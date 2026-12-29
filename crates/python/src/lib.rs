// SPDX-License-Identifier: Apache-2.0
// Copyright © 2026 Au-Zone Technologies. All Rights Reserved.

//! Python bindings for `edgefirst-schemas`.
//!
// pyo3 `#[new]` constructors often exceed 7 args and `to_bytes(&self)` on
// Copy types is the expected pyo3 pattern. Silence these crate-wide.
#![allow(clippy::too_many_arguments, clippy::wrong_self_convention)]
//! The compiled binary IS the `edgefirst.schemas` package — no Python
//! wrapper layer, no `_native` indirection. Submodules
//! (`sensor_msgs`, `std_msgs`, `geometry_msgs`, `edgefirst_msgs`,
//! `foxglove_msgs`, `builtin_interfaces`, `rosgraph_msgs`) are
//! registered into `sys.modules` at module-init time so dotted imports
//! (`from edgefirst.schemas.sensor_msgs import Image`) resolve directly
//! to the in-binary objects.
//!
//! ## Buffer semantics
//!
//! **`from_cdr(buf)`** — zero-copy for `bytes`, safe copy otherwise:
//! - `bytes` → borrowed zero-copy (the message holds a refcount on the
//!   input; no memcpy).
//! - `bytearray` / `memoryview` / other mutable buffer → copied under
//!   the GIL (prevents data races from concurrent Python threads).
//!
//! **`Type(…, data=buf)`** (builders) — always copies the bulk payload
//! into the CDR buffer with the GIL released for the heavy build step.

#[cfg(any(not(Py_LIMITED_API), Py_3_11))]
use std::ffi::{c_int, c_void, CString};
// `c_char` is only used inside the buffer-protocol gates; the cfg
// keeps it from triggering an unused-import warning on abi3-py38.
#[cfg(any(not(Py_LIMITED_API), Py_3_11))]
use std::os::raw::c_char;

use edgefirst_schemas::builtin_interfaces::{Duration, Time};
use edgefirst_schemas::cdr::{decode_fixed, encode_fixed};
use edgefirst_schemas::edgefirst_msgs::{
    controller_status, costmap_status, lidar_info, model_info, obstacle_track, passage,
    planner_status, reason, surface_grid, target, CameraFrame, ControllerStatus, CostmapStatus,
    Date, Detect, DetectBoxView, LidarInfo, LocalTime, Mask, MaskView, Model, ModelInfo,
    ObstacleTrack, ObstacleTrackArray, ObstacleTrackView, Passage, PassageArray, PassageView,
    PlannerStatus, PointSeq, RadarCube, RadarInfo, Reason, ReasonView, SurfaceGrid, Target,
    TargetView, TensorStamped, Track, Vibration,
};
use edgefirst_schemas::foxglove_msgs::{
    FoxgloveCircleAnnotations, FoxgloveColor, FoxgloveCompressedImage, FoxgloveCompressedVideo,
    FoxgloveImageAnnotation, FoxglovePoint2, FoxglovePointAnnotation, FoxglovePointAnnotationView,
    FoxgloveTextAnnotation, FoxgloveTextAnnotationView,
};
use edgefirst_schemas::geometry_msgs::{
    Accel, AccelStamped, AccelWithCovariance, AccelWithCovarianceStamped, Inertia, InertiaStamped,
    Point, Point32, PointStamped, Polygon, PolygonStamped, Pose, Pose2D, PoseArray, PoseStamped,
    PoseWithCovariance, PoseWithCovarianceStamped, Quaternion, QuaternionStamped, Transform,
    TransformStamped, Twist, TwistStamped, TwistWithCovariance, TwistWithCovarianceStamped,
    Vector3, Vector3Stamped, Wrench, WrenchStamped,
};
use edgefirst_schemas::mavros_msgs::{
    Altitude as MavAltitude, EstimatorStatus, ExtendedState, GpsRaw, State as MavState, StatusText,
    SysStatus, TimesyncStatus, VfrHud,
};
use edgefirst_schemas::nav_msgs::{GridCells, MapMetaData, OccupancyGrid, Odometry, Path};
use edgefirst_schemas::rosgraph_msgs::Clock;
use edgefirst_schemas::sensor_msgs::{
    point_field, BatteryState, CameraInfo, CompressedImage, FluidPressure, Image, Imu,
    MagneticField, NavSatFix, NavSatStatus, PointCloud2, PointFieldView, RegionOfInterest,
    RelativeHumidity, Temperature, TimeReference,
};
use edgefirst_schemas::std_msgs::{Bool, ColorRGBA, Header, UInt8};
use edgefirst_schemas::tensor::{Tensor, TensorFields, TensorPlaneView};

#[cfg(any(not(Py_LIMITED_API), Py_3_11))]
use pyo3::exceptions::PyBufferError;
use pyo3::exceptions::PyValueError;
#[cfg(any(not(Py_LIMITED_API), Py_3_11))]
use pyo3::ffi::{self, Py_buffer};
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyType};

// ── Error mapping ────────────────────────────────────────────────────

fn map_cdr_err(e: edgefirst_schemas::cdr::CdrError) -> PyErr {
    PyValueError::new_err(format!("CDR error: {e}"))
}

/// RAII guard for a Python buffer view.
///
/// On non-`abi3` builds and `abi3-py311` the buffer is acquired via
/// `PyObject_GetBuffer` (zero-copy: the slice points directly at the
/// source object's memory and the guard releases it on drop). On
/// `abi3-py38` (where `Py_buffer` isn't in the limited API) we fall back
/// to extracting an owned `Vec<u8>` and exposing its pointer; the slice
/// then points into the guard's owned storage. Either way the
/// `(*const u8, usize)` returned by `buffer_as_bytes()` stays valid for
/// the lifetime of the guard.
#[cfg(any(not(Py_LIMITED_API), Py_3_11))]
pub struct BufferGuard {
    view: Py_buffer,
    acquired: bool,
}

#[cfg(any(not(Py_LIMITED_API), Py_3_11))]
impl BufferGuard {
    fn ptr(&self) -> *const u8 {
        self.view.buf as *const u8
    }
    fn len(&self) -> usize {
        self.view.len as usize
    }
}

#[cfg(any(not(Py_LIMITED_API), Py_3_11))]
impl Drop for BufferGuard {
    fn drop(&mut self) {
        if self.acquired {
            unsafe { ffi::PyBuffer_Release(&mut self.view) };
        }
    }
}

/// Owned-storage variant of `BufferGuard` used on `abi3-py38` where the
/// buffer protocol isn't in the limited API. Holds the bytes alive for
/// the duration of the borrow.
#[cfg(all(Py_LIMITED_API, not(Py_3_11)))]
pub struct BufferGuard {
    _owned: Vec<u8>,
}

/// Acquire a contiguous byte view over a Python buffer-like object.
///
/// Accepts:
///   * `bytes` / `bytearray` — zero-copy on non-abi3, single copy on abi3-py38.
///   * `memoryview` — zero-copy on non-abi3 / abi3-py311; iterated copy on abi3-py38.
///   * `numpy.ndarray` of any dtype — zero-copy on non-abi3 / abi3-py311
///     (the byte payload is exposed regardless of element type); copy on abi3-py38.
///
/// On abi3-py38 the implementation goes through `Vec<u8>::extract()`,
/// which `pyo3` implements over `bytes`/`bytearray` / sequence protocol.
/// Multi-dtype numpy support on abi3-py38 requires the user to call
/// `arr.tobytes()` first.
#[cfg(any(not(Py_LIMITED_API), Py_3_11))]
fn buffer_as_bytes(obj: &Bound<'_, PyAny>) -> PyResult<(BufferGuard, *const u8, usize)> {
    let mut guard = BufferGuard {
        view: unsafe { std::mem::zeroed() },
        acquired: false,
    };
    let rc = unsafe {
        ffi::PyObject_GetBuffer(
            obj.as_ptr(),
            &mut guard.view as *mut Py_buffer,
            ffi::PyBUF_SIMPLE,
        )
    };
    if rc != 0 {
        return Err(PyErr::fetch(obj.py()));
    }
    guard.acquired = true;
    let ptr = guard.ptr();
    let len = guard.len();
    Ok((guard, ptr, len))
}

#[cfg(all(Py_LIMITED_API, not(Py_3_11)))]
fn buffer_as_bytes(obj: &Bound<'_, PyAny>) -> PyResult<(BufferGuard, *const u8, usize)> {
    // Typed numpy / array.array inputs would otherwise be silently
    // truncated: `Vec<u8>::extract` iterates the sequence and casts each
    // element to `u8`, so `np.array([1,2,3], dtype=np.uint16)` produces
    // 3 bytes instead of 6. The shape of the output looks plausible until
    // a value > 255 raises an OverflowError.
    //
    // We detect this BEFORE extract by checking the `itemsize` attribute
    // (numpy ndarrays, array.array, and memoryview all expose it; bytes
    // and bytearray don't). Anything with itemsize > 1 is rejected with
    // a clear message pointing at `arr.tobytes()` as the portable path.
    if let Ok(itemsize_attr) = obj.getattr("itemsize") {
        if let Ok(itemsize) = itemsize_attr.extract::<usize>() {
            if itemsize > 1 {
                return Err(PyValueError::new_err(format!(
                    "input has itemsize={} bytes per element; abi3-py38 builds \
                     reject typed buffers (Py_buffer is not in the limited API \
                     at this floor). Pass `arr.tobytes()` for typed numpy \
                     arrays, or rebuild with `--no-default-features --features \
                     abi3-py311` for the zero-copy typed-buffer path.",
                    itemsize
                )));
            }
        }
    }
    let owned: Vec<u8> = obj.extract().map_err(|e| {
        PyValueError::new_err(format!("expected bytes / bytearray / sequence of u8: {e}"))
    })?;
    let ptr = owned.as_ptr();
    let len = owned.len();
    Ok((BufferGuard { _owned: owned }, ptr, len))
}

/// Copy bytes from a Python buffer-protocol object while holding the GIL.
///
/// This ensures safety with mutable sources (bytearray, memoryview):
/// the GIL prevents other Python threads from mutating the buffer while
/// we copy. For immutable `bytes` inputs this is still a memcpy — a
/// future `PyBuf` zero-copy path can avoid this for readonly sources.
fn copy_buffer(buf: &Bound<'_, PyAny>) -> PyResult<Vec<u8>> {
    let (pybuf, ptr, len) = buffer_as_bytes(buf)?;
    // Safety: buffer is locked via buffer protocol and GIL is held,
    // so no other Python thread can mutate or deallocate the memory.
    let owned = unsafe { std::slice::from_raw_parts(ptr, len) }.to_vec();
    drop(pybuf);
    Ok(owned)
}

// ── PyBuf — zero-copy or owned CDR buffer ───────────────────────────

/// A CDR buffer that is either owned (`Vec<u8>`) or borrowed zero-copy
/// from a Python `bytes` object.
///
/// # Safety invariants
///
/// For `Borrowed`:
/// - `obj` is a `Py<PyBytes>` whose refcount keeps the underlying
///   CPython bytes object alive (preventing GC).
/// - `ptr` and `len` are derived from the immutable bytes buffer and
///   remain valid for the lifetime of `obj`. CPython `bytes` objects
///   never move or reallocate their internal buffer.
/// - Concurrent reads are safe because the bytes content is immutable.
pub enum PyBuf {
    Owned(Vec<u8>),
    Borrowed {
        obj: Py<PyBytes>,
        ptr: *const u8,
        len: usize,
    },
}

// Safety: Py<PyBytes> is Send+Sync. The raw pointer is derived from an
// immutable bytes object whose lifetime is held by `obj`. Concurrent
// reads of immutable data are safe (same reasoning as &[u8]: Sync).
unsafe impl Send for PyBuf {}
unsafe impl Sync for PyBuf {}

impl AsRef<[u8]> for PyBuf {
    #[inline]
    fn as_ref(&self) -> &[u8] {
        match self {
            PyBuf::Owned(v) => v.as_ref(),
            // Safety: ptr/len are derived from a Py<PyBytes> that is kept
            // alive by the `obj` field. Bytes content is immutable.
            PyBuf::Borrowed { ptr, len, .. } => unsafe { std::slice::from_raw_parts(*ptr, *len) },
        }
    }
}

/// Acquire a CDR buffer from a Python object, choosing zero-copy or copy
/// based on mutability.
///
/// - `bytes` input → zero-copy `PyBuf::Borrowed` (no memcpy)
/// - `bytearray` / `memoryview` / other → copied `PyBuf::Owned` (GIL-safe)
fn smart_buffer(buf: &Bound<'_, PyAny>) -> PyResult<PyBuf> {
    // Fast path: if it's a `bytes` object, borrow zero-copy.
    if let Ok(pybytes) = buf.cast::<PyBytes>() {
        let slice = pybytes.as_bytes();
        let ptr = slice.as_ptr();
        let len = slice.len();
        let obj: Py<PyBytes> = pybytes.clone().unbind();
        return Ok(PyBuf::Borrowed { obj, ptr, len });
    }
    // Slow path: copy under GIL for mutable buffer safety.
    let owned = copy_buffer(buf)?;
    Ok(PyBuf::Owned(owned))
}

// ── BorrowedBuf — buffer-protocol view with parent lifetime ─────────

/// A read-only byte view that exposes a slice of a parent message's CDR
/// buffer via the Python buffer protocol. Lifetime is tied to the parent
/// through the `obj` field of `Py_buffer`, which Python's buffer machinery
/// keeps alive for the duration of any consumer (numpy, memoryview, etc.).
#[pyclass(name = "BorrowedBuf", module = "edgefirst.schemas", frozen)]
pub struct BorrowedBuf {
    /// Owner kept alive while this view exists. `()` is a placeholder so
    /// instances constructed from raw pointers + an explicit Python parent
    /// stay sound; in practice the parent ref is held via the buffer
    /// protocol's `obj` slot once `__getbuffer__` runs.
    parent: Py<PyAny>,
    /// Stored as `usize` to be `Send` — reconstructed in `__getbuffer__`.
    ptr: usize,
    len: usize,
}

unsafe impl Send for BorrowedBuf {}
unsafe impl Sync for BorrowedBuf {}

impl BorrowedBuf {
    /// SAFETY: `ptr` must point to `len` bytes that remain valid as long
    /// as `parent` is alive. The parent must be the Python wrapper around
    /// the Rust message that owns the buffer.
    unsafe fn new(parent: Py<PyAny>, ptr: *const u8, len: usize) -> Self {
        Self {
            parent,
            ptr: ptr as usize,
            len,
        }
    }
}

#[pymethods]
impl BorrowedBuf {
    fn __len__(&self) -> usize {
        self.len
    }

    fn __repr__(&self) -> String {
        format!("BorrowedBuf(len={})", self.len)
    }

    /// Materialize a Python `bytes` copy of the view.
    fn tobytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        let slice = unsafe { std::slice::from_raw_parts(self.ptr as *const u8, self.len) };
        PyBytes::new(py, slice)
    }

    /// Return a memoryview-or-bytes view of the parent's bytes.
    ///
    /// On non-`abi3` builds and `abi3-py311`+ this returns a
    /// ``memoryview`` that aliases the parent's bytes (zero-copy). The
    /// memoryview's lifetime is anchored to the parent message via the
    /// buffer protocol's ``obj`` slot, so the parent stays alive for as
    /// long as the memoryview is held — even if the local
    /// ``BorrowedBuf`` reference is dropped first.
    ///
    /// On `abi3-py38` the buffer protocol isn't in the limited API, so
    /// there is no safe way to construct a parent-anchored memoryview.
    /// In that build mode `view()` returns a fresh ``bytes`` copy
    /// instead — one memcpy as the safety tradeoff for the older Python
    /// floor. The same call site works on both ABI levels: callers can
    /// always treat the result as a bytes-like object.
    #[cfg(any(not(Py_LIMITED_API), Py_3_11))]
    fn view(slf: Bound<'_, Self>) -> PyResult<Py<PyAny>> {
        // `PyMemoryView_FromObject` invokes our `__getbuffer__`, which
        // sets the `obj` slot to keep the parent alive. The resulting
        // memoryview holds a strong reference to this `BorrowedBuf`
        // (and therefore to the message that owns the bytes) for its
        // entire lifetime.
        let py = slf.py();
        let obj_ptr = slf.into_ptr();
        let mem = unsafe { pyo3::ffi::PyMemoryView_FromObject(obj_ptr) };
        // `PyMemoryView_FromObject` does NOT steal `obj_ptr`; release
        // our scratch reference now that the memoryview owns its own.
        unsafe { pyo3::ffi::Py_DECREF(obj_ptr) };
        unsafe { Bound::from_owned_ptr_or_err(py, mem) }.map(Bound::unbind)
    }

    #[cfg(all(Py_LIMITED_API, not(Py_3_11)))]
    fn view<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        // abi3-py38 has no buffer protocol in the limited API and
        // `PyMemoryView_FromMemory` returns a memoryview without any
        // owner — that's a use-after-free waiting to happen if the
        // parent is collected before the memoryview. Return `bytes`
        // (one copy) instead, matching the call shape on Py 3.11+
        // (both branches return bytes-like objects).
        self.tobytes(py)
    }

    /// Strong reference to the parent message keeping this view valid.
    #[getter]
    fn parent(&self, py: Python<'_>) -> Py<PyAny> {
        self.parent.clone_ref(py)
    }

    /// `__getbuffer__` is part of the buffer protocol but not in the
    /// limited API until Python 3.11. When building with abi3-py38 the
    /// cfg below evaluates false and the slot is omitted; consumers
    /// must use ``tobytes()`` (one copy) or ``view()`` (also one copy
    /// on that ABI) for byte access. On non-abi3 / abi3-py311 builds
    /// this stays in and ``np.frombuffer(buf)`` / ``memoryview(buf)``
    /// work directly with proper parent lifetime anchoring.
    #[cfg(any(not(Py_LIMITED_API), Py_3_11))]
    unsafe fn __getbuffer__(
        slf: Bound<'_, Self>,
        view: *mut Py_buffer,
        _flags: c_int,
    ) -> PyResult<()> {
        if view.is_null() {
            return Err(PyBufferError::new_err("null buffer view"));
        }
        // Allocate state (format CString + shape array) before any
        // fallible op on `slf` — if `slf.into_ptr()` later fails, we
        // leak only the box, not a half-initialised Py_buffer.
        let inner = slf.borrow();
        let state = Box::new(BufferViewState {
            format: CString::new("B").unwrap(),
            shape: [inner.len as isize],
        });
        // `Box::into_raw` transfers ownership; `__releasebuffer__`
        // reclaims via `Box::from_raw` on the same pointer.
        let state_ptr = Box::into_raw(state);
        unsafe {
            (*view).buf = inner.ptr as *mut c_void;
            (*view).len = inner.len as isize;
            (*view).itemsize = 1;
            (*view).readonly = 1;
            (*view).ndim = 1;
            (*view).format = (*state_ptr).format.as_ptr() as *mut c_char;
            // PEP 3118: when `ndim >= 1`, `shape` MUST be a non-null
            // pointer to `ndim` `Py_ssize_t` values. NumPy's
            // `PyArray_FromBuffer` (and `np.frombuffer(...)`)
            // dereferences `shape[0]` unconditionally — leaving it
            // null would crash the consumer. We carry the storage in
            // the boxed `BufferViewState`.
            (*view).shape = (*state_ptr).shape.as_mut_ptr();
            // `strides == NULL` is valid for C-contiguous buffers per
            // PEP 3118; consumers compute strides from
            // `shape × itemsize`. No allocation needed.
            (*view).strides = std::ptr::null_mut();
            (*view).suboffsets = std::ptr::null_mut();
            (*view).internal = state_ptr as *mut c_void;
            (*view).obj = slf.into_ptr();
        }
        Ok(())
    }

    #[cfg(any(not(Py_LIMITED_API), Py_3_11))]
    unsafe fn __releasebuffer__(&self, view: *mut Py_buffer) {
        if view.is_null() {
            return;
        }
        let state_ptr = unsafe { (*view).internal as *mut BufferViewState };
        if !state_ptr.is_null() {
            // Reclaim the boxed CString + shape allocated in
            // `__getbuffer__`. Single drop handles both fields.
            drop(unsafe { Box::from_raw(state_ptr) });
            unsafe { (*view).internal = std::ptr::null_mut() };
        }
    }
}

/// Per-view state owned by `Py_buffer.internal` — one allocation
/// covers the format CString and the 1-element shape array. PEP 3118
/// requires `shape` to be a non-null pointer to `ndim` `Py_ssize_t`
/// values when `ndim >= 1`; this struct holds that storage while the
/// parent `BorrowedBuf` keeps the byte payload alive via
/// `Py_buffer.obj`.
#[cfg(any(not(Py_LIMITED_API), Py_3_11))]
struct BufferViewState {
    /// `as_ptr()` lifetime is tied to the box; `Py_buffer.format`
    /// reads the C string via that pointer for the consumer's lifetime.
    format: CString,
    /// 1-D byte buffer ⇒ shape is a single-element array `[len]`.
    shape: [isize; 1],
}

// ── Time / Duration ─────────────────────────────────────────────────

/// Common helper used by every CdrFixed pyclass for the round-trip
/// encode/decode pair so we don't repeat the boilerplate per type.
///
/// Decode a small fixed-size CdrFixed type from a Python buffer.
/// These are tiny (8–56 bytes), so we decode under the GIL without
/// releasing it — the buffer protocol lock prevents races.
fn cdrfixed_decode<T: edgefirst_schemas::cdr::CdrFixed>(
    _py: Python<'_>,
    buf: &Bound<'_, PyAny>,
) -> PyResult<T> {
    let (pybuf, ptr, len) = buffer_as_bytes(buf)?;
    // Safety: buffer locked via protocol, GIL held — no races possible.
    let slice = unsafe { std::slice::from_raw_parts(ptr, len) };
    let val = decode_fixed::<T>(slice);
    drop(pybuf);
    val.map_err(map_cdr_err)
}

fn cdrfixed_encode<'py, T: edgefirst_schemas::cdr::CdrFixed>(
    py: Python<'py>,
    val: &T,
) -> PyResult<Bound<'py, PyBytes>> {
    let bytes = encode_fixed(val).map_err(map_cdr_err)?;
    Ok(PyBytes::new(py, &bytes))
}

/// `builtin_interfaces.Time` — seconds (i32) + nanoseconds (u32).
#[pyclass(
    name = "Time",
    module = "edgefirst.schemas.builtin_interfaces",
    frozen,
    from_py_object
)]
#[derive(Clone, Copy)]
pub struct PyTime(pub Time);

#[pymethods]
impl PyTime {
    #[new]
    #[pyo3(signature = (sec=0, nanosec=0))]
    fn new(sec: i32, nanosec: u32) -> Self {
        Self(Time { sec, nanosec })
    }

    #[staticmethod]
    fn from_nanos(nanos: u64) -> Self {
        Self(Time::from_nanos(nanos))
    }

    fn to_nanos(&self) -> Option<u64> {
        self.0.to_nanos()
    }

    #[getter]
    fn sec(&self) -> i32 {
        self.0.sec
    }
    #[getter]
    fn nanosec(&self) -> u32 {
        self.0.nanosec
    }

    /// Encode this `Time` as a standalone CDR buffer (header + 8 bytes).
    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        cdrfixed_encode(py, &self.0)
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        Ok(Self(cdrfixed_decode::<Time>(py, buf)?))
    }

    fn __repr__(&self) -> String {
        format!("Time(sec={}, nanosec={})", self.0.sec, self.0.nanosec)
    }

    fn __eq__(&self, other: &Self) -> bool {
        self.0 == other.0
    }

    fn __hash__(&self) -> u64 {
        ((self.0.sec as u64) << 32) | self.0.nanosec as u64
    }
}

/// `builtin_interfaces.Duration` — seconds (i32) + nanoseconds (u32).
#[pyclass(
    name = "Duration",
    module = "edgefirst.schemas.builtin_interfaces",
    frozen,
    from_py_object
)]
#[derive(Clone, Copy)]
pub struct PyDuration(pub Duration);

#[pymethods]
impl PyDuration {
    #[new]
    #[pyo3(signature = (sec=0, nanosec=0))]
    fn new(sec: i32, nanosec: u32) -> Self {
        Self(Duration { sec, nanosec })
    }

    #[getter]
    fn sec(&self) -> i32 {
        self.0.sec
    }
    #[getter]
    fn nanosec(&self) -> u32 {
        self.0.nanosec
    }

    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        cdrfixed_encode(py, &self.0)
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        Ok(Self(cdrfixed_decode::<Duration>(py, buf)?))
    }

    fn __repr__(&self) -> String {
        format!("Duration(sec={}, nanosec={})", self.0.sec, self.0.nanosec)
    }

    fn __eq__(&self, other: &Self) -> bool {
        self.0 == other.0
    }

    // Hash matches PyTime's encoding so a (sec, nanosec) pair maps the
    // same way regardless of which type wraps it. Required for Python
    // hash/eq consistency: classes that define __eq__ without __hash__
    // are unhashable, breaking dict/set membership.
    fn __hash__(&self) -> u64 {
        ((self.0.sec as u64) << 32) | self.0.nanosec as u64
    }
}

// ── ColorRGBA (CdrFixed, std_msgs) ──────────────────────────────────

#[pyclass(
    name = "ColorRGBA",
    module = "edgefirst.schemas.std_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone, Copy)]
pub struct PyColorRGBA(pub ColorRGBA);

#[pymethods]
impl PyColorRGBA {
    #[new]
    #[pyo3(signature = (r=0.0, g=0.0, b=0.0, a=0.0))]
    fn new(r: f32, g: f32, b: f32, a: f32) -> Self {
        Self(ColorRGBA { r, g, b, a })
    }

    #[getter]
    fn r(&self) -> f32 {
        self.0.r
    }
    #[getter]
    fn g(&self) -> f32 {
        self.0.g
    }
    #[getter]
    fn b(&self) -> f32 {
        self.0.b
    }
    #[getter]
    fn a(&self) -> f32 {
        self.0.a
    }

    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        cdrfixed_encode(py, &self.0)
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        Ok(Self(cdrfixed_decode::<ColorRGBA>(py, buf)?))
    }

    fn __repr__(&self) -> String {
        format!(
            "ColorRGBA(r={}, g={}, b={}, a={})",
            self.0.r, self.0.g, self.0.b, self.0.a
        )
    }
}

// ── Bool / UInt8 (CdrFixed, std_msgs) ───────────────────────────────

/// `std_msgs.Bool` — a single boolean.
#[pyclass(
    name = "Bool",
    module = "edgefirst.schemas.std_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone, Copy)]
pub struct PyStdBool(pub Bool);

#[pymethods]
impl PyStdBool {
    #[new]
    #[pyo3(signature = (data=false))]
    fn new(data: bool) -> Self {
        Self(Bool { data })
    }

    #[getter]
    fn data(&self) -> bool {
        self.0.data
    }

    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        cdrfixed_encode(py, &self.0)
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        Ok(Self(cdrfixed_decode::<Bool>(py, buf)?))
    }

    fn __repr__(&self) -> String {
        format!("Bool(data={})", if self.0.data { "True" } else { "False" })
    }
}

/// `std_msgs.UInt8` — a single unsigned 8-bit integer.
#[pyclass(
    name = "UInt8",
    module = "edgefirst.schemas.std_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone, Copy)]
pub struct PyStdUInt8(pub UInt8);

#[pymethods]
impl PyStdUInt8 {
    #[new]
    #[pyo3(signature = (data=0))]
    fn new(data: u8) -> Self {
        Self(UInt8 { data })
    }

    #[getter]
    fn data(&self) -> u8 {
        self.0.data
    }

    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        cdrfixed_encode(py, &self.0)
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        Ok(Self(cdrfixed_decode::<UInt8>(py, buf)?))
    }

    fn __repr__(&self) -> String {
        format!("UInt8(data={})", self.0.data)
    }
}

// ── geometry_msgs CdrFixed types ────────────────────────────────────

#[pyclass(
    name = "Vector3",
    module = "edgefirst.schemas.geometry_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone, Copy)]
pub struct PyVector3(pub Vector3);

#[pymethods]
impl PyVector3 {
    #[new]
    #[pyo3(signature = (x=0.0, y=0.0, z=0.0))]
    fn new(x: f64, y: f64, z: f64) -> Self {
        Self(Vector3 { x, y, z })
    }
    #[getter]
    fn x(&self) -> f64 {
        self.0.x
    }
    #[getter]
    fn y(&self) -> f64 {
        self.0.y
    }
    #[getter]
    fn z(&self) -> f64 {
        self.0.z
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        cdrfixed_encode(py, &self.0)
    }
    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        Ok(Self(cdrfixed_decode::<Vector3>(py, buf)?))
    }
    fn __repr__(&self) -> String {
        format!("Vector3(x={}, y={}, z={})", self.0.x, self.0.y, self.0.z)
    }
}

#[pyclass(
    name = "Point",
    module = "edgefirst.schemas.geometry_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone, Copy)]
pub struct PyPoint(pub Point);

#[pymethods]
impl PyPoint {
    #[new]
    #[pyo3(signature = (x=0.0, y=0.0, z=0.0))]
    fn new(x: f64, y: f64, z: f64) -> Self {
        Self(Point { x, y, z })
    }
    #[getter]
    fn x(&self) -> f64 {
        self.0.x
    }
    #[getter]
    fn y(&self) -> f64 {
        self.0.y
    }
    #[getter]
    fn z(&self) -> f64 {
        self.0.z
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        cdrfixed_encode(py, &self.0)
    }
    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        Ok(Self(cdrfixed_decode::<Point>(py, buf)?))
    }
    fn __repr__(&self) -> String {
        format!("Point(x={}, y={}, z={})", self.0.x, self.0.y, self.0.z)
    }
}

#[pyclass(
    name = "Point32",
    module = "edgefirst.schemas.geometry_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone, Copy)]
pub struct PyPoint32(pub Point32);

#[pymethods]
impl PyPoint32 {
    #[new]
    #[pyo3(signature = (x=0.0, y=0.0, z=0.0))]
    fn new(x: f32, y: f32, z: f32) -> Self {
        Self(Point32 { x, y, z })
    }
    #[getter]
    fn x(&self) -> f32 {
        self.0.x
    }
    #[getter]
    fn y(&self) -> f32 {
        self.0.y
    }
    #[getter]
    fn z(&self) -> f32 {
        self.0.z
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        cdrfixed_encode(py, &self.0)
    }
    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        Ok(Self(cdrfixed_decode::<Point32>(py, buf)?))
    }
    fn __repr__(&self) -> String {
        format!("Point32(x={}, y={}, z={})", self.0.x, self.0.y, self.0.z)
    }
}

#[pyclass(
    name = "Quaternion",
    module = "edgefirst.schemas.geometry_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone, Copy)]
pub struct PyQuaternion(pub Quaternion);

#[pymethods]
impl PyQuaternion {
    #[new]
    #[pyo3(signature = (x=0.0, y=0.0, z=0.0, w=1.0))]
    fn new(x: f64, y: f64, z: f64, w: f64) -> Self {
        Self(Quaternion { x, y, z, w })
    }
    #[getter]
    fn x(&self) -> f64 {
        self.0.x
    }
    #[getter]
    fn y(&self) -> f64 {
        self.0.y
    }
    #[getter]
    fn z(&self) -> f64 {
        self.0.z
    }
    #[getter]
    fn w(&self) -> f64 {
        self.0.w
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        cdrfixed_encode(py, &self.0)
    }
    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        Ok(Self(cdrfixed_decode::<Quaternion>(py, buf)?))
    }
    fn __repr__(&self) -> String {
        format!(
            "Quaternion(x={}, y={}, z={}, w={})",
            self.0.x, self.0.y, self.0.z, self.0.w
        )
    }
}

#[pyclass(
    name = "Pose2D",
    module = "edgefirst.schemas.geometry_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone, Copy)]
pub struct PyPose2D(pub Pose2D);

#[pymethods]
impl PyPose2D {
    #[new]
    #[pyo3(signature = (x=0.0, y=0.0, theta=0.0))]
    fn new(x: f64, y: f64, theta: f64) -> Self {
        Self(Pose2D { x, y, theta })
    }
    #[getter]
    fn x(&self) -> f64 {
        self.0.x
    }
    #[getter]
    fn y(&self) -> f64 {
        self.0.y
    }
    #[getter]
    fn theta(&self) -> f64 {
        self.0.theta
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        cdrfixed_encode(py, &self.0)
    }
    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        Ok(Self(cdrfixed_decode::<Pose2D>(py, buf)?))
    }
    fn __repr__(&self) -> String {
        format!(
            "Pose2D(x={}, y={}, theta={})",
            self.0.x, self.0.y, self.0.theta
        )
    }
}

#[pyclass(
    name = "Pose",
    module = "edgefirst.schemas.geometry_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone, Copy)]
pub struct PyPose(pub Pose);

#[pymethods]
impl PyPose {
    #[new]
    #[pyo3(signature = (position=None, orientation=None))]
    fn new(position: Option<PyPoint>, orientation: Option<PyQuaternion>) -> Self {
        Self(Pose {
            position: position.map(|p| p.0).unwrap_or(Point {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            }),
            orientation: orientation.map(|q| q.0).unwrap_or(Quaternion {
                x: 0.0,
                y: 0.0,
                z: 0.0,
                w: 1.0,
            }),
        })
    }
    #[getter]
    fn position(&self) -> PyPoint {
        PyPoint(self.0.position)
    }
    #[getter]
    fn orientation(&self) -> PyQuaternion {
        PyQuaternion(self.0.orientation)
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        cdrfixed_encode(py, &self.0)
    }
    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        Ok(Self(cdrfixed_decode::<Pose>(py, buf)?))
    }
    fn __repr__(&self) -> String {
        format!(
            "Pose(position={:?}, orientation={:?})",
            self.0.position, self.0.orientation
        )
    }
}

#[pyclass(
    name = "Transform",
    module = "edgefirst.schemas.geometry_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone, Copy)]
pub struct PyTransform(pub Transform);

#[pymethods]
impl PyTransform {
    #[new]
    #[pyo3(signature = (translation=None, rotation=None))]
    fn new(translation: Option<PyVector3>, rotation: Option<PyQuaternion>) -> Self {
        Self(Transform {
            translation: translation.map(|v| v.0).unwrap_or(Vector3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            }),
            rotation: rotation.map(|q| q.0).unwrap_or(Quaternion {
                x: 0.0,
                y: 0.0,
                z: 0.0,
                w: 1.0,
            }),
        })
    }
    #[getter]
    fn translation(&self) -> PyVector3 {
        PyVector3(self.0.translation)
    }
    #[getter]
    fn rotation(&self) -> PyQuaternion {
        PyQuaternion(self.0.rotation)
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        cdrfixed_encode(py, &self.0)
    }
    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        Ok(Self(cdrfixed_decode::<Transform>(py, buf)?))
    }
}

#[pyclass(
    name = "Twist",
    module = "edgefirst.schemas.geometry_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone, Copy)]
pub struct PyTwist(pub Twist);

#[pymethods]
impl PyTwist {
    #[new]
    #[pyo3(signature = (linear=None, angular=None))]
    fn new(linear: Option<PyVector3>, angular: Option<PyVector3>) -> Self {
        Self(Twist {
            linear: linear.map(|v| v.0).unwrap_or(Vector3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            }),
            angular: angular.map(|v| v.0).unwrap_or(Vector3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            }),
        })
    }
    #[getter]
    fn linear(&self) -> PyVector3 {
        PyVector3(self.0.linear)
    }
    #[getter]
    fn angular(&self) -> PyVector3 {
        PyVector3(self.0.angular)
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        cdrfixed_encode(py, &self.0)
    }
    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        Ok(Self(cdrfixed_decode::<Twist>(py, buf)?))
    }
}

// ── Header (buffer-backed) ──────────────────────────────────────────

/// `std_msgs.Header` — `stamp` + `frame_id`. Backs onto an owned CDR
/// buffer; metadata fields read directly from the buffer at known offsets.
#[pyclass(name = "Header", module = "edgefirst.schemas.std_msgs", frozen)]
pub struct PyHeader {
    inner: Header<PyBuf>,
}

#[pymethods]
impl PyHeader {
    #[new]
    #[pyo3(signature = (stamp=None, frame_id=""))]
    fn new(stamp: Option<PyTime>, frame_id: &str) -> PyResult<Self> {
        let stamp = stamp.map(|t| t.0).unwrap_or(Time { sec: 0, nanosec: 0 });
        let inner = Header::builder()
            .stamp(stamp)
            .frame_id(frame_id)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    /// Decode an existing CDR buffer. Currently copies the buffer into a
    /// `Vec<u8>` (memcpy path); zero-copy borrow lands in phase 2.
    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = Header::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }

    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }

    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.cdr_size()
    }

    /// Return the full CDR buffer as `bytes` (one copy).
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }

    fn __repr__(&self) -> String {
        format!(
            "Header(stamp={:?}, frame_id={:?})",
            self.inner.stamp(),
            self.inner.frame_id()
        )
    }
}

// ── Image (buffer-backed, canonical heavy type) ──────────────────────

/// `sensor_msgs.Image` — owned CDR buffer with O(1) field accessors.
///
/// Construction copies the bulk `data` payload once into the CDR buffer
/// (GIL released). Read-side `data()` returns a `BorrowedBuf` exposing the
/// in-buffer payload via the buffer protocol — zero-copy for `np.frombuffer`,
/// `memoryview`, etc.
#[pyclass(name = "Image", module = "edgefirst.schemas.sensor_msgs", frozen)]
pub struct PyImage {
    inner: Image<PyBuf>,
}

#[pymethods]
impl PyImage {
    #[new]
    #[pyo3(signature = (
        header,
        height,
        width,
        encoding,
        is_bigendian,
        step,
        data,
    ))]
    fn new(
        py: Python<'_>,
        header: &PyHeader,
        height: u32,
        width: u32,
        encoding: &str,
        is_bigendian: u8,
        step: u32,
        data: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let data_owned = copy_buffer(data)?;
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let encoding_owned = encoding.to_string();

        let inner = py.detach(move || {
            Image::builder()
                .stamp(stamp)
                .frame_id(frame_id.as_str())
                .height(height)
                .width(width)
                .encoding(encoding_owned.as_str())
                .is_bigendian(is_bigendian)
                .step(step)
                .data(&data_owned)
                .build()
        });
        let inner = inner.map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    /// Decode an existing CDR buffer. Phase 1 copies; phase 2 will offer a
    /// zero-copy borrow path.
    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = Image::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn height(&self) -> u32 {
        self.inner.height()
    }
    #[getter]
    fn width(&self) -> u32 {
        self.inner.width()
    }
    #[getter]
    fn encoding(&self) -> &str {
        self.inner.encoding()
    }
    #[getter]
    fn is_bigendian(&self) -> u8 {
        self.inner.is_bigendian()
    }
    #[getter]
    fn step(&self) -> u32 {
        self.inner.step()
    }

    /// Zero-copy view of the pixel data backed by this Image's CDR buffer.
    /// Returns a `BorrowedBuf` that exposes the buffer protocol.
    #[getter]
    fn data(slf: Bound<'_, Self>) -> PyResult<Py<BorrowedBuf>> {
        let py = slf.py();
        let (ptr, len) = {
            let s = slf.borrow();
            let d = s.inner.data();
            (d.as_ptr(), d.len())
        };
        let parent: Py<PyAny> = slf.into_any().unbind();
        let view = unsafe { BorrowedBuf::new(parent, ptr, len) };
        Py::new(py, view)
    }

    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.cdr_size()
    }

    /// Return the full CDR buffer as `bytes` (one copy). Use this when
    /// publishing to a transport that requires owned bytes.
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }

    /// Zero-copy view of the full CDR buffer (header + payload).
    fn cdr_view(slf: Bound<'_, Self>) -> PyResult<Py<BorrowedBuf>> {
        let py = slf.py();
        let (ptr, len) = {
            let s = slf.borrow();
            let b = s.inner.as_cdr();
            (b.as_ptr(), b.len())
        };
        let parent: Py<PyAny> = slf.into_any().unbind();
        let view = unsafe { BorrowedBuf::new(parent, ptr, len) };
        Py::new(py, view)
    }

    fn __repr__(&self) -> String {
        format!(
            "Image(stamp={:?}, frame_id={:?}, height={}, width={}, encoding={:?}, step={}, data=<{} bytes>)",
            self.inner.stamp(),
            self.inner.frame_id(),
            self.inner.height(),
            self.inner.width(),
            self.inner.encoding(),
            self.inner.step(),
            self.inner.data().len(),
        )
    }
}

// ── Clock (rosgraph_msgs, CdrFixed) ─────────────────────────────────

/// `rosgraph_msgs.Clock` — a single `Time` value used for the ROS 2
/// /clock topic.
#[pyclass(
    name = "Clock",
    module = "edgefirst.schemas.rosgraph_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone, Copy)]
pub struct PyClock(pub Clock);

#[pymethods]
impl PyClock {
    #[new]
    #[pyo3(signature = (clock=None))]
    fn new(clock: Option<PyTime>) -> Self {
        Self(Clock {
            clock: clock.map(|t| t.0).unwrap_or(Time { sec: 0, nanosec: 0 }),
        })
    }

    #[getter]
    fn clock(&self) -> PyTime {
        PyTime(self.0.clock)
    }

    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        cdrfixed_encode(py, &self.0)
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        Ok(Self(cdrfixed_decode::<Clock>(py, buf)?))
    }

    fn __repr__(&self) -> String {
        format!(
            "Clock(clock=Time(sec={}, nanosec={}))",
            self.0.clock.sec, self.0.clock.nanosec
        )
    }
}

// ── NavSatStatus (sensor_msgs, CdrFixed) ────────────────────────────

/// `sensor_msgs.NavSatStatus` — GNSS fix status + service bitmask.
///
/// Status constants (per ROS 2 spec):
///     -1 = NO_FIX, 0 = FIX, 1 = SBAS_FIX, 2 = GBAS_FIX
///
/// Service bitmask:
///     0x01 = GPS, 0x02 = GLONASS, 0x04 = COMPASS, 0x08 = GALILEO
#[pyclass(
    name = "NavSatStatus",
    module = "edgefirst.schemas.sensor_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone, Copy)]
pub struct PyNavSatStatus(pub NavSatStatus);

#[pymethods]
impl PyNavSatStatus {
    #[new]
    #[pyo3(signature = (status=0, service=0))]
    fn new(status: i8, service: u16) -> Self {
        Self(NavSatStatus { status, service })
    }

    #[getter]
    fn status(&self) -> i8 {
        self.0.status
    }
    #[getter]
    fn service(&self) -> u16 {
        self.0.service
    }

    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        cdrfixed_encode(py, &self.0)
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        Ok(Self(cdrfixed_decode::<NavSatStatus>(py, buf)?))
    }

    fn __repr__(&self) -> String {
        format!(
            "NavSatStatus(status={}, service={})",
            self.0.status, self.0.service
        )
    }
}

// ── RegionOfInterest (sensor_msgs, CdrFixed) ────────────────────────

/// `sensor_msgs.RegionOfInterest` — sub-window of a camera image.
#[pyclass(
    name = "RegionOfInterest",
    module = "edgefirst.schemas.sensor_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone, Copy)]
pub struct PyRegionOfInterest(pub RegionOfInterest);

#[pymethods]
impl PyRegionOfInterest {
    #[new]
    #[pyo3(signature = (x_offset=0, y_offset=0, height=0, width=0, do_rectify=false))]
    fn new(x_offset: u32, y_offset: u32, height: u32, width: u32, do_rectify: bool) -> Self {
        Self(RegionOfInterest {
            x_offset,
            y_offset,
            height,
            width,
            do_rectify,
        })
    }

    #[getter]
    fn x_offset(&self) -> u32 {
        self.0.x_offset
    }
    #[getter]
    fn y_offset(&self) -> u32 {
        self.0.y_offset
    }
    #[getter]
    fn height(&self) -> u32 {
        self.0.height
    }
    #[getter]
    fn width(&self) -> u32 {
        self.0.width
    }
    #[getter]
    fn do_rectify(&self) -> bool {
        self.0.do_rectify
    }

    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        cdrfixed_encode(py, &self.0)
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        Ok(Self(cdrfixed_decode::<RegionOfInterest>(py, buf)?))
    }

    fn __repr__(&self) -> String {
        format!(
            "RegionOfInterest(x_offset={}, y_offset={}, height={}, width={}, do_rectify={})",
            self.0.x_offset, self.0.y_offset, self.0.height, self.0.width, self.0.do_rectify
        )
    }
}

// ── Date (edgefirst_msgs, CdrFixed) ─────────────────────────────────

/// `edgefirst_msgs.Date` — calendar date used by `LocalTime`.
#[pyclass(
    name = "Date",
    module = "edgefirst.schemas.edgefirst_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone, Copy)]
pub struct PyDate(pub Date);

#[pymethods]
impl PyDate {
    #[new]
    #[pyo3(signature = (year=1970, month=1, day=1))]
    fn new(year: u16, month: u8, day: u8) -> Self {
        Self(Date { year, month, day })
    }

    #[getter]
    fn year(&self) -> u16 {
        self.0.year
    }
    #[getter]
    fn month(&self) -> u8 {
        self.0.month
    }
    #[getter]
    fn day(&self) -> u8 {
        self.0.day
    }

    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        cdrfixed_encode(py, &self.0)
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        Ok(Self(cdrfixed_decode::<Date>(py, buf)?))
    }

    fn __repr__(&self) -> String {
        format!(
            "Date(year={}, month={}, day={})",
            self.0.year, self.0.month, self.0.day
        )
    }
}

// ── CompressedImage (sensor_msgs, buffer-backed) ────────────────────

/// `sensor_msgs.CompressedImage` — JPEG/PNG/etc. encoded image.
#[pyclass(
    name = "CompressedImage",
    module = "edgefirst.schemas.sensor_msgs",
    frozen
)]
pub struct PyCompressedImage {
    inner: CompressedImage<PyBuf>,
}

#[pymethods]
impl PyCompressedImage {
    #[new]
    #[pyo3(signature = (header, format, data))]
    fn new(
        py: Python<'_>,
        header: &PyHeader,
        format: &str,
        data: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let data_owned = copy_buffer(data)?;
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let format_owned = format.to_string();

        let inner = py.detach(move || {
            CompressedImage::builder()
                .stamp(stamp)
                .frame_id(frame_id.as_str())
                .format(format_owned.as_str())
                .data(&data_owned)
                .build()
        });
        let inner = inner.map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = CompressedImage::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn format(&self) -> &str {
        self.inner.format()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.cdr_size()
    }

    /// Zero-copy view of the encoded image bytes.
    #[getter]
    fn data(slf: Bound<'_, Self>) -> PyResult<Py<BorrowedBuf>> {
        let py = slf.py();
        let (ptr, len) = {
            let s = slf.borrow();
            let d = s.inner.data();
            (d.as_ptr(), d.len())
        };
        let parent: Py<PyAny> = slf.into_any().unbind();
        let view = unsafe { BorrowedBuf::new(parent, ptr, len) };
        Py::new(py, view)
    }

    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }

    fn __repr__(&self) -> String {
        format!(
            "CompressedImage(stamp={:?}, frame_id={:?}, format={:?}, data=<{} bytes>)",
            self.inner.stamp(),
            self.inner.frame_id(),
            self.inner.format(),
            self.inner.data().len(),
        )
    }
}

// ── Mask (edgefirst_msgs, buffer-backed) ────────────────────────────

/// `edgefirst_msgs.Mask` — segmentation mask: HxWxL bytes plus encoding
/// (e.g. "" or "zstd") and a `boxed` flag.
#[pyclass(name = "Mask", module = "edgefirst.schemas.edgefirst_msgs", frozen)]
pub struct PyMask {
    inner: Mask<PyBuf>,
}

#[pymethods]
impl PyMask {
    #[new]
    #[pyo3(signature = (height, width, length, encoding, mask, boxed=false))]
    fn new(
        py: Python<'_>,
        height: u32,
        width: u32,
        length: u32,
        encoding: &str,
        mask: &Bound<'_, PyAny>,
        boxed: bool,
    ) -> PyResult<Self> {
        let mask_owned = copy_buffer(mask)?;
        let encoding_owned = encoding.to_string();

        let inner = py.detach(move || {
            Mask::builder()
                .height(height)
                .width(width)
                .length(length)
                .encoding(encoding_owned.as_str())
                .mask(&mask_owned)
                .boxed(boxed)
                .build()
        });
        let inner = inner.map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = Mask::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn height(&self) -> u32 {
        self.inner.height()
    }
    #[getter]
    fn width(&self) -> u32 {
        self.inner.width()
    }
    #[getter]
    fn length(&self) -> u32 {
        self.inner.length()
    }
    #[getter]
    fn encoding(&self) -> &str {
        self.inner.encoding()
    }
    #[getter]
    fn boxed(&self) -> bool {
        self.inner.boxed()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.cdr_size()
    }

    /// Zero-copy view of the mask bytes. For typed mask data, wrap with
    /// `np.frombuffer(mask.mask, dtype=np.uint8).reshape(L, H, W)`.
    #[getter]
    fn mask(slf: Bound<'_, Self>) -> PyResult<Py<BorrowedBuf>> {
        let py = slf.py();
        let (ptr, len) = {
            let s = slf.borrow();
            let d = s.inner.mask_data();
            (d.as_ptr(), d.len())
        };
        let parent: Py<PyAny> = slf.into_any().unbind();
        let view = unsafe { BorrowedBuf::new(parent, ptr, len) };
        Py::new(py, view)
    }

    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }

    fn __repr__(&self) -> String {
        format!(
            "Mask(height={}, width={}, length={}, encoding={:?}, boxed={}, mask=<{} bytes>)",
            self.inner.height(),
            self.inner.width(),
            self.inner.length(),
            self.inner.encoding(),
            self.inner.boxed(),
            self.inner.mask_data().len(),
        )
    }
}

// ── RadarCube (edgefirst_msgs, buffer-backed) ───────────────────────

/// `edgefirst_msgs.RadarCube` — the bulk i16 cube plus typed metadata
/// arrays (layout u8, shape u16, scales f32). Bulk accessors return
/// `BorrowedBuf` views; reinterpret with the documented dtype:
///
/// - `cube` → `np.frombuffer(rc.cube, dtype=np.int16)`
/// - `shape` → `np.frombuffer(rc.shape, dtype=np.uint16)`
/// - `scales` → `np.frombuffer(rc.scales, dtype=np.float32)`
/// - `layout` → `bytes(rc.layout)` (single bytes; small)
#[pyclass(
    name = "RadarCube",
    module = "edgefirst.schemas.edgefirst_msgs",
    frozen
)]
pub struct PyRadarCube {
    inner: RadarCube<PyBuf>,
}

#[pymethods]
impl PyRadarCube {
    #[new]
    #[pyo3(signature = (
        header,
        timestamp,
        layout,
        shape,
        scales,
        cube,
        is_complex=false,
    ))]
    fn new(
        py: Python<'_>,
        header: &PyHeader,
        timestamp: u64,
        layout: &Bound<'_, PyAny>,
        shape: &Bound<'_, PyAny>,
        scales: &Bound<'_, PyAny>,
        cube: &Bound<'_, PyAny>,
        is_complex: bool,
    ) -> PyResult<Self> {
        let layout_owned = copy_buffer(layout)?;
        let (sbuf, sptr, slen_bytes) = buffer_as_bytes(shape)?;
        let (scbuf, scptr, sclen_bytes) = buffer_as_bytes(scales)?;
        let (cbuf, cptr, clen_bytes) = buffer_as_bytes(cube)?;

        if slen_bytes % 2 != 0 {
            return Err(PyValueError::new_err(
                "shape buffer length must be a multiple of 2 (uint16)",
            ));
        }
        if sclen_bytes % 4 != 0 {
            return Err(PyValueError::new_err(
                "scales buffer length must be a multiple of 4 (float32)",
            ));
        }
        if clen_bytes % 2 != 0 {
            return Err(PyValueError::new_err(
                "cube buffer length must be a multiple of 2 (int16)",
            ));
        }

        // Copy typed buffers under GIL without assuming alignment
        // (Python buffer pointers are only guaranteed byte-aligned)
        // `as_chunks::<N>()` yields `&[u8; N]`, which `from_le_bytes` takes
        // directly — no re-indexing, and the length is checked at compile time.
        // The `% N` guards above make each remainder empty.
        let shape_bytes = unsafe { std::slice::from_raw_parts(sptr, slen_bytes) };
        let shape_owned: Vec<u16> = shape_bytes
            .as_chunks::<2>()
            .0
            .iter()
            .map(|chunk| u16::from_le_bytes(*chunk))
            .collect();
        let scales_bytes = unsafe { std::slice::from_raw_parts(scptr, sclen_bytes) };
        let scales_owned: Vec<f32> = scales_bytes
            .as_chunks::<4>()
            .0
            .iter()
            .map(|chunk| f32::from_le_bytes(*chunk))
            .collect();
        let cube_bytes = unsafe { std::slice::from_raw_parts(cptr, clen_bytes) };
        let cube_owned: Vec<i16> = cube_bytes
            .as_chunks::<2>()
            .0
            .iter()
            .map(|chunk| i16::from_le_bytes(*chunk))
            .collect();
        drop(sbuf);
        drop(scbuf);
        drop(cbuf);

        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();

        let inner = py.detach(move || {
            RadarCube::builder()
                .stamp(stamp)
                .frame_id(frame_id.as_str())
                .timestamp(timestamp)
                .layout(&layout_owned)
                .shape(&shape_owned)
                .scales(&scales_owned)
                .cube(&cube_owned)
                .is_complex(is_complex)
                .build()
        });
        let inner = inner.map_err(map_cdr_err)?.map_buffer(PyBuf::Owned);
        Ok(Self { inner })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = RadarCube::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn timestamp(&self) -> u64 {
        self.inner.timestamp()
    }
    #[getter]
    fn is_complex(&self) -> bool {
        self.inner.is_complex()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }

    /// Zero-copy view of the layout bytes (uint8 sequence).
    #[getter]
    fn layout(slf: Bound<'_, Self>) -> PyResult<Py<BorrowedBuf>> {
        let py = slf.py();
        let (ptr, len) = {
            let s = slf.borrow();
            let d = s.inner.layout();
            (d.as_ptr(), d.len())
        };
        let parent: Py<PyAny> = slf.into_any().unbind();
        let view = unsafe { BorrowedBuf::new(parent, ptr, len) };
        Py::new(py, view)
    }

    /// Zero-copy view of the shape array (interpret as uint16).
    #[getter]
    fn shape(slf: Bound<'_, Self>) -> PyResult<Py<BorrowedBuf>> {
        let py = slf.py();
        let (ptr, len) = {
            let s = slf.borrow();
            let arr = s.inner.shape();
            (arr.as_ptr() as *const u8, arr.len() * 2)
        };
        let parent: Py<PyAny> = slf.into_any().unbind();
        let view = unsafe { BorrowedBuf::new(parent, ptr, len) };
        Py::new(py, view)
    }

    /// Zero-copy view of the scales array (interpret as float32).
    #[getter]
    fn scales(slf: Bound<'_, Self>) -> PyResult<Py<BorrowedBuf>> {
        let py = slf.py();
        let (ptr, len) = {
            let s = slf.borrow();
            let arr = s.inner.scales();
            (arr.as_ptr() as *const u8, arr.len() * 4)
        };
        let parent: Py<PyAny> = slf.into_any().unbind();
        let view = unsafe { BorrowedBuf::new(parent, ptr, len) };
        Py::new(py, view)
    }

    /// Zero-copy view of the cube data (interpret as int16).
    #[getter]
    fn cube(slf: Bound<'_, Self>) -> PyResult<Py<BorrowedBuf>> {
        let py = slf.py();
        let (ptr, len) = {
            let s = slf.borrow();
            let raw = s.inner.cube_raw();
            (raw.as_ptr(), raw.len())
        };
        let parent: Py<PyAny> = slf.into_any().unbind();
        let view = unsafe { BorrowedBuf::new(parent, ptr, len) };
        Py::new(py, view)
    }

    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }

    fn __repr__(&self) -> String {
        format!(
            "RadarCube(stamp={:?}, frame_id={:?}, timestamp={}, shape={:?}, is_complex={})",
            self.inner.stamp(),
            self.inner.frame_id(),
            self.inner.timestamp(),
            self.inner.shape(),
            self.inner.is_complex(),
        )
    }
}

// ── PointCloud2 (sensor_msgs, buffer-backed) ────────────────────────

/// `sensor_msgs.PointField` — Python-side dataclass-style holder for one
/// field descriptor used when constructing a PointCloud2. Carries the
/// owned `name` so it survives builder borrow lifetimes.
#[pyclass(
    name = "PointField",
    module = "edgefirst.schemas.sensor_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone)]
pub struct PyPointField {
    pub name: String,
    pub offset: u32,
    pub datatype: u8,
    pub count: u32,
}

#[pymethods]
impl PyPointField {
    // ROS 2 PointField datatype codes.
    #[classattr]
    const INT8: u8 = point_field::INT8;
    #[classattr]
    const UINT8: u8 = point_field::UINT8;
    #[classattr]
    const INT16: u8 = point_field::INT16;
    #[classattr]
    const UINT16: u8 = point_field::UINT16;
    #[classattr]
    const INT32: u8 = point_field::INT32;
    #[classattr]
    const UINT32: u8 = point_field::UINT32;
    #[classattr]
    const FLOAT32: u8 = point_field::FLOAT32;
    #[classattr]
    const FLOAT64: u8 = point_field::FLOAT64;

    #[new]
    #[pyo3(signature = (name="", offset=0, datatype=0, count=1))]
    fn new(name: &str, offset: u32, datatype: u8, count: u32) -> Self {
        Self {
            name: name.to_string(),
            offset,
            datatype,
            count,
        }
    }

    #[getter]
    fn name(&self) -> &str {
        &self.name
    }
    #[getter]
    fn offset(&self) -> u32 {
        self.offset
    }
    #[getter]
    fn datatype(&self) -> u8 {
        self.datatype
    }
    #[getter]
    fn count(&self) -> u32 {
        self.count
    }

    fn __repr__(&self) -> String {
        format!(
            "PointField(name={:?}, offset={}, datatype={}, count={})",
            self.name, self.offset, self.datatype, self.count
        )
    }
}

#[pyclass(name = "PointCloud2", module = "edgefirst.schemas.sensor_msgs", frozen)]
pub struct PyPointCloud2 {
    inner: PointCloud2<PyBuf>,
}

#[pymethods]
impl PyPointCloud2 {
    #[new]
    #[pyo3(signature = (
        header,
        height,
        width,
        fields,
        is_bigendian,
        point_step,
        row_step,
        data,
        is_dense=true,
    ))]
    fn new(
        py: Python<'_>,
        header: &PyHeader,
        height: u32,
        width: u32,
        fields: Vec<PyPointField>,
        is_bigendian: bool,
        point_step: u32,
        row_step: u32,
        data: &Bound<'_, PyAny>,
        is_dense: bool,
    ) -> PyResult<Self> {
        let data_owned = copy_buffer(data)?;
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();

        // Build PointFieldView slice; names borrow from fields' owned strings.
        let field_views: Vec<PointFieldView<'_>> = fields
            .iter()
            .map(|f| PointFieldView {
                name: f.name.as_str(),
                offset: f.offset,
                datatype: f.datatype,
                count: f.count,
            })
            .collect();

        let field_views_ptr = field_views.as_ptr() as usize;
        let field_views_len = field_views.len();

        let inner = py.detach(move || {
            let fields_slice = unsafe {
                std::slice::from_raw_parts(
                    field_views_ptr as *const PointFieldView<'_>,
                    field_views_len,
                )
            };
            PointCloud2::builder()
                .stamp(stamp)
                .frame_id(frame_id.as_str())
                .height(height)
                .width(width)
                .fields(fields_slice)
                .is_bigendian(is_bigendian)
                .point_step(point_step)
                .row_step(row_step)
                .data(&data_owned)
                .is_dense(is_dense)
                .build()
        });
        // Keep `fields` alive past the closure boundary: Vec dropped here.
        drop(field_views);
        drop(fields);
        let inner = inner.map_err(map_cdr_err)?.map_buffer(PyBuf::Owned);
        Ok(Self { inner })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = PointCloud2::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn height(&self) -> u32 {
        self.inner.height()
    }
    #[getter]
    fn width(&self) -> u32 {
        self.inner.width()
    }
    #[getter]
    fn is_bigendian(&self) -> bool {
        self.inner.is_bigendian()
    }
    #[getter]
    fn point_step(&self) -> u32 {
        self.inner.point_step()
    }
    #[getter]
    fn row_step(&self) -> u32 {
        self.inner.row_step()
    }
    #[getter]
    fn is_dense(&self) -> bool {
        self.inner.is_dense()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }

    /// PointField descriptors as a list of `PointField` Python objects.
    #[getter]
    fn fields(&self) -> Vec<PyPointField> {
        self.inner
            .fields_iter()
            .map(|f| PyPointField {
                name: f.name.to_string(),
                offset: f.offset,
                datatype: f.datatype,
                count: f.count,
            })
            .collect()
    }

    /// Zero-copy view of the point data (interpret per the field layout).
    #[getter]
    fn data(slf: Bound<'_, Self>) -> PyResult<Py<BorrowedBuf>> {
        let py = slf.py();
        let (ptr, len) = {
            let s = slf.borrow();
            let d = s.inner.data();
            (d.as_ptr(), d.len())
        };
        let parent: Py<PyAny> = slf.into_any().unbind();
        let view = unsafe { BorrowedBuf::new(parent, ptr, len) };
        Py::new(py, view)
    }

    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }

    fn __repr__(&self) -> String {
        format!(
            "PointCloud2(stamp={:?}, frame_id={:?}, height={}, width={}, point_step={}, data=<{} bytes>)",
            self.inner.stamp(),
            self.inner.frame_id(),
            self.inner.height(),
            self.inner.width(),
            self.inner.point_step(),
            self.inner.data().len(),
        )
    }
}

// ── FoxgloveCompressedVideo (foxglove_msgs) ─────────────────────────

/// `foxglove_msgs.CompressedVideo` — H.264/H.265 NAL units plus a format
/// string and timestamp.
#[pyclass(
    name = "CompressedVideo",
    module = "edgefirst.schemas.foxglove_msgs",
    frozen
)]
pub struct PyFoxgloveCompressedVideo {
    inner: FoxgloveCompressedVideo<PyBuf>,
}

#[pymethods]
impl PyFoxgloveCompressedVideo {
    #[new]
    #[pyo3(signature = (timestamp, frame_id, data, format))]
    fn new(
        py: Python<'_>,
        timestamp: PyTime,
        frame_id: &str,
        data: &Bound<'_, PyAny>,
        format: &str,
    ) -> PyResult<Self> {
        let data_owned = copy_buffer(data)?;
        let stamp = timestamp.0;
        let frame_id_owned = frame_id.to_string();
        let format_owned = format.to_string();

        let inner = py.detach(move || {
            FoxgloveCompressedVideo::builder()
                .stamp(stamp)
                .frame_id(frame_id_owned.as_str())
                .data(&data_owned)
                .format(format_owned.as_str())
                .build()
        });
        let inner = inner.map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = FoxgloveCompressedVideo::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn timestamp(&self) -> PyTime {
        PyTime(self.inner.timestamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn format(&self) -> &str {
        self.inner.format()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.cdr_size()
    }

    /// Zero-copy view of the encoded video payload.
    #[getter]
    fn data(slf: Bound<'_, Self>) -> PyResult<Py<BorrowedBuf>> {
        let py = slf.py();
        let (ptr, len) = {
            let s = slf.borrow();
            let d = s.inner.data();
            (d.as_ptr(), d.len())
        };
        let parent: Py<PyAny> = slf.into_any().unbind();
        let view = unsafe { BorrowedBuf::new(parent, ptr, len) };
        Py::new(py, view)
    }

    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }

    fn __repr__(&self) -> String {
        format!(
            "CompressedVideo(timestamp={:?}, frame_id={:?}, format={:?}, data=<{} bytes>)",
            self.inner.timestamp(),
            self.inner.frame_id(),
            self.inner.format(),
            self.inner.data().len(),
        )
    }
}

// ── FoxgloveCompressedImage (foxglove_msgs) ─────────────────────────

/// `foxglove_msgs.CompressedImage` — JPEG/PNG/WebP/etc. encoded image plus a
/// format string and timestamp.
#[pyclass(
    name = "CompressedImage",
    module = "edgefirst.schemas.foxglove_msgs",
    frozen
)]
pub struct PyFoxgloveCompressedImage {
    inner: FoxgloveCompressedImage<PyBuf>,
}

#[pymethods]
impl PyFoxgloveCompressedImage {
    #[new]
    #[pyo3(signature = (timestamp, frame_id, data, format))]
    fn new(
        py: Python<'_>,
        timestamp: PyTime,
        frame_id: &str,
        data: &Bound<'_, PyAny>,
        format: &str,
    ) -> PyResult<Self> {
        let data_owned = copy_buffer(data)?;
        let stamp = timestamp.0;
        let frame_id_owned = frame_id.to_string();
        let format_owned = format.to_string();

        let inner = py.detach(move || {
            FoxgloveCompressedImage::builder()
                .stamp(stamp)
                .frame_id(frame_id_owned.as_str())
                .data(&data_owned)
                .format(format_owned.as_str())
                .build()
        });
        let inner = inner.map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = FoxgloveCompressedImage::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn timestamp(&self) -> PyTime {
        PyTime(self.inner.timestamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn format(&self) -> &str {
        self.inner.format()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.cdr_size()
    }

    /// Zero-copy view of the encoded image payload.
    #[getter]
    fn data(slf: Bound<'_, Self>) -> PyResult<Py<BorrowedBuf>> {
        let py = slf.py();
        let (ptr, len) = {
            let s = slf.borrow();
            let d = s.inner.data();
            (d.as_ptr(), d.len())
        };
        let parent: Py<PyAny> = slf.into_any().unbind();
        let view = unsafe { BorrowedBuf::new(parent, ptr, len) };
        Py::new(py, view)
    }

    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }

    fn __repr__(&self) -> String {
        format!(
            "CompressedImage(timestamp={:?}, frame_id={:?}, format={:?}, data=<{} bytes>)",
            self.inner.timestamp(),
            self.inner.frame_id(),
            self.inner.format(),
            self.inner.data().len(),
        )
    }
}

// ── Geometry composite CdrFixed types ──────────────────────────────

/// Helper: convert `[f64; N]` to a Python list of floats.
fn array9_to_list(py: Python<'_>, arr: [f64; 9]) -> PyResult<Py<PyAny>> {
    use pyo3::types::PyList;
    Ok(PyList::new(py, arr.iter())?.into_any().unbind())
}

fn array36_to_list(py: Python<'_>, arr: [f64; 36]) -> PyResult<Py<PyAny>> {
    use pyo3::types::PyList;
    Ok(PyList::new(py, arr.iter())?.into_any().unbind())
}

/// Convert any sequence (list/tuple/numpy 1D float array) into a fixed-N
/// f64 array. Used by the Imu/NavSatFix/Pose covariance setters.
fn extract_array9(seq: Option<Vec<f64>>) -> PyResult<[f64; 9]> {
    let v = seq.unwrap_or_else(|| vec![0.0; 9]);
    if v.len() != 9 {
        return Err(PyValueError::new_err(format!(
            "expected 9-element sequence, got {}",
            v.len()
        )));
    }
    let mut out = [0.0_f64; 9];
    out.copy_from_slice(&v);
    Ok(out)
}

fn extract_array36(seq: Option<Vec<f64>>) -> PyResult<[f64; 36]> {
    let v = seq.unwrap_or_else(|| vec![0.0; 36]);
    if v.len() != 36 {
        return Err(PyValueError::new_err(format!(
            "expected 36-element sequence, got {}",
            v.len()
        )));
    }
    let mut out = [0.0_f64; 36];
    out.copy_from_slice(&v);
    Ok(out)
}

#[pyclass(
    name = "Accel",
    module = "edgefirst.schemas.geometry_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone, Copy)]
pub struct PyAccel(pub Accel);

#[pymethods]
impl PyAccel {
    #[new]
    #[pyo3(signature = (linear=None, angular=None))]
    fn new(linear: Option<PyVector3>, angular: Option<PyVector3>) -> Self {
        Self(Accel {
            linear: linear.map(|v| v.0).unwrap_or(Vector3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            }),
            angular: angular.map(|v| v.0).unwrap_or(Vector3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            }),
        })
    }
    #[getter]
    fn linear(&self) -> PyVector3 {
        PyVector3(self.0.linear)
    }
    #[getter]
    fn angular(&self) -> PyVector3 {
        PyVector3(self.0.angular)
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        cdrfixed_encode(py, &self.0)
    }
    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        Ok(Self(cdrfixed_decode::<Accel>(py, buf)?))
    }
}

#[pyclass(
    name = "Inertia",
    module = "edgefirst.schemas.geometry_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone, Copy)]
pub struct PyInertia(pub Inertia);

#[pymethods]
impl PyInertia {
    #[new]
    #[pyo3(signature = (m=0.0, com=None, ixx=0.0, ixy=0.0, ixz=0.0, iyy=0.0, iyz=0.0, izz=0.0))]
    fn new(
        m: f64,
        com: Option<PyVector3>,
        ixx: f64,
        ixy: f64,
        ixz: f64,
        iyy: f64,
        iyz: f64,
        izz: f64,
    ) -> Self {
        Self(Inertia {
            m,
            com: com.map(|v| v.0).unwrap_or(Vector3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            }),
            ixx,
            ixy,
            ixz,
            iyy,
            iyz,
            izz,
        })
    }
    #[getter]
    fn m(&self) -> f64 {
        self.0.m
    }
    #[getter]
    fn com(&self) -> PyVector3 {
        PyVector3(self.0.com)
    }
    #[getter]
    fn ixx(&self) -> f64 {
        self.0.ixx
    }
    #[getter]
    fn ixy(&self) -> f64 {
        self.0.ixy
    }
    #[getter]
    fn ixz(&self) -> f64 {
        self.0.ixz
    }
    #[getter]
    fn iyy(&self) -> f64 {
        self.0.iyy
    }
    #[getter]
    fn iyz(&self) -> f64 {
        self.0.iyz
    }
    #[getter]
    fn izz(&self) -> f64 {
        self.0.izz
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        cdrfixed_encode(py, &self.0)
    }
    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        Ok(Self(cdrfixed_decode::<Inertia>(py, buf)?))
    }
}

#[pyclass(
    name = "PoseWithCovariance",
    module = "edgefirst.schemas.geometry_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone, Copy)]
pub struct PyPoseWithCovariance(pub PoseWithCovariance);

#[pymethods]
impl PyPoseWithCovariance {
    #[new]
    #[pyo3(signature = (pose=None, covariance=None))]
    fn new(pose: Option<PyPose>, covariance: Option<Vec<f64>>) -> PyResult<Self> {
        let pose = pose.map(|p| p.0).unwrap_or(Pose {
            position: Point {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            orientation: Quaternion {
                x: 0.0,
                y: 0.0,
                z: 0.0,
                w: 1.0,
            },
        });
        Ok(Self(PoseWithCovariance {
            pose,
            covariance: extract_array36(covariance)?,
        }))
    }
    #[getter]
    fn pose(&self) -> PyPose {
        PyPose(self.0.pose)
    }
    #[getter]
    fn covariance(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        array36_to_list(py, self.0.covariance)
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        cdrfixed_encode(py, &self.0)
    }
    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        Ok(Self(cdrfixed_decode::<PoseWithCovariance>(py, buf)?))
    }
}

#[pyclass(
    name = "TwistWithCovariance",
    module = "edgefirst.schemas.geometry_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone, Copy)]
pub struct PyTwistWithCovariance(pub TwistWithCovariance);

#[pymethods]
impl PyTwistWithCovariance {
    #[new]
    #[pyo3(signature = (twist=None, covariance=None))]
    fn new(twist: Option<PyTwist>, covariance: Option<Vec<f64>>) -> PyResult<Self> {
        let twist = twist.map(|t| t.0).unwrap_or(Twist {
            linear: Vector3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            angular: Vector3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        });
        Ok(Self(TwistWithCovariance {
            twist,
            covariance: extract_array36(covariance)?,
        }))
    }
    #[getter]
    fn twist(&self) -> PyTwist {
        PyTwist(self.0.twist)
    }
    #[getter]
    fn covariance(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        array36_to_list(py, self.0.covariance)
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        cdrfixed_encode(py, &self.0)
    }
    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        Ok(Self(cdrfixed_decode::<TwistWithCovariance>(py, buf)?))
    }
}

#[pyclass(
    name = "Wrench",
    module = "edgefirst.schemas.geometry_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone, Copy)]
pub struct PyWrench(pub Wrench);

#[pymethods]
impl PyWrench {
    #[new]
    #[pyo3(signature = (force=None, torque=None))]
    fn new(force: Option<PyVector3>, torque: Option<PyVector3>) -> Self {
        Self(Wrench {
            force: force.map(|v| v.0).unwrap_or(Vector3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            }),
            torque: torque.map(|v| v.0).unwrap_or(Vector3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            }),
        })
    }
    #[getter]
    fn force(&self) -> PyVector3 {
        PyVector3(self.0.force)
    }
    #[getter]
    fn torque(&self) -> PyVector3 {
        PyVector3(self.0.torque)
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        cdrfixed_encode(py, &self.0)
    }
    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        Ok(Self(cdrfixed_decode::<Wrench>(py, buf)?))
    }
}

#[pyclass(
    name = "AccelWithCovariance",
    module = "edgefirst.schemas.geometry_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone, Copy)]
pub struct PyAccelWithCovariance(pub AccelWithCovariance);

#[pymethods]
impl PyAccelWithCovariance {
    #[new]
    #[pyo3(signature = (accel=None, covariance=None))]
    fn new(accel: Option<PyAccel>, covariance: Option<Vec<f64>>) -> PyResult<Self> {
        let accel = accel.map(|a| a.0).unwrap_or(Accel {
            linear: Vector3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            angular: Vector3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        });
        Ok(Self(AccelWithCovariance {
            accel,
            covariance: extract_array36(covariance)?,
        }))
    }
    #[getter]
    fn accel(&self) -> PyAccel {
        PyAccel(self.0.accel)
    }
    #[getter]
    fn covariance(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        array36_to_list(py, self.0.covariance)
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        cdrfixed_encode(py, &self.0)
    }
    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        Ok(Self(cdrfixed_decode::<AccelWithCovariance>(py, buf)?))
    }
}

// ── geometry_msgs stamped types (buffer-backed) ─────────────────────

macro_rules! stamped_boilerplate {
    ($py_name:ident, $rust_ty:ident, $py_str_name:literal, $mod_name:literal, $payload_getter:ident, $py_payload:ident, $default_payload:expr) => {
        #[pyclass(name = $py_str_name, module = $mod_name, frozen)]
        pub struct $py_name {
            inner: $rust_ty<PyBuf>,
        }

        #[pymethods]
        impl $py_name {
            #[new]
            #[pyo3(signature = (header, $payload_getter=None))]
            fn new(header: &PyHeader, $payload_getter: Option<$py_payload>) -> PyResult<Self> {
                let stamp = header.inner.stamp();
                let frame_id = header.inner.frame_id().to_string();
                let payload = $payload_getter.map(|v| v.0).unwrap_or($default_payload);
                let inner = $rust_ty::builder()
                    .stamp(stamp)
                    .frame_id(frame_id.as_str())
                    .$payload_getter(payload)
                    .build()
                    .map_err(map_cdr_err)?
                    .map_buffer(PyBuf::Owned);
                Ok(Self { inner })
            }

            #[classmethod]
            fn from_cdr(
                _cls: &Bound<'_, PyType>,
                _py: Python<'_>,
                buf: &Bound<'_, PyAny>,
            ) -> PyResult<Self> {
                let pybuf = smart_buffer(buf)?;
                let inner = $rust_ty::from_cdr(pybuf).map_err(map_cdr_err)?;
                Ok(Self { inner })
            }

            #[getter]
            fn stamp(&self) -> PyTime {
                PyTime(self.inner.stamp())
            }
            #[getter]
            fn frame_id(&self) -> &str {
                self.inner.frame_id()
            }
            #[getter]
            fn $payload_getter(&self) -> $py_payload {
                $py_payload(self.inner.$payload_getter())
            }
            #[getter]
            fn cdr_size(&self) -> usize {
                self.inner.as_cdr().len()
            }
            fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
                Ok(PyBytes::new(py, self.inner.as_cdr()))
            }
        }
    };
}

stamped_boilerplate!(
    PyTwistStamped,
    TwistStamped,
    "TwistStamped",
    "edgefirst.schemas.geometry_msgs",
    twist,
    PyTwist,
    Twist {
        linear: Vector3 {
            x: 0.0,
            y: 0.0,
            z: 0.0
        },
        angular: Vector3 {
            x: 0.0,
            y: 0.0,
            z: 0.0
        }
    }
);
stamped_boilerplate!(
    PyAccelStamped,
    AccelStamped,
    "AccelStamped",
    "edgefirst.schemas.geometry_msgs",
    accel,
    PyAccel,
    Accel {
        linear: Vector3 {
            x: 0.0,
            y: 0.0,
            z: 0.0
        },
        angular: Vector3 {
            x: 0.0,
            y: 0.0,
            z: 0.0
        }
    }
);
stamped_boilerplate!(
    PyInertiaStamped,
    InertiaStamped,
    "InertiaStamped",
    "edgefirst.schemas.geometry_msgs",
    inertia,
    PyInertia,
    Inertia {
        m: 0.0,
        com: Vector3 {
            x: 0.0,
            y: 0.0,
            z: 0.0
        },
        ixx: 0.0,
        ixy: 0.0,
        ixz: 0.0,
        iyy: 0.0,
        iyz: 0.0,
        izz: 0.0
    }
);
stamped_boilerplate!(
    PyPointStamped,
    PointStamped,
    "PointStamped",
    "edgefirst.schemas.geometry_msgs",
    point,
    PyPoint,
    Point {
        x: 0.0,
        y: 0.0,
        z: 0.0
    }
);

stamped_boilerplate!(
    PyVector3Stamped,
    Vector3Stamped,
    "Vector3Stamped",
    "edgefirst.schemas.geometry_msgs",
    vector,
    PyVector3,
    Vector3 {
        x: 0.0,
        y: 0.0,
        z: 0.0
    }
);

stamped_boilerplate!(
    PyPoseStamped,
    PoseStamped,
    "PoseStamped",
    "edgefirst.schemas.geometry_msgs",
    pose,
    PyPose,
    Pose {
        position: Point {
            x: 0.0,
            y: 0.0,
            z: 0.0
        },
        orientation: Quaternion {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            w: 1.0
        }
    }
);

stamped_boilerplate!(
    PyQuaternionStamped,
    QuaternionStamped,
    "QuaternionStamped",
    "edgefirst.schemas.geometry_msgs",
    quaternion,
    PyQuaternion,
    Quaternion {
        x: 0.0,
        y: 0.0,
        z: 0.0,
        w: 1.0
    }
);

stamped_boilerplate!(
    PyWrenchStamped,
    WrenchStamped,
    "WrenchStamped",
    "edgefirst.schemas.geometry_msgs",
    wrench,
    PyWrench,
    Wrench {
        force: Vector3 {
            x: 0.0,
            y: 0.0,
            z: 0.0
        },
        torque: Vector3 {
            x: 0.0,
            y: 0.0,
            z: 0.0
        }
    }
);

stamped_boilerplate!(
    PyPoseWithCovarianceStamped,
    PoseWithCovarianceStamped,
    "PoseWithCovarianceStamped",
    "edgefirst.schemas.geometry_msgs",
    pose_with_covariance,
    PyPoseWithCovariance,
    PoseWithCovariance {
        pose: Pose {
            position: Point {
                x: 0.0,
                y: 0.0,
                z: 0.0
            },
            orientation: Quaternion {
                x: 0.0,
                y: 0.0,
                z: 0.0,
                w: 1.0
            }
        },
        covariance: [0.0; 36]
    }
);

stamped_boilerplate!(
    PyTwistWithCovarianceStamped,
    TwistWithCovarianceStamped,
    "TwistWithCovarianceStamped",
    "edgefirst.schemas.geometry_msgs",
    twist_with_covariance,
    PyTwistWithCovariance,
    TwistWithCovariance {
        twist: Twist {
            linear: Vector3 {
                x: 0.0,
                y: 0.0,
                z: 0.0
            },
            angular: Vector3 {
                x: 0.0,
                y: 0.0,
                z: 0.0
            }
        },
        covariance: [0.0; 36]
    }
);

stamped_boilerplate!(
    PyAccelWithCovarianceStamped,
    AccelWithCovarianceStamped,
    "AccelWithCovarianceStamped",
    "edgefirst.schemas.geometry_msgs",
    accel_with_covariance,
    PyAccelWithCovariance,
    AccelWithCovariance {
        accel: Accel {
            linear: Vector3 {
                x: 0.0,
                y: 0.0,
                z: 0.0
            },
            angular: Vector3 {
                x: 0.0,
                y: 0.0,
                z: 0.0
            }
        },
        covariance: [0.0; 36]
    }
);

// ── geometry_msgs.TransformStamped (two string fields) ──────────────

#[pyclass(
    name = "TransformStamped",
    module = "edgefirst.schemas.geometry_msgs",
    frozen
)]
pub struct PyTransformStamped {
    inner: TransformStamped<PyBuf>,
}

#[pymethods]
impl PyTransformStamped {
    #[new]
    #[pyo3(signature = (header, child_frame_id="", transform=None))]
    fn new(
        header: &PyHeader,
        child_frame_id: &str,
        transform: Option<PyTransform>,
    ) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let t = transform.map(|v| v.0).unwrap_or(Transform {
            translation: Vector3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            rotation: Quaternion {
                x: 0.0,
                y: 0.0,
                z: 0.0,
                w: 1.0,
            },
        });
        let inner = TransformStamped::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .child_frame_id(child_frame_id)
            .transform(t)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = TransformStamped::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn child_frame_id(&self) -> &str {
        self.inner.child_frame_id()
    }
    #[getter]
    fn transform(&self) -> PyTransform {
        PyTransform(self.inner.transform())
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── geometry_msgs.Polygon (buffer-backed, sequence of Point32) ──────

#[pyclass(name = "Polygon", module = "edgefirst.schemas.geometry_msgs", frozen)]
pub struct PyPolygon {
    inner: Polygon<PyBuf>,
}

#[pymethods]
impl PyPolygon {
    #[new]
    #[pyo3(signature = (points=None))]
    fn new(points: Option<Vec<PyPoint32>>) -> PyResult<Self> {
        let pts: Vec<Point32> = points
            .unwrap_or_default()
            .into_iter()
            .map(|p| p.0)
            .collect();
        let inner = Polygon::builder()
            .points(&pts)
            .build()
            .map_err(map_cdr_err)?
            .map_buffer(PyBuf::Owned);
        Ok(Self { inner })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = Polygon::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }

    fn __len__(&self) -> usize {
        self.inner.len()
    }

    fn __getitem__(&self, idx: isize) -> PyResult<PyPoint32> {
        let len = self.inner.len();
        let idx = if idx < 0 {
            (len as isize + idx) as usize
        } else {
            idx as usize
        };
        self.inner
            .point(idx)
            .map(PyPoint32)
            .ok_or_else(|| pyo3::exceptions::PyIndexError::new_err("index out of range"))
    }

    #[getter]
    fn points(&self) -> Vec<PyPoint32> {
        self.inner.points().into_iter().map(PyPoint32).collect()
    }

    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        Ok(PyBytes::new(py, self.inner.as_cdr()))
    }
}

// ── geometry_msgs.PolygonStamped (Header + Polygon) ─────────────────

#[pyclass(
    name = "PolygonStamped",
    module = "edgefirst.schemas.geometry_msgs",
    frozen
)]
pub struct PyPolygonStamped {
    inner: PolygonStamped<PyBuf>,
}

#[pymethods]
impl PyPolygonStamped {
    #[new]
    #[pyo3(signature = (header, points=None))]
    fn new(header: &PyHeader, points: Option<Vec<PyPoint32>>) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let pts: Vec<Point32> = points
            .unwrap_or_default()
            .into_iter()
            .map(|p| p.0)
            .collect();
        let inner = PolygonStamped::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .points(&pts)
            .build()
            .map_err(map_cdr_err)?
            .map_buffer(PyBuf::Owned);
        Ok(Self { inner })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = PolygonStamped::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }

    fn __len__(&self) -> usize {
        self.inner.len()
    }

    fn __getitem__(&self, idx: isize) -> PyResult<PyPoint32> {
        let len = self.inner.len();
        let idx = if idx < 0 {
            (len as isize + idx) as usize
        } else {
            idx as usize
        };
        self.inner
            .point(idx)
            .map(PyPoint32)
            .ok_or_else(|| pyo3::exceptions::PyIndexError::new_err("index out of range"))
    }

    #[getter]
    fn points(&self) -> Vec<PyPoint32> {
        self.inner.points().into_iter().map(PyPoint32).collect()
    }

    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        Ok(PyBytes::new(py, self.inner.as_cdr()))
    }
}

// ── geometry_msgs.PoseArray (Header + sequence<Pose>) ───────────────

#[pyclass(name = "PoseArray", module = "edgefirst.schemas.geometry_msgs", frozen)]
pub struct PyPoseArray {
    inner: PoseArray<PyBuf>,
}

#[pymethods]
impl PyPoseArray {
    #[new]
    #[pyo3(signature = (header, poses=None))]
    fn new(header: &PyHeader, poses: Option<Vec<PyPose>>) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let ps: Vec<Pose> = poses.unwrap_or_default().into_iter().map(|p| p.0).collect();
        let inner = PoseArray::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .poses(&ps)
            .build()
            .map_err(map_cdr_err)?
            .map_buffer(PyBuf::Owned);
        Ok(Self { inner })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = PoseArray::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }

    fn __len__(&self) -> usize {
        self.inner.len()
    }

    fn __getitem__(&self, idx: isize) -> PyResult<PyPose> {
        let len = self.inner.len();
        let idx = if idx < 0 {
            (len as isize + idx) as usize
        } else {
            idx as usize
        };
        self.inner
            .pose(idx)
            .map(PyPose)
            .ok_or_else(|| pyo3::exceptions::PyIndexError::new_err("index out of range"))
    }

    #[getter]
    fn poses(&self) -> Vec<PyPose> {
        self.inner.poses().into_iter().map(PyPose).collect()
    }

    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        Ok(PyBytes::new(py, self.inner.as_cdr()))
    }
}

/// `sensor_msgs.Imu` — orientation + angular velocity + linear
/// acceleration, each with a 3×3 covariance.
#[pyclass(name = "Imu", module = "edgefirst.schemas.sensor_msgs", frozen)]
pub struct PyImu {
    inner: Imu<PyBuf>,
}

#[pymethods]
impl PyImu {
    #[new]
    #[pyo3(signature = (
        header,
        orientation=None,
        orientation_covariance=None,
        angular_velocity=None,
        angular_velocity_covariance=None,
        linear_acceleration=None,
        linear_acceleration_covariance=None,
    ))]
    fn new(
        header: &PyHeader,
        orientation: Option<PyQuaternion>,
        orientation_covariance: Option<Vec<f64>>,
        angular_velocity: Option<PyVector3>,
        angular_velocity_covariance: Option<Vec<f64>>,
        linear_acceleration: Option<PyVector3>,
        linear_acceleration_covariance: Option<Vec<f64>>,
    ) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        // Identity quaternion (w=1) — matches the default in PyPose,
        // PyTransform, PyOdometry, and the ROS 2 IMU convention. The
        // zero quaternion (w=0) isn't a rotation and using it as a
        // default would silently corrupt downstream consumers that
        // re-normalize.
        let q = orientation.map(|q| q.0).unwrap_or(Quaternion {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            w: 1.0,
        });
        let av = angular_velocity.map(|v| v.0).unwrap_or(Vector3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        });
        let la = linear_acceleration.map(|v| v.0).unwrap_or(Vector3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        });
        let oc = extract_array9(orientation_covariance)?;
        let avc = extract_array9(angular_velocity_covariance)?;
        let lac = extract_array9(linear_acceleration_covariance)?;
        let inner = Imu::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .orientation(q)
            .orientation_covariance(oc)
            .angular_velocity(av)
            .angular_velocity_covariance(avc)
            .linear_acceleration(la)
            .linear_acceleration_covariance(lac)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = Imu::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn orientation(&self) -> PyQuaternion {
        PyQuaternion(self.inner.orientation())
    }
    #[getter]
    fn orientation_covariance(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        array9_to_list(py, self.inner.orientation_covariance())
    }
    #[getter]
    fn angular_velocity(&self) -> PyVector3 {
        PyVector3(self.inner.angular_velocity())
    }
    #[getter]
    fn angular_velocity_covariance(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        array9_to_list(py, self.inner.angular_velocity_covariance())
    }
    #[getter]
    fn linear_acceleration(&self) -> PyVector3 {
        PyVector3(self.inner.linear_acceleration())
    }
    #[getter]
    fn linear_acceleration_covariance(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        array9_to_list(py, self.inner.linear_acceleration_covariance())
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }

    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── sensor_msgs.NavSatFix ───────────────────────────────────────────

#[pyclass(name = "NavSatFix", module = "edgefirst.schemas.sensor_msgs", frozen)]
pub struct PyNavSatFix {
    inner: NavSatFix<PyBuf>,
}

#[pymethods]
impl PyNavSatFix {
    #[new]
    #[pyo3(signature = (
        header,
        status=None,
        latitude=0.0,
        longitude=0.0,
        altitude=0.0,
        position_covariance=None,
        position_covariance_type=0,
    ))]
    fn new(
        header: &PyHeader,
        status: Option<PyNavSatStatus>,
        latitude: f64,
        longitude: f64,
        altitude: f64,
        position_covariance: Option<Vec<f64>>,
        position_covariance_type: u8,
    ) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let st = status.map(|s| s.0).unwrap_or(NavSatStatus {
            status: 0,
            service: 0,
        });
        let cov = extract_array9(position_covariance)?;
        let inner = NavSatFix::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .status(st)
            .latitude(latitude)
            .longitude(longitude)
            .altitude(altitude)
            .position_covariance(cov)
            .position_covariance_type(position_covariance_type)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = NavSatFix::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn status(&self) -> PyNavSatStatus {
        PyNavSatStatus(self.inner.status())
    }
    #[getter]
    fn latitude(&self) -> f64 {
        self.inner.latitude()
    }
    #[getter]
    fn longitude(&self) -> f64 {
        self.inner.longitude()
    }
    #[getter]
    fn altitude(&self) -> f64 {
        self.inner.altitude()
    }
    #[getter]
    fn position_covariance(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        array9_to_list(py, self.inner.position_covariance())
    }
    #[getter]
    fn position_covariance_type(&self) -> u8 {
        self.inner.position_covariance_type()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }

    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── sensor_msgs.MagneticField ───────────────────────────────────────

#[pyclass(
    name = "MagneticField",
    module = "edgefirst.schemas.sensor_msgs",
    frozen
)]
pub struct PyMagneticField {
    inner: MagneticField<PyBuf>,
}

#[pymethods]
impl PyMagneticField {
    #[new]
    #[pyo3(signature = (header, magnetic_field=None, magnetic_field_covariance=None))]
    fn new(
        header: &PyHeader,
        magnetic_field: Option<PyVector3>,
        magnetic_field_covariance: Option<Vec<f64>>,
    ) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let mf = magnetic_field.map(|v| v.0).unwrap_or(Vector3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        });
        let cov = extract_array9(magnetic_field_covariance)?;
        let inner = MagneticField::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .magnetic_field(mf)
            .magnetic_field_covariance(cov)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = MagneticField::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn magnetic_field(&self) -> PyVector3 {
        PyVector3(self.inner.magnetic_field())
    }
    #[getter]
    fn magnetic_field_covariance(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        array9_to_list(py, self.inner.magnetic_field_covariance())
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── sensor_msgs.FluidPressure ───────────────────────────────────────

#[pyclass(
    name = "FluidPressure",
    module = "edgefirst.schemas.sensor_msgs",
    frozen
)]
pub struct PyFluidPressure {
    inner: FluidPressure<PyBuf>,
}

#[pymethods]
impl PyFluidPressure {
    #[new]
    #[pyo3(signature = (header, fluid_pressure=0.0, variance=0.0))]
    fn new(header: &PyHeader, fluid_pressure: f64, variance: f64) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let inner = FluidPressure::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .fluid_pressure(fluid_pressure)
            .variance(variance)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = FluidPressure::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn fluid_pressure(&self) -> f64 {
        self.inner.fluid_pressure()
    }
    #[getter]
    fn variance(&self) -> f64 {
        self.inner.variance()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── sensor_msgs.Temperature ─────────────────────────────────────────

#[pyclass(name = "Temperature", module = "edgefirst.schemas.sensor_msgs", frozen)]
pub struct PyTemperature {
    inner: Temperature<PyBuf>,
}

#[pymethods]
impl PyTemperature {
    #[new]
    #[pyo3(signature = (header, temperature=0.0, variance=0.0))]
    fn new(header: &PyHeader, temperature: f64, variance: f64) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let inner = Temperature::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .temperature(temperature)
            .variance(variance)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = Temperature::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn temperature(&self) -> f64 {
        self.inner.temperature()
    }
    #[getter]
    fn variance(&self) -> f64 {
        self.inner.variance()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── sensor_msgs.RelativeHumidity ────────────────────────────────────

#[pyclass(
    name = "RelativeHumidity",
    module = "edgefirst.schemas.sensor_msgs",
    frozen
)]
pub struct PyRelativeHumidity {
    inner: RelativeHumidity<PyBuf>,
}

#[pymethods]
impl PyRelativeHumidity {
    #[new]
    #[pyo3(signature = (header, relative_humidity=0.0, variance=0.0))]
    fn new(header: &PyHeader, relative_humidity: f64, variance: f64) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let inner = RelativeHumidity::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .relative_humidity(relative_humidity)
            .variance(variance)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = RelativeHumidity::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn relative_humidity(&self) -> f64 {
        self.inner.relative_humidity()
    }
    #[getter]
    fn variance(&self) -> f64 {
        self.inner.variance()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── sensor_msgs.TimeReference ────────────────────────────────────────

#[pyclass(
    name = "TimeReference",
    module = "edgefirst.schemas.sensor_msgs",
    frozen
)]
pub struct PyTimeReference {
    inner: TimeReference<PyBuf>,
}

#[pymethods]
impl PyTimeReference {
    #[new]
    #[pyo3(signature = (header, time_ref=None, source=""))]
    fn new(header: &PyHeader, time_ref: Option<PyTime>, source: &str) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let tref = time_ref
            .map(|t| t.0)
            .unwrap_or(edgefirst_schemas::builtin_interfaces::Time { sec: 0, nanosec: 0 });
        let inner = TimeReference::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .time_ref(tref)
            .source(source)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = TimeReference::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn time_ref(&self) -> PyTime {
        PyTime(self.inner.time_ref())
    }
    #[getter]
    fn source(&self) -> &str {
        self.inner.source()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── sensor_msgs.CameraInfo (buffer-backed) ──────────────────────────

#[pyclass(name = "CameraInfo", module = "edgefirst.schemas.sensor_msgs", frozen)]
pub struct PyCameraInfo {
    inner: CameraInfo<PyBuf>,
}

#[pymethods]
impl PyCameraInfo {
    #[new]
    #[pyo3(signature = (
        header,
        height=0,
        width=0,
        distortion_model="",
        d=None,
        k=None,
        r=None,
        p=None,
        binning_x=0,
        binning_y=0,
        roi=None,
    ))]
    fn new(
        header: &PyHeader,
        height: u32,
        width: u32,
        distortion_model: &str,
        d: Option<Vec<f64>>,
        k: Option<Vec<f64>>,
        r: Option<Vec<f64>>,
        p: Option<Vec<f64>>,
        binning_x: u32,
        binning_y: u32,
        roi: Option<PyRegionOfInterest>,
    ) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let d_vec = d.unwrap_or_default();
        let k_arr = extract_f64_array::<9>(k)?;
        let r_arr = extract_f64_array::<9>(r)?;
        let p_arr = extract_f64_array::<12>(p)?;
        let roi_val = roi.map(|r| r.0).unwrap_or(RegionOfInterest {
            x_offset: 0,
            y_offset: 0,
            height: 0,
            width: 0,
            do_rectify: false,
        });
        let inner = CameraInfo::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .height(height)
            .width(width)
            .distortion_model(distortion_model)
            .d(&d_vec)
            .k(k_arr)
            .r(r_arr)
            .p(p_arr)
            .binning_x(binning_x)
            .binning_y(binning_y)
            .roi(roi_val)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = CameraInfo::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn height(&self) -> u32 {
        self.inner.height()
    }
    #[getter]
    fn width(&self) -> u32 {
        self.inner.width()
    }
    #[getter]
    fn distortion_model(&self) -> &str {
        self.inner.distortion_model()
    }
    #[getter]
    fn d(&self) -> Vec<f64> {
        (0..self.inner.d_len())
            .map(|i| self.inner.d_get(i))
            .collect()
    }
    #[getter]
    fn k(&self) -> [f64; 9] {
        self.inner.k()
    }
    #[getter]
    fn r(&self) -> [f64; 9] {
        self.inner.r()
    }
    #[getter]
    fn p(&self) -> [f64; 12] {
        self.inner.p()
    }
    #[getter]
    fn binning_x(&self) -> u32 {
        self.inner.binning_x()
    }
    #[getter]
    fn binning_y(&self) -> u32 {
        self.inner.binning_y()
    }
    #[getter]
    fn roi(&self) -> PyRegionOfInterest {
        PyRegionOfInterest(self.inner.roi())
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

/// Extract a fixed-size f64 array from an optional Vec, defaulting to zeros.
fn extract_f64_array<const N: usize>(v: Option<Vec<f64>>) -> PyResult<[f64; N]> {
    match v {
        None => Ok([0.0; N]),
        Some(vec) => {
            if vec.len() != N {
                return Err(PyValueError::new_err(format!(
                    "expected {} elements, got {}",
                    N,
                    vec.len()
                )));
            }
            let mut arr = [0.0; N];
            arr.copy_from_slice(&vec);
            Ok(arr)
        }
    }
}

// ── sensor_msgs.BatteryState (buffer-backed) ────────────────────────

#[pyclass(
    name = "BatteryState",
    module = "edgefirst.schemas.sensor_msgs",
    frozen
)]
pub struct PyBatteryState {
    inner: BatteryState<PyBuf>,
}

#[pymethods]
impl PyBatteryState {
    #[new]
    #[pyo3(signature = (
        header,
        voltage=0.0,
        temperature=0.0,
        current=0.0,
        charge=0.0,
        capacity=0.0,
        design_capacity=0.0,
        percentage=0.0,
        power_supply_status=0,
        power_supply_health=0,
        power_supply_technology=0,
        present=false,
        cell_voltage=None,
        cell_temperature=None,
        location="",
        serial_number="",
    ))]
    fn new(
        header: &PyHeader,
        voltage: f32,
        temperature: f32,
        current: f32,
        charge: f32,
        capacity: f32,
        design_capacity: f32,
        percentage: f32,
        power_supply_status: u8,
        power_supply_health: u8,
        power_supply_technology: u8,
        present: bool,
        cell_voltage: Option<Vec<f32>>,
        cell_temperature: Option<Vec<f32>>,
        location: &str,
        serial_number: &str,
    ) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let cv = cell_voltage.unwrap_or_default();
        let ct = cell_temperature.unwrap_or_default();
        let inner = BatteryState::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .voltage(voltage)
            .temperature(temperature)
            .current(current)
            .charge(charge)
            .capacity(capacity)
            .design_capacity(design_capacity)
            .percentage(percentage)
            .power_supply_status(power_supply_status)
            .power_supply_health(power_supply_health)
            .power_supply_technology(power_supply_technology)
            .present(present)
            .cell_voltage(&cv)
            .cell_temperature(&ct)
            .location(location)
            .serial_number(serial_number)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = BatteryState::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn voltage(&self) -> f32 {
        self.inner.voltage()
    }
    #[getter]
    fn temperature(&self) -> f32 {
        self.inner.temperature()
    }
    #[getter]
    fn current(&self) -> f32 {
        self.inner.current()
    }
    #[getter]
    fn charge(&self) -> f32 {
        self.inner.charge()
    }
    #[getter]
    fn capacity(&self) -> f32 {
        self.inner.capacity()
    }
    #[getter]
    fn design_capacity(&self) -> f32 {
        self.inner.design_capacity()
    }
    #[getter]
    fn percentage(&self) -> f32 {
        self.inner.percentage()
    }
    #[getter]
    fn power_supply_status(&self) -> u8 {
        self.inner.power_supply_status()
    }
    #[getter]
    fn power_supply_health(&self) -> u8 {
        self.inner.power_supply_health()
    }
    #[getter]
    fn power_supply_technology(&self) -> u8 {
        self.inner.power_supply_technology()
    }
    #[getter]
    fn present(&self) -> bool {
        self.inner.present()
    }
    #[getter]
    fn cell_voltage(&self) -> Vec<f32> {
        self.inner.cell_voltage()
    }
    #[getter]
    fn cell_temperature(&self) -> Vec<f32> {
        self.inner.cell_temperature()
    }
    #[getter]
    fn location(&self) -> &str {
        self.inner.location()
    }
    #[getter]
    fn serial_number(&self) -> &str {
        self.inner.serial_number()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── nav_msgs.Odometry ───────────────────────────────────────────────

#[pyclass(name = "Odometry", module = "edgefirst.schemas.nav_msgs", frozen)]
pub struct PyOdometry {
    inner: Odometry<PyBuf>,
}

#[pymethods]
impl PyOdometry {
    #[new]
    #[pyo3(signature = (header, child_frame_id="", pose=None, twist=None))]
    fn new(
        header: &PyHeader,
        child_frame_id: &str,
        pose: Option<PyPoseWithCovariance>,
        twist: Option<PyTwistWithCovariance>,
    ) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let p = pose.map(|x| x.0).unwrap_or(PoseWithCovariance {
            pose: Pose {
                position: Point {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
                orientation: Quaternion {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                    w: 1.0,
                },
            },
            covariance: [0.0; 36],
        });
        let t = twist.map(|x| x.0).unwrap_or(TwistWithCovariance {
            twist: Twist {
                linear: Vector3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
                angular: Vector3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
            },
            covariance: [0.0; 36],
        });
        let inner = Odometry::builder()
            .stamp(stamp)
            .frame_id(&frame_id)
            .child_frame_id(child_frame_id)
            .pose(p)
            .twist(t)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = Odometry::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn child_frame_id(&self) -> &str {
        self.inner.child_frame_id()
    }
    #[getter]
    fn pose(&self) -> PyPoseWithCovariance {
        PyPoseWithCovariance(self.inner.pose())
    }
    #[getter]
    fn twist(&self) -> PyTwistWithCovariance {
        PyTwistWithCovariance(self.inner.twist())
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }

    fn __repr__(&self) -> String {
        format!(
            "Odometry(stamp={:?}, frame_id={:?}, child_frame_id={:?}, pose=PoseWithCovariance(...), twist=TwistWithCovariance(...))",
            self.inner.stamp(),
            self.inner.frame_id(),
            self.inner.child_frame_id(),
        )
    }
}

// ── nav_msgs.MapMetaData (CdrFixed) ─────────────────────────────────

/// `nav_msgs.MapMetaData` — map metadata with load time, resolution, size, and origin pose.
#[pyclass(
    name = "MapMetaData",
    module = "edgefirst.schemas.nav_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone, Copy)]
pub struct PyMapMetaData(pub MapMetaData);

#[pymethods]
impl PyMapMetaData {
    #[new]
    #[pyo3(signature = (map_load_time=None, resolution=0.0, width=0, height=0, origin=None))]
    fn new(
        map_load_time: Option<PyTime>,
        resolution: f32,
        width: u32,
        height: u32,
        origin: Option<PyPose>,
    ) -> Self {
        use edgefirst_schemas::builtin_interfaces::Time as BITime;
        use edgefirst_schemas::geometry_msgs::{Point, Quaternion};
        let mlt = map_load_time
            .map(|t| t.0)
            .unwrap_or(BITime { sec: 0, nanosec: 0 });
        let orig = origin.map(|p| p.0).unwrap_or(Pose {
            position: Point {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            orientation: Quaternion {
                x: 0.0,
                y: 0.0,
                z: 0.0,
                w: 1.0,
            },
        });
        Self(MapMetaData {
            map_load_time: mlt,
            resolution,
            width,
            height,
            origin: orig,
        })
    }

    #[getter]
    fn map_load_time(&self) -> PyTime {
        PyTime(self.0.map_load_time)
    }
    #[getter]
    fn resolution(&self) -> f32 {
        self.0.resolution
    }
    #[getter]
    fn width(&self) -> u32 {
        self.0.width
    }
    #[getter]
    fn height(&self) -> u32 {
        self.0.height
    }
    #[getter]
    fn origin(&self) -> PyPose {
        PyPose(self.0.origin)
    }

    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        cdrfixed_encode(py, &self.0)
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        Ok(Self(cdrfixed_decode::<MapMetaData>(py, buf)?))
    }

    fn __repr__(&self) -> String {
        format!(
            "MapMetaData(resolution={}, width={}, height={})",
            self.0.resolution, self.0.width, self.0.height
        )
    }
}

// ── nav_msgs.GridCells ───────────────────────────────────────────────

#[pyclass(name = "GridCells", module = "edgefirst.schemas.nav_msgs", frozen)]
pub struct PyGridCells {
    inner: GridCells<PyBuf>,
}

#[pymethods]
impl PyGridCells {
    #[new]
    #[pyo3(signature = (header, cell_width=0.0, cell_height=0.0, cells=None))]
    fn new(
        header: &PyHeader,
        cell_width: f32,
        cell_height: f32,
        cells: Option<Vec<PyPoint>>,
    ) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let pts: Vec<Point> = cells.unwrap_or_default().into_iter().map(|p| p.0).collect();
        let inner = GridCells::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .cell_width(cell_width)
            .cell_height(cell_height)
            .cells(&pts)
            .build()
            .map_err(map_cdr_err)?
            .map_buffer(PyBuf::Owned);
        Ok(Self { inner })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = GridCells::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn cell_width(&self) -> f32 {
        self.inner.cell_width()
    }
    #[getter]
    fn cell_height(&self) -> f32 {
        self.inner.cell_height()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }

    fn __len__(&self) -> usize {
        self.inner.len()
    }

    fn __getitem__(&self, idx: isize) -> PyResult<PyPoint> {
        let len = self.inner.len();
        let idx = if idx < 0 {
            (len as isize + idx) as usize
        } else {
            idx as usize
        };
        self.inner
            .cell(idx)
            .map(PyPoint)
            .ok_or_else(|| pyo3::exceptions::PyIndexError::new_err("index out of range"))
    }

    #[getter]
    fn cells(&self) -> Vec<PyPoint> {
        self.inner.cells().into_iter().map(PyPoint).collect()
    }

    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── nav_msgs.OccupancyGrid ───────────────────────────────────────────

#[pyclass(name = "OccupancyGrid", module = "edgefirst.schemas.nav_msgs", frozen)]
pub struct PyOccupancyGrid {
    inner: OccupancyGrid<PyBuf>,
}

#[pymethods]
impl PyOccupancyGrid {
    #[new]
    #[pyo3(signature = (header, info=None, data=None))]
    fn new(
        header: &PyHeader,
        info: Option<PyMapMetaData>,
        data: Option<Vec<i8>>,
    ) -> PyResult<Self> {
        use edgefirst_schemas::builtin_interfaces::Time as BITime;
        use edgefirst_schemas::geometry_msgs::{Point, Quaternion};
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let meta = info.map(|m| m.0).unwrap_or(MapMetaData {
            map_load_time: BITime { sec: 0, nanosec: 0 },
            resolution: 0.0,
            width: 0,
            height: 0,
            origin: Pose {
                position: Point {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
                orientation: Quaternion {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                    w: 1.0,
                },
            },
        });
        let d = data.unwrap_or_default();
        let inner = OccupancyGrid::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .info(meta)
            .data(&d)
            .build()
            .map_err(map_cdr_err)?
            .map_buffer(PyBuf::Owned);
        Ok(Self { inner })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = OccupancyGrid::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn info(&self) -> PyMapMetaData {
        PyMapMetaData(self.inner.info())
    }
    /// Zero-copy view of the occupancy cell data (one i8 per cell).
    #[getter]
    fn data(slf: Bound<'_, Self>) -> PyResult<Py<BorrowedBuf>> {
        let py = slf.py();
        let (ptr, len) = {
            let s = slf.borrow();
            let d = s.inner.data();
            // SAFETY: i8 and u8 have the same size/alignment.
            (d.as_ptr() as *const u8, d.len())
        };
        let parent: Py<PyAny> = slf.into_any().unbind();
        let view = unsafe { BorrowedBuf::new(parent, ptr, len) };
        Py::new(py, view)
    }
    #[getter]
    fn data_len(&self) -> usize {
        self.inner.len()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── nav_msgs.Path ────────────────────────────────────────────────────

#[pyclass(name = "Path", module = "edgefirst.schemas.nav_msgs", frozen)]
pub struct PyPath {
    inner: Path<PyBuf>,
}

#[pymethods]
impl PyPath {
    #[new]
    #[pyo3(signature = (header, poses=None))]
    fn new(header: &PyHeader, poses: Option<Vec<PyPose>>) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let ps: Vec<Pose> = poses.unwrap_or_default().into_iter().map(|p| p.0).collect();
        let tuples: Vec<_> = ps.iter().map(|p| (stamp, frame_id.as_str(), *p)).collect();
        let inner = Path::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .poses(&tuples)
            .build()
            .map_err(map_cdr_err)?
            .map_buffer(PyBuf::Owned);
        Ok(Self { inner })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = Path::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }

    fn __len__(&self) -> usize {
        self.inner.len()
    }

    /// Random access to a single pose by index, returning a
    /// `(stamp, frame_id, pose)` tuple. Supports negative indices.
    ///
    /// O(n) per call because `PoseStamped` elements are variable-length and
    /// must be scanned sequentially. To traverse the whole path use iteration
    /// (`for p in path`), which is a single O(n) pass — a manual
    /// `path[i]` loop over every index is O(n²).
    fn __getitem__(&self, idx: isize) -> PyResult<(PyTime, String, PyPose)> {
        let len = self.inner.len();
        let idx = if idx < 0 {
            (len as isize + idx) as usize
        } else {
            idx as usize
        };
        self.inner
            .pose_at(idx)
            .map(|(s, f, p)| (PyTime(s), f.to_owned(), PyPose(p)))
            .ok_or_else(|| pyo3::exceptions::PyIndexError::new_err("index out of range"))
    }

    /// Iterate over all poses in a single O(n) pass, yielding
    /// `(stamp, frame_id, pose)` tuples. `for p in path` is therefore O(n),
    /// not O(n²): the elements are materialised once from a zero-copy scan of
    /// the CDR buffer rather than by repeated `__getitem__` calls.
    fn __iter__(slf: PyRef<'_, Self>) -> PyResult<Py<pyo3::types::PyIterator>> {
        use pyo3::types::PyList;
        let py = slf.py();
        // Single O(n) zero-copy pass; each frame_id is borrowed from the CDR
        // buffer and copied into an owned String only at the Python boundary.
        let items: Vec<(PyTime, String, PyPose)> = slf
            .inner
            .iter()
            .map(|(s, f, p)| (PyTime(s), f.to_owned(), PyPose(p)))
            .collect();
        let list = PyList::new(py, items)?;
        Ok(list.try_iter()?.unbind())
    }

    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }

    /// Returns list of (stamp, frame_id, pose) tuples for all poses.
    fn poses(&self) -> Vec<(PyTime, String, PyPose)> {
        self.inner
            .poses()
            .into_iter()
            .map(|(s, f, p)| (PyTime(s), f, PyPose(p)))
            .collect()
    }
}

// ── edgefirst_msgs.LocalTime ────────────────────────────────────────

#[pyclass(
    name = "LocalTime",
    module = "edgefirst.schemas.edgefirst_msgs",
    frozen
)]
pub struct PyLocalTime {
    inner: LocalTime<PyBuf>,
}

#[pymethods]
impl PyLocalTime {
    #[new]
    #[pyo3(signature = (header, date=None, time=None, timezone=0))]
    fn new(
        header: &PyHeader,
        date: Option<PyDate>,
        time: Option<PyTime>,
        timezone: i16,
    ) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let d = date.map(|d| d.0).unwrap_or(Date {
            year: 1970,
            month: 1,
            day: 1,
        });
        let t = time.map(|t| t.0).unwrap_or(Time { sec: 0, nanosec: 0 });
        let inner = LocalTime::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .date(d)
            .time(t)
            .timezone(timezone)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = LocalTime::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn date(&self) -> PyDate {
        PyDate(self.inner.date())
    }
    #[getter]
    fn time(&self) -> PyTime {
        PyTime(self.inner.time())
    }
    #[getter]
    fn timezone(&self) -> i16 {
        self.inner.timezone()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── edgefirst_msgs.Track ────────────────────────────────────────────

#[pyclass(name = "Track", module = "edgefirst.schemas.edgefirst_msgs", frozen)]
pub struct PyTrack {
    inner: Track<PyBuf>,
}

#[pymethods]
impl PyTrack {
    #[new]
    #[pyo3(signature = (id="", lifetime=0, created=None))]
    fn new(id: &str, lifetime: i32, created: Option<PyTime>) -> PyResult<Self> {
        let c = created.map(|t| t.0).unwrap_or(Time { sec: 0, nanosec: 0 });
        let inner = Track::builder()
            .id(id)
            .lifetime(lifetime)
            .created(c)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = Track::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn id(&self) -> &str {
        self.inner.id()
    }
    #[getter]
    fn lifetime(&self) -> i32 {
        self.inner.lifetime()
    }
    #[getter]
    fn created(&self) -> PyTime {
        PyTime(self.inner.created())
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── edgefirst_msgs.RadarInfo (buffer-backed) ────────────────────────

#[pyclass(
    name = "RadarInfo",
    module = "edgefirst.schemas.edgefirst_msgs",
    frozen
)]
pub struct PyRadarInfo {
    inner: RadarInfo<PyBuf>,
}

#[pymethods]
impl PyRadarInfo {
    #[new]
    #[pyo3(signature = (header, center_frequency="", frequency_sweep="", range_toggle="", detection_sensitivity="", cube=false))]
    fn new(
        header: &PyHeader,
        center_frequency: &str,
        frequency_sweep: &str,
        range_toggle: &str,
        detection_sensitivity: &str,
        cube: bool,
    ) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let inner = RadarInfo::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .center_frequency(center_frequency)
            .frequency_sweep(frequency_sweep)
            .range_toggle(range_toggle)
            .detection_sensitivity(detection_sensitivity)
            .cube(cube)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = RadarInfo::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn center_frequency(&self) -> &str {
        self.inner.center_frequency()
    }
    #[getter]
    fn frequency_sweep(&self) -> &str {
        self.inner.frequency_sweep()
    }
    #[getter]
    fn range_toggle(&self) -> &str {
        self.inner.range_toggle()
    }
    #[getter]
    fn detection_sensitivity(&self) -> &str {
        self.inner.detection_sensitivity()
    }
    #[getter]
    fn cube(&self) -> bool {
        self.inner.cube()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── edgefirst_msgs.Vibration (buffer-backed) ────────────────────────

#[pyclass(
    name = "Vibration",
    module = "edgefirst.schemas.edgefirst_msgs",
    frozen
)]
pub struct PyVibration {
    inner: Vibration<PyBuf>,
}

#[pymethods]
impl PyVibration {
    #[new]
    #[pyo3(signature = (
        header,
        vibration=None,
        band_lower_hz=0.0,
        band_upper_hz=0.0,
        measurement_type=0,
        unit=0,
        clipping=None,
    ))]
    fn new(
        header: &PyHeader,
        vibration: Option<PyVector3>,
        band_lower_hz: f32,
        band_upper_hz: f32,
        measurement_type: u8,
        unit: u8,
        clipping: Option<Vec<u32>>,
    ) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let v = vibration.map(|v| v.0).unwrap_or(Vector3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        });
        let clip = clipping.unwrap_or_default();
        let inner = Vibration::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .vibration(v)
            .band_lower_hz(band_lower_hz)
            .band_upper_hz(band_upper_hz)
            .measurement_type(measurement_type)
            .unit(unit)
            .clipping(&clip)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = Vibration::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn vibration(&self) -> PyVector3 {
        PyVector3(self.inner.vibration())
    }
    #[getter]
    fn band_lower_hz(&self) -> f32 {
        self.inner.band_lower_hz()
    }
    #[getter]
    fn band_upper_hz(&self) -> f32 {
        self.inner.band_upper_hz()
    }
    #[getter]
    fn measurement_type(&self) -> u8 {
        self.inner.measurement_type()
    }
    #[getter]
    fn unit(&self) -> u8 {
        self.inner.unit()
    }
    #[getter]
    fn clipping(&self) -> Vec<u32> {
        self.inner.clipping()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── edgefirst_msgs.Reason ───────────────────────────────────────────

const NAN_POINT: Point = Point {
    x: f64::NAN,
    y: f64::NAN,
    z: f64::NAN,
};

const NAN_VECTOR3: Vector3 = Vector3 {
    x: f64::NAN,
    y: f64::NAN,
    z: f64::NAN,
};

/// `edgefirst_msgs.Reason` — why a navigation service is in a state or
/// changed its output: a code and the facts that describe it.
///
/// **Experimental:** draft schema for testing the navigation prototype;
/// fields, constants and the CDR layout are likely to change, including
/// breaking changes, until the schema is finalized.
///
/// `code` 0 is no reason. Unset text is empty, unset scalars and
/// `position` are NaN, unset enums and `subject_id` are 0.
#[pyclass(
    name = "Reason",
    module = "edgefirst.schemas.edgefirst_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone)]
pub struct PyReason {
    pub code: u16,
    pub subject: u8,
    pub motion: u8,
    pub side: u8,
    pub label: String,
    pub subject_id: u32,
    pub position: Point,
    pub distance: f32,
    pub along: f32,
    pub time_in: f32,
    pub time_out: f32,
    pub eta: f32,
    pub value: f32,
    pub limit: f32,
}

impl PyReason {
    fn from_view(v: &ReasonView<'_>) -> Self {
        Self {
            code: v.code,
            subject: v.subject,
            motion: v.motion,
            side: v.side,
            label: v.label.to_string(),
            subject_id: v.subject_id,
            position: v.position,
            distance: v.distance,
            along: v.along,
            time_in: v.time_in,
            time_out: v.time_out,
            eta: v.eta,
            value: v.value,
            limit: v.limit,
        }
    }

    fn to_view(&self) -> ReasonView<'_> {
        ReasonView {
            code: self.code,
            subject: self.subject,
            motion: self.motion,
            side: self.side,
            label: &self.label,
            subject_id: self.subject_id,
            position: self.position,
            distance: self.distance,
            along: self.along,
            time_in: self.time_in,
            time_out: self.time_out,
            eta: self.eta,
            value: self.value,
            limit: self.limit,
        }
    }

    fn encode(&self) -> PyResult<Vec<u8>> {
        Reason::builder()
            .code(self.code)
            .subject(self.subject)
            .motion(self.motion)
            .side(self.side)
            .label(self.label.as_str())
            .subject_id(self.subject_id)
            .position(self.position)
            .distance(self.distance)
            .along(self.along)
            .time_in(self.time_in)
            .time_out(self.time_out)
            .eta(self.eta)
            .value(self.value)
            .limit(self.limit)
            .build()
            .map(Reason::into_cdr)
            .map_err(map_cdr_err)
    }
}

#[pymethods]
impl PyReason {
    #[classattr]
    const CODE_NONE: u16 = reason::CODE_NONE;
    #[classattr]
    const CODE_GOAL_NOT_FINITE: u16 = reason::CODE_GOAL_NOT_FINITE;
    #[classattr]
    const CODE_GOAL_OUTSIDE_GRID: u16 = reason::CODE_GOAL_OUTSIDE_GRID;
    #[classattr]
    const CODE_GOAL_OUTSIDE_VIEW: u16 = reason::CODE_GOAL_OUTSIDE_VIEW;
    #[classattr]
    const CODE_GOAL_BLOCKED: u16 = reason::CODE_GOAL_BLOCKED;
    #[classattr]
    const CODE_GOAL_FRAME_UNKNOWN: u16 = reason::CODE_GOAL_FRAME_UNKNOWN;
    #[classattr]
    const CODE_GOAL_BEYOND_GRID: u16 = reason::CODE_GOAL_BEYOND_GRID;
    #[classattr]
    const CODE_AT_STANDOFF: u16 = reason::CODE_AT_STANDOFF;
    #[classattr]
    const CODE_PATH_BLOCKED: u16 = reason::CODE_PATH_BLOCKED;
    #[classattr]
    const CODE_NO_OPENING: u16 = reason::CODE_NO_OPENING;
    #[classattr]
    const CODE_START_BLOCKED: u16 = reason::CODE_START_BLOCKED;
    #[classattr]
    const CODE_VIEW_OBSTRUCTED: u16 = reason::CODE_VIEW_OBSTRUCTED;
    #[classattr]
    const CODE_UNSEEN_FLOOR: u16 = reason::CODE_UNSEEN_FLOOR;
    #[classattr]
    const CODE_NO_GRID: u16 = reason::CODE_NO_GRID;
    #[classattr]
    const CODE_GRID_REFUSED: u16 = reason::CODE_GRID_REFUSED;
    #[classattr]
    const CODE_COLLISION_PREDICTED: u16 = reason::CODE_COLLISION_PREDICTED;
    #[classattr]
    const CODE_PASSAGE_CLOSED: u16 = reason::CODE_PASSAGE_CLOSED;
    #[classattr]
    const CODE_NEW_GOAL: u16 = reason::CODE_NEW_GOAL;
    #[classattr]
    const CODE_REROUTED: u16 = reason::CODE_REROUTED;
    #[classattr]
    const CODE_SHORTER_FOUND: u16 = reason::CODE_SHORTER_FOUND;
    #[classattr]
    const CODE_OPENED: u16 = reason::CODE_OPENED;
    #[classattr]
    const CODE_CUT_BACK: u16 = reason::CODE_CUT_BACK;
    #[classattr]
    const CODE_GOAL_CLEARED: u16 = reason::CODE_GOAL_CLEARED;
    #[classattr]
    const CODE_FRAME_CHANGED: u16 = reason::CODE_FRAME_CHANGED;
    #[classattr]
    const CODE_OFF_PATH: u16 = reason::CODE_OFF_PATH;
    #[classattr]
    const CODE_EXTENDED: u16 = reason::CODE_EXTENDED;
    #[classattr]
    const CODE_TARGET_SET: u16 = reason::CODE_TARGET_SET;
    #[classattr]
    const CODE_TARGET_MOVED: u16 = reason::CODE_TARGET_MOVED;
    #[classattr]
    const CODE_PASSAGE_OPENED: u16 = reason::CODE_PASSAGE_OPENED;
    #[classattr]
    const CODE_WILL_ENTER: u16 = reason::CODE_WILL_ENTER;
    #[classattr]
    const CODE_IN_CORRIDOR: u16 = reason::CODE_IN_CORRIDOR;
    #[classattr]
    const CODE_WILL_CLEAR: u16 = reason::CODE_WILL_CLEAR;
    #[classattr]
    const CODE_HELD: u16 = reason::CODE_HELD;
    #[classattr]
    const CODE_SURFACE_COST: u16 = reason::CODE_SURFACE_COST;
    #[classattr]
    const CODE_YIELD: u16 = reason::CODE_YIELD;
    #[classattr]
    const CODE_TARGET_HIDDEN: u16 = reason::CODE_TARGET_HIDDEN;
    #[classattr]
    const CODE_TARGET_LOST: u16 = reason::CODE_TARGET_LOST;
    #[classattr]
    const CODE_TARGET_SILENT: u16 = reason::CODE_TARGET_SILENT;
    #[classattr]
    const CODE_UNSEEN_AHEAD: u16 = reason::CODE_UNSEEN_AHEAD;
    #[classattr]
    const CODE_KEEPING_VIEW: u16 = reason::CODE_KEEPING_VIEW;
    #[classattr]
    const CODE_PASSAGE_AHEAD: u16 = reason::CODE_PASSAGE_AHEAD;
    #[classattr]
    const CODE_OBSTACLE_AHEAD: u16 = reason::CODE_OBSTACLE_AHEAD;
    #[classattr]
    const CODE_TURN_BLOCKED: u16 = reason::CODE_TURN_BLOCKED;
    #[classattr]
    const CODE_DYNAMIC_MARGIN: u16 = reason::CODE_DYNAMIC_MARGIN;
    #[classattr]
    const CODE_UNSEEN_DIRECTION: u16 = reason::CODE_UNSEEN_DIRECTION;
    #[classattr]
    const CODE_DATA_STALE: u16 = reason::CODE_DATA_STALE;
    #[classattr]
    const CODE_NO_POSE: u16 = reason::CODE_NO_POSE;
    #[classattr]
    const CODE_BAD_COMMAND: u16 = reason::CODE_BAD_COMMAND;
    #[classattr]
    const CODE_OPERATOR_STOP: u16 = reason::CODE_OPERATOR_STOP;
    #[classattr]
    const CODE_WAITING: u16 = reason::CODE_WAITING;
    #[classattr]
    const CODE_NO_PROGRESS: u16 = reason::CODE_NO_PROGRESS;
    #[classattr]
    const CODE_ARRIVED: u16 = reason::CODE_ARRIVED;
    #[classattr]
    const CODE_NOT_IN_AUTO: u16 = reason::CODE_NOT_IN_AUTO;
    #[classattr]
    const CODE_SPEED_CAPPED: u16 = reason::CODE_SPEED_CAPPED;
    #[classattr]
    const CODE_YIELDING: u16 = reason::CODE_YIELDING;
    #[classattr]
    const CODE_TURN_LIMITED: u16 = reason::CODE_TURN_LIMITED;
    #[classattr]
    const CODE_HOLDING: u16 = reason::CODE_HOLDING;
    #[classattr]
    const CODE_AT_PASSAGE: u16 = reason::CODE_AT_PASSAGE;
    #[classattr]
    const CODE_MANUAL_OVERRIDE: u16 = reason::CODE_MANUAL_OVERRIDE;
    #[classattr]
    const CODE_PREVIEW: u16 = reason::CODE_PREVIEW;
    #[classattr]
    const CODE_MAP_STARTED: u16 = reason::CODE_MAP_STARTED;
    #[classattr]
    const CODE_POSES_STARTED: u16 = reason::CODE_POSES_STARTED;
    #[classattr]
    const CODE_POSES_LOST: u16 = reason::CODE_POSES_LOST;
    #[classattr]
    const CODE_POSES_RESTARTED: u16 = reason::CODE_POSES_RESTARTED;
    #[classattr]
    const SUBJECT_NONE: u8 = reason::SUBJECT_NONE;
    #[classattr]
    const SUBJECT_OBSTACLE: u8 = reason::SUBJECT_OBSTACLE;
    #[classattr]
    const SUBJECT_SURFACE: u8 = reason::SUBJECT_SURFACE;
    #[classattr]
    const SUBJECT_VOID: u8 = reason::SUBJECT_VOID;
    #[classattr]
    const SUBJECT_UNSEEN: u8 = reason::SUBJECT_UNSEEN;
    #[classattr]
    const SUBJECT_HIDDEN: u8 = reason::SUBJECT_HIDDEN;
    #[classattr]
    const SUBJECT_GRID_EDGE: u8 = reason::SUBJECT_GRID_EDGE;
    #[classattr]
    const SUBJECT_SENSOR: u8 = reason::SUBJECT_SENSOR;
    #[classattr]
    const SUBJECT_TARGET: u8 = reason::SUBJECT_TARGET;
    #[classattr]
    const SUBJECT_PASSAGE: u8 = reason::SUBJECT_PASSAGE;
    #[classattr]
    const MOTION_UNKNOWN: u8 = reason::MOTION_UNKNOWN;
    #[classattr]
    const MOTION_STATIONARY: u8 = reason::MOTION_STATIONARY;
    #[classattr]
    const MOTION_TOWARDS: u8 = reason::MOTION_TOWARDS;
    #[classattr]
    const MOTION_AWAY: u8 = reason::MOTION_AWAY;
    #[classattr]
    const MOTION_CROSSING: u8 = reason::MOTION_CROSSING;
    #[classattr]
    const MOTION_ALONG: u8 = reason::MOTION_ALONG;
    #[classattr]
    const MOTION_AGAINST: u8 = reason::MOTION_AGAINST;
    #[classattr]
    const SIDE_UNKNOWN: u8 = reason::SIDE_UNKNOWN;
    #[classattr]
    const SIDE_LEFT: u8 = reason::SIDE_LEFT;
    #[classattr]
    const SIDE_RIGHT: u8 = reason::SIDE_RIGHT;
    #[classattr]
    const SIDE_AHEAD: u8 = reason::SIDE_AHEAD;

    #[new]
    #[pyo3(signature = (
        code=0,
        subject=0,
        motion=0,
        side=0,
        label="",
        subject_id=0,
        position=None,
        distance=f32::NAN,
        along=f32::NAN,
        time_in=f32::NAN,
        time_out=f32::NAN,
        eta=f32::NAN,
        value=f32::NAN,
        limit=f32::NAN,
    ))]
    fn new(
        code: u16,
        subject: u8,
        motion: u8,
        side: u8,
        label: &str,
        subject_id: u32,
        position: Option<PyPoint>,
        distance: f32,
        along: f32,
        time_in: f32,
        time_out: f32,
        eta: f32,
        value: f32,
        limit: f32,
    ) -> Self {
        Self {
            code,
            subject,
            motion,
            side,
            label: label.to_string(),
            subject_id,
            position: position.map(|p| p.0).unwrap_or(NAN_POINT),
            distance,
            along,
            time_in,
            time_out,
            eta,
            value,
            limit,
        }
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let view = Reason::from_cdr_as_view(pybuf.as_ref()).map_err(map_cdr_err)?;
        Ok(Self::from_view(&view))
    }

    #[getter]
    fn code(&self) -> u16 {
        self.code
    }
    #[getter]
    fn subject(&self) -> u8 {
        self.subject
    }
    #[getter]
    fn motion(&self) -> u8 {
        self.motion
    }
    #[getter]
    fn side(&self) -> u8 {
        self.side
    }
    #[getter]
    fn label(&self) -> &str {
        &self.label
    }
    #[getter]
    fn subject_id(&self) -> u32 {
        self.subject_id
    }
    #[getter]
    fn position(&self) -> PyPoint {
        PyPoint(self.position)
    }
    #[getter]
    fn distance(&self) -> f32 {
        self.distance
    }
    #[getter]
    fn along(&self) -> f32 {
        self.along
    }
    #[getter]
    fn time_in(&self) -> f32 {
        self.time_in
    }
    #[getter]
    fn time_out(&self) -> f32 {
        self.time_out
    }
    #[getter]
    fn eta(&self) -> f32 {
        self.eta
    }
    #[getter]
    fn value(&self) -> f32 {
        self.value
    }
    #[getter]
    fn limit(&self) -> f32 {
        self.limit
    }
    #[getter]
    fn cdr_size(&self) -> PyResult<usize> {
        Ok(self.encode()?.len())
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        Ok(PyBytes::new(py, &self.encode()?))
    }
}

// ── edgefirst_msgs.Target ───────────────────────────────────────────

/// `edgefirst_msgs.Target` — something for the robot to go to and stay
/// near, at a position a service estimates.
///
/// **Experimental:** draft schema for testing the navigation prototype;
/// fields, constants and the CDR layout are likely to change, including
/// breaking changes, until the schema is finalized.
///
/// `stamp` is the time the position is for and `frame_id` the frame of
/// `position` and `velocity`, which are on the floor. Unknown scalars,
/// positions, velocities and covariances are NaN; an unknown label is
/// empty; an unknown `track_id` is 0. `state` `STATE_NONE` is no target.
#[pyclass(
    name = "Target",
    module = "edgefirst.schemas.edgefirst_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone)]
pub struct PyTarget {
    pub stamp: Time,
    pub frame_id: String,
    pub id: u32,
    pub state: u8,
    pub sources: u8,
    pub label: String,
    pub confidence: f32,
    pub track_id: u32,
    pub position: Point,
    pub velocity: Vector3,
    pub position_covariance: [f32; 4],
    pub radius: f32,
    pub standoff: f32,
    pub unseen: f32,
}

impl PyTarget {
    fn from_view(v: &TargetView<'_>) -> Self {
        Self {
            stamp: v.stamp,
            frame_id: v.frame_id.to_string(),
            id: v.id,
            state: v.state,
            sources: v.sources,
            label: v.label.to_string(),
            confidence: v.confidence,
            track_id: v.track_id,
            position: v.position,
            velocity: v.velocity,
            position_covariance: v.position_covariance,
            radius: v.radius,
            standoff: v.standoff,
            unseen: v.unseen,
        }
    }

    fn to_view(&self) -> TargetView<'_> {
        TargetView {
            stamp: self.stamp,
            frame_id: &self.frame_id,
            id: self.id,
            state: self.state,
            sources: self.sources,
            label: &self.label,
            confidence: self.confidence,
            track_id: self.track_id,
            position: self.position,
            velocity: self.velocity,
            position_covariance: self.position_covariance,
            radius: self.radius,
            standoff: self.standoff,
            unseen: self.unseen,
        }
    }

    fn encode(&self) -> PyResult<Vec<u8>> {
        Target::builder()
            .stamp(self.stamp)
            .frame_id(self.frame_id.as_str())
            .id(self.id)
            .state(self.state)
            .sources(self.sources)
            .label(self.label.as_str())
            .confidence(self.confidence)
            .track_id(self.track_id)
            .position(self.position)
            .velocity(self.velocity)
            .position_covariance(self.position_covariance)
            .radius(self.radius)
            .standoff(self.standoff)
            .unseen(self.unseen)
            .build()
            .map(Target::into_cdr)
            .map_err(map_cdr_err)
    }
}

#[pymethods]
impl PyTarget {
    #[classattr]
    const STATE_NONE: u8 = target::STATE_NONE;
    #[classattr]
    const STATE_OBSERVED: u8 = target::STATE_OBSERVED;
    #[classattr]
    const STATE_PREDICTED: u8 = target::STATE_PREDICTED;
    #[classattr]
    const STATE_LOST: u8 = target::STATE_LOST;
    #[classattr]
    const SOURCE_LIDAR: u8 = target::SOURCE_LIDAR;
    #[classattr]
    const SOURCE_CAMERA: u8 = target::SOURCE_CAMERA;
    #[classattr]
    const SOURCE_RADAR: u8 = target::SOURCE_RADAR;
    #[classattr]
    const SOURCE_MARKER: u8 = target::SOURCE_MARKER;
    #[classattr]
    const SOURCE_RADIO: u8 = target::SOURCE_RADIO;
    #[classattr]
    const SOURCE_OPERATOR: u8 = target::SOURCE_OPERATOR;

    #[new]
    #[pyo3(signature = (
        header,
        id=0,
        state=0,
        sources=0,
        label="",
        confidence=f32::NAN,
        track_id=0,
        position=None,
        velocity=None,
        position_covariance=None,
        radius=f32::NAN,
        standoff=f32::NAN,
        unseen=f32::NAN,
    ))]
    fn new(
        header: &PyHeader,
        id: u32,
        state: u8,
        sources: u8,
        label: &str,
        confidence: f32,
        track_id: u32,
        position: Option<PyPoint>,
        velocity: Option<PyVector3>,
        position_covariance: Option<Vec<f32>>,
        radius: f32,
        standoff: f32,
        unseen: f32,
    ) -> PyResult<Self> {
        Ok(Self {
            stamp: header.inner.stamp(),
            frame_id: header.inner.frame_id().to_string(),
            id,
            state,
            sources,
            label: label.to_string(),
            confidence,
            track_id,
            position: position.map(|p| p.0).unwrap_or(NAN_POINT),
            velocity: velocity.map(|v| v.0).unwrap_or(NAN_VECTOR3),
            position_covariance: extract_f32x4("position_covariance", position_covariance)?,
            radius,
            standoff,
            unseen,
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let view = Target::from_cdr_as_view(pybuf.as_ref()).map_err(map_cdr_err)?;
        Ok(Self::from_view(&view))
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.stamp)
    }
    #[getter]
    fn frame_id(&self) -> &str {
        &self.frame_id
    }
    #[getter]
    fn id(&self) -> u32 {
        self.id
    }
    #[getter]
    fn state(&self) -> u8 {
        self.state
    }
    #[getter]
    fn sources(&self) -> u8 {
        self.sources
    }
    #[getter]
    fn label(&self) -> &str {
        &self.label
    }
    #[getter]
    fn confidence(&self) -> f32 {
        self.confidence
    }
    #[getter]
    fn track_id(&self) -> u32 {
        self.track_id
    }
    #[getter]
    fn position(&self) -> PyPoint {
        PyPoint(self.position)
    }
    #[getter]
    fn velocity(&self) -> PyVector3 {
        PyVector3(self.velocity)
    }
    #[getter]
    fn position_covariance(&self) -> Vec<f32> {
        self.position_covariance.to_vec()
    }
    #[getter]
    fn radius(&self) -> f32 {
        self.radius
    }
    #[getter]
    fn standoff(&self) -> f32 {
        self.standoff
    }
    #[getter]
    fn unseen(&self) -> f32 {
        self.unseen
    }
    #[getter]
    fn cdr_size(&self) -> PyResult<usize> {
        Ok(self.encode()?.len())
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        Ok(PyBytes::new(py, &self.encode()?))
    }
}

// ── edgefirst_msgs.CostmapStatus (buffer-backed) ────────────────────

/// `edgefirst_msgs.CostmapStatus` — counters and state published by the
/// costmap service with each grid.
///
/// **Experimental:** draft schema for testing the navigation prototype;
/// fields, constants and the CDR layout are likely to change, including
/// breaking changes, until the schema is finalized.
///
/// `stamp` is the stamp of the source scan. Counters count from
/// `reset_stamp`. Unknown scalars are NaN; unknown enums are 0. A
/// `last_change` with code 0 is no reason.
#[pyclass(
    name = "CostmapStatus",
    module = "edgefirst.schemas.edgefirst_msgs",
    frozen
)]
pub struct PyCostmapStatus {
    inner: CostmapStatus<PyBuf>,
}

#[pymethods]
impl PyCostmapStatus {
    #[classattr]
    const FLAG_POSE_EXTRAPOLATED: u32 = costmap_status::FLAG_POSE_EXTRAPOLATED;
    #[classattr]
    const FLAG_SINGLE_SCAN: u32 = costmap_status::FLAG_SINGLE_SCAN;
    #[classattr]
    const FLAG_CLASS_MISS: u32 = costmap_status::FLAG_CLASS_MISS;
    #[classattr]
    const FLAG_OBSTRUCTED: u32 = costmap_status::FLAG_OBSTRUCTED;
    #[classattr]
    const POSE_SOURCE_UNKNOWN: u8 = costmap_status::POSE_SOURCE_UNKNOWN;
    #[classattr]
    const POSE_SOURCE_ODOMETRY: u8 = costmap_status::POSE_SOURCE_ODOMETRY;
    #[classattr]
    const POSE_SOURCE_EXTERNAL: u8 = costmap_status::POSE_SOURCE_EXTERNAL;
    #[classattr]
    const POSE_SOURCE_STATIC: u8 = costmap_status::POSE_SOURCE_STATIC;
    #[classattr]
    const POSE_SOURCE_NONE: u8 = costmap_status::POSE_SOURCE_NONE;
    #[classattr]
    const SOURCE_UNKNOWN: u8 = costmap_status::SOURCE_UNKNOWN;
    #[classattr]
    const SOURCE_LIDAR_CAMERA: u8 = costmap_status::SOURCE_LIDAR_CAMERA;
    #[classattr]
    const SOURCE_LIDAR: u8 = costmap_status::SOURCE_LIDAR;
    #[classattr]
    const SOURCE_CAMERA: u8 = costmap_status::SOURCE_CAMERA;
    #[classattr]
    const SOURCE_NONE: u8 = costmap_status::SOURCE_NONE;
    #[classattr]
    const HEALTH_UNKNOWN: u8 = costmap_status::HEALTH_UNKNOWN;
    #[classattr]
    const HEALTH_OK: u8 = costmap_status::HEALTH_OK;
    #[classattr]
    const HEALTH_STALE: u8 = costmap_status::HEALTH_STALE;
    #[classattr]
    const HEALTH_MISSING: u8 = costmap_status::HEALTH_MISSING;

    #[new]
    #[pyo3(signature = (
        header,
        reset_stamp=None,
        scans_processed=0,
        scans_skipped=0,
        scans_dropped=0,
        class_misses=0,
        conflicts=0,
        flags=0,
        trusted_range=f32::NAN,
        pose_source=0,
        source_mode=0,
        lidar_health=0,
        camera_health=0,
        imu_health=0,
        map_stamp=None,
        last_change=None,
        last_change_stamp=None,
        blind_range=f32::NAN,
        tracks=0,
    ))]
    fn new(
        header: &PyHeader,
        reset_stamp: Option<PyTime>,
        scans_processed: u32,
        scans_skipped: u32,
        scans_dropped: u32,
        class_misses: u32,
        conflicts: u32,
        flags: u32,
        trusted_range: f32,
        pose_source: u8,
        source_mode: u8,
        lidar_health: u8,
        camera_health: u8,
        imu_health: u8,
        map_stamp: Option<PyTime>,
        last_change: Option<PyReason>,
        last_change_stamp: Option<PyTime>,
        blind_range: f32,
        tracks: u32,
    ) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let reset = reset_stamp
            .map(|t| t.0)
            .unwrap_or(Time { sec: 0, nanosec: 0 });
        let map = map_stamp
            .map(|t| t.0)
            .unwrap_or(Time { sec: 0, nanosec: 0 });
        let change = last_change
            .as_ref()
            .map(PyReason::to_view)
            .unwrap_or_default();
        let change_stamp = last_change_stamp
            .map(|t| t.0)
            .unwrap_or(Time { sec: 0, nanosec: 0 });
        let inner = CostmapStatus::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .reset_stamp(reset)
            .scans_processed(scans_processed)
            .scans_skipped(scans_skipped)
            .scans_dropped(scans_dropped)
            .class_misses(class_misses)
            .conflicts(conflicts)
            .flags(flags)
            .trusted_range(trusted_range)
            .pose_source(pose_source)
            .source_mode(source_mode)
            .lidar_health(lidar_health)
            .camera_health(camera_health)
            .imu_health(imu_health)
            .map_stamp(map)
            .last_change(change)
            .last_change_stamp(change_stamp)
            .blind_range(blind_range)
            .tracks(tracks)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = CostmapStatus::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn reset_stamp(&self) -> PyTime {
        PyTime(self.inner.reset_stamp())
    }
    #[getter]
    fn scans_processed(&self) -> u32 {
        self.inner.scans_processed()
    }
    #[getter]
    fn scans_skipped(&self) -> u32 {
        self.inner.scans_skipped()
    }
    #[getter]
    fn scans_dropped(&self) -> u32 {
        self.inner.scans_dropped()
    }
    #[getter]
    fn class_misses(&self) -> u32 {
        self.inner.class_misses()
    }
    #[getter]
    fn conflicts(&self) -> u32 {
        self.inner.conflicts()
    }
    #[getter]
    fn flags(&self) -> u32 {
        self.inner.flags()
    }
    #[getter]
    fn trusted_range(&self) -> f32 {
        self.inner.trusted_range()
    }
    #[getter]
    fn pose_source(&self) -> u8 {
        self.inner.pose_source()
    }
    #[getter]
    fn source_mode(&self) -> u8 {
        self.inner.source_mode()
    }
    #[getter]
    fn lidar_health(&self) -> u8 {
        self.inner.lidar_health()
    }
    #[getter]
    fn camera_health(&self) -> u8 {
        self.inner.camera_health()
    }
    #[getter]
    fn imu_health(&self) -> u8 {
        self.inner.imu_health()
    }
    #[getter]
    fn map_stamp(&self) -> PyTime {
        PyTime(self.inner.map_stamp())
    }
    #[getter]
    fn last_change(&self) -> PyReason {
        PyReason::from_view(&self.inner.last_change())
    }
    #[getter]
    fn last_change_stamp(&self) -> PyTime {
        PyTime(self.inner.last_change_stamp())
    }
    #[getter]
    fn blind_range(&self) -> f32 {
        self.inner.blind_range()
    }
    #[getter]
    fn tracks(&self) -> u32 {
        self.inner.tracks()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── edgefirst_msgs.PlannerStatus (buffer-backed) ────────────────────

/// `edgefirst_msgs.PlannerStatus` — counters and state published by the
/// planner service each planning cycle.
///
/// **Experimental:** draft schema for testing the navigation prototype;
/// fields, constants and the CDR layout are likely to change, including
/// breaking changes, until the schema is finalized.
///
/// `stamp` is the stamp of the scan behind the grid the plan was last
/// checked against. Counters count from `reset_stamp`. Unknown scalars are
/// NaN; unknown enums are 0. A reason with code 0 is no reason; a `target`
/// with state 0 is no target. Positions are in `frame_id`.
#[pyclass(
    name = "PlannerStatus",
    module = "edgefirst.schemas.edgefirst_msgs",
    frozen
)]
pub struct PyPlannerStatus {
    inner: PlannerStatus<PyBuf>,
}

#[pymethods]
impl PyPlannerStatus {
    #[classattr]
    const STATE_UNKNOWN: u8 = planner_status::STATE_UNKNOWN;
    #[classattr]
    const STATE_NO_GOAL: u8 = planner_status::STATE_NO_GOAL;
    #[classattr]
    const STATE_PLANNING: u8 = planner_status::STATE_PLANNING;
    #[classattr]
    const STATE_FOLLOWING: u8 = planner_status::STATE_FOLLOWING;
    #[classattr]
    const STATE_REPLANNING: u8 = planner_status::STATE_REPLANNING;
    #[classattr]
    const STATE_NO_PATH: u8 = planner_status::STATE_NO_PATH;
    #[classattr]
    const STATE_GOAL_BLOCKED: u8 = planner_status::STATE_GOAL_BLOCKED;
    #[classattr]
    const STATE_GOAL_REFUSED: u8 = planner_status::STATE_GOAL_REFUSED;
    #[classattr]
    const STATE_AT_TARGET: u8 = planner_status::STATE_AT_TARGET;
    #[classattr]
    const TERM_NONE: u8 = planner_status::TERM_NONE;
    #[classattr]
    const TERM_STOPPING_DISTANCE: u8 = planner_status::TERM_STOPPING_DISTANCE;
    #[classattr]
    const TERM_TIME_TO_COLLISION: u8 = planner_status::TERM_TIME_TO_COLLISION;
    #[classattr]
    const TERM_CLEARANCE: u8 = planner_status::TERM_CLEARANCE;
    #[classattr]
    const TERM_CURVATURE: u8 = planner_status::TERM_CURVATURE;
    #[classattr]
    const TERM_YIELD: u8 = planner_status::TERM_YIELD;
    #[classattr]
    const TERM_SEEN_FLOOR: u8 = planner_status::TERM_SEEN_FLOOR;
    #[classattr]
    const TERM_TARGET: u8 = planner_status::TERM_TARGET;
    #[classattr]
    const TERM_PASSAGE: u8 = planner_status::TERM_PASSAGE;

    #[new]
    #[pyo3(signature = (
        header,
        reset_stamp=None,
        plans=0,
        failed_checks=0,
        inputs_skipped=0,
        known_free_length=f32::NAN,
        speed_limit=f32::NAN,
        time_to_collision=f32::NAN,
        state=0,
        speed_limit_term=0,
        changes=0,
        reroutes=0,
        holds=0,
        length=f32::NAN,
        cost=f32::NAN,
        cause=None,
        last_change=None,
        last_change_stamp=None,
        advisories=None,
        suggested_goal=None,
        target=None,
    ))]
    fn new(
        header: &PyHeader,
        reset_stamp: Option<PyTime>,
        plans: u32,
        failed_checks: u32,
        inputs_skipped: u32,
        known_free_length: f32,
        speed_limit: f32,
        time_to_collision: f32,
        state: u8,
        speed_limit_term: u8,
        changes: u32,
        reroutes: u32,
        holds: u32,
        length: f32,
        cost: f32,
        cause: Option<PyReason>,
        last_change: Option<PyReason>,
        last_change_stamp: Option<PyTime>,
        advisories: Option<Vec<PyReason>>,
        suggested_goal: Option<PyPoint>,
        target: Option<PyTarget>,
    ) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let reset = reset_stamp
            .map(|t| t.0)
            .unwrap_or(Time { sec: 0, nanosec: 0 });
        let cause_view = cause.as_ref().map(PyReason::to_view).unwrap_or_default();
        let change = last_change
            .as_ref()
            .map(PyReason::to_view)
            .unwrap_or_default();
        let change_stamp = last_change_stamp
            .map(|t| t.0)
            .unwrap_or(Time { sec: 0, nanosec: 0 });
        let advisory_views: Vec<ReasonView<'_>> = advisories
            .as_ref()
            .map(|a| a.iter().map(PyReason::to_view).collect())
            .unwrap_or_default();
        let goal = suggested_goal.map(|p| p.0).unwrap_or(NAN_POINT);
        let target_view = target.as_ref().map(PyTarget::to_view).unwrap_or_default();
        let inner = PlannerStatus::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .reset_stamp(reset)
            .plans(plans)
            .failed_checks(failed_checks)
            .inputs_skipped(inputs_skipped)
            .known_free_length(known_free_length)
            .speed_limit(speed_limit)
            .time_to_collision(time_to_collision)
            .state(state)
            .speed_limit_term(speed_limit_term)
            .changes(changes)
            .reroutes(reroutes)
            .holds(holds)
            .length(length)
            .cost(cost)
            .cause(cause_view)
            .last_change(change)
            .last_change_stamp(change_stamp)
            .advisories(&advisory_views)
            .suggested_goal(goal)
            .target(target_view)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = PlannerStatus::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn reset_stamp(&self) -> PyTime {
        PyTime(self.inner.reset_stamp())
    }
    #[getter]
    fn plans(&self) -> u32 {
        self.inner.plans()
    }
    #[getter]
    fn failed_checks(&self) -> u32 {
        self.inner.failed_checks()
    }
    #[getter]
    fn inputs_skipped(&self) -> u32 {
        self.inner.inputs_skipped()
    }
    #[getter]
    fn known_free_length(&self) -> f32 {
        self.inner.known_free_length()
    }
    #[getter]
    fn speed_limit(&self) -> f32 {
        self.inner.speed_limit()
    }
    #[getter]
    fn time_to_collision(&self) -> f32 {
        self.inner.time_to_collision()
    }
    #[getter]
    fn state(&self) -> u8 {
        self.inner.state()
    }
    #[getter]
    fn speed_limit_term(&self) -> u8 {
        self.inner.speed_limit_term()
    }
    #[getter]
    fn changes(&self) -> u32 {
        self.inner.changes()
    }
    #[getter]
    fn reroutes(&self) -> u32 {
        self.inner.reroutes()
    }
    #[getter]
    fn holds(&self) -> u32 {
        self.inner.holds()
    }
    #[getter]
    fn length(&self) -> f32 {
        self.inner.length()
    }
    #[getter]
    fn cost(&self) -> f32 {
        self.inner.cost()
    }
    #[getter]
    fn cause(&self) -> PyReason {
        PyReason::from_view(&self.inner.cause())
    }
    #[getter]
    fn last_change(&self) -> PyReason {
        PyReason::from_view(&self.inner.last_change())
    }
    #[getter]
    fn last_change_stamp(&self) -> PyTime {
        PyTime(self.inner.last_change_stamp())
    }
    #[getter]
    fn advisories(&self) -> Vec<PyReason> {
        self.inner
            .advisories()
            .iter()
            .map(PyReason::from_view)
            .collect()
    }
    #[getter]
    fn suggested_goal(&self) -> PyPoint {
        PyPoint(self.inner.suggested_goal())
    }
    #[getter]
    fn target(&self) -> PyTarget {
        PyTarget::from_view(&self.inner.target())
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── edgefirst_msgs.ControllerStatus (buffer-backed) ─────────────────

const NAN_TWIST: Twist = Twist {
    linear: NAN_VECTOR3,
    angular: NAN_VECTOR3,
};

/// `edgefirst_msgs.ControllerStatus` — counters and state published by the
/// controller service each control cycle.
///
/// **Experimental:** draft schema for testing the navigation prototype;
/// fields, constants and the CDR layout are likely to change, including
/// breaking changes, until the schema is finalized.
///
/// `stamp` is the time of the control cycle and `frame_id` the frame of the
/// robot's base, in which the twists are expressed. Counters count from
/// `reset_stamp`. Unknown scalars and twists are NaN; unknown enums are 0.
/// A `reason` with code 0 is no reason.
#[pyclass(
    name = "ControllerStatus",
    module = "edgefirst.schemas.edgefirst_msgs",
    frozen
)]
pub struct PyControllerStatus {
    inner: ControllerStatus<PyBuf>,
}

#[pymethods]
impl PyControllerStatus {
    #[classattr]
    const MODE_UNKNOWN: u8 = controller_status::MODE_UNKNOWN;
    #[classattr]
    const MODE_WATCH: u8 = controller_status::MODE_WATCH;
    #[classattr]
    const MODE_DRIVE: u8 = controller_status::MODE_DRIVE;
    #[classattr]
    const MODE_PREVIEW: u8 = controller_status::MODE_PREVIEW;
    #[classattr]
    const STATE_UNKNOWN: u8 = controller_status::STATE_UNKNOWN;
    #[classattr]
    const STATE_IDLE: u8 = controller_status::STATE_IDLE;
    #[classattr]
    const STATE_FOLLOWING: u8 = controller_status::STATE_FOLLOWING;
    #[classattr]
    const STATE_YIELDING: u8 = controller_status::STATE_YIELDING;
    #[classattr]
    const STATE_BLOCKED: u8 = controller_status::STATE_BLOCKED;
    #[classattr]
    const STATE_ARRIVED: u8 = controller_status::STATE_ARRIVED;
    #[classattr]
    const STATE_PAUSED: u8 = controller_status::STATE_PAUSED;
    #[classattr]
    const STATE_HOLDING: u8 = controller_status::STATE_HOLDING;
    #[classattr]
    const STATE_AT_PASSAGE: u8 = controller_status::STATE_AT_PASSAGE;
    #[classattr]
    const OWNER_NONE: u8 = controller_status::OWNER_NONE;
    #[classattr]
    const OWNER_NAVIGATION: u8 = controller_status::OWNER_NAVIGATION;
    #[classattr]
    const OWNER_FOLLOW: u8 = controller_status::OWNER_FOLLOW;
    #[classattr]
    const OWNER_TELEOP: u8 = controller_status::OWNER_TELEOP;
    #[classattr]
    const OWNER_OPERATOR_STOP: u8 = controller_status::OWNER_OPERATOR_STOP;
    #[classattr]
    const ROBOT_MODE_UNKNOWN: u8 = controller_status::ROBOT_MODE_UNKNOWN;
    #[classattr]
    const ROBOT_MODE_MANUAL: u8 = controller_status::ROBOT_MODE_MANUAL;
    #[classattr]
    const ROBOT_MODE_AUTO: u8 = controller_status::ROBOT_MODE_AUTO;
    #[classattr]
    const ROBOT_MODE_HOLD: u8 = controller_status::ROBOT_MODE_HOLD;
    #[classattr]
    const ROBOT_MODE_ESTOP: u8 = controller_status::ROBOT_MODE_ESTOP;
    #[classattr]
    const VERDICT_UNKNOWN: u8 = controller_status::VERDICT_UNKNOWN;
    #[classattr]
    const VERDICT_ADMIT: u8 = controller_status::VERDICT_ADMIT;
    #[classattr]
    const VERDICT_SLOWED: u8 = controller_status::VERDICT_SLOWED;
    #[classattr]
    const VERDICT_STOPPED: u8 = controller_status::VERDICT_STOPPED;
    #[classattr]
    const TERM_NONE: u8 = controller_status::TERM_NONE;
    #[classattr]
    const TERM_ROBOT_LIMIT: u8 = controller_status::TERM_ROBOT_LIMIT;
    #[classattr]
    const TERM_PLANNER: u8 = controller_status::TERM_PLANNER;
    #[classattr]
    const TERM_CURVATURE: u8 = controller_status::TERM_CURVATURE;
    #[classattr]
    const TERM_CLEARANCE: u8 = controller_status::TERM_CLEARANCE;
    #[classattr]
    const TERM_APPROACH: u8 = controller_status::TERM_APPROACH;
    #[classattr]
    const TERM_GUARD: u8 = controller_status::TERM_GUARD;
    #[classattr]
    const TERM_TARGET: u8 = controller_status::TERM_TARGET;
    #[classattr]
    const TERM_SEEN_FLOOR: u8 = controller_status::TERM_SEEN_FLOOR;
    #[classattr]
    const TERM_PASSAGE: u8 = controller_status::TERM_PASSAGE;

    #[new]
    #[pyo3(signature = (
        header,
        reset_stamp=None,
        stops=0,
        slowdowns=0,
        waits=0,
        blocks=0,
        mode=0,
        state=0,
        owner=0,
        robot_mode=0,
        verdict=0,
        speed_cap_term=0,
        speed_cap=f32::NAN,
        free_distance=f32::NAN,
        cross_track_error=f32::NAN,
        goal_distance=f32::NAN,
        target_bearing=f32::NAN,
        requested=None,
        sent=None,
        measured=None,
        reason=None,
    ))]
    fn new(
        header: &PyHeader,
        reset_stamp: Option<PyTime>,
        stops: u32,
        slowdowns: u32,
        waits: u32,
        blocks: u32,
        mode: u8,
        state: u8,
        owner: u8,
        robot_mode: u8,
        verdict: u8,
        speed_cap_term: u8,
        speed_cap: f32,
        free_distance: f32,
        cross_track_error: f32,
        goal_distance: f32,
        target_bearing: f32,
        requested: Option<PyTwist>,
        sent: Option<PyTwist>,
        measured: Option<PyTwist>,
        reason: Option<PyReason>,
    ) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let reset = reset_stamp
            .map(|t| t.0)
            .unwrap_or(Time { sec: 0, nanosec: 0 });
        let reason_view = reason.as_ref().map(PyReason::to_view).unwrap_or_default();
        let inner = ControllerStatus::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .reset_stamp(reset)
            .stops(stops)
            .slowdowns(slowdowns)
            .waits(waits)
            .blocks(blocks)
            .mode(mode)
            .state(state)
            .owner(owner)
            .robot_mode(robot_mode)
            .verdict(verdict)
            .speed_cap_term(speed_cap_term)
            .speed_cap(speed_cap)
            .free_distance(free_distance)
            .cross_track_error(cross_track_error)
            .goal_distance(goal_distance)
            .target_bearing(target_bearing)
            .requested(requested.map(|t| t.0).unwrap_or(NAN_TWIST))
            .sent(sent.map(|t| t.0).unwrap_or(NAN_TWIST))
            .measured(measured.map(|t| t.0).unwrap_or(NAN_TWIST))
            .reason(reason_view)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = ControllerStatus::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn reset_stamp(&self) -> PyTime {
        PyTime(self.inner.reset_stamp())
    }
    #[getter]
    fn stops(&self) -> u32 {
        self.inner.stops()
    }
    #[getter]
    fn slowdowns(&self) -> u32 {
        self.inner.slowdowns()
    }
    #[getter]
    fn waits(&self) -> u32 {
        self.inner.waits()
    }
    #[getter]
    fn blocks(&self) -> u32 {
        self.inner.blocks()
    }
    #[getter]
    fn mode(&self) -> u8 {
        self.inner.mode()
    }
    #[getter]
    fn state(&self) -> u8 {
        self.inner.state()
    }
    #[getter]
    fn owner(&self) -> u8 {
        self.inner.owner()
    }
    #[getter]
    fn robot_mode(&self) -> u8 {
        self.inner.robot_mode()
    }
    #[getter]
    fn verdict(&self) -> u8 {
        self.inner.verdict()
    }
    #[getter]
    fn speed_cap_term(&self) -> u8 {
        self.inner.speed_cap_term()
    }
    #[getter]
    fn speed_cap(&self) -> f32 {
        self.inner.speed_cap()
    }
    #[getter]
    fn free_distance(&self) -> f32 {
        self.inner.free_distance()
    }
    #[getter]
    fn cross_track_error(&self) -> f32 {
        self.inner.cross_track_error()
    }
    #[getter]
    fn goal_distance(&self) -> f32 {
        self.inner.goal_distance()
    }
    #[getter]
    fn target_bearing(&self) -> f32 {
        self.inner.target_bearing()
    }
    #[getter]
    fn requested(&self) -> PyTwist {
        PyTwist(self.inner.requested())
    }
    #[getter]
    fn sent(&self) -> PyTwist {
        PyTwist(self.inner.sent())
    }
    #[getter]
    fn measured(&self) -> PyTwist {
        PyTwist(self.inner.measured())
    }
    #[getter]
    fn reason(&self) -> PyReason {
        PyReason::from_view(&self.inner.reason())
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── edgefirst_msgs.ObstacleTrack ────────────────────────────────────

fn extract_f32x4(name: &str, seq: Option<Vec<f32>>) -> PyResult<[f32; 4]> {
    match seq {
        None => Ok([f32::NAN; 4]),
        Some(v) => <[f32; 4]>::try_from(v.as_slice()).map_err(|_| {
            PyValueError::new_err(format!("{name}: expected 4 elements, got {}", v.len()))
        }),
    }
}

/// `edgefirst_msgs.ObstacleTrack` — one object on the floor followed from
/// scan to scan.
///
/// **Experimental:** draft schema for testing the navigation prototype;
/// fields, constants and the CDR layout are likely to change, including
/// breaking changes, until the schema is finalized.
///
/// Positions and velocities are on the floor in the frame of the
/// `ObstacleTrackArray` that carries the track. Unknown scalars, positions,
/// velocities and covariances are NaN; unknown enums are 0; an unknown
/// label is empty.
#[pyclass(
    name = "ObstacleTrack",
    module = "edgefirst.schemas.edgefirst_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone)]
pub struct PyObstacleTrack {
    pub id: u32,
    pub camera_track_id: u32,
    pub state: u8,
    pub sources: u8,
    pub dynamic: bool,
    pub label: String,
    pub confidence: f32,
    pub position: Point,
    pub velocity: Vector3,
    pub position_covariance: [f32; 4],
    pub velocity_covariance: [f32; 4],
    pub radius: f32,
    pub expected_radius: f32,
    pub length: f32,
    pub width: f32,
    pub heading: f32,
    pub height: f32,
    pub points: u32,
    pub age: f32,
    pub unseen: f32,
    pub prediction_step: f32,
    pub prediction: Vec<Point>,
    pub prediction_sigma: Vec<f32>,
}

impl PyObstacleTrack {
    fn from_view(v: &ObstacleTrackView<'_>) -> Self {
        Self {
            id: v.id,
            camera_track_id: v.camera_track_id,
            state: v.state,
            sources: v.sources,
            dynamic: v.dynamic,
            label: v.label.to_string(),
            confidence: v.confidence,
            position: v.position,
            velocity: v.velocity,
            position_covariance: v.position_covariance,
            velocity_covariance: v.velocity_covariance,
            radius: v.radius,
            expected_radius: v.expected_radius,
            length: v.length,
            width: v.width,
            heading: v.heading,
            height: v.height,
            points: v.points,
            age: v.age,
            unseen: v.unseen,
            prediction_step: v.prediction_step,
            prediction: v.prediction.to_vec(),
            prediction_sigma: v.prediction_sigma.to_vec(),
        }
    }

    fn to_view(&self) -> ObstacleTrackView<'_> {
        ObstacleTrackView {
            id: self.id,
            camera_track_id: self.camera_track_id,
            state: self.state,
            sources: self.sources,
            dynamic: self.dynamic,
            label: &self.label,
            confidence: self.confidence,
            position: self.position,
            velocity: self.velocity,
            position_covariance: self.position_covariance,
            velocity_covariance: self.velocity_covariance,
            radius: self.radius,
            expected_radius: self.expected_radius,
            length: self.length,
            width: self.width,
            heading: self.heading,
            height: self.height,
            points: self.points,
            age: self.age,
            unseen: self.unseen,
            prediction_step: self.prediction_step,
            prediction: PointSeq::new(&self.prediction),
            prediction_sigma: &self.prediction_sigma,
        }
    }

    fn encode(&self) -> PyResult<Vec<u8>> {
        ObstacleTrack::builder()
            .id(self.id)
            .camera_track_id(self.camera_track_id)
            .state(self.state)
            .sources(self.sources)
            .dynamic(self.dynamic)
            .label(self.label.as_str())
            .confidence(self.confidence)
            .position(self.position)
            .velocity(self.velocity)
            .position_covariance(self.position_covariance)
            .velocity_covariance(self.velocity_covariance)
            .radius(self.radius)
            .expected_radius(self.expected_radius)
            .length(self.length)
            .width(self.width)
            .heading(self.heading)
            .height(self.height)
            .points(self.points)
            .age(self.age)
            .unseen(self.unseen)
            .prediction_step(self.prediction_step)
            .prediction(&self.prediction)
            .prediction_sigma(&self.prediction_sigma)
            .build()
            .map(ObstacleTrack::into_cdr)
            .map_err(map_cdr_err)
    }
}

#[pymethods]
impl PyObstacleTrack {
    #[classattr]
    const STATE_UNKNOWN: u8 = obstacle_track::STATE_UNKNOWN;
    #[classattr]
    const STATE_TENTATIVE: u8 = obstacle_track::STATE_TENTATIVE;
    #[classattr]
    const STATE_CONFIRMED: u8 = obstacle_track::STATE_CONFIRMED;
    #[classattr]
    const STATE_COASTING: u8 = obstacle_track::STATE_COASTING;
    #[classattr]
    const SOURCE_LIDAR: u8 = obstacle_track::SOURCE_LIDAR;
    #[classattr]
    const SOURCE_CAMERA: u8 = obstacle_track::SOURCE_CAMERA;
    #[classattr]
    const SOURCE_RADAR: u8 = obstacle_track::SOURCE_RADAR;

    #[new]
    #[pyo3(signature = (
        id=0,
        camera_track_id=0,
        state=0,
        sources=0,
        dynamic=false,
        label="",
        confidence=f32::NAN,
        position=None,
        velocity=None,
        position_covariance=None,
        velocity_covariance=None,
        radius=f32::NAN,
        expected_radius=f32::NAN,
        length=f32::NAN,
        width=f32::NAN,
        heading=f32::NAN,
        height=f32::NAN,
        points=0,
        age=f32::NAN,
        unseen=f32::NAN,
        prediction_step=0.0,
        prediction=None,
        prediction_sigma=None,
    ))]
    fn new(
        id: u32,
        camera_track_id: u32,
        state: u8,
        sources: u8,
        dynamic: bool,
        label: &str,
        confidence: f32,
        position: Option<PyPoint>,
        velocity: Option<PyVector3>,
        position_covariance: Option<Vec<f32>>,
        velocity_covariance: Option<Vec<f32>>,
        radius: f32,
        expected_radius: f32,
        length: f32,
        width: f32,
        heading: f32,
        height: f32,
        points: u32,
        age: f32,
        unseen: f32,
        prediction_step: f32,
        prediction: Option<Vec<PyPoint>>,
        prediction_sigma: Option<Vec<f32>>,
    ) -> PyResult<Self> {
        Ok(Self {
            id,
            camera_track_id,
            state,
            sources,
            dynamic,
            label: label.to_string(),
            confidence,
            position: position.map(|p| p.0).unwrap_or(NAN_POINT),
            velocity: velocity.map(|v| v.0).unwrap_or(NAN_VECTOR3),
            position_covariance: extract_f32x4("position_covariance", position_covariance)?,
            velocity_covariance: extract_f32x4("velocity_covariance", velocity_covariance)?,
            radius,
            expected_radius,
            length,
            width,
            heading,
            height,
            points,
            age,
            unseen,
            prediction_step,
            prediction: prediction
                .unwrap_or_default()
                .into_iter()
                .map(|p| p.0)
                .collect(),
            prediction_sigma: prediction_sigma.unwrap_or_default(),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let view = ObstacleTrack::from_cdr_as_view(pybuf.as_ref()).map_err(map_cdr_err)?;
        Ok(Self::from_view(&view))
    }

    #[getter]
    fn id(&self) -> u32 {
        self.id
    }
    #[getter]
    fn camera_track_id(&self) -> u32 {
        self.camera_track_id
    }
    #[getter]
    fn state(&self) -> u8 {
        self.state
    }
    #[getter]
    fn sources(&self) -> u8 {
        self.sources
    }
    #[getter]
    fn dynamic(&self) -> bool {
        self.dynamic
    }
    #[getter]
    fn label(&self) -> &str {
        &self.label
    }
    #[getter]
    fn confidence(&self) -> f32 {
        self.confidence
    }
    #[getter]
    fn position(&self) -> PyPoint {
        PyPoint(self.position)
    }
    #[getter]
    fn velocity(&self) -> PyVector3 {
        PyVector3(self.velocity)
    }
    #[getter]
    fn position_covariance(&self) -> Vec<f32> {
        self.position_covariance.to_vec()
    }
    #[getter]
    fn velocity_covariance(&self) -> Vec<f32> {
        self.velocity_covariance.to_vec()
    }
    #[getter]
    fn radius(&self) -> f32 {
        self.radius
    }
    #[getter]
    fn expected_radius(&self) -> f32 {
        self.expected_radius
    }
    #[getter]
    fn length(&self) -> f32 {
        self.length
    }
    #[getter]
    fn width(&self) -> f32 {
        self.width
    }
    #[getter]
    fn heading(&self) -> f32 {
        self.heading
    }
    #[getter]
    fn height(&self) -> f32 {
        self.height
    }
    #[getter]
    fn points(&self) -> u32 {
        self.points
    }
    #[getter]
    fn age(&self) -> f32 {
        self.age
    }
    #[getter]
    fn unseen(&self) -> f32 {
        self.unseen
    }
    #[getter]
    fn prediction_step(&self) -> f32 {
        self.prediction_step
    }
    #[getter]
    fn prediction(&self) -> Vec<PyPoint> {
        self.prediction.iter().copied().map(PyPoint).collect()
    }
    #[getter]
    fn prediction_sigma(&self) -> Vec<f32> {
        self.prediction_sigma.clone()
    }
    #[getter]
    fn cdr_size(&self) -> PyResult<usize> {
        Ok(self.encode()?.len())
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        Ok(PyBytes::new(py, &self.encode()?))
    }
}

// ── edgefirst_msgs.ObstacleTrackArray (buffer-backed) ───────────────

/// `edgefirst_msgs.ObstacleTrackArray` — the tracks of one scan, published
/// by the costmap service before the grid of that scan.
///
/// **Experimental:** draft schema for testing the navigation prototype;
/// fields, constants and the CDR layout are likely to change, including
/// breaking changes, until the schema is finalized.
///
/// `stamp` is the stamp of the source scan and `frame_id` the frame the
/// tracks are expressed in.
#[pyclass(
    name = "ObstacleTrackArray",
    module = "edgefirst.schemas.edgefirst_msgs",
    frozen
)]
pub struct PyObstacleTrackArray {
    inner: ObstacleTrackArray<PyBuf>,
}

#[pymethods]
impl PyObstacleTrackArray {
    #[new]
    #[pyo3(signature = (header, tracks=None))]
    fn new(header: &PyHeader, tracks: Option<Vec<PyObstacleTrack>>) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let track_views: Vec<ObstacleTrackView<'_>> = tracks
            .as_ref()
            .map(|t| t.iter().map(PyObstacleTrack::to_view).collect())
            .unwrap_or_default();
        let inner = ObstacleTrackArray::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .tracks(&track_views)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = ObstacleTrackArray::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn tracks(&self) -> Vec<PyObstacleTrack> {
        self.inner
            .tracks()
            .iter()
            .map(PyObstacleTrack::from_view)
            .collect()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── edgefirst_msgs.Passage ──────────────────────────────────────────

/// `edgefirst_msgs.Passage` — a way through that can be open or closed: a
/// door, a gate, a lift door or a barrier.
///
/// **Experimental:** draft schema for testing the navigation prototype;
/// fields, constants and the CDR layout are likely to change, including
/// breaking changes, until the schema is finalized.
///
/// `start` and `end` are the ends of the opening on the floor, in the
/// frame of the `PassageArray` that carries the passage. Unknown scalars
/// and positions are NaN; unknown enums are 0; an unknown label is empty.
#[pyclass(
    name = "Passage",
    module = "edgefirst.schemas.edgefirst_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone)]
pub struct PyPassage {
    pub id: u32,
    pub kind: u8,
    pub state: u8,
    pub sources: u8,
    pub opens: u8,
    pub label: String,
    pub confidence: f32,
    pub start: Point,
    pub end: Point,
    pub clear_width: f32,
    pub swing: f32,
    pub angle: f32,
    pub unseen: f32,
    pub since_change: f32,
}

impl PyPassage {
    fn from_view(v: &PassageView<'_>) -> Self {
        Self {
            id: v.id,
            kind: v.kind,
            state: v.state,
            sources: v.sources,
            opens: v.opens,
            label: v.label.to_string(),
            confidence: v.confidence,
            start: v.start,
            end: v.end,
            clear_width: v.clear_width,
            swing: v.swing,
            angle: v.angle,
            unseen: v.unseen,
            since_change: v.since_change,
        }
    }

    fn to_view(&self) -> PassageView<'_> {
        PassageView {
            id: self.id,
            kind: self.kind,
            state: self.state,
            sources: self.sources,
            opens: self.opens,
            label: &self.label,
            confidence: self.confidence,
            start: self.start,
            end: self.end,
            clear_width: self.clear_width,
            swing: self.swing,
            angle: self.angle,
            unseen: self.unseen,
            since_change: self.since_change,
        }
    }

    fn encode(&self) -> PyResult<Vec<u8>> {
        Passage::builder()
            .id(self.id)
            .kind(self.kind)
            .state(self.state)
            .sources(self.sources)
            .opens(self.opens)
            .label(self.label.as_str())
            .confidence(self.confidence)
            .start(self.start)
            .end(self.end)
            .clear_width(self.clear_width)
            .swing(self.swing)
            .angle(self.angle)
            .unseen(self.unseen)
            .since_change(self.since_change)
            .build()
            .map(Passage::into_cdr)
            .map_err(map_cdr_err)
    }
}

#[pymethods]
impl PyPassage {
    #[classattr]
    const KIND_UNKNOWN: u8 = passage::KIND_UNKNOWN;
    #[classattr]
    const KIND_OPENING: u8 = passage::KIND_OPENING;
    #[classattr]
    const KIND_SWING: u8 = passage::KIND_SWING;
    #[classattr]
    const KIND_DOUBLE_SWING: u8 = passage::KIND_DOUBLE_SWING;
    #[classattr]
    const KIND_SLIDING: u8 = passage::KIND_SLIDING;
    #[classattr]
    const KIND_DOUBLE_SLIDING: u8 = passage::KIND_DOUBLE_SLIDING;
    #[classattr]
    const KIND_RISING: u8 = passage::KIND_RISING;
    #[classattr]
    const KIND_REVOLVING: u8 = passage::KIND_REVOLVING;
    #[classattr]
    const STATE_UNKNOWN: u8 = passage::STATE_UNKNOWN;
    #[classattr]
    const STATE_CLOSED: u8 = passage::STATE_CLOSED;
    #[classattr]
    const STATE_OPENING: u8 = passage::STATE_OPENING;
    #[classattr]
    const STATE_OPEN: u8 = passage::STATE_OPEN;
    #[classattr]
    const STATE_CLOSING: u8 = passage::STATE_CLOSING;
    #[classattr]
    const STATE_PARTLY_OPEN: u8 = passage::STATE_PARTLY_OPEN;
    #[classattr]
    const SOURCE_LIDAR: u8 = passage::SOURCE_LIDAR;
    #[classattr]
    const SOURCE_CAMERA: u8 = passage::SOURCE_CAMERA;
    #[classattr]
    const SOURCE_RADAR: u8 = passage::SOURCE_RADAR;
    #[classattr]
    const SOURCE_MARKER: u8 = passage::SOURCE_MARKER;
    #[classattr]
    const SOURCE_RADIO: u8 = passage::SOURCE_RADIO;
    #[classattr]
    const SOURCE_OPERATOR: u8 = passage::SOURCE_OPERATOR;
    #[classattr]
    const SOURCE_MAP: u8 = passage::SOURCE_MAP;
    #[classattr]
    const SOURCE_CONTROLLER: u8 = passage::SOURCE_CONTROLLER;
    #[classattr]
    const OPENS_UNKNOWN: u8 = passage::OPENS_UNKNOWN;
    #[classattr]
    const OPENS_ON_APPROACH: u8 = passage::OPENS_ON_APPROACH;
    #[classattr]
    const OPENS_ON_REQUEST: u8 = passage::OPENS_ON_REQUEST;
    #[classattr]
    const OPENS_BY_PUSH: u8 = passage::OPENS_BY_PUSH;
    #[classattr]
    const OPENS_BY_PERSON: u8 = passage::OPENS_BY_PERSON;
    #[classattr]
    const OPENS_NEVER: u8 = passage::OPENS_NEVER;

    #[new]
    #[pyo3(signature = (
        id=0,
        kind=0,
        state=0,
        sources=0,
        opens=0,
        label="",
        confidence=f32::NAN,
        start=None,
        end=None,
        clear_width=f32::NAN,
        swing=f32::NAN,
        angle=f32::NAN,
        unseen=f32::NAN,
        since_change=f32::NAN,
    ))]
    fn new(
        id: u32,
        kind: u8,
        state: u8,
        sources: u8,
        opens: u8,
        label: &str,
        confidence: f32,
        start: Option<PyPoint>,
        end: Option<PyPoint>,
        clear_width: f32,
        swing: f32,
        angle: f32,
        unseen: f32,
        since_change: f32,
    ) -> Self {
        Self {
            id,
            kind,
            state,
            sources,
            opens,
            label: label.to_string(),
            confidence,
            start: start.map(|p| p.0).unwrap_or(NAN_POINT),
            end: end.map(|p| p.0).unwrap_or(NAN_POINT),
            clear_width,
            swing,
            angle,
            unseen,
            since_change,
        }
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let view = Passage::from_cdr_as_view(pybuf.as_ref()).map_err(map_cdr_err)?;
        Ok(Self::from_view(&view))
    }

    #[getter]
    fn id(&self) -> u32 {
        self.id
    }
    #[getter]
    fn kind(&self) -> u8 {
        self.kind
    }
    #[getter]
    fn state(&self) -> u8 {
        self.state
    }
    #[getter]
    fn sources(&self) -> u8 {
        self.sources
    }
    #[getter]
    fn opens(&self) -> u8 {
        self.opens
    }
    #[getter]
    fn label(&self) -> &str {
        &self.label
    }
    #[getter]
    fn confidence(&self) -> f32 {
        self.confidence
    }
    #[getter]
    fn start(&self) -> PyPoint {
        PyPoint(self.start)
    }
    #[getter]
    fn end(&self) -> PyPoint {
        PyPoint(self.end)
    }
    #[getter]
    fn clear_width(&self) -> f32 {
        self.clear_width
    }
    #[getter]
    fn swing(&self) -> f32 {
        self.swing
    }
    #[getter]
    fn angle(&self) -> f32 {
        self.angle
    }
    #[getter]
    fn unseen(&self) -> f32 {
        self.unseen
    }
    #[getter]
    fn since_change(&self) -> f32 {
        self.since_change
    }
    #[getter]
    fn cdr_size(&self) -> PyResult<usize> {
        Ok(self.encode()?.len())
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        Ok(PyBytes::new(py, &self.encode()?))
    }
}

// ── edgefirst_msgs.PassageArray (buffer-backed) ─────────────────────

/// `edgefirst_msgs.PassageArray` — every passage one source knows.
///
/// **Experimental:** draft schema for testing the navigation prototype;
/// fields, constants and the CDR layout are likely to change, including
/// breaking changes, until the schema is finalized.
///
/// `stamp` is the time the states are for and `frame_id` the frame the
/// passages are expressed in. `source` is the name of the publisher; the
/// `id` of a passage is unique within it.
#[pyclass(
    name = "PassageArray",
    module = "edgefirst.schemas.edgefirst_msgs",
    frozen
)]
pub struct PyPassageArray {
    inner: PassageArray<PyBuf>,
}

#[pymethods]
impl PyPassageArray {
    #[new]
    #[pyo3(signature = (header, source="", passages=None))]
    fn new(header: &PyHeader, source: &str, passages: Option<Vec<PyPassage>>) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let passage_views: Vec<PassageView<'_>> = passages
            .as_ref()
            .map(|p| p.iter().map(PyPassage::to_view).collect())
            .unwrap_or_default();
        let inner = PassageArray::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .source(source)
            .passages(&passage_views)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = PassageArray::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn source(&self) -> &str {
        self.inner.source()
    }
    #[getter]
    fn passages(&self) -> Vec<PyPassage> {
        self.inner
            .passages()
            .iter()
            .map(PyPassage::from_view)
            .collect()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── edgefirst_msgs.SurfaceGrid (buffer-backed) ──────────────────────

/// `edgefirst_msgs.SurfaceGrid` — the class of floor surface in each cell
/// of a costmap grid.
///
/// **Experimental:** draft schema for testing the navigation prototype;
/// fields, constants and the CDR layout are likely to change, including
/// breaking changes, until the schema is finalized.
///
/// `stamp` is the stamp of the source scan and `frame_id` the frame the
/// grid is expressed in. `labels` and `cost` have the same length; `data`
/// holds one index into `labels` per cell, row-major from the grid's
/// origin, with `CLASS_UNKNOWN` for a cell of no class.
#[pyclass(
    name = "SurfaceGrid",
    module = "edgefirst.schemas.edgefirst_msgs",
    frozen
)]
pub struct PySurfaceGrid {
    inner: SurfaceGrid<PyBuf>,
}

#[pymethods]
impl PySurfaceGrid {
    #[classattr]
    const COST_FREE: u8 = surface_grid::COST_FREE;
    #[classattr]
    const COST_IMPASSABLE: u8 = surface_grid::COST_IMPASSABLE;
    #[classattr]
    const CLASS_UNKNOWN: u8 = surface_grid::CLASS_UNKNOWN;

    #[new]
    #[pyo3(signature = (header, info=None, labels=None, cost=None, data=None))]
    fn new(
        py: Python<'_>,
        header: &PyHeader,
        info: Option<PyMapMetaData>,
        labels: Option<Vec<String>>,
        cost: Option<Vec<u8>>,
        data: Option<&Bound<'_, PyAny>>,
    ) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let labels_owned = labels.unwrap_or_default();
        let cost_owned = cost.unwrap_or_default();
        let data_owned = data.map(copy_buffer).transpose()?.unwrap_or_default();
        let meta = info.map(|m| m.0);

        let inner = py.detach(move || {
            let labels_refs: Vec<&str> = labels_owned.iter().map(String::as_str).collect();
            let mut b = SurfaceGrid::builder();
            b.stamp(stamp)
                .frame_id(frame_id.as_str())
                .labels(&labels_refs)
                .cost(&cost_owned)
                .data(&data_owned);
            if let Some(m) = meta {
                b.info(m);
            }
            b.build()
        });
        let inner = inner.map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = SurfaceGrid::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn info(&self) -> PyMapMetaData {
        PyMapMetaData(self.inner.info())
    }
    #[getter]
    fn labels(&self) -> Vec<String> {
        self.inner.labels().into_iter().map(String::from).collect()
    }
    #[getter]
    fn cost<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, pyo3::types::PyList>> {
        pyo3::types::PyList::new(py, self.inner.cost())
    }
    /// Zero-copy view of the cell data (one class index per cell).
    #[getter]
    fn data(slf: Bound<'_, Self>) -> PyResult<Py<BorrowedBuf>> {
        let py = slf.py();
        let (ptr, len) = {
            let s = slf.borrow();
            let d = s.inner.data();
            (d.as_ptr(), d.len())
        };
        let parent: Py<PyAny> = slf.into_any().unbind();
        let view = unsafe { BorrowedBuf::new(parent, ptr, len) };
        Py::new(py, view)
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── edgefirst_msgs.LidarInfo (buffer-backed) ────────────────────────

/// `edgefirst_msgs.LidarInfo` — what a LiDAR is, how it is configured and
/// what it is known to do.
///
/// **Experimental:** draft schema for testing the navigation prototype;
/// fields, constants and the CDR layout are likely to change, including
/// breaking changes, until the schema is finalized.
///
/// `frame_id` is the frame of the sensor's points. Angles are in radians in
/// that frame. Unknown text is empty, unknown scalars are NaN, unknown
/// counts and enums are 0.
#[pyclass(
    name = "LidarInfo",
    module = "edgefirst.schemas.edgefirst_msgs",
    frozen
)]
pub struct PyLidarInfo {
    inner: LidarInfo<PyBuf>,
}

#[pymethods]
impl PyLidarInfo {
    #[classattr]
    const TIME_SYNC_UNKNOWN: u8 = lidar_info::TIME_SYNC_UNKNOWN;
    #[classattr]
    const TIME_SYNC_NONE: u8 = lidar_info::TIME_SYNC_NONE;
    #[classattr]
    const TIME_SYNC_PTP: u8 = lidar_info::TIME_SYNC_PTP;
    #[classattr]
    const TIME_SYNC_GPTP: u8 = lidar_info::TIME_SYNC_GPTP;

    #[new]
    #[pyo3(signature = (
        header,
        family="",
        model="",
        serial="",
        firmware="",
        parameter_names=None,
        parameter_values=None,
        time_sync=0,
        scan_rate=f32::NAN,
        scan_duration=f32::NAN,
        points=0,
        columns=0,
        rows=0,
        returns=0,
        range_min=f32::NAN,
        range_max=f32::NAN,
        azimuth_min=f32::NAN,
        azimuth_max=f32::NAN,
        elevation_min=f32::NAN,
        elevation_max=f32::NAN,
        azimuth_step=f32::NAN,
        elevation_low=None,
        elevation_high=None,
    ))]
    fn new(
        header: &PyHeader,
        family: &str,
        model: &str,
        serial: &str,
        firmware: &str,
        parameter_names: Option<Vec<String>>,
        parameter_values: Option<Vec<String>>,
        time_sync: u8,
        scan_rate: f32,
        scan_duration: f32,
        points: u32,
        columns: u32,
        rows: u32,
        returns: u8,
        range_min: f32,
        range_max: f32,
        azimuth_min: f32,
        azimuth_max: f32,
        elevation_min: f32,
        elevation_max: f32,
        azimuth_step: f32,
        elevation_low: Option<Vec<f32>>,
        elevation_high: Option<Vec<f32>>,
    ) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let names_owned = parameter_names.unwrap_or_default();
        let names_refs: Vec<&str> = names_owned.iter().map(String::as_str).collect();
        let values_owned = parameter_values.unwrap_or_default();
        let values_refs: Vec<&str> = values_owned.iter().map(String::as_str).collect();
        let low = elevation_low.unwrap_or_default();
        let high = elevation_high.unwrap_or_default();
        let inner = LidarInfo::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .family(family)
            .model(model)
            .serial(serial)
            .firmware(firmware)
            .parameter_names(&names_refs)
            .parameter_values(&values_refs)
            .time_sync(time_sync)
            .scan_rate(scan_rate)
            .scan_duration(scan_duration)
            .points(points)
            .columns(columns)
            .rows(rows)
            .returns(returns)
            .range_min(range_min)
            .range_max(range_max)
            .azimuth_min(azimuth_min)
            .azimuth_max(azimuth_max)
            .elevation_min(elevation_min)
            .elevation_max(elevation_max)
            .azimuth_step(azimuth_step)
            .elevation_low(&low)
            .elevation_high(&high)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = LidarInfo::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn family(&self) -> &str {
        self.inner.family()
    }
    #[getter]
    fn model(&self) -> &str {
        self.inner.model()
    }
    #[getter]
    fn serial(&self) -> &str {
        self.inner.serial()
    }
    #[getter]
    fn firmware(&self) -> &str {
        self.inner.firmware()
    }
    #[getter]
    fn parameter_names(&self) -> Vec<String> {
        self.inner
            .parameter_names()
            .into_iter()
            .map(String::from)
            .collect()
    }
    #[getter]
    fn parameter_values(&self) -> Vec<String> {
        self.inner
            .parameter_values()
            .into_iter()
            .map(String::from)
            .collect()
    }
    #[getter]
    fn time_sync(&self) -> u8 {
        self.inner.time_sync()
    }
    #[getter]
    fn scan_rate(&self) -> f32 {
        self.inner.scan_rate()
    }
    #[getter]
    fn scan_duration(&self) -> f32 {
        self.inner.scan_duration()
    }
    #[getter]
    fn points(&self) -> u32 {
        self.inner.points()
    }
    #[getter]
    fn columns(&self) -> u32 {
        self.inner.columns()
    }
    #[getter]
    fn rows(&self) -> u32 {
        self.inner.rows()
    }
    #[getter]
    fn returns(&self) -> u8 {
        self.inner.returns()
    }
    #[getter]
    fn range_min(&self) -> f32 {
        self.inner.range_min()
    }
    #[getter]
    fn range_max(&self) -> f32 {
        self.inner.range_max()
    }
    #[getter]
    fn azimuth_min(&self) -> f32 {
        self.inner.azimuth_min()
    }
    #[getter]
    fn azimuth_max(&self) -> f32 {
        self.inner.azimuth_max()
    }
    #[getter]
    fn elevation_min(&self) -> f32 {
        self.inner.elevation_min()
    }
    #[getter]
    fn elevation_max(&self) -> f32 {
        self.inner.elevation_max()
    }
    #[getter]
    fn azimuth_step(&self) -> f32 {
        self.inner.azimuth_step()
    }
    #[getter]
    fn elevation_low(&self) -> Vec<f32> {
        self.inner.elevation_low().to_vec()
    }
    #[getter]
    fn elevation_high(&self) -> Vec<f32> {
        self.inner.elevation_high().to_vec()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── edgefirst_msgs.ModelInfo (buffer-backed) ────────────────────────

#[pyclass(
    name = "ModelInfo",
    module = "edgefirst.schemas.edgefirst_msgs",
    frozen
)]
pub struct PyModelInfo {
    inner: ModelInfo<PyBuf>,
}

#[pymethods]
impl PyModelInfo {
    // HAL tensor dtype codes for input_dtype / output_dtype.
    #[classattr]
    const DTYPE_U8: u8 = model_info::DTYPE_U8;
    #[classattr]
    const DTYPE_I8: u8 = model_info::DTYPE_I8;
    #[classattr]
    const DTYPE_U16: u8 = model_info::DTYPE_U16;
    #[classattr]
    const DTYPE_I16: u8 = model_info::DTYPE_I16;
    #[classattr]
    const DTYPE_U32: u8 = model_info::DTYPE_U32;
    #[classattr]
    const DTYPE_I32: u8 = model_info::DTYPE_I32;
    #[classattr]
    const DTYPE_U64: u8 = model_info::DTYPE_U64;
    #[classattr]
    const DTYPE_I64: u8 = model_info::DTYPE_I64;
    #[classattr]
    const DTYPE_F16: u8 = model_info::DTYPE_F16;
    #[classattr]
    const DTYPE_F32: u8 = model_info::DTYPE_F32;
    #[classattr]
    const DTYPE_F64: u8 = model_info::DTYPE_F64;
    #[classattr]
    const DTYPE_UNKNOWN: u8 = model_info::DTYPE_UNKNOWN;

    #[new]
    #[pyo3(signature = (
        header,
        input_shape=None,
        input_type=None,
        output_shape=None,
        output_type=None,
        labels=None,
        model_type="",
        model_format="",
        model_name="",
        input_dtype=None,
        output_dtype=None,
    ))]
    #[allow(clippy::too_many_arguments)]
    #[allow(deprecated)]
    fn new(
        header: &PyHeader,
        input_shape: Option<Vec<u32>>,
        input_type: Option<u8>,
        output_shape: Option<Vec<u32>>,
        output_type: Option<u8>,
        labels: Option<Vec<String>>,
        model_type: &str,
        model_format: &str,
        model_name: &str,
        input_dtype: Option<u8>,
        output_dtype: Option<u8>,
    ) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let is = input_shape.unwrap_or_default();
        let os = output_shape.unwrap_or_default();
        let labels_owned = labels.unwrap_or_default();
        let labels_refs: Vec<&str> = labels_owned.iter().map(String::as_str).collect();
        let mut b = ModelInfo::builder();
        b.stamp(stamp)
            .frame_id(frame_id.as_str())
            .input_shape(&is)
            .output_shape(&os)
            .labels(&labels_refs)
            .model_type(model_type)
            .model_format(model_format)
            .model_name(model_name);
        if let Some(v) = input_type {
            b.input_type(v);
        }
        if let Some(v) = output_type {
            b.output_type(v);
        }
        if let Some(v) = input_dtype {
            b.input_dtype(v);
        }
        if let Some(v) = output_dtype {
            b.output_dtype(v);
        }
        let inner = b.build().map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = ModelInfo::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn input_shape(&self) -> Vec<u32> {
        self.inner.input_shape().to_vec()
    }
    #[getter]
    #[allow(deprecated)]
    fn input_type(&self) -> u8 {
        self.inner.input_type()
    }
    #[getter]
    fn input_dtype(&self) -> u8 {
        self.inner.input_dtype()
    }
    #[getter]
    fn output_dtype(&self) -> u8 {
        self.inner.output_dtype()
    }
    #[getter]
    fn has_dtype_fields(&self) -> bool {
        self.inner.has_dtype_fields()
    }
    #[getter]
    fn output_shape(&self) -> Vec<u32> {
        self.inner.output_shape().to_vec()
    }
    #[getter]
    #[allow(deprecated)]
    fn output_type(&self) -> u8 {
        self.inner.output_type()
    }
    #[getter]
    fn labels(&self) -> Vec<String> {
        self.inner.labels().into_iter().map(String::from).collect()
    }
    #[getter]
    fn model_type(&self) -> &str {
        self.inner.model_type()
    }
    #[getter]
    fn model_format(&self) -> &str {
        self.inner.model_format()
    }
    #[getter]
    fn model_name(&self) -> &str {
        self.inner.model_name()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── edgefirst_msgs view/helper types ────────────────────────────────

/// Python-facing DetectBox (read from CDR or used as constructor parameter).
#[pyclass(
    name = "DetectBox",
    module = "edgefirst.schemas.edgefirst_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone)]
pub struct PyDetectBox {
    pub center_x: f32,
    pub center_y: f32,
    pub width: f32,
    pub height: f32,
    pub label: String,
    pub score: f32,
    pub distance: f32,
    pub speed: f32,
    pub track_id: String,
    pub track_lifetime: i32,
    pub track_created: Time,
}

impl PyDetectBox {
    fn from_view(v: &DetectBoxView<'_>) -> Self {
        Self {
            center_x: v.center_x,
            center_y: v.center_y,
            width: v.width,
            height: v.height,
            label: v.label.to_string(),
            score: v.score,
            distance: v.distance,
            speed: v.speed,
            track_id: v.track_id.to_string(),
            track_lifetime: v.track_lifetime,
            track_created: v.track_created,
        }
    }

    fn to_view(&self) -> DetectBoxView<'_> {
        DetectBoxView {
            center_x: self.center_x,
            center_y: self.center_y,
            width: self.width,
            height: self.height,
            label: &self.label,
            score: self.score,
            distance: self.distance,
            speed: self.speed,
            track_id: &self.track_id,
            track_lifetime: self.track_lifetime,
            track_created: self.track_created,
        }
    }
}

#[pymethods]
impl PyDetectBox {
    #[new]
    #[pyo3(signature = (
        center_x=0.0, center_y=0.0, width=0.0, height=0.0,
        label="", score=0.0, distance=0.0, speed=0.0,
        track_id="", track_lifetime=0, track_created=None,
    ))]
    fn new(
        center_x: f32,
        center_y: f32,
        width: f32,
        height: f32,
        label: &str,
        score: f32,
        distance: f32,
        speed: f32,
        track_id: &str,
        track_lifetime: i32,
        track_created: Option<PyTime>,
    ) -> Self {
        Self {
            center_x,
            center_y,
            width,
            height,
            label: label.to_string(),
            score,
            distance,
            speed,
            track_id: track_id.to_string(),
            track_lifetime,
            track_created: track_created
                .map(|t| t.0)
                .unwrap_or(Time { sec: 0, nanosec: 0 }),
        }
    }

    #[getter]
    fn center_x(&self) -> f32 {
        self.center_x
    }
    #[getter]
    fn center_y(&self) -> f32 {
        self.center_y
    }
    #[getter]
    fn width(&self) -> f32 {
        self.width
    }
    #[getter]
    fn height(&self) -> f32 {
        self.height
    }
    #[getter]
    fn label(&self) -> &str {
        &self.label
    }
    #[getter]
    fn score(&self) -> f32 {
        self.score
    }
    #[getter]
    fn distance(&self) -> f32 {
        self.distance
    }
    #[getter]
    fn speed(&self) -> f32 {
        self.speed
    }
    #[getter]
    fn track_id(&self) -> &str {
        &self.track_id
    }
    #[getter]
    fn track_lifetime(&self) -> i32 {
        self.track_lifetime
    }
    #[getter]
    fn track_created(&self) -> PyTime {
        PyTime(self.track_created)
    }
}

// ── edgefirst_msgs.Detect (buffer-backed) ───────────────────────────

#[pyclass(name = "Detect", module = "edgefirst.schemas.edgefirst_msgs", frozen)]
pub struct PyDetect {
    inner: Detect<PyBuf>,
}

#[pymethods]
impl PyDetect {
    #[new]
    #[pyo3(signature = (
        header,
        input_timestamp=None,
        model_time=None,
        output_time=None,
        boxes=None,
    ))]
    fn new(
        header: &PyHeader,
        input_timestamp: Option<PyTime>,
        model_time: Option<PyTime>,
        output_time: Option<PyTime>,
        boxes: Option<Vec<PyDetectBox>>,
    ) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let it = input_timestamp
            .map(|t| t.0)
            .unwrap_or(Time { sec: 0, nanosec: 0 });
        let mt = model_time
            .map(|t| t.0)
            .unwrap_or(Time { sec: 0, nanosec: 0 });
        let ot = output_time
            .map(|t| t.0)
            .unwrap_or(Time { sec: 0, nanosec: 0 });
        let box_views: Vec<DetectBoxView<'_>> = boxes
            .as_ref()
            .map(|b| b.iter().map(PyDetectBox::to_view).collect())
            .unwrap_or_default();
        let inner = Detect::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .input_timestamp(it)
            .model_time(mt)
            .output_time(ot)
            .boxes(&box_views)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = Detect::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn input_timestamp(&self) -> PyTime {
        PyTime(self.inner.input_timestamp())
    }
    #[getter]
    fn model_time(&self) -> PyTime {
        PyTime(self.inner.model_time())
    }
    #[getter]
    fn output_time(&self) -> PyTime {
        PyTime(self.inner.output_time())
    }
    #[getter]
    fn boxes(&self) -> Vec<PyDetectBox> {
        self.inner
            .boxes()
            .iter()
            .map(PyDetectBox::from_view)
            .collect()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── edgefirst_msgs.Model (buffer-backed) ────────────────────────────

/// Python-facing MaskView (for Model.masks() results).
#[pyclass(
    name = "MaskBox",
    module = "edgefirst.schemas.edgefirst_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone)]
pub struct PyMaskBox {
    pub mask_height: u32,
    pub mask_width: u32,
    pub length: u32,
    pub mask_encoding: String,
    pub mask_data: Vec<u8>,
    pub boxed: bool,
}

impl PyMaskBox {
    fn from_view(v: &MaskView<'_>) -> Self {
        Self {
            mask_height: v.height,
            mask_width: v.width,
            length: v.length,
            mask_encoding: v.encoding.to_string(),
            mask_data: v.mask.to_vec(),
            boxed: v.boxed,
        }
    }

    fn to_view(&self) -> MaskView<'_> {
        MaskView {
            height: self.mask_height,
            width: self.mask_width,
            length: self.length,
            encoding: &self.mask_encoding,
            mask: &self.mask_data,
            boxed: self.boxed,
        }
    }
}

#[pymethods]
impl PyMaskBox {
    #[new]
    #[pyo3(signature = (height=0, width=0, length=0, encoding="", mask=None, boxed=false))]
    fn new(
        height: u32,
        width: u32,
        length: u32,
        encoding: &str,
        mask: Option<Vec<u8>>,
        boxed: bool,
    ) -> Self {
        Self {
            mask_height: height,
            mask_width: width,
            length,
            mask_encoding: encoding.to_string(),
            mask_data: mask.unwrap_or_default(),
            boxed,
        }
    }

    #[getter]
    fn height(&self) -> u32 {
        self.mask_height
    }
    #[getter]
    fn width(&self) -> u32 {
        self.mask_width
    }
    #[getter]
    fn length(&self) -> u32 {
        self.length
    }
    #[getter]
    fn encoding(&self) -> &str {
        &self.mask_encoding
    }
    #[getter]
    fn mask<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, &self.mask_data)
    }
    #[getter]
    fn boxed(&self) -> bool {
        self.boxed
    }
}

#[pyclass(name = "Model", module = "edgefirst.schemas.edgefirst_msgs", frozen)]
pub struct PyModel {
    inner: Model<PyBuf>,
}

#[pymethods]
impl PyModel {
    #[new]
    #[pyo3(signature = (
        header,
        input_time=None,
        model_time=None,
        output_time=None,
        decode_time=None,
        boxes=None,
        masks=None,
    ))]
    fn new(
        header: &PyHeader,
        input_time: Option<PyDuration>,
        model_time: Option<PyDuration>,
        output_time: Option<PyDuration>,
        decode_time: Option<PyDuration>,
        boxes: Option<Vec<PyDetectBox>>,
        masks: Option<Vec<PyMaskBox>>,
    ) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let zero_dur = Duration { sec: 0, nanosec: 0 };
        let it = input_time.map(|d| d.0).unwrap_or(zero_dur);
        let mt = model_time.map(|d| d.0).unwrap_or(zero_dur);
        let ot = output_time.map(|d| d.0).unwrap_or(zero_dur);
        let dt = decode_time.map(|d| d.0).unwrap_or(zero_dur);
        let box_views: Vec<DetectBoxView<'_>> = boxes
            .as_ref()
            .map(|b| b.iter().map(PyDetectBox::to_view).collect())
            .unwrap_or_default();
        let mask_views: Vec<MaskView<'_>> = masks
            .as_ref()
            .map(|m| m.iter().map(PyMaskBox::to_view).collect())
            .unwrap_or_default();
        let inner = Model::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .input_time(it)
            .model_time(mt)
            .output_time(ot)
            .decode_time(dt)
            .boxes(&box_views)
            .masks(&mask_views)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = Model::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn input_time(&self) -> PyDuration {
        PyDuration(self.inner.input_time())
    }
    #[getter]
    fn model_time(&self) -> PyDuration {
        PyDuration(self.inner.model_time())
    }
    #[getter]
    fn output_time(&self) -> PyDuration {
        PyDuration(self.inner.output_time())
    }
    #[getter]
    fn decode_time(&self) -> PyDuration {
        PyDuration(self.inner.decode_time())
    }
    #[getter]
    fn boxes(&self) -> Vec<PyDetectBox> {
        self.inner
            .boxes()
            .iter()
            .map(PyDetectBox::from_view)
            .collect()
    }
    #[getter]
    fn masks(&self) -> Vec<PyMaskBox> {
        self.inner
            .masks()
            .iter()
            .map(PyMaskBox::from_view)
            .collect()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── foxglove_msgs CdrFixed value types ──────────────────────────────

#[pyclass(
    name = "Point2",
    module = "edgefirst.schemas.foxglove_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone, Copy)]
pub struct PyFoxglovePoint2(pub FoxglovePoint2);

#[pymethods]
impl PyFoxglovePoint2 {
    #[new]
    #[pyo3(signature = (x=0.0, y=0.0))]
    fn new(x: f64, y: f64) -> Self {
        Self(FoxglovePoint2 { x, y })
    }
    #[getter]
    fn x(&self) -> f64 {
        self.0.x
    }
    #[getter]
    fn y(&self) -> f64 {
        self.0.y
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        cdrfixed_encode(py, &self.0)
    }
    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        Ok(Self(cdrfixed_decode::<FoxglovePoint2>(py, buf)?))
    }
}

#[pyclass(
    name = "Color",
    module = "edgefirst.schemas.foxglove_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone, Copy)]
pub struct PyFoxgloveColor(pub FoxgloveColor);

#[pymethods]
impl PyFoxgloveColor {
    #[new]
    #[pyo3(signature = (r=0.0, g=0.0, b=0.0, a=0.0))]
    fn new(r: f64, g: f64, b: f64, a: f64) -> Self {
        Self(FoxgloveColor { r, g, b, a })
    }
    #[getter]
    fn r(&self) -> f64 {
        self.0.r
    }
    #[getter]
    fn g(&self) -> f64 {
        self.0.g
    }
    #[getter]
    fn b(&self) -> f64 {
        self.0.b
    }
    #[getter]
    fn a(&self) -> f64 {
        self.0.a
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        cdrfixed_encode(py, &self.0)
    }
    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        Ok(Self(cdrfixed_decode::<FoxgloveColor>(py, buf)?))
    }
}

// ── foxglove_msgs.CircleAnnotations (CdrFixed) ──────────────────────

#[pyclass(
    name = "CircleAnnotations",
    module = "edgefirst.schemas.foxglove_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone, Copy)]
pub struct PyFoxgloveCircleAnnotations(pub FoxgloveCircleAnnotations);

#[pymethods]
impl PyFoxgloveCircleAnnotations {
    #[new]
    #[pyo3(signature = (
        timestamp=None, position=None, diameter=0.0, thickness=0.0,
        fill_color=None, outline_color=None,
    ))]
    fn new(
        timestamp: Option<PyTime>,
        position: Option<PyFoxglovePoint2>,
        diameter: f64,
        thickness: f64,
        fill_color: Option<PyFoxgloveColor>,
        outline_color: Option<PyFoxgloveColor>,
    ) -> Self {
        Self(FoxgloveCircleAnnotations {
            timestamp: timestamp
                .map(|t| t.0)
                .unwrap_or(Time { sec: 0, nanosec: 0 }),
            position: position
                .map(|p| p.0)
                .unwrap_or(FoxglovePoint2 { x: 0.0, y: 0.0 }),
            diameter,
            thickness,
            fill_color: fill_color.map(|c| c.0).unwrap_or(FoxgloveColor {
                r: 0.0,
                g: 0.0,
                b: 0.0,
                a: 0.0,
            }),
            outline_color: outline_color.map(|c| c.0).unwrap_or(FoxgloveColor {
                r: 0.0,
                g: 0.0,
                b: 0.0,
                a: 0.0,
            }),
        })
    }

    #[getter]
    fn timestamp(&self) -> PyTime {
        PyTime(self.0.timestamp)
    }
    #[getter]
    fn position(&self) -> PyFoxglovePoint2 {
        PyFoxglovePoint2(self.0.position)
    }
    #[getter]
    fn diameter(&self) -> f64 {
        self.0.diameter
    }
    #[getter]
    fn thickness(&self) -> f64 {
        self.0.thickness
    }
    #[getter]
    fn fill_color(&self) -> PyFoxgloveColor {
        PyFoxgloveColor(self.0.fill_color)
    }
    #[getter]
    fn outline_color(&self) -> PyFoxgloveColor {
        PyFoxgloveColor(self.0.outline_color)
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        cdrfixed_encode(py, &self.0)
    }
    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        Ok(Self(cdrfixed_decode::<FoxgloveCircleAnnotations>(py, buf)?))
    }
}

// ── foxglove_msgs.TextAnnotation (buffer-backed) ────────────────────

#[pyclass(
    name = "TextAnnotation",
    module = "edgefirst.schemas.foxglove_msgs",
    frozen
)]
pub struct PyFoxgloveTextAnnotation {
    inner: FoxgloveTextAnnotation<PyBuf>,
}

#[pymethods]
impl PyFoxgloveTextAnnotation {
    #[new]
    #[pyo3(signature = (
        timestamp=None, position=None, text="", font_size=0.0,
        text_color=None, background_color=None,
    ))]
    fn new(
        timestamp: Option<PyTime>,
        position: Option<PyFoxglovePoint2>,
        text: &str,
        font_size: f64,
        text_color: Option<PyFoxgloveColor>,
        background_color: Option<PyFoxgloveColor>,
    ) -> PyResult<Self> {
        let ts = timestamp
            .map(|t| t.0)
            .unwrap_or(Time { sec: 0, nanosec: 0 });
        let pos = position
            .map(|p| p.0)
            .unwrap_or(FoxglovePoint2 { x: 0.0, y: 0.0 });
        let tc = text_color.map(|c| c.0).unwrap_or(FoxgloveColor {
            r: 0.0,
            g: 0.0,
            b: 0.0,
            a: 0.0,
        });
        let bc = background_color.map(|c| c.0).unwrap_or(FoxgloveColor {
            r: 0.0,
            g: 0.0,
            b: 0.0,
            a: 0.0,
        });
        let inner = FoxgloveTextAnnotation::builder()
            .timestamp(ts)
            .position(pos)
            .text(text)
            .font_size(font_size)
            .text_color(tc)
            .background_color(bc)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = FoxgloveTextAnnotation::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn timestamp(&self) -> PyTime {
        PyTime(self.inner.timestamp())
    }
    #[getter]
    fn position(&self) -> PyFoxglovePoint2 {
        PyFoxglovePoint2(self.inner.position())
    }
    #[getter]
    fn text(&self) -> &str {
        self.inner.text()
    }
    #[getter]
    fn font_size(&self) -> f64 {
        self.inner.font_size()
    }
    #[getter]
    fn text_color(&self) -> PyFoxgloveColor {
        PyFoxgloveColor(self.inner.text_color())
    }
    #[getter]
    fn background_color(&self) -> PyFoxgloveColor {
        PyFoxgloveColor(self.inner.background_color())
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── foxglove_msgs.PointAnnotation (buffer-backed) ───────────────────

/// Python-facing PointAnnotation view (for ImageAnnotation.points()).
#[pyclass(
    name = "PointAnnotation",
    module = "edgefirst.schemas.foxglove_msgs",
    frozen
)]
pub struct PyFoxglovePointAnnotation {
    inner: FoxglovePointAnnotation<PyBuf>,
}

#[pymethods]
impl PyFoxglovePointAnnotation {
    #[new]
    #[pyo3(signature = (
        timestamp=None, type_=0, points=None, outline_color=None,
        outline_colors=None, fill_color=None, thickness=0.0,
    ))]
    fn new(
        timestamp: Option<PyTime>,
        type_: u8,
        points: Option<Vec<PyFoxglovePoint2>>,
        outline_color: Option<PyFoxgloveColor>,
        outline_colors: Option<Vec<PyFoxgloveColor>>,
        fill_color: Option<PyFoxgloveColor>,
        thickness: f64,
    ) -> PyResult<Self> {
        let ts = timestamp
            .map(|t| t.0)
            .unwrap_or(Time { sec: 0, nanosec: 0 });
        let pts: Vec<FoxglovePoint2> = points
            .map(|p| p.iter().map(|pt| pt.0).collect())
            .unwrap_or_default();
        let oc = outline_color.map(|c| c.0).unwrap_or(FoxgloveColor {
            r: 0.0,
            g: 0.0,
            b: 0.0,
            a: 0.0,
        });
        let ocs: Vec<FoxgloveColor> = outline_colors
            .map(|c| c.iter().map(|cc| cc.0).collect())
            .unwrap_or_default();
        let fc = fill_color.map(|c| c.0).unwrap_or(FoxgloveColor {
            r: 0.0,
            g: 0.0,
            b: 0.0,
            a: 0.0,
        });
        let inner = FoxglovePointAnnotation::builder()
            .timestamp(ts)
            .type_(type_)
            .points(&pts)
            .outline_color(oc)
            .outline_colors(&ocs)
            .fill_color(fc)
            .thickness(thickness)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = FoxglovePointAnnotation::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn timestamp(&self) -> PyTime {
        PyTime(self.inner.timestamp())
    }
    #[getter]
    fn type_(&self) -> u8 {
        self.inner.type_()
    }
    #[getter]
    fn points(&self) -> Vec<PyFoxglovePoint2> {
        self.inner
            .points()
            .into_iter()
            .map(PyFoxglovePoint2)
            .collect()
    }
    #[getter]
    fn outline_color(&self) -> PyFoxgloveColor {
        PyFoxgloveColor(self.inner.outline_color())
    }
    #[getter]
    fn outline_colors(&self) -> Vec<PyFoxgloveColor> {
        self.inner
            .outline_colors()
            .into_iter()
            .map(PyFoxgloveColor)
            .collect()
    }
    #[getter]
    fn fill_color(&self) -> PyFoxgloveColor {
        PyFoxgloveColor(self.inner.fill_color())
    }
    #[getter]
    fn thickness(&self) -> f64 {
        self.inner.thickness()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── foxglove_msgs.ImageAnnotation (buffer-backed) ───────────────────

/// Helper to convert FoxgloveTextAnnotationView → PyFoxgloveTextAnnotation.
fn text_annotation_view_to_py(
    v: &FoxgloveTextAnnotationView<'_>,
) -> PyResult<PyFoxgloveTextAnnotation> {
    let inner = FoxgloveTextAnnotation::builder()
        .timestamp(v.timestamp)
        .position(v.position)
        .text(v.text)
        .font_size(v.font_size)
        .text_color(v.text_color)
        .background_color(v.background_color)
        .build()
        .map_err(map_cdr_err)?
        .map_buffer(PyBuf::Owned);
    Ok(PyFoxgloveTextAnnotation { inner })
}

/// Helper to convert FoxglovePointAnnotationView → Python object.
fn point_annotation_view_to_py(
    v: &FoxglovePointAnnotationView,
) -> PyResult<PyFoxglovePointAnnotation> {
    let inner = FoxglovePointAnnotation::builder()
        .timestamp(v.timestamp)
        .type_(v.type_)
        .points(&v.points)
        .outline_color(v.outline_color)
        .outline_colors(&v.outline_colors)
        .fill_color(v.fill_color)
        .thickness(v.thickness)
        .build()
        .map_err(map_cdr_err)?
        .map_buffer(PyBuf::Owned);
    Ok(PyFoxglovePointAnnotation { inner })
}

#[pyclass(
    name = "ImageAnnotation",
    module = "edgefirst.schemas.foxglove_msgs",
    frozen
)]
pub struct PyFoxgloveImageAnnotation {
    inner: FoxgloveImageAnnotation<PyBuf>,
}

#[pymethods]
impl PyFoxgloveImageAnnotation {
    #[new]
    #[pyo3(signature = (circles=None, points=None, texts=None))]
    fn new(
        py: Python<'_>,
        circles: Option<Vec<PyFoxgloveCircleAnnotations>>,
        points: Option<Bound<'_, pyo3::types::PyList>>,
        texts: Option<Bound<'_, pyo3::types::PyList>>,
    ) -> PyResult<Self> {
        let c: Vec<FoxgloveCircleAnnotations> = circles
            .map(|cs| cs.iter().map(|ci| ci.0).collect())
            .unwrap_or_default();
        // Extract point annotations from Python list
        let point_objs: Vec<PyRef<'_, PyFoxglovePointAnnotation>> = match &points {
            Some(list) => list
                .iter()
                .map(|item| {
                    item.extract::<PyRef<'_, PyFoxglovePointAnnotation>>()
                        .map_err(PyErr::from)
                })
                .collect::<PyResult<Vec<_>>>()?,
            None => Vec::new(),
        };
        let point_views: Vec<FoxglovePointAnnotationView> = point_objs
            .iter()
            .map(|p| FoxglovePointAnnotationView {
                timestamp: p.inner.timestamp(),
                type_: p.inner.type_(),
                points: p.inner.points(),
                outline_color: p.inner.outline_color(),
                outline_colors: p.inner.outline_colors(),
                fill_color: p.inner.fill_color(),
                thickness: p.inner.thickness(),
            })
            .collect();
        // Extract text annotations from Python list
        let text_objs: Vec<PyRef<'_, PyFoxgloveTextAnnotation>> = match &texts {
            Some(list) => list
                .iter()
                .map(|item| {
                    item.extract::<PyRef<'_, PyFoxgloveTextAnnotation>>()
                        .map_err(PyErr::from)
                })
                .collect::<PyResult<Vec<_>>>()?,
            None => Vec::new(),
        };
        let text_views: Vec<FoxgloveTextAnnotationView<'_>> = text_objs
            .iter()
            .map(|t| FoxgloveTextAnnotationView {
                timestamp: t.inner.timestamp(),
                position: t.inner.position(),
                text: t.inner.text(),
                font_size: t.inner.font_size(),
                text_color: t.inner.text_color(),
                background_color: t.inner.background_color(),
            })
            .collect();
        let _ = py;
        let inner = FoxgloveImageAnnotation::builder()
            .circles(&c)
            .points(&point_views)
            .texts(&text_views)
            .build()
            .map_err(map_cdr_err)?
            .map_buffer(PyBuf::Owned);
        Ok(Self { inner })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = FoxgloveImageAnnotation::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn circles(&self) -> Vec<PyFoxgloveCircleAnnotations> {
        self.inner
            .circles()
            .into_iter()
            .map(PyFoxgloveCircleAnnotations)
            .collect()
    }
    #[getter]
    fn points(&self) -> PyResult<Vec<PyFoxglovePointAnnotation>> {
        self.inner
            .points()
            .iter()
            .map(point_annotation_view_to_py)
            .collect()
    }
    #[getter]
    fn texts(&self) -> PyResult<Vec<PyFoxgloveTextAnnotation>> {
        self.inner
            .texts()
            .iter()
            .map(text_annotation_view_to_py)
            .collect()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── mavros_msgs bindings ─────────────────────────────────────────────

#[pyclass(name = "Altitude", module = "edgefirst.schemas.mavros_msgs", frozen)]
pub struct PyMavrosAltitude {
    inner: MavAltitude<PyBuf>,
}

#[pymethods]
impl PyMavrosAltitude {
    #[new]
    #[pyo3(signature = (header, monotonic=0.0, amsl=0.0, local=0.0, relative=0.0, terrain=0.0, bottom_clearance=0.0))]
    fn new(
        header: &PyHeader,
        monotonic: f32,
        amsl: f32,
        local: f32,
        relative: f32,
        terrain: f32,
        bottom_clearance: f32,
    ) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let inner = MavAltitude::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .monotonic(monotonic)
            .amsl(amsl)
            .local(local)
            .relative(relative)
            .terrain(terrain)
            .bottom_clearance(bottom_clearance)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = MavAltitude::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn monotonic(&self) -> f32 {
        self.inner.monotonic()
    }
    #[getter]
    fn amsl(&self) -> f32 {
        self.inner.amsl()
    }
    #[getter]
    fn local(&self) -> f32 {
        self.inner.local()
    }
    #[getter]
    fn relative(&self) -> f32 {
        self.inner.relative()
    }
    #[getter]
    fn terrain(&self) -> f32 {
        self.inner.terrain()
    }
    #[getter]
    fn bottom_clearance(&self) -> f32 {
        self.inner.bottom_clearance()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

#[pyclass(name = "VfrHud", module = "edgefirst.schemas.mavros_msgs", frozen)]
pub struct PyMavrosVfrHud {
    inner: VfrHud<PyBuf>,
}

#[pymethods]
impl PyMavrosVfrHud {
    #[new]
    #[pyo3(signature = (header, airspeed=0.0, groundspeed=0.0, heading=0, throttle=0.0, altitude=0.0, climb=0.0))]
    fn new(
        header: &PyHeader,
        airspeed: f32,
        groundspeed: f32,
        heading: i16,
        throttle: f32,
        altitude: f32,
        climb: f32,
    ) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let inner = VfrHud::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .airspeed(airspeed)
            .groundspeed(groundspeed)
            .heading(heading)
            .throttle(throttle)
            .altitude(altitude)
            .climb(climb)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = VfrHud::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn airspeed(&self) -> f32 {
        self.inner.airspeed()
    }
    #[getter]
    fn groundspeed(&self) -> f32 {
        self.inner.groundspeed()
    }
    #[getter]
    fn heading(&self) -> i16 {
        self.inner.heading()
    }
    #[getter]
    fn throttle(&self) -> f32 {
        self.inner.throttle()
    }
    #[getter]
    fn altitude(&self) -> f32 {
        self.inner.altitude()
    }
    #[getter]
    fn climb(&self) -> f32 {
        self.inner.climb()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

#[pyclass(
    name = "EstimatorStatus",
    module = "edgefirst.schemas.mavros_msgs",
    frozen
)]
pub struct PyMavrosEstimatorStatus {
    inner: EstimatorStatus<PyBuf>,
}

#[pymethods]
impl PyMavrosEstimatorStatus {
    #[new]
    #[pyo3(signature = (header, attitude_status_flag=false, velocity_horiz_status_flag=false, velocity_vert_status_flag=false, pos_horiz_rel_status_flag=false, pos_horiz_abs_status_flag=false, pos_vert_abs_status_flag=false, pos_vert_agl_status_flag=false, const_pos_mode_status_flag=false, pred_pos_horiz_rel_status_flag=false, pred_pos_horiz_abs_status_flag=false, gps_glitch_status_flag=false, accel_error_status_flag=false))]
    fn new(
        header: &PyHeader,
        attitude_status_flag: bool,
        velocity_horiz_status_flag: bool,
        velocity_vert_status_flag: bool,
        pos_horiz_rel_status_flag: bool,
        pos_horiz_abs_status_flag: bool,
        pos_vert_abs_status_flag: bool,
        pos_vert_agl_status_flag: bool,
        const_pos_mode_status_flag: bool,
        pred_pos_horiz_rel_status_flag: bool,
        pred_pos_horiz_abs_status_flag: bool,
        gps_glitch_status_flag: bool,
        accel_error_status_flag: bool,
    ) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let inner = EstimatorStatus::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .attitude_status_flag(attitude_status_flag)
            .velocity_horiz_status_flag(velocity_horiz_status_flag)
            .velocity_vert_status_flag(velocity_vert_status_flag)
            .pos_horiz_rel_status_flag(pos_horiz_rel_status_flag)
            .pos_horiz_abs_status_flag(pos_horiz_abs_status_flag)
            .pos_vert_abs_status_flag(pos_vert_abs_status_flag)
            .pos_vert_agl_status_flag(pos_vert_agl_status_flag)
            .const_pos_mode_status_flag(const_pos_mode_status_flag)
            .pred_pos_horiz_rel_status_flag(pred_pos_horiz_rel_status_flag)
            .pred_pos_horiz_abs_status_flag(pred_pos_horiz_abs_status_flag)
            .gps_glitch_status_flag(gps_glitch_status_flag)
            .accel_error_status_flag(accel_error_status_flag)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = EstimatorStatus::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn attitude_status_flag(&self) -> bool {
        self.inner.attitude_status_flag()
    }
    #[getter]
    fn velocity_horiz_status_flag(&self) -> bool {
        self.inner.velocity_horiz_status_flag()
    }
    #[getter]
    fn velocity_vert_status_flag(&self) -> bool {
        self.inner.velocity_vert_status_flag()
    }
    #[getter]
    fn pos_horiz_rel_status_flag(&self) -> bool {
        self.inner.pos_horiz_rel_status_flag()
    }
    #[getter]
    fn pos_horiz_abs_status_flag(&self) -> bool {
        self.inner.pos_horiz_abs_status_flag()
    }
    #[getter]
    fn pos_vert_abs_status_flag(&self) -> bool {
        self.inner.pos_vert_abs_status_flag()
    }
    #[getter]
    fn pos_vert_agl_status_flag(&self) -> bool {
        self.inner.pos_vert_agl_status_flag()
    }
    #[getter]
    fn const_pos_mode_status_flag(&self) -> bool {
        self.inner.const_pos_mode_status_flag()
    }
    #[getter]
    fn pred_pos_horiz_rel_status_flag(&self) -> bool {
        self.inner.pred_pos_horiz_rel_status_flag()
    }
    #[getter]
    fn pred_pos_horiz_abs_status_flag(&self) -> bool {
        self.inner.pred_pos_horiz_abs_status_flag()
    }
    #[getter]
    fn gps_glitch_status_flag(&self) -> bool {
        self.inner.gps_glitch_status_flag()
    }
    #[getter]
    fn accel_error_status_flag(&self) -> bool {
        self.inner.accel_error_status_flag()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

#[pyclass(
    name = "ExtendedState",
    module = "edgefirst.schemas.mavros_msgs",
    frozen
)]
pub struct PyMavrosExtendedState {
    inner: ExtendedState<PyBuf>,
}

#[pymethods]
impl PyMavrosExtendedState {
    // VTOL state constants
    #[classattr]
    const VTOL_STATE_UNDEFINED: u8 = 0;
    #[classattr]
    const VTOL_STATE_TRANSITION_TO_FW: u8 = 1;
    #[classattr]
    const VTOL_STATE_TRANSITION_TO_MC: u8 = 2;
    #[classattr]
    const VTOL_STATE_MC: u8 = 3;
    #[classattr]
    const VTOL_STATE_FW: u8 = 4;
    // Landed state constants
    #[classattr]
    const LANDED_STATE_UNDEFINED: u8 = 0;
    #[classattr]
    const LANDED_STATE_ON_GROUND: u8 = 1;
    #[classattr]
    const LANDED_STATE_IN_AIR: u8 = 2;
    #[classattr]
    const LANDED_STATE_TAKEOFF: u8 = 3;
    #[classattr]
    const LANDED_STATE_LANDING: u8 = 4;

    #[new]
    #[pyo3(signature = (header, vtol_state=0, landed_state=0))]
    fn new(header: &PyHeader, vtol_state: u8, landed_state: u8) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let inner = ExtendedState::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .vtol_state(vtol_state)
            .landed_state(landed_state)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = ExtendedState::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn vtol_state(&self) -> u8 {
        self.inner.vtol_state()
    }
    #[getter]
    fn landed_state(&self) -> u8 {
        self.inner.landed_state()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

#[pyclass(name = "SysStatus", module = "edgefirst.schemas.mavros_msgs", frozen)]
pub struct PyMavrosSysStatus {
    inner: SysStatus<PyBuf>,
}

#[pymethods]
impl PyMavrosSysStatus {
    #[new]
    #[pyo3(signature = (header, sensors_present=0, sensors_enabled=0, sensors_health=0, load=0, voltage_battery=0, current_battery=0, battery_remaining=0, drop_rate_comm=0, errors_comm=0, errors_count1=0, errors_count2=0, errors_count3=0, errors_count4=0))]
    fn new(
        header: &PyHeader,
        sensors_present: u32,
        sensors_enabled: u32,
        sensors_health: u32,
        load: u16,
        voltage_battery: u16,
        current_battery: i16,
        battery_remaining: i8,
        drop_rate_comm: u16,
        errors_comm: u16,
        errors_count1: u16,
        errors_count2: u16,
        errors_count3: u16,
        errors_count4: u16,
    ) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let inner = SysStatus::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .sensors_present(sensors_present)
            .sensors_enabled(sensors_enabled)
            .sensors_health(sensors_health)
            .load(load)
            .voltage_battery(voltage_battery)
            .current_battery(current_battery)
            .battery_remaining(battery_remaining)
            .drop_rate_comm(drop_rate_comm)
            .errors_comm(errors_comm)
            .errors_count1(errors_count1)
            .errors_count2(errors_count2)
            .errors_count3(errors_count3)
            .errors_count4(errors_count4)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = SysStatus::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn sensors_present(&self) -> u32 {
        self.inner.sensors_present()
    }
    #[getter]
    fn sensors_enabled(&self) -> u32 {
        self.inner.sensors_enabled()
    }
    #[getter]
    fn sensors_health(&self) -> u32 {
        self.inner.sensors_health()
    }
    #[getter]
    fn load(&self) -> u16 {
        self.inner.load()
    }
    #[getter]
    fn voltage_battery(&self) -> u16 {
        self.inner.voltage_battery()
    }
    #[getter]
    fn current_battery(&self) -> i16 {
        self.inner.current_battery()
    }
    #[getter]
    fn battery_remaining(&self) -> i8 {
        self.inner.battery_remaining()
    }
    #[getter]
    fn drop_rate_comm(&self) -> u16 {
        self.inner.drop_rate_comm()
    }
    #[getter]
    fn errors_comm(&self) -> u16 {
        self.inner.errors_comm()
    }
    #[getter]
    fn errors_count1(&self) -> u16 {
        self.inner.errors_count1()
    }
    #[getter]
    fn errors_count2(&self) -> u16 {
        self.inner.errors_count2()
    }
    #[getter]
    fn errors_count3(&self) -> u16 {
        self.inner.errors_count3()
    }
    #[getter]
    fn errors_count4(&self) -> u16 {
        self.inner.errors_count4()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

#[pyclass(name = "State", module = "edgefirst.schemas.mavros_msgs", frozen)]
pub struct PyMavrosState {
    inner: MavState<PyBuf>,
}

#[pymethods]
impl PyMavrosState {
    #[classattr]
    const MAV_STATE_UNINIT: u8 = 0;
    #[classattr]
    const MAV_STATE_BOOT: u8 = 1;
    #[classattr]
    const MAV_STATE_CALIBRATING: u8 = 2;
    #[classattr]
    const MAV_STATE_STANDBY: u8 = 3;
    #[classattr]
    const MAV_STATE_ACTIVE: u8 = 4;
    #[classattr]
    const MAV_STATE_CRITICAL: u8 = 5;
    #[classattr]
    const MAV_STATE_EMERGENCY: u8 = 6;
    #[classattr]
    const MAV_STATE_POWEROFF: u8 = 7;
    #[classattr]
    const MAV_STATE_FLIGHT_TERMINATION: u8 = 8;

    #[new]
    #[pyo3(signature = (header, connected=false, armed=false, guided=false, manual_input=false, mode="", system_status=0))]
    fn new(
        header: &PyHeader,
        connected: bool,
        armed: bool,
        guided: bool,
        manual_input: bool,
        mode: &str,
        system_status: u8,
    ) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let inner = MavState::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .connected(connected)
            .armed(armed)
            .guided(guided)
            .manual_input(manual_input)
            .mode(mode)
            .system_status(system_status)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = MavState::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn connected(&self) -> bool {
        self.inner.connected()
    }
    #[getter]
    fn armed(&self) -> bool {
        self.inner.armed()
    }
    #[getter]
    fn guided(&self) -> bool {
        self.inner.guided()
    }
    #[getter]
    fn manual_input(&self) -> bool {
        self.inner.manual_input()
    }
    #[getter]
    fn mode(&self) -> &str {
        self.inner.mode()
    }
    #[getter]
    fn system_status(&self) -> u8 {
        self.inner.system_status()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

#[pyclass(name = "StatusText", module = "edgefirst.schemas.mavros_msgs", frozen)]
pub struct PyMavrosStatusText {
    inner: StatusText<PyBuf>,
}

#[pymethods]
impl PyMavrosStatusText {
    #[classattr]
    const EMERGENCY: u8 = 0;
    #[classattr]
    const ALERT: u8 = 1;
    #[classattr]
    const CRITICAL: u8 = 2;
    #[classattr]
    const ERROR: u8 = 3;
    #[classattr]
    const WARNING: u8 = 4;
    #[classattr]
    const NOTICE: u8 = 5;
    #[classattr]
    const INFO: u8 = 6;
    #[classattr]
    const DEBUG: u8 = 7;

    #[new]
    #[pyo3(signature = (header, severity=0, text=""))]
    fn new(header: &PyHeader, severity: u8, text: &str) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let inner = StatusText::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .severity(severity)
            .text(text)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = StatusText::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn severity(&self) -> u8 {
        self.inner.severity()
    }
    #[getter]
    fn text(&self) -> &str {
        self.inner.text()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

#[pyclass(name = "GpsRaw", module = "edgefirst.schemas.mavros_msgs", frozen)]
pub struct PyMavrosGpsRaw {
    inner: GpsRaw<PyBuf>,
}

#[pymethods]
impl PyMavrosGpsRaw {
    #[classattr]
    const GPS_FIX_TYPE_NO_GPS: u8 = 0;
    #[classattr]
    const GPS_FIX_TYPE_NO_FIX: u8 = 1;
    #[classattr]
    const GPS_FIX_TYPE_2D_FIX: u8 = 2;
    #[classattr]
    const GPS_FIX_TYPE_3D_FIX: u8 = 3;
    #[classattr]
    const GPS_FIX_TYPE_DGPS: u8 = 4;
    #[classattr]
    const GPS_FIX_TYPE_RTK_FLOAT: u8 = 5;
    #[classattr]
    const GPS_FIX_TYPE_RTK_FIXED: u8 = 6;
    #[classattr]
    const GPS_FIX_TYPE_STATIC: u8 = 7;
    #[classattr]
    const GPS_FIX_TYPE_PPP: u8 = 8;

    #[new]
    #[pyo3(signature = (header, fix_type=0, lat=0, lon=0, alt=0, eph=0, epv=0, vel=0, cog=0, satellites_visible=0, alt_ellipsoid=0, h_acc=0, v_acc=0, vel_acc=0, hdg_acc=0, yaw=0, dgps_numch=0, dgps_age=0))]
    fn new(
        header: &PyHeader,
        fix_type: u8,
        lat: i32,
        lon: i32,
        alt: i32,
        eph: u16,
        epv: u16,
        vel: u16,
        cog: u16,
        satellites_visible: u8,
        alt_ellipsoid: i32,
        h_acc: u32,
        v_acc: u32,
        vel_acc: u32,
        hdg_acc: i32,
        yaw: u16,
        dgps_numch: u8,
        dgps_age: u32,
    ) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let inner = GpsRaw::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .fix_type(fix_type)
            .lat(lat)
            .lon(lon)
            .alt(alt)
            .eph(eph)
            .epv(epv)
            .vel(vel)
            .cog(cog)
            .satellites_visible(satellites_visible)
            .alt_ellipsoid(alt_ellipsoid)
            .h_acc(h_acc)
            .v_acc(v_acc)
            .vel_acc(vel_acc)
            .hdg_acc(hdg_acc)
            .yaw(yaw)
            .dgps_numch(dgps_numch)
            .dgps_age(dgps_age)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = GpsRaw::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn fix_type(&self) -> u8 {
        self.inner.fix_type()
    }
    #[getter]
    fn lat(&self) -> i32 {
        self.inner.lat()
    }
    #[getter]
    fn lon(&self) -> i32 {
        self.inner.lon()
    }
    #[getter]
    fn alt(&self) -> i32 {
        self.inner.alt()
    }
    #[getter]
    fn eph(&self) -> u16 {
        self.inner.eph()
    }
    #[getter]
    fn epv(&self) -> u16 {
        self.inner.epv()
    }
    #[getter]
    fn vel(&self) -> u16 {
        self.inner.vel()
    }
    #[getter]
    fn cog(&self) -> u16 {
        self.inner.cog()
    }
    #[getter]
    fn satellites_visible(&self) -> u8 {
        self.inner.satellites_visible()
    }
    #[getter]
    fn alt_ellipsoid(&self) -> i32 {
        self.inner.alt_ellipsoid()
    }
    #[getter]
    fn h_acc(&self) -> u32 {
        self.inner.h_acc()
    }
    #[getter]
    fn v_acc(&self) -> u32 {
        self.inner.v_acc()
    }
    #[getter]
    fn vel_acc(&self) -> u32 {
        self.inner.vel_acc()
    }
    #[getter]
    fn hdg_acc(&self) -> i32 {
        self.inner.hdg_acc()
    }
    #[getter]
    fn yaw(&self) -> u16 {
        self.inner.yaw()
    }
    #[getter]
    fn dgps_numch(&self) -> u8 {
        self.inner.dgps_numch()
    }
    #[getter]
    fn dgps_age(&self) -> u32 {
        self.inner.dgps_age()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

#[pyclass(
    name = "TimesyncStatus",
    module = "edgefirst.schemas.mavros_msgs",
    frozen
)]
pub struct PyMavrosTimesyncStatus {
    inner: TimesyncStatus<PyBuf>,
}

#[pymethods]
impl PyMavrosTimesyncStatus {
    #[new]
    #[pyo3(signature = (header, remote_timestamp_ns=0, observed_offset_ns=0, estimated_offset_ns=0, round_trip_time_ms=0.0))]
    fn new(
        header: &PyHeader,
        remote_timestamp_ns: u64,
        observed_offset_ns: i64,
        estimated_offset_ns: i64,
        round_trip_time_ms: f32,
    ) -> PyResult<Self> {
        let stamp = header.inner.stamp();
        let frame_id = header.inner.frame_id().to_string();
        let inner = TimesyncStatus::builder()
            .stamp(stamp)
            .frame_id(frame_id.as_str())
            .remote_timestamp_ns(remote_timestamp_ns)
            .observed_offset_ns(observed_offset_ns)
            .estimated_offset_ns(estimated_offset_ns)
            .round_trip_time_ms(round_trip_time_ms)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = TimesyncStatus::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn remote_timestamp_ns(&self) -> u64 {
        self.inner.remote_timestamp_ns()
    }
    #[getter]
    fn observed_offset_ns(&self) -> i64 {
        self.inner.observed_offset_ns()
    }
    #[getter]
    fn estimated_offset_ns(&self) -> i64 {
        self.inner.estimated_offset_ns()
    }
    #[getter]
    fn round_trip_time_ms(&self) -> f32 {
        self.inner.round_trip_time_ms()
    }
    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }
    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }
}

// ── edgefirst_msgs Tensor family (Tensor / TensorPlane / TensorStamped /
//    CameraFrame) ───────────────────────────────────────────────────────
//
// `Tensor` is the payload; `TensorStamped` and `CameraFrame` are
// byte-identical wrappers around it. These bindings mirror that composition:
// a wrapper exposes `.tensor`, which shares the parent's buffer rather than
// re-encoding it.

/// Duplicate a `PyBuf` so two views can share one set of bytes.
///
/// `Borrowed` duplicates as a refcount bump on the same Python `bytes`
/// object — genuinely free, and it is the variant every `from_cdr` on a
/// `bytes` input produces, so the consumer path never copies. `Owned` has to
/// clone its `Vec`, but that variant only arises from a message just built
/// in-process, and plane payloads travel behind handles rather than inline,
/// so the copy is metadata-sized rather than frame-sized.
fn dup_pybuf(b: &PyBuf, py: Python<'_>) -> PyBuf {
    match b {
        PyBuf::Owned(v) => PyBuf::Owned(v.clone()),
        PyBuf::Borrowed { obj, ptr, len } => PyBuf::Borrowed {
            obj: obj.clone_ref(py),
            ptr: *ptr,
            len: *len,
        },
    }
}

/// `edgefirst_msgs.TensorPlane` — one plane of a `Tensor`.
///
/// Two exclusive transport modes:
///
/// - ``handle >= 0`` — the bytes live behind the platform handle and
///   ``data`` is empty. This is the dma-buf / shared-memory path.
/// - ``handle == -1`` — the bytes are inline in ``data``; ``is_inline`` is
///   True, ``size == len(data)``, ``modifier == 0`` and ``handle_bytes`` is
///   empty.
///
/// A frame must not mix modes: all planes inline, or none.
///
/// Read from a `Tensor` this is a value copy, including ``data``. For a
/// large inline payload prefer :meth:`Tensor.plane_data`, which returns a
/// zero-copy view instead.
#[pyclass(
    name = "TensorPlane",
    module = "edgefirst.schemas.edgefirst_msgs",
    frozen,
    from_py_object
)]
#[derive(Clone)]
pub struct PyTensorPlane {
    pub handle: i64,
    pub offset: u64,
    pub stride: u64,
    pub size: u64,
    pub used: u64,
    pub modifier: u64,
    pub handle_bytes: Vec<u8>,
    pub data: Vec<u8>,
}

impl PyTensorPlane {
    fn from_view(v: &TensorPlaneView<'_>) -> Self {
        Self {
            handle: v.handle,
            offset: v.offset,
            stride: v.stride,
            size: v.size,
            used: v.used,
            modifier: v.modifier,
            handle_bytes: v.handle_bytes.to_vec(),
            data: v.data.to_vec(),
        }
    }

    fn to_view(&self) -> TensorPlaneView<'_> {
        TensorPlaneView {
            handle: self.handle,
            offset: self.offset,
            stride: self.stride,
            size: self.size,
            used: self.used,
            modifier: self.modifier,
            handle_bytes: &self.handle_bytes,
            data: &self.data,
        }
    }
}

#[pymethods]
impl PyTensorPlane {
    #[new]
    #[pyo3(signature = (
        handle=-1, offset=0, stride=0, size=0, used=0, modifier=0,
        handle_bytes=None, data=None,
    ))]
    fn new(
        handle: i64,
        offset: u64,
        stride: u64,
        size: u64,
        used: u64,
        modifier: u64,
        handle_bytes: Option<Vec<u8>>,
        data: Option<Vec<u8>>,
    ) -> Self {
        Self {
            handle,
            offset,
            stride,
            size,
            used,
            modifier,
            handle_bytes: handle_bytes.unwrap_or_default(),
            data: data.unwrap_or_default(),
        }
    }

    #[getter]
    fn handle(&self) -> i64 {
        self.handle
    }
    #[getter]
    fn offset(&self) -> u64 {
        self.offset
    }
    #[getter]
    fn stride(&self) -> u64 {
        self.stride
    }
    #[getter]
    fn size(&self) -> u64 {
        self.size
    }
    #[getter]
    fn used(&self) -> u64 {
        self.used
    }
    #[getter]
    fn modifier(&self) -> u64 {
        self.modifier
    }
    #[getter]
    fn handle_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, &self.handle_bytes)
    }
    #[getter]
    fn data<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, &self.data)
    }
    /// True when this plane's bytes travel inline rather than by handle.
    #[getter]
    fn is_inline(&self) -> bool {
        self.handle == -1
    }

    fn __repr__(&self) -> String {
        format!(
            "TensorPlane(handle={}, offset={}, stride={}, size={}, used={}, modifier={})",
            self.handle, self.offset, self.stride, self.size, self.used, self.modifier
        )
    }
}

/// Owned materialization of every `TensorFields` component.
///
/// `TensorFields` borrows, so both the `Tensor` constructor and the wrapper
/// constructors need somewhere to keep the pieces alive across the build
/// call. Holding that in one place also means the Python-supplied path and
/// the re-encode-an-existing-tensor path share exactly one conversion.
struct OwnedTensorParts {
    storage_kind: u32,
    pid: u32,
    fence_fd: i32,
    dtype: u32,
    quant_axis: i32,
    shape: Vec<u64>,
    strides: Vec<i64>,
    quant_scales: Vec<f32>,
    quant_zero_points: Vec<i32>,
    format: String,
    color_space: String,
    color_transfer: String,
    color_encoding: String,
    color_range: String,
    planes: Vec<PyTensorPlane>,
}

impl OwnedTensorParts {
    #[allow(clippy::too_many_arguments)]
    fn from_py(
        storage_kind: u32,
        pid: u32,
        fence_fd: i32,
        dtype: u32,
        quant_axis: i32,
        shape: Option<Vec<u64>>,
        strides: Option<Vec<i64>>,
        quant_scales: Option<Vec<f32>>,
        quant_zero_points: Option<Vec<i32>>,
        format: &str,
        color_space: &str,
        color_transfer: &str,
        color_encoding: &str,
        color_range: &str,
        planes: Option<Vec<PyTensorPlane>>,
    ) -> Self {
        Self {
            storage_kind,
            pid,
            fence_fd,
            dtype,
            quant_axis,
            shape: shape.unwrap_or_default(),
            strides: strides.unwrap_or_default(),
            quant_scales: quant_scales.unwrap_or_default(),
            quant_zero_points: quant_zero_points.unwrap_or_default(),
            format: format.to_string(),
            color_space: color_space.to_string(),
            color_transfer: color_transfer.to_string(),
            color_encoding: color_encoding.to_string(),
            color_range: color_range.to_string(),
            planes: planes.unwrap_or_default(),
        }
    }

    /// Materialize from an already-parsed tensor, so a wrapper can re-encode
    /// a `Tensor` handed to its constructor.
    fn from_tensor(t: &Tensor<PyBuf>) -> Self {
        Self {
            storage_kind: t.storage_kind(),
            pid: t.pid(),
            fence_fd: t.fence_fd(),
            dtype: t.dtype(),
            quant_axis: t.quant_axis(),
            shape: t.shape().collect(),
            strides: t.strides().collect(),
            quant_scales: t.quant_scales().to_vec(),
            quant_zero_points: t.quant_zero_points().to_vec(),
            format: t.format().to_string(),
            color_space: t.color_space().to_string(),
            color_transfer: t.color_transfer().to_string(),
            color_encoding: t.color_encoding().to_string(),
            color_range: t.color_range().to_string(),
            planes: t.planes().map(|p| PyTensorPlane::from_view(&p)).collect(),
        }
    }

    fn plane_views(&self) -> Vec<TensorPlaneView<'_>> {
        self.planes.iter().map(PyTensorPlane::to_view).collect()
    }

    fn fields<'a>(&'a self, planes: &'a [TensorPlaneView<'a>]) -> TensorFields<'a> {
        TensorFields {
            storage_kind: self.storage_kind,
            pid: self.pid,
            fence_fd: self.fence_fd,
            dtype: self.dtype,
            quant_axis: self.quant_axis,
            shape: &self.shape,
            strides: &self.strides,
            quant_scales: &self.quant_scales,
            quant_zero_points: &self.quant_zero_points,
            format: self.format.as_str().into(),
            color_space: self.color_space.as_str().into(),
            color_transfer: self.color_transfer.as_str().into(),
            color_encoding: self.color_encoding.as_str().into(),
            color_range: self.color_range.as_str().into(),
            planes,
        }
    }
}

/// `edgefirst_msgs.Tensor` — the unstamped tensor payload.
///
/// Carries the element type, the addressing grid, optional quantization
/// parameters, optional colorimetry, and one or more planes.
///
/// ``shape`` is the addressing grid, NOT the byte layout: an NV12 frame
/// carries ``shape == [h, w]`` with a U8 dtype against an ``h*w*3/2``
/// allocation. It is deliberately never validated against any buffer size.
/// ``strides`` is in BYTES, and is either empty or exactly as long as
/// ``shape``.
///
/// ``quant_axis`` selects which shape the quantization parameters take, and
/// the encoder enforces the match:
///
/// - ``-2`` unquantized — ``quant_scales`` must be empty
/// - ``-1`` per-tensor — exactly one scale
/// - ``>= 0`` per-axis — exactly ``shape[quant_axis]`` scales
#[pyclass(name = "Tensor", module = "edgefirst.schemas.edgefirst_msgs", frozen)]
pub struct PyTensor {
    inner: Tensor<PyBuf>,
}

#[pymethods]
impl PyTensor {
    #[new]
    #[pyo3(signature = (
        storage_kind=0, pid=0, fence_fd=-1, dtype=0, quant_axis=-2,
        shape=None, strides=None, quant_scales=None, quant_zero_points=None,
        format="", color_space="", color_transfer="", color_encoding="",
        color_range="", planes=None,
    ))]
    #[allow(clippy::too_many_arguments)]
    fn new(
        storage_kind: u32,
        pid: u32,
        fence_fd: i32,
        dtype: u32,
        quant_axis: i32,
        shape: Option<Vec<u64>>,
        strides: Option<Vec<i64>>,
        quant_scales: Option<Vec<f32>>,
        quant_zero_points: Option<Vec<i32>>,
        format: &str,
        color_space: &str,
        color_transfer: &str,
        color_encoding: &str,
        color_range: &str,
        planes: Option<Vec<PyTensorPlane>>,
    ) -> PyResult<Self> {
        let parts = OwnedTensorParts::from_py(
            storage_kind,
            pid,
            fence_fd,
            dtype,
            quant_axis,
            shape,
            strides,
            quant_scales,
            quant_zero_points,
            format,
            color_space,
            color_transfer,
            color_encoding,
            color_range,
            planes,
        );
        let views = parts.plane_views();
        let fields = parts.fields(&views);
        let mut b = Tensor::builder();
        apply_tensor_fields(&mut b, &fields);
        let inner = b.build().map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = Tensor::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn storage_kind(&self) -> u32 {
        self.inner.storage_kind()
    }
    #[getter]
    fn pid(&self) -> u32 {
        self.inner.pid()
    }
    #[getter]
    fn fence_fd(&self) -> i32 {
        self.inner.fence_fd()
    }
    #[getter]
    fn dtype(&self) -> u32 {
        self.inner.dtype()
    }
    #[getter]
    fn quant_axis(&self) -> i32 {
        self.inner.quant_axis()
    }
    #[getter]
    fn shape(&self) -> Vec<u64> {
        self.inner.shape().collect()
    }
    #[getter]
    fn strides(&self) -> Vec<i64> {
        self.inner.strides().collect()
    }
    #[getter]
    fn quant_scales(&self) -> Vec<f32> {
        self.inner.quant_scales().to_vec()
    }
    #[getter]
    fn quant_zero_points(&self) -> Vec<i32> {
        self.inner.quant_zero_points().to_vec()
    }
    #[getter]
    fn format(&self) -> &str {
        self.inner.format()
    }
    #[getter]
    fn color_space(&self) -> &str {
        self.inner.color_space()
    }
    #[getter]
    fn color_transfer(&self) -> &str {
        self.inner.color_transfer()
    }
    #[getter]
    fn color_encoding(&self) -> &str {
        self.inner.color_encoding()
    }
    #[getter]
    fn color_range(&self) -> &str {
        self.inner.color_range()
    }
    #[getter]
    fn num_planes(&self) -> u32 {
        self.inner.num_planes()
    }
    #[getter]
    fn planes(&self) -> Vec<PyTensorPlane> {
        self.inner
            .planes()
            .map(|p| PyTensorPlane::from_view(&p))
            .collect()
    }

    /// Zero-copy view of one plane's inline bytes.
    ///
    /// ``planes`` copies each plane's ``data``; this does not. Use it when a
    /// plane carries a large inline payload::
    ///
    ///     np.frombuffer(t.plane_data(0), dtype=np.uint8)
    ///
    /// Returns an empty view for a plane whose bytes travel behind a handle.
    fn plane_data(slf: Bound<'_, Self>, index: usize) -> PyResult<Py<BorrowedBuf>> {
        let py = slf.py();
        let (ptr, len) = {
            let s = slf.borrow();
            let p = s
                .inner
                .plane_at(index)
                .ok_or_else(|| PyValueError::new_err("plane index out of range"))?;
            (p.data.as_ptr(), p.data.len())
        };
        let parent: Py<PyAny> = slf.into_any().unbind();
        let view = unsafe { BorrowedBuf::new(parent, ptr, len) };
        Py::new(py, view)
    }

    /// Re-head this tensor as a standalone `Tensor` CDR message.
    ///
    /// The republish path — forwarding a camera frame's tensor onto a tensor
    /// topic. Copies metadata only; plane payloads stay behind their handles.
    /// Because the layout is position-independent the result is
    /// byte-identical to encoding the same tensor standalone from scratch.
    fn to_standalone_cdr<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, &self.inner.to_standalone_cdr())
    }

    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }

    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }

    fn __repr__(&self) -> String {
        format!(
            "Tensor(dtype={}, shape={:?}, format='{}', num_planes={})",
            self.inner.dtype(),
            self.inner.shape().collect::<Vec<_>>(),
            self.inner.format(),
            self.inner.num_planes()
        )
    }
}

/// Copy a borrowed `TensorFields` into a `TensorBuilder`.
fn apply_tensor_fields<'a>(
    b: &mut edgefirst_schemas::tensor::TensorBuilder<'a>,
    f: &TensorFields<'a>,
) {
    b.storage_kind(f.storage_kind)
        .pid(f.pid)
        .fence_fd(f.fence_fd)
        .dtype(f.dtype)
        .quant_axis(f.quant_axis)
        .shape(f.shape)
        .strides(f.strides)
        .quant_scales(f.quant_scales)
        .quant_zero_points(f.quant_zero_points)
        .format(f.format.clone())
        .color_space(f.color_space.clone())
        .color_transfer(f.color_transfer.clone())
        .color_encoding(f.color_encoding.clone())
        .color_range(f.color_range.clone())
        .planes(f.planes);
}

/// `edgefirst_msgs.TensorStamped` — a timestamped tensor, for model input and output topics.
///
/// A header (``stamp``, ``frame_id``), a ``seq``, and an embedded
/// :class:`Tensor` reached through ``.tensor``.
///
/// ``seq`` is more than drop detection: it is a uint64 that forces the
/// embedded tensor to an 8-aligned offset regardless of ``frame_id`` length,
/// which is what makes the nested layout byte-identical across wrappers.
#[pyclass(
    name = "TensorStamped",
    module = "edgefirst.schemas.edgefirst_msgs",
    frozen
)]
pub struct PyTensorStamped {
    inner: TensorStamped<PyBuf>,
}

#[pymethods]
impl PyTensorStamped {
    #[new]
    #[pyo3(signature = (stamp=None, frame_id="", seq=0, tensor=None))]
    fn new(
        stamp: Option<PyTime>,
        frame_id: &str,
        seq: u64,
        tensor: Option<&PyTensor>,
    ) -> PyResult<Self> {
        let parts = match tensor {
            Some(t) => OwnedTensorParts::from_tensor(&t.inner),
            None => OwnedTensorParts::from_py(
                0, 0, -1, 0, -2, None, None, None, None, "", "", "", "", "", None,
            ),
        };
        let views = parts.plane_views();
        let fields = parts.fields(&views);
        let inner = TensorStamped::builder()
            .stamp(stamp.map(|t| t.0).unwrap_or(Time { sec: 0, nanosec: 0 }))
            .frame_id(frame_id)
            .seq(seq)
            .tensor(&fields)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = TensorStamped::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn seq(&self) -> u64 {
        self.inner.seq()
    }

    /// The embedded tensor, sharing this message's buffer.
    ///
    /// For a message decoded from ``bytes`` this shares the underlying
    /// object outright — no copy. For one just constructed in-process the
    /// metadata is duplicated; plane payloads travel behind handles either
    /// way, so nothing frame-sized is copied.
    #[getter]
    fn tensor(&self, py: Python<'_>) -> PyResult<PyTensor> {
        let buf = dup_pybuf(self.inner.buffer(), py);
        let inner = Tensor::from_cdr_at(buf, self.inner.tensor_base()).map_err(map_cdr_err)?;
        Ok(PyTensor { inner })
    }

    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }

    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }

    fn __repr__(&self) -> String {
        format!(
            "TensorStamped(frame_id='{}', seq={}, num_planes={})",
            self.inner.frame_id(),
            self.inner.seq(),
            self.inner.tensor().num_planes()
        )
    }
}

/// `edgefirst_msgs.CameraFrame` — a timestamped camera frame, carried as a tensor.
///
/// A header (``stamp``, ``frame_id``), a ``seq``, and an embedded
/// :class:`Tensor` reached through ``.tensor``.
///
/// ``seq`` is more than drop detection: it is a uint64 that forces the
/// embedded tensor to an 8-aligned offset regardless of ``frame_id`` length,
/// which is what makes the nested layout byte-identical across wrappers.
#[pyclass(
    name = "CameraFrame",
    module = "edgefirst.schemas.edgefirst_msgs",
    frozen
)]
pub struct PyCameraFrame {
    inner: CameraFrame<PyBuf>,
}

#[pymethods]
impl PyCameraFrame {
    #[new]
    #[pyo3(signature = (stamp=None, frame_id="", seq=0, tensor=None))]
    fn new(
        stamp: Option<PyTime>,
        frame_id: &str,
        seq: u64,
        tensor: Option<&PyTensor>,
    ) -> PyResult<Self> {
        let parts = match tensor {
            Some(t) => OwnedTensorParts::from_tensor(&t.inner),
            None => OwnedTensorParts::from_py(
                0, 0, -1, 0, -2, None, None, None, None, "", "", "", "", "", None,
            ),
        };
        let views = parts.plane_views();
        let fields = parts.fields(&views);
        let inner = CameraFrame::builder()
            .stamp(stamp.map(|t| t.0).unwrap_or(Time { sec: 0, nanosec: 0 }))
            .frame_id(frame_id)
            .seq(seq)
            .tensor(&fields)
            .build()
            .map_err(map_cdr_err)?;
        Ok(Self {
            inner: inner.map_buffer(PyBuf::Owned),
        })
    }

    #[classmethod]
    fn from_cdr(
        _cls: &Bound<'_, PyType>,
        _py: Python<'_>,
        buf: &Bound<'_, PyAny>,
    ) -> PyResult<Self> {
        let pybuf = smart_buffer(buf)?;
        let inner = CameraFrame::from_cdr(pybuf).map_err(map_cdr_err)?;
        Ok(Self { inner })
    }

    #[getter]
    fn stamp(&self) -> PyTime {
        PyTime(self.inner.stamp())
    }
    #[getter]
    fn frame_id(&self) -> &str {
        self.inner.frame_id()
    }
    #[getter]
    fn seq(&self) -> u64 {
        self.inner.seq()
    }

    /// The embedded tensor, sharing this message's buffer.
    ///
    /// For a message decoded from ``bytes`` this shares the underlying
    /// object outright — no copy. For one just constructed in-process the
    /// metadata is duplicated; plane payloads travel behind handles either
    /// way, so nothing frame-sized is copied.
    #[getter]
    fn tensor(&self, py: Python<'_>) -> PyResult<PyTensor> {
        let buf = dup_pybuf(self.inner.buffer(), py);
        let inner = Tensor::from_cdr_at(buf, self.inner.tensor_base()).map_err(map_cdr_err)?;
        Ok(PyTensor { inner })
    }

    #[getter]
    fn cdr_size(&self) -> usize {
        self.inner.as_cdr().len()
    }

    fn to_bytes<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, self.inner.as_cdr())
    }

    fn __repr__(&self) -> String {
        format!(
            "CameraFrame(frame_id='{}', seq={}, num_planes={})",
            self.inner.frame_id(),
            self.inner.seq(),
            self.inner.tensor().num_planes()
        )
    }
}

// ── Module setup ────────────────────────────────────────────────────

#[pymodule]
fn schemas(m: &Bound<'_, PyModule>) -> PyResult<()> {
    let py = m.py();

    // PEP 440 spelling of the crate version, set by build.rs.
    m.add("__version__", env!("EDGEFIRST_SCHEMAS_PYTHON_VERSION"))?;
    m.add_class::<BorrowedBuf>()?;

    // builtin_interfaces submodule
    let bi = PyModule::new(py, "builtin_interfaces")?;
    bi.add_class::<PyTime>()?;
    bi.add_class::<PyDuration>()?;
    m.add_submodule(&bi)?;
    register_submodule(py, m, "builtin_interfaces", &bi)?;

    // std_msgs submodule
    let stdm = PyModule::new(py, "std_msgs")?;
    stdm.add_class::<PyHeader>()?;
    stdm.add_class::<PyColorRGBA>()?;
    stdm.add_class::<PyStdBool>()?;
    stdm.add_class::<PyStdUInt8>()?;
    m.add_submodule(&stdm)?;
    register_submodule(py, m, "std_msgs", &stdm)?;

    // sensor_msgs submodule
    let sensor = PyModule::new(py, "sensor_msgs")?;
    sensor.add_class::<PyImage>()?;
    sensor.add_class::<PyCompressedImage>()?;
    sensor.add_class::<PyPointCloud2>()?;
    sensor.add_class::<PyPointField>()?;
    sensor.add_class::<PyNavSatStatus>()?;
    sensor.add_class::<PyRegionOfInterest>()?;
    sensor.add_class::<PyImu>()?;
    sensor.add_class::<PyNavSatFix>()?;
    sensor.add_class::<PyMagneticField>()?;
    sensor.add_class::<PyFluidPressure>()?;
    sensor.add_class::<PyTemperature>()?;
    sensor.add_class::<PyCameraInfo>()?;
    sensor.add_class::<PyBatteryState>()?;
    sensor.add_class::<PyRelativeHumidity>()?;
    sensor.add_class::<PyTimeReference>()?;
    m.add_submodule(&sensor)?;
    register_submodule(py, m, "sensor_msgs", &sensor)?;

    // geometry_msgs submodule
    let geom = PyModule::new(py, "geometry_msgs")?;
    geom.add_class::<PyVector3>()?;
    geom.add_class::<PyPoint>()?;
    geom.add_class::<PyPoint32>()?;
    geom.add_class::<PyQuaternion>()?;
    geom.add_class::<PyPose>()?;
    geom.add_class::<PyPose2D>()?;
    geom.add_class::<PyTransform>()?;
    geom.add_class::<PyTwist>()?;
    geom.add_class::<PyAccel>()?;
    geom.add_class::<PyInertia>()?;
    geom.add_class::<PyPoseWithCovariance>()?;
    geom.add_class::<PyTwistWithCovariance>()?;
    geom.add_class::<PyTwistStamped>()?;
    geom.add_class::<PyAccelStamped>()?;
    geom.add_class::<PyInertiaStamped>()?;
    geom.add_class::<PyPointStamped>()?;
    geom.add_class::<PyTransformStamped>()?;
    geom.add_class::<PyWrench>()?;
    geom.add_class::<PyAccelWithCovariance>()?;
    geom.add_class::<PyVector3Stamped>()?;
    geom.add_class::<PyPoseStamped>()?;
    geom.add_class::<PyQuaternionStamped>()?;
    geom.add_class::<PyWrenchStamped>()?;
    geom.add_class::<PyPoseWithCovarianceStamped>()?;
    geom.add_class::<PyTwistWithCovarianceStamped>()?;
    geom.add_class::<PyAccelWithCovarianceStamped>()?;
    geom.add_class::<PyPolygon>()?;
    geom.add_class::<PyPolygonStamped>()?;
    geom.add_class::<PyPoseArray>()?;
    m.add_submodule(&geom)?;
    register_submodule(py, m, "geometry_msgs", &geom)?;

    // nav_msgs submodule
    let nav = PyModule::new(py, "nav_msgs")?;
    nav.add_class::<PyOdometry>()?;
    nav.add_class::<PyMapMetaData>()?;
    nav.add_class::<PyGridCells>()?;
    nav.add_class::<PyOccupancyGrid>()?;
    nav.add_class::<PyPath>()?;
    m.add_submodule(&nav)?;
    register_submodule(py, m, "nav_msgs", &nav)?;

    // edgefirst_msgs submodule
    let edgef = PyModule::new(py, "edgefirst_msgs")?;
    edgef.add_class::<PyMask>()?;
    edgef.add_class::<PyRadarCube>()?;
    edgef.add_class::<PyDate>()?;
    edgef.add_class::<PyLocalTime>()?;
    edgef.add_class::<PyTrack>()?;
    edgef.add_class::<PyRadarInfo>()?;
    edgef.add_class::<PyVibration>()?;
    edgef.add_class::<PyReason>()?;
    edgef.add_class::<PyTarget>()?;
    edgef.add_class::<PyCostmapStatus>()?;
    edgef.add_class::<PyPlannerStatus>()?;
    edgef.add_class::<PyControllerStatus>()?;
    edgef.add_class::<PyObstacleTrack>()?;
    edgef.add_class::<PyObstacleTrackArray>()?;
    edgef.add_class::<PyPassage>()?;
    edgef.add_class::<PyPassageArray>()?;
    edgef.add_class::<PySurfaceGrid>()?;
    edgef.add_class::<PyLidarInfo>()?;
    edgef.add_class::<PyModelInfo>()?;
    edgef.add_class::<PyDetectBox>()?;
    // Backwards-compatibility alias: the message was exposed as `Box` in the
    // pure-Python module (<= 3.1.0). When the package became a pyo3 binding in
    // 3.2.0 the type was renamed `DetectBox` to avoid shadowing the Rust
    // prelude's `std::boxed::Box`. Keep `Box` resolvable so pre-3.2.0 code and
    // documentation that reference `edgefirst.schemas.edgefirst_msgs.Box`
    // continue to work; both names point at the same class object.
    edgef.add("Box", py.get_type::<PyDetectBox>())?;
    edgef.add_class::<PyDetect>()?;
    edgef.add_class::<PyMaskBox>()?;
    edgef.add_class::<PyModel>()?;
    edgef.add_class::<PyTensorPlane>()?;
    edgef.add_class::<PyTensor>()?;
    edgef.add_class::<PyTensorStamped>()?;
    edgef.add_class::<PyCameraFrame>()?;
    m.add_submodule(&edgef)?;
    register_submodule(py, m, "edgefirst_msgs", &edgef)?;

    // rosgraph_msgs submodule
    let rosgraph = PyModule::new(py, "rosgraph_msgs")?;
    rosgraph.add_class::<PyClock>()?;
    m.add_submodule(&rosgraph)?;
    register_submodule(py, m, "rosgraph_msgs", &rosgraph)?;

    // foxglove_msgs submodule
    let foxg = PyModule::new(py, "foxglove_msgs")?;
    foxg.add_class::<PyFoxgloveCompressedVideo>()?;
    foxg.add_class::<PyFoxgloveCompressedImage>()?;
    foxg.add_class::<PyFoxglovePoint2>()?;
    foxg.add_class::<PyFoxgloveColor>()?;
    foxg.add_class::<PyFoxgloveCircleAnnotations>()?;
    foxg.add_class::<PyFoxgloveTextAnnotation>()?;
    foxg.add_class::<PyFoxglovePointAnnotation>()?;
    foxg.add_class::<PyFoxgloveImageAnnotation>()?;
    // Backwards-compatibility aliases: the pure-Python module (<= 3.1.0) and
    // Foxglove ROS typenames use CircleAnnotation, PointsAnnotation, and
    // ImageAnnotations. The pyo3 binding (3.2.0+) renamed them to
    // CircleAnnotations, PointAnnotation, and ImageAnnotation. Keep the legacy
    // names resolvable so pre-3.2.0 code and mkdocstrings documentation
    // continue to work; each alias points at the same class object.
    foxg.add(
        "CircleAnnotation",
        py.get_type::<PyFoxgloveCircleAnnotations>(),
    )?;
    foxg.add(
        "PointsAnnotation",
        py.get_type::<PyFoxglovePointAnnotation>(),
    )?;
    foxg.add(
        "ImageAnnotations",
        py.get_type::<PyFoxgloveImageAnnotation>(),
    )?;
    m.add_submodule(&foxg)?;
    register_submodule(py, m, "foxglove_msgs", &foxg)?;

    // mavros_msgs submodule
    let mav = PyModule::new(py, "mavros_msgs")?;
    mav.add_class::<PyMavrosAltitude>()?;
    mav.add_class::<PyMavrosVfrHud>()?;
    mav.add_class::<PyMavrosEstimatorStatus>()?;
    mav.add_class::<PyMavrosExtendedState>()?;
    mav.add_class::<PyMavrosSysStatus>()?;
    mav.add_class::<PyMavrosState>()?;
    mav.add_class::<PyMavrosStatusText>()?;
    mav.add_class::<PyMavrosGpsRaw>()?;
    mav.add_class::<PyMavrosTimesyncStatus>()?;
    m.add_submodule(&mav)?;
    register_submodule(py, m, "mavros_msgs", &mav)?;

    Ok(())
}

/// Register a submodule in `sys.modules` so `from edgefirst.schemas.X import …`
/// works. pyo3's `add_submodule` only attaches the child as an attribute; without
/// this, dotted imports raise `ModuleNotFoundError` because Python's import
/// machinery looks in `sys.modules`, not on the parent module's attributes.
/// Register a submodule into `sys.modules` under its dotted path so
/// `from edgefirst.schemas.sensor_msgs import Image` resolves directly
/// to the in-binary submodule object. Without this, Python's import
/// machinery looks in `sys.modules` first and only falls through to
/// attribute lookup if the dotted name isn't registered — which would
/// raise `ModuleNotFoundError` for our pyo3-defined children.
fn register_submodule(
    py: Python<'_>,
    parent: &Bound<'_, PyModule>,
    name: &str,
    child: &Bound<'_, PyModule>,
) -> PyResult<()> {
    let parent_name: String = parent.getattr("__name__")?.extract()?;
    let full_name = format!("{parent_name}.{name}");
    child.setattr("__name__", &full_name)?;
    let sys_modules = py.import("sys")?.getattr("modules")?;
    sys_modules.set_item(&full_name, child)?;
    Ok(())
}
