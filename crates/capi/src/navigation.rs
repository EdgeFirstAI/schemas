// SPDX-License-Identifier: Apache-2.0
// Copyright © 2026 Au-Zone Technologies. All Rights Reserved.

//! C FFI for the navigation types of `edgefirst_msgs`: `Reason`, `Target`,
//! `ObstacleTrack`, `ObstacleTrackArray`, `Passage`, `PassageArray`,
//! `SurfaceGrid`, `LidarInfo` and `ControllerStatus`.
#![allow(non_camel_case_types)]
#![allow(clippy::not_unsafe_ptr_arg_deref)]
#![allow(clippy::too_many_arguments)]

use super::{
    c_to_str_checked, erase_lifetime, return_cdr_bytes, set_errno, str_as_c, EBADMSG, EINVAL,
    ENOBUFS,
};
use edgefirst_schemas::builtin_interfaces::Time;
use edgefirst_schemas::cdr::CdrError;
use edgefirst_schemas::edgefirst_msgs::{
    ControllerStatus, ControllerStatusBuilder, LidarInfo, LidarInfoBuilder, ObstacleTrack,
    ObstacleTrackArray, ObstacleTrackBuilder, ObstacleTrackView, Passage, PassageArray,
    PassageArrayBuilder, PassageBuilder, PassageView, PointSeq, Reason, ReasonBuilder, ReasonView,
    SurfaceGrid, SurfaceGridBuilder, Target, TargetBuilder, TargetView,
};
use edgefirst_schemas::geometry_msgs::{Point, Pose, Quaternion, Twist, Vector3};
use edgefirst_schemas::nav_msgs::MapMetaData;
use std::os::raw::c_char;
use std::ptr;
use std::slice;

// =============================================================================
// Helpers
// =============================================================================

fn map_build<T>(
    r: Result<T, CdrError>,
    into: impl FnOnce(T) -> Vec<u8>,
    out_bytes: *mut *mut u8,
    out_len: *mut usize,
) -> i32 {
    match r {
        Ok(v) => return_cdr_bytes(into(v), out_bytes, out_len),
        Err(_) => {
            set_errno(EBADMSG);
            -1
        }
    }
}

fn map_encode_into(r: Result<usize, CdrError>, out_len: *mut usize) -> i32 {
    match r {
        Ok(n) => {
            unsafe {
                *out_len = n;
            }
            0
        }
        Err(CdrError::BufferTooShort { .. }) => {
            set_errno(ENOBUFS);
            -1
        }
        Err(_) => {
            set_errno(EBADMSG);
            -1
        }
    }
}

/// Write `x`, `y` and `z` through the output pointers that are not NULL.
///
/// # Safety
/// Each non-NULL pointer must be valid for a write of one `f64`.
unsafe fn write_xyz(out_x: *mut f64, out_y: *mut f64, out_z: *mut f64, x: f64, y: f64, z: f64) {
    if !out_x.is_null() {
        *out_x = x;
    }
    if !out_y.is_null() {
        *out_y = y;
    }
    if !out_z.is_null() {
        *out_z = z;
    }
}

/// A sequence borrowed from the C caller as pointer and element count.
struct BorrowedSeq<T> {
    ptr: *const T,
    len: usize,
}

impl<T> BorrowedSeq<T> {
    const EMPTY: Self = Self {
        ptr: ptr::null(),
        len: 0,
    };

    /// # Safety
    /// The storage the sequence was set from must still be valid.
    unsafe fn as_slice<'a>(&self) -> &'a [T] {
        if self.ptr.is_null() || self.len == 0 {
            &[]
        } else {
            slice::from_raw_parts(self.ptr, self.len)
        }
    }
}

/// Convert `count` xyz triples into points. NULL with `count > 0`, or a count
/// whose triples overflow `usize`, sets `errno = EINVAL`.
///
/// # Safety
/// A non-NULL `xyz` must point at `count * 3` valid doubles.
unsafe fn xyz_to_points(xyz: *const f64, count: usize) -> Result<Vec<Point>, ()> {
    if count == 0 {
        return Ok(Vec::new());
    }
    let Some(len) = count.checked_mul(3).filter(|_| !xyz.is_null()) else {
        set_errno(EINVAL);
        return Err(());
    };
    let raw = slice::from_raw_parts(xyz, len);
    Ok(raw
        .as_chunks::<3>()
        .0
        .iter()
        .map(|c| Point {
            x: c[0],
            y: c[1],
            z: c[2],
        })
        .collect())
}

/// Copy `count` C strings into owned storage. A NULL array with `count > 0`,
/// a NULL element or invalid UTF-8 sets `errno = EINVAL`.
///
/// # Safety
/// A non-NULL `strings` must point at `count` pointers, each NULL or a valid
/// NUL-terminated C string.
unsafe fn copy_c_strings(strings: *const *const c_char, count: usize) -> Result<Vec<String>, ()> {
    if count == 0 {
        return Ok(Vec::new());
    }
    if strings.is_null() {
        set_errno(EINVAL);
        return Err(());
    }
    slice::from_raw_parts(strings, count)
        .iter()
        .map(|&p| c_to_str_checked(p).map(str::to_string))
        .collect()
}

macro_rules! view_free {
    ($name:ident, $handle:ty) => {
        #[no_mangle]
        pub extern "C" fn $name(view: *mut $handle) {
            if !view.is_null() {
                unsafe {
                    drop(Box::from_raw(view));
                }
            }
        }
    };
}

/// Frees an owned child-capable handle; a parent-borrowed handle is left
/// alone and `errno` is set to `EINVAL`.
macro_rules! child_view_free {
    ($name:ident, $handle:ty) => {
        #[no_mangle]
        pub extern "C" fn $name(view: *mut $handle) {
            if view.is_null() {
                return;
            }
            unsafe {
                if (*view).owned {
                    drop(Box::from_raw(view));
                } else {
                    set_errno(EINVAL);
                }
            }
        }
    };
}

/// Getter returning `$default` for a NULL handle.
macro_rules! getter {
    ($name:ident, $handle:ty, $ty:ty, $default:expr, |$v:ident| $body:expr) => {
        #[no_mangle]
        pub extern "C" fn $name(view: *const $handle) -> $ty {
            if view.is_null() {
                return $default;
            }
            let $v = unsafe { &*view };
            $body
        }
    };
}

/// Getter writing an (x, y, z) triple through output pointers.
macro_rules! xyz_getter {
    ($name:ident, $handle:ty, |$v:ident| $body:expr) => {
        #[no_mangle]
        pub extern "C" fn $name(view: *const $handle, x: *mut f64, y: *mut f64, z: *mut f64) {
            if view.is_null() {
                return;
            }
            let $v = unsafe { &*view };
            let p = $body;
            unsafe { write_xyz(x, y, z, p.x, p.y, p.z) }
        }
    };
}

/// Getter copying a four-element array to `out`.
macro_rules! array4_getter {
    ($name:ident, $handle:ty, |$v:ident| $body:expr) => {
        #[no_mangle]
        pub extern "C" fn $name(view: *const $handle, out: *mut f32) {
            if view.is_null() || out.is_null() {
                return;
            }
            let $v = unsafe { &*view };
            let a: [f32; 4] = $body;
            unsafe {
                ptr::copy_nonoverlapping(a.as_ptr(), out, 4);
            }
        }
    };
}

/// Getter returning a slice borrowed from the CDR buffer and its length.
macro_rules! slice_getter {
    ($name:ident, $handle:ty, $elem:ty, |$v:ident| $body:expr) => {
        #[no_mangle]
        pub extern "C" fn $name(view: *const $handle, out_len: *mut usize) -> *const $elem {
            if view.is_null() {
                if !out_len.is_null() {
                    unsafe {
                        *out_len = 0;
                    }
                }
                return ptr::null();
            }
            let $v = unsafe { &*view };
            let data: &[$elem] = $body;
            if !out_len.is_null() {
                unsafe {
                    *out_len = data.len();
                }
            }
            data.as_ptr()
        }
    };
}

/// Getter returning one string of a string sequence; an index out of range
/// sets `errno = EINVAL`.
macro_rules! indexed_string_getter {
    ($name:ident, $handle:ty, |$v:ident| $body:expr) => {
        #[no_mangle]
        pub extern "C" fn $name(view: *const $handle, index: u32) -> *const c_char {
            if view.is_null() {
                return ptr::null();
            }
            let $v = unsafe { &*view };
            let strings: Vec<&str> = $body;
            match strings.get(index as usize) {
                Some(s) => str_as_c(s),
                None => {
                    set_errno(EINVAL);
                    ptr::null()
                }
            }
        }
    };
}

macro_rules! as_cdr {
    ($name:ident, $handle:ty, |$v:ident| $body:expr) => {
        #[no_mangle]
        pub extern "C" fn $name(view: *const $handle, out_len: *mut usize) -> *const u8 {
            if view.is_null() {
                if !out_len.is_null() {
                    unsafe {
                        *out_len = 0;
                    }
                }
                return ptr::null();
            }
            let $v = unsafe { &*view };
            let cdr: &[u8] = $body;
            if !out_len.is_null() {
                unsafe {
                    *out_len = cdr.len();
                }
            }
            cdr.as_ptr()
        }
    };
}

macro_rules! builder_new_free {
    ($handle:ident, $owned:ty, $new:ident, $free:ident) => {
        pub struct $handle($owned);

        #[no_mangle]
        pub extern "C" fn $new() -> *mut $handle {
            Box::into_raw(Box::new($handle(<$owned>::new())))
        }

        #[no_mangle]
        pub extern "C" fn $free(b: *mut $handle) {
            if !b.is_null() {
                unsafe {
                    drop(Box::from_raw(b));
                }
            }
        }
    };
}

macro_rules! builder_setter {
    ($name:ident, $handle:ty, $field:ident, $ty:ty) => {
        #[no_mangle]
        pub extern "C" fn $name(b: *mut $handle, v: $ty) {
            if b.is_null() {
                return;
            }
            unsafe {
                (*b).0.$field = v;
            }
        }
    };
}

macro_rules! builder_stamp_setter {
    ($name:ident, $handle:ty, $field:ident) => {
        #[no_mangle]
        pub extern "C" fn $name(b: *mut $handle, sec: i32, nanosec: u32) {
            if b.is_null() {
                return;
            }
            unsafe {
                (*b).0.$field = Time::new(sec, nanosec);
            }
        }
    };
}

/// Builder setter copying a C string; NULL or invalid UTF-8 sets
/// `errno = EINVAL`.
macro_rules! builder_string_setter {
    ($name:ident, $handle:ty, $field:ident) => {
        #[no_mangle]
        pub extern "C" fn $name(b: *mut $handle, s: *const c_char) -> i32 {
            if b.is_null() {
                set_errno(EINVAL);
                return -1;
            }
            let s_str = match unsafe { c_to_str_checked(s) } {
                Ok(v) => v,
                Err(()) => return -1,
            };
            unsafe {
                (*b).0.$field = s_str.to_string();
            }
            0
        }
    };
}

/// Builder setter storing an (x, y, z) triple as `$ty { x, y, z }`.
macro_rules! builder_xyz_setter {
    ($name:ident, $handle:ty, $field:ident, $ty:ident) => {
        #[no_mangle]
        pub extern "C" fn $name(b: *mut $handle, x: f64, y: f64, z: f64) {
            if b.is_null() {
                return;
            }
            unsafe {
                (*b).0.$field = $ty { x, y, z };
            }
        }
    };
}

/// Builder setter copying four floats from `cov`.
macro_rules! builder_array4_setter {
    ($name:ident, $handle:ty, $field:ident) => {
        #[no_mangle]
        pub extern "C" fn $name(b: *mut $handle, cov: *const f32) -> i32 {
            if b.is_null() || cov.is_null() {
                set_errno(EINVAL);
                return -1;
            }
            unsafe {
                (*b).0.$field.copy_from_slice(slice::from_raw_parts(cov, 4));
            }
            0
        }
    };
}

/// Builder setter borrowing a sequence; NULL with `len > 0` sets
/// `errno = EINVAL`.
macro_rules! builder_seq_setter {
    ($name:ident, $handle:ty, $field:ident, $ty:ty) => {
        #[no_mangle]
        pub extern "C" fn $name(b: *mut $handle, v: *const $ty, len: usize) -> i32 {
            if b.is_null() || (v.is_null() && len > 0) {
                set_errno(EINVAL);
                return -1;
            }
            unsafe {
                (*b).0.$field = BorrowedSeq { ptr: v, len };
            }
            0
        }
    };
}

/// Builder setter copying a sequence of C strings.
macro_rules! builder_strings_setter {
    ($name:ident, $handle:ty, $field:ident) => {
        #[no_mangle]
        pub extern "C" fn $name(
            b: *mut $handle,
            strings: *const *const c_char,
            count: usize,
        ) -> i32 {
            if b.is_null() {
                set_errno(EINVAL);
                return -1;
            }
            match unsafe { copy_c_strings(strings, count) } {
                Ok(v) => {
                    unsafe {
                        (*b).0.$field = v;
                    }
                    0
                }
                Err(()) => -1,
            }
        }
    };
}

/// In-place setter: decodes `buf` as `$msg` and calls `$method($value)`.
macro_rules! in_place_setter {
    ($name:ident, $msg:ident, $method:ident, ($($arg:ident: $ty:ty),+), $value:expr) => {
        #[no_mangle]
        pub extern "C" fn $name(buf: *mut u8, len: usize, $($arg: $ty),+) -> i32 {
            if buf.is_null() {
                set_errno(EINVAL);
                return -1;
            }
            let slice = unsafe { slice::from_raw_parts_mut(buf, len) };
            let mut m = match $msg::from_cdr(slice) {
                Ok(m) => m,
                Err(_) => {
                    set_errno(EBADMSG);
                    return -1;
                }
            };
            match m.$method($value) {
                Ok(()) => 0,
                Err(_) => {
                    set_errno(EBADMSG);
                    -1
                }
            }
        }
    };
}

/// In-place setter for a four-element float array read from `cov`.
macro_rules! in_place_array4_setter {
    ($name:ident, $msg:ident, $method:ident) => {
        #[no_mangle]
        pub extern "C" fn $name(buf: *mut u8, len: usize, cov: *const f32) -> i32 {
            if buf.is_null() || cov.is_null() {
                set_errno(EINVAL);
                return -1;
            }
            let mut v = [0.0f32; 4];
            v.copy_from_slice(unsafe { slice::from_raw_parts(cov, 4) });
            let slice = unsafe { slice::from_raw_parts_mut(buf, len) };
            let mut m = match $msg::from_cdr(slice) {
                Ok(m) => m,
                Err(_) => {
                    set_errno(EBADMSG);
                    return -1;
                }
            };
            match m.$method(v) {
                Ok(()) => 0,
                Err(_) => {
                    set_errno(EBADMSG);
                    -1
                }
            }
        }
    };
}

// =============================================================================
// Reason (buffer-backed)
// =============================================================================

/// Opaque handle for a `Reason` view.
///
/// `owned` is `true` for a handle returned by `edgefirst_msgs_reason_from_cdr`
/// and `false` for one stored inside a parent status handle.
pub struct edgefirst_msgs_reason_t {
    pub(crate) view: ReasonView<'static>,
    pub(crate) owned: bool,
}

#[no_mangle]
pub extern "C" fn edgefirst_msgs_reason_from_cdr(
    data: *const u8,
    len: usize,
) -> *mut edgefirst_msgs_reason_t {
    check_null_ret_null!(data);
    let slice = unsafe { slice::from_raw_parts(data, len) };
    match Reason::from_cdr_as_view(unsafe { erase_lifetime(slice) }) {
        Ok(view) => Box::into_raw(Box::new(edgefirst_msgs_reason_t { view, owned: true })),
        Err(_) => {
            set_errno(EBADMSG);
            ptr::null_mut()
        }
    }
}

child_view_free!(edgefirst_msgs_reason_free, edgefirst_msgs_reason_t);

macro_rules! reason_getter {
    ($name:ident, $field:ident, $ty:ty, $default:expr) => {
        getter!($name, edgefirst_msgs_reason_t, $ty, $default, |v| v
            .view
            .$field);
    };
}

reason_getter!(edgefirst_msgs_reason_get_code, code, u16, 0);
reason_getter!(edgefirst_msgs_reason_get_subject, subject, u8, 0);
reason_getter!(edgefirst_msgs_reason_get_motion, motion, u8, 0);
reason_getter!(edgefirst_msgs_reason_get_side, side, u8, 0);
getter!(
    edgefirst_msgs_reason_get_label,
    edgefirst_msgs_reason_t,
    *const c_char,
    ptr::null(),
    |v| str_as_c(v.view.label)
);
reason_getter!(edgefirst_msgs_reason_get_subject_id, subject_id, u32, 0);
xyz_getter!(
    edgefirst_msgs_reason_get_position,
    edgefirst_msgs_reason_t,
    |v| v.view.position
);
reason_getter!(edgefirst_msgs_reason_get_distance, distance, f32, 0.0);
reason_getter!(edgefirst_msgs_reason_get_along, along, f32, 0.0);
reason_getter!(edgefirst_msgs_reason_get_time_in, time_in, f32, 0.0);
reason_getter!(edgefirst_msgs_reason_get_time_out, time_out, f32, 0.0);
reason_getter!(edgefirst_msgs_reason_get_eta, eta, f32, 0.0);
reason_getter!(edgefirst_msgs_reason_get_value, value, f32, 0.0);
reason_getter!(edgefirst_msgs_reason_get_limit, limit, f32, 0.0);

// ── Reason descriptor ───────────────────────────────────────────────

/// C-POD descriptor for one `Reason`. `label` is a borrowed C string.
#[repr(C)]
pub struct edgefirst_msgs_reason_elem_t {
    pub code: u16,
    pub subject: u8,
    pub motion: u8,
    pub side: u8,
    pub label: *const c_char,
    pub subject_id: u32,
    pub position_x: f64,
    pub position_y: f64,
    pub position_z: f64,
    pub distance: f32,
    pub along: f32,
    pub time_in: f32,
    pub time_out: f32,
    pub eta: f32,
    pub value: f32,
    pub limit: f32,
}

/// Fill `elem` with the unset reason.
#[no_mangle]
pub extern "C" fn edgefirst_msgs_reason_elem_init(elem: *mut edgefirst_msgs_reason_elem_t) {
    if elem.is_null() {
        return;
    }
    let d = ReasonView::default();
    unsafe {
        elem.write(edgefirst_msgs_reason_elem_t {
            code: d.code,
            subject: d.subject,
            motion: d.motion,
            side: d.side,
            label: c"".as_ptr(),
            subject_id: d.subject_id,
            position_x: d.position.x,
            position_y: d.position.y,
            position_z: d.position.z,
            distance: d.distance,
            along: d.along,
            time_in: d.time_in,
            time_out: d.time_out,
            eta: d.eta,
            value: d.value,
            limit: d.limit,
        });
    }
}

/// Build a `ReasonView` from one descriptor. A NULL or non-UTF-8 `label` sets
/// `errno = EINVAL`.
///
/// # Safety
/// `d.label` must be NULL or a valid NUL-terminated C string that outlives
/// the returned view.
unsafe fn reason_desc_to_view(d: &edgefirst_msgs_reason_elem_t) -> Result<ReasonView<'static>, ()> {
    Ok(ReasonView {
        code: d.code,
        subject: d.subject,
        motion: d.motion,
        side: d.side,
        label: c_to_str_checked(d.label)?,
        subject_id: d.subject_id,
        position: Point {
            x: d.position_x,
            y: d.position_y,
            z: d.position_z,
        },
        distance: d.distance,
        along: d.along,
        time_in: d.time_in,
        time_out: d.time_out,
        eta: d.eta,
        value: d.value,
        limit: d.limit,
    })
}

/// Build a `ReasonView` from an optional descriptor; NULL gives the unset
/// reason.
///
/// # Safety
/// A non-NULL `desc` must point at a valid descriptor that meets the contract
/// of [`reason_desc_to_view`].
pub(crate) unsafe fn reason_ptr_to_view(
    desc: *const edgefirst_msgs_reason_elem_t,
) -> Result<ReasonView<'static>, ()> {
    if desc.is_null() {
        Ok(ReasonView::default())
    } else {
        reason_desc_to_view(&*desc)
    }
}

/// Build one `ReasonView` per descriptor of an array.
///
/// # Safety
/// A non-NULL `descs` must point at `count` valid descriptors, each meeting
/// the contract of [`reason_desc_to_view`].
pub(crate) unsafe fn reason_descs_to_views(
    descs: *const edgefirst_msgs_reason_elem_t,
    count: usize,
) -> Result<Vec<ReasonView<'static>>, ()> {
    if descs.is_null() || count == 0 {
        return Ok(Vec::new());
    }
    slice::from_raw_parts(descs, count)
        .iter()
        .map(|d| reason_desc_to_view(d))
        .collect()
}

// ── Reason builder ──────────────────────────────────────────────────

struct ReasonBuilderOwned {
    code: u16,
    subject: u8,
    motion: u8,
    side: u8,
    label: String,
    subject_id: u32,
    position: Point,
    distance: f32,
    along: f32,
    time_in: f32,
    time_out: f32,
    eta: f32,
    value: f32,
    limit: f32,
}

impl ReasonBuilderOwned {
    fn new() -> Self {
        let d = ReasonView::default();
        Self {
            code: d.code,
            subject: d.subject,
            motion: d.motion,
            side: d.side,
            label: String::new(),
            subject_id: d.subject_id,
            position: d.position,
            distance: d.distance,
            along: d.along,
            time_in: d.time_in,
            time_out: d.time_out,
            eta: d.eta,
            value: d.value,
            limit: d.limit,
        }
    }
}

builder_new_free!(
    edgefirst_msgs_reason_builder_t,
    ReasonBuilderOwned,
    edgefirst_msgs_reason_builder_new,
    edgefirst_msgs_reason_builder_free
);

macro_rules! reason_builder_setter {
    ($name:ident, $field:ident, $ty:ty) => {
        builder_setter!($name, edgefirst_msgs_reason_builder_t, $field, $ty);
    };
}

reason_builder_setter!(edgefirst_msgs_reason_builder_set_code, code, u16);
reason_builder_setter!(edgefirst_msgs_reason_builder_set_subject, subject, u8);
reason_builder_setter!(edgefirst_msgs_reason_builder_set_motion, motion, u8);
reason_builder_setter!(edgefirst_msgs_reason_builder_set_side, side, u8);
builder_string_setter!(
    edgefirst_msgs_reason_builder_set_label,
    edgefirst_msgs_reason_builder_t,
    label
);
reason_builder_setter!(
    edgefirst_msgs_reason_builder_set_subject_id,
    subject_id,
    u32
);
builder_xyz_setter!(
    edgefirst_msgs_reason_builder_set_position,
    edgefirst_msgs_reason_builder_t,
    position,
    Point
);
reason_builder_setter!(edgefirst_msgs_reason_builder_set_distance, distance, f32);
reason_builder_setter!(edgefirst_msgs_reason_builder_set_along, along, f32);
reason_builder_setter!(edgefirst_msgs_reason_builder_set_time_in, time_in, f32);
reason_builder_setter!(edgefirst_msgs_reason_builder_set_time_out, time_out, f32);
reason_builder_setter!(edgefirst_msgs_reason_builder_set_eta, eta, f32);
reason_builder_setter!(edgefirst_msgs_reason_builder_set_value, value, f32);
reason_builder_setter!(edgefirst_msgs_reason_builder_set_limit, limit, f32);

fn reason_builder(inner: &ReasonBuilderOwned) -> ReasonBuilder<'_> {
    let mut bld = Reason::builder();
    bld.code(inner.code)
        .subject(inner.subject)
        .motion(inner.motion)
        .side(inner.side)
        .label(inner.label.as_str())
        .subject_id(inner.subject_id)
        .position(inner.position)
        .distance(inner.distance)
        .along(inner.along)
        .time_in(inner.time_in)
        .time_out(inner.time_out)
        .eta(inner.eta)
        .value(inner.value)
        .limit(inner.limit);
    bld
}

#[no_mangle]
pub extern "C" fn edgefirst_msgs_reason_builder_build(
    b: *mut edgefirst_msgs_reason_builder_t,
    out_bytes: *mut *mut u8,
    out_len: *mut usize,
) -> i32 {
    if b.is_null() {
        set_errno(EINVAL);
        return -1;
    }
    let inner = unsafe { &(*b).0 };
    map_build(
        reason_builder(inner).build(),
        Reason::into_cdr,
        out_bytes,
        out_len,
    )
}

#[no_mangle]
pub extern "C" fn edgefirst_msgs_reason_builder_encode_into(
    b: *mut edgefirst_msgs_reason_builder_t,
    buf: *mut u8,
    cap: usize,
    out_len: *mut usize,
) -> i32 {
    if b.is_null() || buf.is_null() || out_len.is_null() {
        set_errno(EINVAL);
        return -1;
    }
    let inner = unsafe { &(*b).0 };
    let dst = unsafe { slice::from_raw_parts_mut(buf, cap) };
    map_encode_into(reason_builder(inner).encode_into_slice(dst), out_len)
}

// ── Reason in-place setters ─────────────────────────────────────────

in_place_setter!(edgefirst_msgs_reason_set_code, Reason, set_code, (v: u16), v);
in_place_setter!(
    edgefirst_msgs_reason_set_subject,
    Reason,
    set_subject,
    (v: u8),
    v
);
in_place_setter!(
    edgefirst_msgs_reason_set_motion,
    Reason,
    set_motion,
    (v: u8),
    v
);
in_place_setter!(edgefirst_msgs_reason_set_side, Reason, set_side, (v: u8), v);
in_place_setter!(
    edgefirst_msgs_reason_set_subject_id,
    Reason,
    set_subject_id,
    (v: u32),
    v
);
in_place_setter!(
    edgefirst_msgs_reason_set_position,
    Reason,
    set_position,
    (x: f64, y: f64, z: f64),
    Point { x, y, z }
);
in_place_setter!(
    edgefirst_msgs_reason_set_distance,
    Reason,
    set_distance,
    (v: f32),
    v
);
in_place_setter!(
    edgefirst_msgs_reason_set_along,
    Reason,
    set_along,
    (v: f32),
    v
);
in_place_setter!(
    edgefirst_msgs_reason_set_time_in,
    Reason,
    set_time_in,
    (v: f32),
    v
);
in_place_setter!(
    edgefirst_msgs_reason_set_time_out,
    Reason,
    set_time_out,
    (v: f32),
    v
);
in_place_setter!(edgefirst_msgs_reason_set_eta, Reason, set_eta, (v: f32), v);
in_place_setter!(
    edgefirst_msgs_reason_set_value,
    Reason,
    set_value,
    (v: f32),
    v
);
in_place_setter!(
    edgefirst_msgs_reason_set_limit,
    Reason,
    set_limit,
    (v: f32),
    v
);

// =============================================================================
// Target (buffer-backed)
// =============================================================================

/// Opaque handle for a `Target` view.
///
/// `owned` is `true` for a handle returned by `edgefirst_msgs_target_from_cdr`
/// and `false` for one stored inside a parent status handle. `cdr` is the
/// standalone message of an owned handle and empty for a borrowed one.
pub struct edgefirst_msgs_target_t {
    pub(crate) view: TargetView<'static>,
    pub(crate) cdr: &'static [u8],
    pub(crate) owned: bool,
}

#[no_mangle]
pub extern "C" fn edgefirst_msgs_target_from_cdr(
    data: *const u8,
    len: usize,
) -> *mut edgefirst_msgs_target_t {
    check_null_ret_null!(data);
    let cdr = unsafe { erase_lifetime(slice::from_raw_parts(data, len)) };
    match Target::from_cdr(cdr).and_then(|_| Target::from_cdr_as_view(cdr)) {
        Ok(view) => Box::into_raw(Box::new(edgefirst_msgs_target_t {
            view,
            cdr,
            owned: true,
        })),
        Err(_) => {
            set_errno(EBADMSG);
            ptr::null_mut()
        }
    }
}

child_view_free!(edgefirst_msgs_target_free, edgefirst_msgs_target_t);

macro_rules! target_getter {
    ($name:ident, $field:ident, $ty:ty, $default:expr) => {
        getter!($name, edgefirst_msgs_target_t, $ty, $default, |v| v
            .view
            .$field);
    };
}

getter!(
    edgefirst_msgs_target_get_stamp_sec,
    edgefirst_msgs_target_t,
    i32,
    0,
    |v| v.view.stamp.sec
);
getter!(
    edgefirst_msgs_target_get_stamp_nanosec,
    edgefirst_msgs_target_t,
    u32,
    0,
    |v| v.view.stamp.nanosec
);
getter!(
    edgefirst_msgs_target_get_frame_id,
    edgefirst_msgs_target_t,
    *const c_char,
    ptr::null(),
    |v| str_as_c(v.view.frame_id)
);
target_getter!(edgefirst_msgs_target_get_id, id, u32, 0);
target_getter!(edgefirst_msgs_target_get_state, state, u8, 0);
target_getter!(edgefirst_msgs_target_get_sources, sources, u8, 0);
getter!(
    edgefirst_msgs_target_get_label,
    edgefirst_msgs_target_t,
    *const c_char,
    ptr::null(),
    |v| str_as_c(v.view.label)
);
target_getter!(edgefirst_msgs_target_get_confidence, confidence, f32, 0.0);
target_getter!(edgefirst_msgs_target_get_track_id, track_id, u32, 0);
xyz_getter!(
    edgefirst_msgs_target_get_position,
    edgefirst_msgs_target_t,
    |v| v.view.position
);
xyz_getter!(
    edgefirst_msgs_target_get_velocity,
    edgefirst_msgs_target_t,
    |v| v.view.velocity
);
array4_getter!(
    edgefirst_msgs_target_get_position_covariance,
    edgefirst_msgs_target_t,
    |v| v.view.position_covariance
);
target_getter!(edgefirst_msgs_target_get_radius, radius, f32, 0.0);
target_getter!(edgefirst_msgs_target_get_standoff, standoff, f32, 0.0);
target_getter!(edgefirst_msgs_target_get_unseen, unseen, f32, 0.0);

/// Return the standalone CDR bytes of an owned handle. A parent-borrowed
/// handle sets `errno = EINVAL` and returns NULL with a length of 0.
#[no_mangle]
pub extern "C" fn edgefirst_msgs_target_as_cdr(
    view: *const edgefirst_msgs_target_t,
    out_len: *mut usize,
) -> *const u8 {
    let cdr: &[u8] = if view.is_null() {
        &[]
    } else {
        let v = unsafe { &*view };
        if !v.owned {
            set_errno(EINVAL);
        }
        v.cdr
    };
    if !out_len.is_null() {
        unsafe {
            *out_len = cdr.len();
        }
    }
    if cdr.is_empty() {
        ptr::null()
    } else {
        cdr.as_ptr()
    }
}

// ── Target descriptor ───────────────────────────────────────────────

/// C-POD descriptor for one `Target`. `frame_id` and `label` are borrowed C
/// strings.
#[repr(C)]
pub struct edgefirst_msgs_target_elem_t {
    pub stamp_sec: i32,
    pub stamp_nanosec: u32,
    pub frame_id: *const c_char,
    pub id: u32,
    pub state: u8,
    pub sources: u8,
    pub label: *const c_char,
    pub confidence: f32,
    pub track_id: u32,
    pub position_x: f64,
    pub position_y: f64,
    pub position_z: f64,
    pub velocity_x: f64,
    pub velocity_y: f64,
    pub velocity_z: f64,
    pub position_covariance: [f32; 4],
    pub radius: f32,
    pub standoff: f32,
    pub unseen: f32,
}

/// Fill `elem` with no target.
#[no_mangle]
pub extern "C" fn edgefirst_msgs_target_elem_init(elem: *mut edgefirst_msgs_target_elem_t) {
    if elem.is_null() {
        return;
    }
    let d = TargetView::default();
    unsafe {
        elem.write(edgefirst_msgs_target_elem_t {
            stamp_sec: d.stamp.sec,
            stamp_nanosec: d.stamp.nanosec,
            frame_id: c"".as_ptr(),
            id: d.id,
            state: d.state,
            sources: d.sources,
            label: c"".as_ptr(),
            confidence: d.confidence,
            track_id: d.track_id,
            position_x: d.position.x,
            position_y: d.position.y,
            position_z: d.position.z,
            velocity_x: d.velocity.x,
            velocity_y: d.velocity.y,
            velocity_z: d.velocity.z,
            position_covariance: d.position_covariance,
            radius: d.radius,
            standoff: d.standoff,
            unseen: d.unseen,
        });
    }
}

/// Build a `TargetView` from an optional descriptor; NULL gives no target. A
/// NULL or non-UTF-8 `frame_id` or `label` sets `errno = EINVAL`.
///
/// # Safety
/// A non-NULL `desc` must point at a valid descriptor whose `frame_id` and
/// `label` are NULL or valid NUL-terminated C strings that outlive the
/// returned view.
pub(crate) unsafe fn target_ptr_to_view(
    desc: *const edgefirst_msgs_target_elem_t,
) -> Result<TargetView<'static>, ()> {
    if desc.is_null() {
        return Ok(TargetView::default());
    }
    let d = &*desc;
    Ok(TargetView {
        stamp: Time::new(d.stamp_sec, d.stamp_nanosec),
        frame_id: c_to_str_checked(d.frame_id)?,
        id: d.id,
        state: d.state,
        sources: d.sources,
        label: c_to_str_checked(d.label)?,
        confidence: d.confidence,
        track_id: d.track_id,
        position: Point {
            x: d.position_x,
            y: d.position_y,
            z: d.position_z,
        },
        velocity: Vector3 {
            x: d.velocity_x,
            y: d.velocity_y,
            z: d.velocity_z,
        },
        position_covariance: d.position_covariance,
        radius: d.radius,
        standoff: d.standoff,
        unseen: d.unseen,
    })
}

// ── Target builder ──────────────────────────────────────────────────

struct TargetBuilderOwned {
    stamp: Time,
    frame_id: String,
    id: u32,
    state: u8,
    sources: u8,
    label: String,
    confidence: f32,
    track_id: u32,
    position: Point,
    velocity: Vector3,
    position_covariance: [f32; 4],
    radius: f32,
    standoff: f32,
    unseen: f32,
}

impl TargetBuilderOwned {
    fn new() -> Self {
        let d = TargetView::default();
        Self {
            stamp: d.stamp,
            frame_id: String::new(),
            id: d.id,
            state: d.state,
            sources: d.sources,
            label: String::new(),
            confidence: d.confidence,
            track_id: d.track_id,
            position: d.position,
            velocity: d.velocity,
            position_covariance: d.position_covariance,
            radius: d.radius,
            standoff: d.standoff,
            unseen: d.unseen,
        }
    }
}

builder_new_free!(
    edgefirst_msgs_target_builder_t,
    TargetBuilderOwned,
    edgefirst_msgs_target_builder_new,
    edgefirst_msgs_target_builder_free
);

macro_rules! target_builder_setter {
    ($name:ident, $field:ident, $ty:ty) => {
        builder_setter!($name, edgefirst_msgs_target_builder_t, $field, $ty);
    };
}

builder_stamp_setter!(
    edgefirst_msgs_target_builder_set_stamp,
    edgefirst_msgs_target_builder_t,
    stamp
);
builder_string_setter!(
    edgefirst_msgs_target_builder_set_frame_id,
    edgefirst_msgs_target_builder_t,
    frame_id
);
target_builder_setter!(edgefirst_msgs_target_builder_set_id, id, u32);
target_builder_setter!(edgefirst_msgs_target_builder_set_state, state, u8);
target_builder_setter!(edgefirst_msgs_target_builder_set_sources, sources, u8);
builder_string_setter!(
    edgefirst_msgs_target_builder_set_label,
    edgefirst_msgs_target_builder_t,
    label
);
target_builder_setter!(
    edgefirst_msgs_target_builder_set_confidence,
    confidence,
    f32
);
target_builder_setter!(edgefirst_msgs_target_builder_set_track_id, track_id, u32);
builder_xyz_setter!(
    edgefirst_msgs_target_builder_set_position,
    edgefirst_msgs_target_builder_t,
    position,
    Point
);
builder_xyz_setter!(
    edgefirst_msgs_target_builder_set_velocity,
    edgefirst_msgs_target_builder_t,
    velocity,
    Vector3
);
builder_array4_setter!(
    edgefirst_msgs_target_builder_set_position_covariance,
    edgefirst_msgs_target_builder_t,
    position_covariance
);
target_builder_setter!(edgefirst_msgs_target_builder_set_radius, radius, f32);
target_builder_setter!(edgefirst_msgs_target_builder_set_standoff, standoff, f32);
target_builder_setter!(edgefirst_msgs_target_builder_set_unseen, unseen, f32);

fn target_builder(inner: &TargetBuilderOwned) -> TargetBuilder<'_> {
    let mut bld = Target::builder();
    bld.stamp(inner.stamp)
        .frame_id(inner.frame_id.as_str())
        .id(inner.id)
        .state(inner.state)
        .sources(inner.sources)
        .label(inner.label.as_str())
        .confidence(inner.confidence)
        .track_id(inner.track_id)
        .position(inner.position)
        .velocity(inner.velocity)
        .position_covariance(inner.position_covariance)
        .radius(inner.radius)
        .standoff(inner.standoff)
        .unseen(inner.unseen);
    bld
}

#[no_mangle]
pub extern "C" fn edgefirst_msgs_target_builder_build(
    b: *mut edgefirst_msgs_target_builder_t,
    out_bytes: *mut *mut u8,
    out_len: *mut usize,
) -> i32 {
    if b.is_null() {
        set_errno(EINVAL);
        return -1;
    }
    let inner = unsafe { &(*b).0 };
    map_build(
        target_builder(inner).build(),
        Target::into_cdr,
        out_bytes,
        out_len,
    )
}

#[no_mangle]
pub extern "C" fn edgefirst_msgs_target_builder_encode_into(
    b: *mut edgefirst_msgs_target_builder_t,
    buf: *mut u8,
    cap: usize,
    out_len: *mut usize,
) -> i32 {
    if b.is_null() || buf.is_null() || out_len.is_null() {
        set_errno(EINVAL);
        return -1;
    }
    let inner = unsafe { &(*b).0 };
    let dst = unsafe { slice::from_raw_parts_mut(buf, cap) };
    map_encode_into(target_builder(inner).encode_into_slice(dst), out_len)
}

// ── Target in-place setters ─────────────────────────────────────────

macro_rules! target_in_place_setter {
    ($name:ident, $method:ident, $ty:ty) => {
        in_place_setter!($name, Target, $method, (v: $ty), v);
    };
}

in_place_setter!(
    edgefirst_msgs_target_set_stamp,
    Target,
    set_stamp,
    (sec: i32, nsec: u32),
    Time::new(sec, nsec)
);
target_in_place_setter!(edgefirst_msgs_target_set_id, set_id, u32);
target_in_place_setter!(edgefirst_msgs_target_set_state, set_state, u8);
target_in_place_setter!(edgefirst_msgs_target_set_sources, set_sources, u8);
target_in_place_setter!(edgefirst_msgs_target_set_confidence, set_confidence, f32);
target_in_place_setter!(edgefirst_msgs_target_set_track_id, set_track_id, u32);
in_place_setter!(
    edgefirst_msgs_target_set_position,
    Target,
    set_position,
    (x: f64, y: f64, z: f64),
    Point { x, y, z }
);
in_place_setter!(
    edgefirst_msgs_target_set_velocity,
    Target,
    set_velocity,
    (x: f64, y: f64, z: f64),
    Vector3 { x, y, z }
);
in_place_array4_setter!(
    edgefirst_msgs_target_set_position_covariance,
    Target,
    set_position_covariance
);
target_in_place_setter!(edgefirst_msgs_target_set_radius, set_radius, f32);
target_in_place_setter!(edgefirst_msgs_target_set_standoff, set_standoff, f32);
target_in_place_setter!(edgefirst_msgs_target_set_unseen, set_unseen, f32);

// =============================================================================
// ObstacleTrack (buffer-backed)
// =============================================================================

/// Opaque handle for an `ObstacleTrack` view.
///
/// `owned` is `true` for a handle returned by
/// `edgefirst_msgs_obstacle_track_from_cdr` and `false` for one stored inside
/// a parent `edgefirst_msgs_obstacle_track_array_t`.
pub struct edgefirst_msgs_obstacle_track_t {
    view: ObstacleTrackView<'static>,
    owned: bool,
}

#[no_mangle]
pub extern "C" fn edgefirst_msgs_obstacle_track_from_cdr(
    data: *const u8,
    len: usize,
) -> *mut edgefirst_msgs_obstacle_track_t {
    check_null_ret_null!(data);
    let slice = unsafe { slice::from_raw_parts(data, len) };
    match ObstacleTrack::from_cdr_as_view(unsafe { erase_lifetime(slice) }) {
        Ok(view) => Box::into_raw(Box::new(edgefirst_msgs_obstacle_track_t {
            view,
            owned: true,
        })),
        Err(_) => {
            set_errno(EBADMSG);
            ptr::null_mut()
        }
    }
}

child_view_free!(
    edgefirst_msgs_obstacle_track_free,
    edgefirst_msgs_obstacle_track_t
);

macro_rules! track_getter {
    ($name:ident, $field:ident, $ty:ty, $default:expr) => {
        getter!($name, edgefirst_msgs_obstacle_track_t, $ty, $default, |v| v
            .view
            .$field);
    };
}

track_getter!(edgefirst_msgs_obstacle_track_get_id, id, u32, 0);
track_getter!(
    edgefirst_msgs_obstacle_track_get_camera_track_id,
    camera_track_id,
    u32,
    0
);
track_getter!(edgefirst_msgs_obstacle_track_get_state, state, u8, 0);
track_getter!(edgefirst_msgs_obstacle_track_get_sources, sources, u8, 0);
track_getter!(
    edgefirst_msgs_obstacle_track_get_dynamic,
    dynamic,
    bool,
    false
);
getter!(
    edgefirst_msgs_obstacle_track_get_label,
    edgefirst_msgs_obstacle_track_t,
    *const c_char,
    ptr::null(),
    |v| str_as_c(v.view.label)
);
track_getter!(
    edgefirst_msgs_obstacle_track_get_confidence,
    confidence,
    f32,
    0.0
);
xyz_getter!(
    edgefirst_msgs_obstacle_track_get_position,
    edgefirst_msgs_obstacle_track_t,
    |v| v.view.position
);
xyz_getter!(
    edgefirst_msgs_obstacle_track_get_velocity,
    edgefirst_msgs_obstacle_track_t,
    |v| v.view.velocity
);
array4_getter!(
    edgefirst_msgs_obstacle_track_get_position_covariance,
    edgefirst_msgs_obstacle_track_t,
    |v| v.view.position_covariance
);
array4_getter!(
    edgefirst_msgs_obstacle_track_get_velocity_covariance,
    edgefirst_msgs_obstacle_track_t,
    |v| v.view.velocity_covariance
);
track_getter!(edgefirst_msgs_obstacle_track_get_radius, radius, f32, 0.0);
track_getter!(
    edgefirst_msgs_obstacle_track_get_expected_radius,
    expected_radius,
    f32,
    0.0
);
track_getter!(edgefirst_msgs_obstacle_track_get_length, length, f32, 0.0);
track_getter!(edgefirst_msgs_obstacle_track_get_width, width, f32, 0.0);
track_getter!(edgefirst_msgs_obstacle_track_get_heading, heading, f32, 0.0);
track_getter!(edgefirst_msgs_obstacle_track_get_height, height, f32, 0.0);
track_getter!(edgefirst_msgs_obstacle_track_get_points, points, u32, 0);
track_getter!(edgefirst_msgs_obstacle_track_get_age, age, f32, 0.0);
track_getter!(edgefirst_msgs_obstacle_track_get_unseen, unseen, f32, 0.0);
track_getter!(
    edgefirst_msgs_obstacle_track_get_prediction_step,
    prediction_step,
    f32,
    0.0
);
getter!(
    edgefirst_msgs_obstacle_track_get_prediction_len,
    edgefirst_msgs_obstacle_track_t,
    u32,
    0,
    |v| v.view.prediction.len() as u32
);

/// Write the predicted position at `index` to `x`, `y` and `z`. A NULL view
/// or an index out of range sets `errno = EINVAL` and returns -1.
#[no_mangle]
pub extern "C" fn edgefirst_msgs_obstacle_track_get_prediction(
    view: *const edgefirst_msgs_obstacle_track_t,
    index: u32,
    x: *mut f64,
    y: *mut f64,
    z: *mut f64,
) -> i32 {
    if view.is_null() {
        set_errno(EINVAL);
        return -1;
    }
    match unsafe { (*view).view.prediction.get(index as usize) } {
        Some(p) => {
            unsafe { write_xyz(x, y, z, p.x, p.y, p.z) }
            0
        }
        None => {
            set_errno(EINVAL);
            -1
        }
    }
}

slice_getter!(
    edgefirst_msgs_obstacle_track_get_prediction_sigma,
    edgefirst_msgs_obstacle_track_t,
    f32,
    |v| v.view.prediction_sigma
);

// ── ObstacleTrack descriptor ────────────────────────────────────────

/// C-POD descriptor for one `ObstacleTrack`. `label`, `prediction` (xyz
/// triples, `prediction_count` points) and `prediction_sigma` are borrowed.
#[repr(C)]
pub struct edgefirst_msgs_obstacle_track_elem_t {
    pub id: u32,
    pub camera_track_id: u32,
    pub state: u8,
    pub sources: u8,
    pub dynamic: bool,
    pub label: *const c_char,
    pub confidence: f32,
    pub position_x: f64,
    pub position_y: f64,
    pub position_z: f64,
    pub velocity_x: f64,
    pub velocity_y: f64,
    pub velocity_z: f64,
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
    pub prediction: *const f64,
    pub prediction_count: usize,
    pub prediction_sigma: *const f32,
    pub prediction_sigma_count: usize,
}

/// Fill `elem` with the unknown track.
#[no_mangle]
pub extern "C" fn edgefirst_msgs_obstacle_track_elem_init(
    elem: *mut edgefirst_msgs_obstacle_track_elem_t,
) {
    if elem.is_null() {
        return;
    }
    let d = ObstacleTrackView::default();
    unsafe {
        elem.write(edgefirst_msgs_obstacle_track_elem_t {
            id: d.id,
            camera_track_id: d.camera_track_id,
            state: d.state,
            sources: d.sources,
            dynamic: d.dynamic,
            label: c"".as_ptr(),
            confidence: d.confidence,
            position_x: d.position.x,
            position_y: d.position.y,
            position_z: d.position.z,
            velocity_x: d.velocity.x,
            velocity_y: d.velocity.y,
            velocity_z: d.velocity.z,
            position_covariance: d.position_covariance,
            velocity_covariance: d.velocity_covariance,
            radius: d.radius,
            expected_radius: d.expected_radius,
            length: d.length,
            width: d.width,
            heading: d.heading,
            height: d.height,
            points: d.points,
            age: d.age,
            unseen: d.unseen,
            prediction_step: d.prediction_step,
            prediction: ptr::null(),
            prediction_count: 0,
            prediction_sigma: ptr::null(),
            prediction_sigma_count: 0,
        });
    }
}

/// Build an `ObstacleTrackView` from one descriptor and its predicted
/// positions. A NULL or non-UTF-8 `label`, or a NULL `prediction_sigma` with
/// a count above zero, sets `errno = EINVAL`.
///
/// # Safety
/// `d.label` must be NULL or a valid NUL-terminated C string and a non-NULL
/// `d.prediction_sigma` must point at `d.prediction_sigma_count` floats; both
/// must outlive the returned view.
unsafe fn track_desc_to_view<'a>(
    d: &edgefirst_msgs_obstacle_track_elem_t,
    prediction: &'a [Point],
) -> Result<ObstacleTrackView<'a>, ()> {
    if d.prediction_sigma.is_null() && d.prediction_sigma_count > 0 {
        set_errno(EINVAL);
        return Err(());
    }
    let sigma = BorrowedSeq {
        ptr: d.prediction_sigma,
        len: d.prediction_sigma_count,
    };
    Ok(ObstacleTrackView {
        id: d.id,
        camera_track_id: d.camera_track_id,
        state: d.state,
        sources: d.sources,
        dynamic: d.dynamic,
        label: c_to_str_checked(d.label)?,
        confidence: d.confidence,
        position: Point {
            x: d.position_x,
            y: d.position_y,
            z: d.position_z,
        },
        velocity: Vector3 {
            x: d.velocity_x,
            y: d.velocity_y,
            z: d.velocity_z,
        },
        position_covariance: d.position_covariance,
        velocity_covariance: d.velocity_covariance,
        radius: d.radius,
        expected_radius: d.expected_radius,
        length: d.length,
        width: d.width,
        heading: d.heading,
        height: d.height,
        points: d.points,
        age: d.age,
        unseen: d.unseen,
        prediction_step: d.prediction_step,
        prediction: PointSeq::new(prediction),
        prediction_sigma: sigma.as_slice(),
    })
}

// ── ObstacleTrack builder ───────────────────────────────────────────

struct ObstacleTrackBuilderOwned {
    id: u32,
    camera_track_id: u32,
    state: u8,
    sources: u8,
    dynamic: bool,
    label: String,
    confidence: f32,
    position: Point,
    velocity: Vector3,
    position_covariance: [f32; 4],
    velocity_covariance: [f32; 4],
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
    prediction_xyz: *const f64,
    prediction_count: usize,
    prediction_sigma: BorrowedSeq<f32>,
}

impl ObstacleTrackBuilderOwned {
    fn new() -> Self {
        let d = ObstacleTrackView::default();
        Self {
            id: d.id,
            camera_track_id: d.camera_track_id,
            state: d.state,
            sources: d.sources,
            dynamic: d.dynamic,
            label: String::new(),
            confidence: d.confidence,
            position: d.position,
            velocity: d.velocity,
            position_covariance: d.position_covariance,
            velocity_covariance: d.velocity_covariance,
            radius: d.radius,
            expected_radius: d.expected_radius,
            length: d.length,
            width: d.width,
            heading: d.heading,
            height: d.height,
            points: d.points,
            age: d.age,
            unseen: d.unseen,
            prediction_step: d.prediction_step,
            prediction_xyz: ptr::null(),
            prediction_count: 0,
            prediction_sigma: BorrowedSeq::EMPTY,
        }
    }
}

builder_new_free!(
    edgefirst_msgs_obstacle_track_builder_t,
    ObstacleTrackBuilderOwned,
    edgefirst_msgs_obstacle_track_builder_new,
    edgefirst_msgs_obstacle_track_builder_free
);

macro_rules! track_builder_setter {
    ($name:ident, $field:ident, $ty:ty) => {
        builder_setter!($name, edgefirst_msgs_obstacle_track_builder_t, $field, $ty);
    };
}

track_builder_setter!(edgefirst_msgs_obstacle_track_builder_set_id, id, u32);
track_builder_setter!(
    edgefirst_msgs_obstacle_track_builder_set_camera_track_id,
    camera_track_id,
    u32
);
track_builder_setter!(edgefirst_msgs_obstacle_track_builder_set_state, state, u8);
track_builder_setter!(
    edgefirst_msgs_obstacle_track_builder_set_sources,
    sources,
    u8
);
track_builder_setter!(
    edgefirst_msgs_obstacle_track_builder_set_dynamic,
    dynamic,
    bool
);
builder_string_setter!(
    edgefirst_msgs_obstacle_track_builder_set_label,
    edgefirst_msgs_obstacle_track_builder_t,
    label
);
track_builder_setter!(
    edgefirst_msgs_obstacle_track_builder_set_confidence,
    confidence,
    f32
);
builder_xyz_setter!(
    edgefirst_msgs_obstacle_track_builder_set_position,
    edgefirst_msgs_obstacle_track_builder_t,
    position,
    Point
);
builder_xyz_setter!(
    edgefirst_msgs_obstacle_track_builder_set_velocity,
    edgefirst_msgs_obstacle_track_builder_t,
    velocity,
    Vector3
);
builder_array4_setter!(
    edgefirst_msgs_obstacle_track_builder_set_position_covariance,
    edgefirst_msgs_obstacle_track_builder_t,
    position_covariance
);
builder_array4_setter!(
    edgefirst_msgs_obstacle_track_builder_set_velocity_covariance,
    edgefirst_msgs_obstacle_track_builder_t,
    velocity_covariance
);
track_builder_setter!(
    edgefirst_msgs_obstacle_track_builder_set_radius,
    radius,
    f32
);
track_builder_setter!(
    edgefirst_msgs_obstacle_track_builder_set_expected_radius,
    expected_radius,
    f32
);
track_builder_setter!(
    edgefirst_msgs_obstacle_track_builder_set_length,
    length,
    f32
);
track_builder_setter!(edgefirst_msgs_obstacle_track_builder_set_width, width, f32);
track_builder_setter!(
    edgefirst_msgs_obstacle_track_builder_set_heading,
    heading,
    f32
);
track_builder_setter!(
    edgefirst_msgs_obstacle_track_builder_set_height,
    height,
    f32
);
track_builder_setter!(
    edgefirst_msgs_obstacle_track_builder_set_points,
    points,
    u32
);
track_builder_setter!(edgefirst_msgs_obstacle_track_builder_set_age, age, f32);
track_builder_setter!(
    edgefirst_msgs_obstacle_track_builder_set_unseen,
    unseen,
    f32
);
track_builder_setter!(
    edgefirst_msgs_obstacle_track_builder_set_prediction_step,
    prediction_step,
    f32
);

/// Borrow `count` predicted positions as xyz triples. NULL with `count > 0`
/// sets `errno = EINVAL`.
#[no_mangle]
pub extern "C" fn edgefirst_msgs_obstacle_track_builder_set_prediction(
    b: *mut edgefirst_msgs_obstacle_track_builder_t,
    xyz: *const f64,
    count: usize,
) -> i32 {
    if b.is_null() || (xyz.is_null() && count > 0) {
        set_errno(EINVAL);
        return -1;
    }
    unsafe {
        (*b).0.prediction_xyz = xyz;
        (*b).0.prediction_count = count;
    }
    0
}

builder_seq_setter!(
    edgefirst_msgs_obstacle_track_builder_set_prediction_sigma,
    edgefirst_msgs_obstacle_track_builder_t,
    prediction_sigma,
    f32
);

fn obstacle_track_builder<'a>(
    inner: &'a ObstacleTrackBuilderOwned,
    prediction: &'a [Point],
) -> ObstacleTrackBuilder<'a> {
    let mut bld = ObstacleTrack::builder();
    bld.id(inner.id)
        .camera_track_id(inner.camera_track_id)
        .state(inner.state)
        .sources(inner.sources)
        .dynamic(inner.dynamic)
        .label(inner.label.as_str())
        .confidence(inner.confidence)
        .position(inner.position)
        .velocity(inner.velocity)
        .position_covariance(inner.position_covariance)
        .velocity_covariance(inner.velocity_covariance)
        .radius(inner.radius)
        .expected_radius(inner.expected_radius)
        .length(inner.length)
        .width(inner.width)
        .heading(inner.heading)
        .height(inner.height)
        .points(inner.points)
        .age(inner.age)
        .unseen(inner.unseen)
        .prediction_step(inner.prediction_step)
        .prediction(prediction)
        .prediction_sigma(unsafe { inner.prediction_sigma.as_slice() });
    bld
}

#[no_mangle]
pub extern "C" fn edgefirst_msgs_obstacle_track_builder_build(
    b: *mut edgefirst_msgs_obstacle_track_builder_t,
    out_bytes: *mut *mut u8,
    out_len: *mut usize,
) -> i32 {
    if b.is_null() {
        set_errno(EINVAL);
        return -1;
    }
    let inner = unsafe { &(*b).0 };
    let Ok(prediction) = (unsafe { xyz_to_points(inner.prediction_xyz, inner.prediction_count) })
    else {
        return -1;
    };
    map_build(
        obstacle_track_builder(inner, &prediction).build(),
        ObstacleTrack::into_cdr,
        out_bytes,
        out_len,
    )
}

#[no_mangle]
pub extern "C" fn edgefirst_msgs_obstacle_track_builder_encode_into(
    b: *mut edgefirst_msgs_obstacle_track_builder_t,
    buf: *mut u8,
    cap: usize,
    out_len: *mut usize,
) -> i32 {
    if b.is_null() || buf.is_null() || out_len.is_null() {
        set_errno(EINVAL);
        return -1;
    }
    let inner = unsafe { &(*b).0 };
    let Ok(prediction) = (unsafe { xyz_to_points(inner.prediction_xyz, inner.prediction_count) })
    else {
        return -1;
    };
    let dst = unsafe { slice::from_raw_parts_mut(buf, cap) };
    map_encode_into(
        obstacle_track_builder(inner, &prediction).encode_into_slice(dst),
        out_len,
    )
}

// ── ObstacleTrack in-place setters ──────────────────────────────────

macro_rules! track_in_place_setter {
    ($name:ident, $method:ident, $ty:ty) => {
        in_place_setter!($name, ObstacleTrack, $method, (v: $ty), v);
    };
}

track_in_place_setter!(edgefirst_msgs_obstacle_track_set_id, set_id, u32);
track_in_place_setter!(
    edgefirst_msgs_obstacle_track_set_camera_track_id,
    set_camera_track_id,
    u32
);
track_in_place_setter!(edgefirst_msgs_obstacle_track_set_state, set_state, u8);
track_in_place_setter!(edgefirst_msgs_obstacle_track_set_sources, set_sources, u8);
track_in_place_setter!(edgefirst_msgs_obstacle_track_set_dynamic, set_dynamic, bool);
track_in_place_setter!(
    edgefirst_msgs_obstacle_track_set_confidence,
    set_confidence,
    f32
);
in_place_setter!(
    edgefirst_msgs_obstacle_track_set_position,
    ObstacleTrack,
    set_position,
    (x: f64, y: f64, z: f64),
    Point { x, y, z }
);
in_place_setter!(
    edgefirst_msgs_obstacle_track_set_velocity,
    ObstacleTrack,
    set_velocity,
    (x: f64, y: f64, z: f64),
    Vector3 { x, y, z }
);
in_place_array4_setter!(
    edgefirst_msgs_obstacle_track_set_position_covariance,
    ObstacleTrack,
    set_position_covariance
);
in_place_array4_setter!(
    edgefirst_msgs_obstacle_track_set_velocity_covariance,
    ObstacleTrack,
    set_velocity_covariance
);
track_in_place_setter!(edgefirst_msgs_obstacle_track_set_radius, set_radius, f32);
track_in_place_setter!(
    edgefirst_msgs_obstacle_track_set_expected_radius,
    set_expected_radius,
    f32
);
track_in_place_setter!(edgefirst_msgs_obstacle_track_set_length, set_length, f32);
track_in_place_setter!(edgefirst_msgs_obstacle_track_set_width, set_width, f32);
track_in_place_setter!(edgefirst_msgs_obstacle_track_set_heading, set_heading, f32);
track_in_place_setter!(edgefirst_msgs_obstacle_track_set_height, set_height, f32);
track_in_place_setter!(edgefirst_msgs_obstacle_track_set_points, set_points, u32);
track_in_place_setter!(edgefirst_msgs_obstacle_track_set_age, set_age, f32);
track_in_place_setter!(edgefirst_msgs_obstacle_track_set_unseen, set_unseen, f32);
track_in_place_setter!(
    edgefirst_msgs_obstacle_track_set_prediction_step,
    set_prediction_step,
    f32
);

// =============================================================================
// ObstacleTrackArray (buffer-backed)
// =============================================================================

pub struct edgefirst_msgs_obstacle_track_array_t {
    inner: ObstacleTrackArray<&'static [u8]>,
    child_tracks: Vec<edgefirst_msgs_obstacle_track_t>,
}

#[no_mangle]
pub extern "C" fn edgefirst_msgs_obstacle_track_array_from_cdr(
    data: *const u8,
    len: usize,
) -> *mut edgefirst_msgs_obstacle_track_array_t {
    check_null_ret_null!(data);
    let slice = unsafe { slice::from_raw_parts(data, len) };
    match ObstacleTrackArray::from_cdr(unsafe { erase_lifetime(slice) }) {
        Ok(inner) => {
            let child_tracks = inner
                .tracks_borrowed()
                .into_iter()
                .map(|view| edgefirst_msgs_obstacle_track_t { view, owned: false })
                .collect();
            Box::into_raw(Box::new(edgefirst_msgs_obstacle_track_array_t {
                inner,
                child_tracks,
            }))
        }
        Err(_) => {
            set_errno(EBADMSG);
            ptr::null_mut()
        }
    }
}

view_free!(
    edgefirst_msgs_obstacle_track_array_free,
    edgefirst_msgs_obstacle_track_array_t
);

getter!(
    edgefirst_msgs_obstacle_track_array_get_stamp_sec,
    edgefirst_msgs_obstacle_track_array_t,
    i32,
    0,
    |v| v.inner.stamp().sec
);
getter!(
    edgefirst_msgs_obstacle_track_array_get_stamp_nanosec,
    edgefirst_msgs_obstacle_track_array_t,
    u32,
    0,
    |v| v.inner.stamp().nanosec
);
getter!(
    edgefirst_msgs_obstacle_track_array_get_frame_id,
    edgefirst_msgs_obstacle_track_array_t,
    *const c_char,
    ptr::null(),
    |v| str_as_c(v.inner.frame_id())
);
getter!(
    edgefirst_msgs_obstacle_track_array_get_tracks_len,
    edgefirst_msgs_obstacle_track_array_t,
    u32,
    0,
    |v| v.child_tracks.len() as u32
);

/// Return the track at `index`, borrowed from the array handle. A NULL view
/// or an index out of range sets `errno = EINVAL` and returns NULL.
#[no_mangle]
pub extern "C" fn edgefirst_msgs_obstacle_track_array_get_track(
    view: *const edgefirst_msgs_obstacle_track_array_t,
    index: u32,
) -> *const edgefirst_msgs_obstacle_track_t {
    if view.is_null() {
        set_errno(EINVAL);
        return ptr::null();
    }
    let v = unsafe { &*view };
    match v.child_tracks.get(index as usize) {
        Some(t) => t as *const edgefirst_msgs_obstacle_track_t,
        None => {
            set_errno(EINVAL);
            ptr::null()
        }
    }
}

as_cdr!(
    edgefirst_msgs_obstacle_track_array_as_cdr,
    edgefirst_msgs_obstacle_track_array_t,
    |v| v.inner.as_cdr()
);

// ── ObstacleTrackArray builder ──────────────────────────────────────

struct ObstacleTrackArrayBuilderOwned {
    stamp: Time,
    frame_id: String,
    tracks: BorrowedSeq<edgefirst_msgs_obstacle_track_elem_t>,
}

impl ObstacleTrackArrayBuilderOwned {
    fn new() -> Self {
        Self {
            stamp: Time::new(0, 0),
            frame_id: String::new(),
            tracks: BorrowedSeq::EMPTY,
        }
    }
}

builder_new_free!(
    edgefirst_msgs_obstacle_track_array_builder_t,
    ObstacleTrackArrayBuilderOwned,
    edgefirst_msgs_obstacle_track_array_builder_new,
    edgefirst_msgs_obstacle_track_array_builder_free
);
builder_stamp_setter!(
    edgefirst_msgs_obstacle_track_array_builder_set_stamp,
    edgefirst_msgs_obstacle_track_array_builder_t,
    stamp
);
builder_string_setter!(
    edgefirst_msgs_obstacle_track_array_builder_set_frame_id,
    edgefirst_msgs_obstacle_track_array_builder_t,
    frame_id
);
builder_seq_setter!(
    edgefirst_msgs_obstacle_track_array_builder_set_tracks,
    edgefirst_msgs_obstacle_track_array_builder_t,
    tracks,
    edgefirst_msgs_obstacle_track_elem_t
);

/// Encode the array with `encode`, which receives the configured builder.
/// A descriptor that fails validation sets `errno = EINVAL`.
fn with_obstacle_track_array_builder<R>(
    inner: &ObstacleTrackArrayBuilderOwned,
    encode: impl FnOnce(&edgefirst_schemas::edgefirst_msgs::ObstacleTrackArrayBuilder<'_>) -> R,
) -> Result<R, ()> {
    let descs = unsafe { inner.tracks.as_slice() };
    let predictions = descs
        .iter()
        .map(|d| unsafe { xyz_to_points(d.prediction, d.prediction_count) })
        .collect::<Result<Vec<_>, ()>>()?;
    let tracks = descs
        .iter()
        .zip(&predictions)
        .map(|(d, p)| unsafe { track_desc_to_view(d, p) })
        .collect::<Result<Vec<_>, ()>>()?;
    let mut bld = ObstacleTrackArray::builder();
    bld.stamp(inner.stamp)
        .frame_id(inner.frame_id.as_str())
        .tracks(&tracks);
    Ok(encode(&bld))
}

#[no_mangle]
pub extern "C" fn edgefirst_msgs_obstacle_track_array_builder_build(
    b: *mut edgefirst_msgs_obstacle_track_array_builder_t,
    out_bytes: *mut *mut u8,
    out_len: *mut usize,
) -> i32 {
    if b.is_null() {
        set_errno(EINVAL);
        return -1;
    }
    let inner = unsafe { &(*b).0 };
    match with_obstacle_track_array_builder(inner, |bld| bld.build()) {
        Ok(r) => map_build(r, ObstacleTrackArray::into_cdr, out_bytes, out_len),
        Err(()) => -1,
    }
}

#[no_mangle]
pub extern "C" fn edgefirst_msgs_obstacle_track_array_builder_encode_into(
    b: *mut edgefirst_msgs_obstacle_track_array_builder_t,
    buf: *mut u8,
    cap: usize,
    out_len: *mut usize,
) -> i32 {
    if b.is_null() || buf.is_null() || out_len.is_null() {
        set_errno(EINVAL);
        return -1;
    }
    let inner = unsafe { &(*b).0 };
    let dst = unsafe { slice::from_raw_parts_mut(buf, cap) };
    match with_obstacle_track_array_builder(inner, |bld| bld.encode_into_slice(dst)) {
        Ok(r) => map_encode_into(r, out_len),
        Err(()) => -1,
    }
}

in_place_setter!(
    edgefirst_msgs_obstacle_track_array_set_stamp,
    ObstacleTrackArray,
    set_stamp,
    (sec: i32, nsec: u32),
    Time::new(sec, nsec)
);

// =============================================================================
// Passage (buffer-backed)
// =============================================================================

/// Opaque handle for a `Passage` view.
///
/// `owned` is `true` for a handle returned by
/// `edgefirst_msgs_passage_from_cdr` and `false` for one stored inside a
/// parent `edgefirst_msgs_passage_array_t`.
pub struct edgefirst_msgs_passage_t {
    view: PassageView<'static>,
    owned: bool,
}

#[no_mangle]
pub extern "C" fn edgefirst_msgs_passage_from_cdr(
    data: *const u8,
    len: usize,
) -> *mut edgefirst_msgs_passage_t {
    check_null_ret_null!(data);
    let slice = unsafe { slice::from_raw_parts(data, len) };
    match Passage::from_cdr_as_view(unsafe { erase_lifetime(slice) }) {
        Ok(view) => Box::into_raw(Box::new(edgefirst_msgs_passage_t { view, owned: true })),
        Err(_) => {
            set_errno(EBADMSG);
            ptr::null_mut()
        }
    }
}

child_view_free!(edgefirst_msgs_passage_free, edgefirst_msgs_passage_t);

macro_rules! passage_getter {
    ($name:ident, $field:ident, $ty:ty, $default:expr) => {
        getter!($name, edgefirst_msgs_passage_t, $ty, $default, |v| v
            .view
            .$field);
    };
}

passage_getter!(edgefirst_msgs_passage_get_id, id, u32, 0);
passage_getter!(edgefirst_msgs_passage_get_kind, kind, u8, 0);
passage_getter!(edgefirst_msgs_passage_get_state, state, u8, 0);
passage_getter!(edgefirst_msgs_passage_get_sources, sources, u8, 0);
passage_getter!(edgefirst_msgs_passage_get_opens, opens, u8, 0);
getter!(
    edgefirst_msgs_passage_get_label,
    edgefirst_msgs_passage_t,
    *const c_char,
    ptr::null(),
    |v| str_as_c(v.view.label)
);
passage_getter!(edgefirst_msgs_passage_get_confidence, confidence, f32, 0.0);
xyz_getter!(
    edgefirst_msgs_passage_get_start,
    edgefirst_msgs_passage_t,
    |v| v.view.start
);
xyz_getter!(
    edgefirst_msgs_passage_get_end,
    edgefirst_msgs_passage_t,
    |v| v.view.end
);
passage_getter!(
    edgefirst_msgs_passage_get_clear_width,
    clear_width,
    f32,
    0.0
);
passage_getter!(edgefirst_msgs_passage_get_swing, swing, f32, 0.0);
passage_getter!(edgefirst_msgs_passage_get_angle, angle, f32, 0.0);
passage_getter!(edgefirst_msgs_passage_get_unseen, unseen, f32, 0.0);
passage_getter!(
    edgefirst_msgs_passage_get_since_change,
    since_change,
    f32,
    0.0
);

// ── Passage descriptor ──────────────────────────────────────────────

/// C-POD descriptor for one `Passage`. `label` is a borrowed C string.
#[repr(C)]
pub struct edgefirst_msgs_passage_elem_t {
    pub id: u32,
    pub kind: u8,
    pub state: u8,
    pub sources: u8,
    pub opens: u8,
    pub label: *const c_char,
    pub confidence: f32,
    pub start_x: f64,
    pub start_y: f64,
    pub start_z: f64,
    pub end_x: f64,
    pub end_y: f64,
    pub end_z: f64,
    pub clear_width: f32,
    pub swing: f32,
    pub angle: f32,
    pub unseen: f32,
    pub since_change: f32,
}

/// Fill `elem` with the unknown passage.
#[no_mangle]
pub extern "C" fn edgefirst_msgs_passage_elem_init(elem: *mut edgefirst_msgs_passage_elem_t) {
    if elem.is_null() {
        return;
    }
    let d = PassageView::default();
    unsafe {
        elem.write(edgefirst_msgs_passage_elem_t {
            id: d.id,
            kind: d.kind,
            state: d.state,
            sources: d.sources,
            opens: d.opens,
            label: c"".as_ptr(),
            confidence: d.confidence,
            start_x: d.start.x,
            start_y: d.start.y,
            start_z: d.start.z,
            end_x: d.end.x,
            end_y: d.end.y,
            end_z: d.end.z,
            clear_width: d.clear_width,
            swing: d.swing,
            angle: d.angle,
            unseen: d.unseen,
            since_change: d.since_change,
        });
    }
}

/// Build a `PassageView` from one descriptor. A NULL or non-UTF-8 `label`
/// sets `errno = EINVAL`.
///
/// # Safety
/// `d.label` must be NULL or a valid NUL-terminated C string that outlives
/// the returned view.
unsafe fn passage_desc_to_view(
    d: &edgefirst_msgs_passage_elem_t,
) -> Result<PassageView<'static>, ()> {
    Ok(PassageView {
        id: d.id,
        kind: d.kind,
        state: d.state,
        sources: d.sources,
        opens: d.opens,
        label: c_to_str_checked(d.label)?,
        confidence: d.confidence,
        start: Point {
            x: d.start_x,
            y: d.start_y,
            z: d.start_z,
        },
        end: Point {
            x: d.end_x,
            y: d.end_y,
            z: d.end_z,
        },
        clear_width: d.clear_width,
        swing: d.swing,
        angle: d.angle,
        unseen: d.unseen,
        since_change: d.since_change,
    })
}

// ── Passage builder ─────────────────────────────────────────────────

struct PassageBuilderOwned {
    id: u32,
    kind: u8,
    state: u8,
    sources: u8,
    opens: u8,
    label: String,
    confidence: f32,
    start: Point,
    end: Point,
    clear_width: f32,
    swing: f32,
    angle: f32,
    unseen: f32,
    since_change: f32,
}

impl PassageBuilderOwned {
    fn new() -> Self {
        let d = PassageView::default();
        Self {
            id: d.id,
            kind: d.kind,
            state: d.state,
            sources: d.sources,
            opens: d.opens,
            label: String::new(),
            confidence: d.confidence,
            start: d.start,
            end: d.end,
            clear_width: d.clear_width,
            swing: d.swing,
            angle: d.angle,
            unseen: d.unseen,
            since_change: d.since_change,
        }
    }
}

builder_new_free!(
    edgefirst_msgs_passage_builder_t,
    PassageBuilderOwned,
    edgefirst_msgs_passage_builder_new,
    edgefirst_msgs_passage_builder_free
);

macro_rules! passage_builder_setter {
    ($name:ident, $field:ident, $ty:ty) => {
        builder_setter!($name, edgefirst_msgs_passage_builder_t, $field, $ty);
    };
}

passage_builder_setter!(edgefirst_msgs_passage_builder_set_id, id, u32);
passage_builder_setter!(edgefirst_msgs_passage_builder_set_kind, kind, u8);
passage_builder_setter!(edgefirst_msgs_passage_builder_set_state, state, u8);
passage_builder_setter!(edgefirst_msgs_passage_builder_set_sources, sources, u8);
passage_builder_setter!(edgefirst_msgs_passage_builder_set_opens, opens, u8);
builder_string_setter!(
    edgefirst_msgs_passage_builder_set_label,
    edgefirst_msgs_passage_builder_t,
    label
);
passage_builder_setter!(
    edgefirst_msgs_passage_builder_set_confidence,
    confidence,
    f32
);
builder_xyz_setter!(
    edgefirst_msgs_passage_builder_set_start,
    edgefirst_msgs_passage_builder_t,
    start,
    Point
);
builder_xyz_setter!(
    edgefirst_msgs_passage_builder_set_end,
    edgefirst_msgs_passage_builder_t,
    end,
    Point
);
passage_builder_setter!(
    edgefirst_msgs_passage_builder_set_clear_width,
    clear_width,
    f32
);
passage_builder_setter!(edgefirst_msgs_passage_builder_set_swing, swing, f32);
passage_builder_setter!(edgefirst_msgs_passage_builder_set_angle, angle, f32);
passage_builder_setter!(edgefirst_msgs_passage_builder_set_unseen, unseen, f32);
passage_builder_setter!(
    edgefirst_msgs_passage_builder_set_since_change,
    since_change,
    f32
);

fn passage_builder(inner: &PassageBuilderOwned) -> PassageBuilder<'_> {
    let mut bld = Passage::builder();
    bld.id(inner.id)
        .kind(inner.kind)
        .state(inner.state)
        .sources(inner.sources)
        .opens(inner.opens)
        .label(inner.label.as_str())
        .confidence(inner.confidence)
        .start(inner.start)
        .end(inner.end)
        .clear_width(inner.clear_width)
        .swing(inner.swing)
        .angle(inner.angle)
        .unseen(inner.unseen)
        .since_change(inner.since_change);
    bld
}

#[no_mangle]
pub extern "C" fn edgefirst_msgs_passage_builder_build(
    b: *mut edgefirst_msgs_passage_builder_t,
    out_bytes: *mut *mut u8,
    out_len: *mut usize,
) -> i32 {
    if b.is_null() {
        set_errno(EINVAL);
        return -1;
    }
    let inner = unsafe { &(*b).0 };
    map_build(
        passage_builder(inner).build(),
        Passage::into_cdr,
        out_bytes,
        out_len,
    )
}

#[no_mangle]
pub extern "C" fn edgefirst_msgs_passage_builder_encode_into(
    b: *mut edgefirst_msgs_passage_builder_t,
    buf: *mut u8,
    cap: usize,
    out_len: *mut usize,
) -> i32 {
    if b.is_null() || buf.is_null() || out_len.is_null() {
        set_errno(EINVAL);
        return -1;
    }
    let inner = unsafe { &(*b).0 };
    let dst = unsafe { slice::from_raw_parts_mut(buf, cap) };
    map_encode_into(passage_builder(inner).encode_into_slice(dst), out_len)
}

// ── Passage in-place setters ────────────────────────────────────────

macro_rules! passage_in_place_setter {
    ($name:ident, $method:ident, $ty:ty) => {
        in_place_setter!($name, Passage, $method, (v: $ty), v);
    };
}

passage_in_place_setter!(edgefirst_msgs_passage_set_id, set_id, u32);
passage_in_place_setter!(edgefirst_msgs_passage_set_kind, set_kind, u8);
passage_in_place_setter!(edgefirst_msgs_passage_set_state, set_state, u8);
passage_in_place_setter!(edgefirst_msgs_passage_set_sources, set_sources, u8);
passage_in_place_setter!(edgefirst_msgs_passage_set_opens, set_opens, u8);
passage_in_place_setter!(edgefirst_msgs_passage_set_confidence, set_confidence, f32);
in_place_setter!(
    edgefirst_msgs_passage_set_start,
    Passage,
    set_start,
    (x: f64, y: f64, z: f64),
    Point { x, y, z }
);
in_place_setter!(
    edgefirst_msgs_passage_set_end,
    Passage,
    set_end,
    (x: f64, y: f64, z: f64),
    Point { x, y, z }
);
passage_in_place_setter!(edgefirst_msgs_passage_set_clear_width, set_clear_width, f32);
passage_in_place_setter!(edgefirst_msgs_passage_set_swing, set_swing, f32);
passage_in_place_setter!(edgefirst_msgs_passage_set_angle, set_angle, f32);
passage_in_place_setter!(edgefirst_msgs_passage_set_unseen, set_unseen, f32);
passage_in_place_setter!(
    edgefirst_msgs_passage_set_since_change,
    set_since_change,
    f32
);

// =============================================================================
// PassageArray (buffer-backed)
// =============================================================================

pub struct edgefirst_msgs_passage_array_t {
    inner: PassageArray<&'static [u8]>,
    child_passages: Vec<edgefirst_msgs_passage_t>,
}

#[no_mangle]
pub extern "C" fn edgefirst_msgs_passage_array_from_cdr(
    data: *const u8,
    len: usize,
) -> *mut edgefirst_msgs_passage_array_t {
    check_null_ret_null!(data);
    let slice = unsafe { slice::from_raw_parts(data, len) };
    match PassageArray::from_cdr(unsafe { erase_lifetime(slice) }) {
        Ok(inner) => {
            let child_passages = inner
                .passages_borrowed()
                .into_iter()
                .map(|view| edgefirst_msgs_passage_t { view, owned: false })
                .collect();
            Box::into_raw(Box::new(edgefirst_msgs_passage_array_t {
                inner,
                child_passages,
            }))
        }
        Err(_) => {
            set_errno(EBADMSG);
            ptr::null_mut()
        }
    }
}

view_free!(
    edgefirst_msgs_passage_array_free,
    edgefirst_msgs_passage_array_t
);

getter!(
    edgefirst_msgs_passage_array_get_stamp_sec,
    edgefirst_msgs_passage_array_t,
    i32,
    0,
    |v| v.inner.stamp().sec
);
getter!(
    edgefirst_msgs_passage_array_get_stamp_nanosec,
    edgefirst_msgs_passage_array_t,
    u32,
    0,
    |v| v.inner.stamp().nanosec
);
getter!(
    edgefirst_msgs_passage_array_get_frame_id,
    edgefirst_msgs_passage_array_t,
    *const c_char,
    ptr::null(),
    |v| str_as_c(v.inner.frame_id())
);
getter!(
    edgefirst_msgs_passage_array_get_source,
    edgefirst_msgs_passage_array_t,
    *const c_char,
    ptr::null(),
    |v| str_as_c(v.inner.source())
);
getter!(
    edgefirst_msgs_passage_array_get_passages_len,
    edgefirst_msgs_passage_array_t,
    u32,
    0,
    |v| v.child_passages.len() as u32
);

/// Return the passage at `index`, borrowed from the array handle. A NULL view
/// or an index out of range sets `errno = EINVAL` and returns NULL.
#[no_mangle]
pub extern "C" fn edgefirst_msgs_passage_array_get_passage(
    view: *const edgefirst_msgs_passage_array_t,
    index: u32,
) -> *const edgefirst_msgs_passage_t {
    if view.is_null() {
        set_errno(EINVAL);
        return ptr::null();
    }
    let v = unsafe { &*view };
    match v.child_passages.get(index as usize) {
        Some(p) => p as *const edgefirst_msgs_passage_t,
        None => {
            set_errno(EINVAL);
            ptr::null()
        }
    }
}

as_cdr!(
    edgefirst_msgs_passage_array_as_cdr,
    edgefirst_msgs_passage_array_t,
    |v| v.inner.as_cdr()
);

// ── PassageArray builder ────────────────────────────────────────────

struct PassageArrayBuilderOwned {
    stamp: Time,
    frame_id: String,
    source: String,
    passages: BorrowedSeq<edgefirst_msgs_passage_elem_t>,
}

impl PassageArrayBuilderOwned {
    fn new() -> Self {
        Self {
            stamp: Time::new(0, 0),
            frame_id: String::new(),
            source: String::new(),
            passages: BorrowedSeq::EMPTY,
        }
    }
}

builder_new_free!(
    edgefirst_msgs_passage_array_builder_t,
    PassageArrayBuilderOwned,
    edgefirst_msgs_passage_array_builder_new,
    edgefirst_msgs_passage_array_builder_free
);
builder_stamp_setter!(
    edgefirst_msgs_passage_array_builder_set_stamp,
    edgefirst_msgs_passage_array_builder_t,
    stamp
);
builder_string_setter!(
    edgefirst_msgs_passage_array_builder_set_frame_id,
    edgefirst_msgs_passage_array_builder_t,
    frame_id
);
builder_string_setter!(
    edgefirst_msgs_passage_array_builder_set_source,
    edgefirst_msgs_passage_array_builder_t,
    source
);
builder_seq_setter!(
    edgefirst_msgs_passage_array_builder_set_passages,
    edgefirst_msgs_passage_array_builder_t,
    passages,
    edgefirst_msgs_passage_elem_t
);

/// Encode the array with `encode`, which receives the configured builder.
/// A descriptor that fails validation sets `errno = EINVAL`.
fn with_passage_array_builder<R>(
    inner: &PassageArrayBuilderOwned,
    encode: impl FnOnce(&PassageArrayBuilder<'_>) -> R,
) -> Result<R, ()> {
    let passages = unsafe { inner.passages.as_slice() }
        .iter()
        .map(|d| unsafe { passage_desc_to_view(d) })
        .collect::<Result<Vec<_>, ()>>()?;
    let mut bld = PassageArray::builder();
    bld.stamp(inner.stamp)
        .frame_id(inner.frame_id.as_str())
        .source(inner.source.as_str())
        .passages(&passages);
    Ok(encode(&bld))
}

#[no_mangle]
pub extern "C" fn edgefirst_msgs_passage_array_builder_build(
    b: *mut edgefirst_msgs_passage_array_builder_t,
    out_bytes: *mut *mut u8,
    out_len: *mut usize,
) -> i32 {
    if b.is_null() {
        set_errno(EINVAL);
        return -1;
    }
    let inner = unsafe { &(*b).0 };
    match with_passage_array_builder(inner, |bld| bld.build()) {
        Ok(r) => map_build(r, PassageArray::into_cdr, out_bytes, out_len),
        Err(()) => -1,
    }
}

#[no_mangle]
pub extern "C" fn edgefirst_msgs_passage_array_builder_encode_into(
    b: *mut edgefirst_msgs_passage_array_builder_t,
    buf: *mut u8,
    cap: usize,
    out_len: *mut usize,
) -> i32 {
    if b.is_null() || buf.is_null() || out_len.is_null() {
        set_errno(EINVAL);
        return -1;
    }
    let inner = unsafe { &(*b).0 };
    let dst = unsafe { slice::from_raw_parts_mut(buf, cap) };
    match with_passage_array_builder(inner, |bld| bld.encode_into_slice(dst)) {
        Ok(r) => map_encode_into(r, out_len),
        Err(()) => -1,
    }
}

in_place_setter!(
    edgefirst_msgs_passage_array_set_stamp,
    PassageArray,
    set_stamp,
    (sec: i32, nsec: u32),
    Time::new(sec, nsec)
);

// =============================================================================
// SurfaceGrid (buffer-backed)
// =============================================================================

pub struct edgefirst_msgs_surface_grid_t(SurfaceGrid<&'static [u8]>);

#[no_mangle]
pub extern "C" fn edgefirst_msgs_surface_grid_from_cdr(
    data: *const u8,
    len: usize,
) -> *mut edgefirst_msgs_surface_grid_t {
    check_null_ret_null!(data);
    let slice = unsafe { slice::from_raw_parts(data, len) };
    match SurfaceGrid::from_cdr(unsafe { erase_lifetime(slice) }) {
        Ok(v) => Box::into_raw(Box::new(edgefirst_msgs_surface_grid_t(v))),
        Err(_) => {
            set_errno(EBADMSG);
            ptr::null_mut()
        }
    }
}

view_free!(
    edgefirst_msgs_surface_grid_free,
    edgefirst_msgs_surface_grid_t
);

getter!(
    edgefirst_msgs_surface_grid_get_stamp_sec,
    edgefirst_msgs_surface_grid_t,
    i32,
    0,
    |v| v.0.stamp().sec
);
getter!(
    edgefirst_msgs_surface_grid_get_stamp_nanosec,
    edgefirst_msgs_surface_grid_t,
    u32,
    0,
    |v| v.0.stamp().nanosec
);
getter!(
    edgefirst_msgs_surface_grid_get_frame_id,
    edgefirst_msgs_surface_grid_t,
    *const c_char,
    ptr::null(),
    |v| str_as_c(v.0.frame_id())
);

/// Write the MapMetaData fields through the output pointers that are not
/// NULL.
#[no_mangle]
pub extern "C" fn edgefirst_msgs_surface_grid_get_info(
    view: *const edgefirst_msgs_surface_grid_t,
    map_load_time_sec: *mut i32,
    map_load_time_nanosec: *mut u32,
    resolution: *mut f32,
    width: *mut u32,
    height: *mut u32,
    origin_px: *mut f64,
    origin_py: *mut f64,
    origin_pz: *mut f64,
    origin_ox: *mut f64,
    origin_oy: *mut f64,
    origin_oz: *mut f64,
    origin_ow: *mut f64,
) {
    if view.is_null() {
        return;
    }
    let info = unsafe { (*view).0.info() };
    unsafe {
        if !map_load_time_sec.is_null() {
            *map_load_time_sec = info.map_load_time.sec;
        }
        if !map_load_time_nanosec.is_null() {
            *map_load_time_nanosec = info.map_load_time.nanosec;
        }
        if !resolution.is_null() {
            *resolution = info.resolution;
        }
        if !width.is_null() {
            *width = info.width;
        }
        if !height.is_null() {
            *height = info.height;
        }
        write_xyz(
            origin_px,
            origin_py,
            origin_pz,
            info.origin.position.x,
            info.origin.position.y,
            info.origin.position.z,
        );
        write_xyz(
            origin_ox,
            origin_oy,
            origin_oz,
            info.origin.orientation.x,
            info.origin.orientation.y,
            info.origin.orientation.z,
        );
        if !origin_ow.is_null() {
            *origin_ow = info.origin.orientation.w;
        }
    }
}

getter!(
    edgefirst_msgs_surface_grid_get_labels_len,
    edgefirst_msgs_surface_grid_t,
    u32,
    0,
    |v| v.0.labels_len()
);
indexed_string_getter!(
    edgefirst_msgs_surface_grid_get_label,
    edgefirst_msgs_surface_grid_t,
    |v| v.0.labels()
);
slice_getter!(
    edgefirst_msgs_surface_grid_get_cost,
    edgefirst_msgs_surface_grid_t,
    u8,
    |v| v.0.cost()
);
slice_getter!(
    edgefirst_msgs_surface_grid_get_data,
    edgefirst_msgs_surface_grid_t,
    u8,
    |v| v.0.data()
);
as_cdr!(
    edgefirst_msgs_surface_grid_as_cdr,
    edgefirst_msgs_surface_grid_t,
    |v| v.0.as_cdr()
);

// ── SurfaceGrid builder ─────────────────────────────────────────────

struct SurfaceGridBuilderOwned {
    stamp: Time,
    frame_id: String,
    info: MapMetaData,
    labels: Vec<String>,
    cost: BorrowedSeq<u8>,
    data: BorrowedSeq<u8>,
}

impl SurfaceGridBuilderOwned {
    fn new() -> Self {
        Self {
            stamp: Time::new(0, 0),
            frame_id: String::new(),
            info: MapMetaData {
                map_load_time: Time::new(0, 0),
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
                        w: 0.0,
                    },
                },
            },
            labels: Vec::new(),
            cost: BorrowedSeq::EMPTY,
            data: BorrowedSeq::EMPTY,
        }
    }
}

builder_new_free!(
    edgefirst_msgs_surface_grid_builder_t,
    SurfaceGridBuilderOwned,
    edgefirst_msgs_surface_grid_builder_new,
    edgefirst_msgs_surface_grid_builder_free
);
builder_stamp_setter!(
    edgefirst_msgs_surface_grid_builder_set_stamp,
    edgefirst_msgs_surface_grid_builder_t,
    stamp
);
builder_string_setter!(
    edgefirst_msgs_surface_grid_builder_set_frame_id,
    edgefirst_msgs_surface_grid_builder_t,
    frame_id
);

#[no_mangle]
pub extern "C" fn edgefirst_msgs_surface_grid_builder_set_info(
    b: *mut edgefirst_msgs_surface_grid_builder_t,
    map_load_time_sec: i32,
    map_load_time_nanosec: u32,
    resolution: f32,
    width: u32,
    height: u32,
    origin_px: f64,
    origin_py: f64,
    origin_pz: f64,
    origin_ox: f64,
    origin_oy: f64,
    origin_oz: f64,
    origin_ow: f64,
) {
    if b.is_null() {
        return;
    }
    unsafe {
        (*b).0.info = MapMetaData {
            map_load_time: Time::new(map_load_time_sec, map_load_time_nanosec),
            resolution,
            width,
            height,
            origin: Pose {
                position: Point {
                    x: origin_px,
                    y: origin_py,
                    z: origin_pz,
                },
                orientation: Quaternion {
                    x: origin_ox,
                    y: origin_oy,
                    z: origin_oz,
                    w: origin_ow,
                },
            },
        };
    }
}

builder_strings_setter!(
    edgefirst_msgs_surface_grid_builder_set_labels,
    edgefirst_msgs_surface_grid_builder_t,
    labels
);
builder_seq_setter!(
    edgefirst_msgs_surface_grid_builder_set_cost,
    edgefirst_msgs_surface_grid_builder_t,
    cost,
    u8
);
builder_seq_setter!(
    edgefirst_msgs_surface_grid_builder_set_data,
    edgefirst_msgs_surface_grid_builder_t,
    data,
    u8
);

fn surface_grid_builder<'a>(
    inner: &'a SurfaceGridBuilderOwned,
    labels: &'a [&'a str],
) -> SurfaceGridBuilder<'a> {
    let mut bld = SurfaceGrid::builder();
    bld.stamp(inner.stamp)
        .frame_id(inner.frame_id.as_str())
        .info(inner.info)
        .labels(labels)
        .cost(unsafe { inner.cost.as_slice() })
        .data(unsafe { inner.data.as_slice() });
    bld
}

#[no_mangle]
pub extern "C" fn edgefirst_msgs_surface_grid_builder_build(
    b: *mut edgefirst_msgs_surface_grid_builder_t,
    out_bytes: *mut *mut u8,
    out_len: *mut usize,
) -> i32 {
    if b.is_null() {
        set_errno(EINVAL);
        return -1;
    }
    let inner = unsafe { &(*b).0 };
    let labels: Vec<&str> = inner.labels.iter().map(String::as_str).collect();
    map_build(
        surface_grid_builder(inner, &labels).build(),
        SurfaceGrid::into_cdr,
        out_bytes,
        out_len,
    )
}

#[no_mangle]
pub extern "C" fn edgefirst_msgs_surface_grid_builder_encode_into(
    b: *mut edgefirst_msgs_surface_grid_builder_t,
    buf: *mut u8,
    cap: usize,
    out_len: *mut usize,
) -> i32 {
    if b.is_null() || buf.is_null() || out_len.is_null() {
        set_errno(EINVAL);
        return -1;
    }
    let inner = unsafe { &(*b).0 };
    let labels: Vec<&str> = inner.labels.iter().map(String::as_str).collect();
    let dst = unsafe { slice::from_raw_parts_mut(buf, cap) };
    map_encode_into(
        surface_grid_builder(inner, &labels).encode_into_slice(dst),
        out_len,
    )
}

in_place_setter!(
    edgefirst_msgs_surface_grid_set_stamp,
    SurfaceGrid,
    set_stamp,
    (sec: i32, nsec: u32),
    Time::new(sec, nsec)
);

// =============================================================================
// LidarInfo (buffer-backed)
// =============================================================================

pub struct edgefirst_msgs_lidar_info_t(LidarInfo<&'static [u8]>);

#[no_mangle]
pub extern "C" fn edgefirst_msgs_lidar_info_from_cdr(
    data: *const u8,
    len: usize,
) -> *mut edgefirst_msgs_lidar_info_t {
    check_null_ret_null!(data);
    let slice = unsafe { slice::from_raw_parts(data, len) };
    match LidarInfo::from_cdr(unsafe { erase_lifetime(slice) }) {
        Ok(v) => Box::into_raw(Box::new(edgefirst_msgs_lidar_info_t(v))),
        Err(_) => {
            set_errno(EBADMSG);
            ptr::null_mut()
        }
    }
}

view_free!(edgefirst_msgs_lidar_info_free, edgefirst_msgs_lidar_info_t);

macro_rules! lidar_getter {
    ($name:ident, $method:ident, $ty:ty, $default:expr) => {
        getter!($name, edgefirst_msgs_lidar_info_t, $ty, $default, |v| v
            .0
            .$method());
    };
}

macro_rules! lidar_string_getter {
    ($name:ident, $method:ident) => {
        getter!(
            $name,
            edgefirst_msgs_lidar_info_t,
            *const c_char,
            ptr::null(),
            |v| str_as_c(v.0.$method())
        );
    };
}

getter!(
    edgefirst_msgs_lidar_info_get_stamp_sec,
    edgefirst_msgs_lidar_info_t,
    i32,
    0,
    |v| v.0.stamp().sec
);
getter!(
    edgefirst_msgs_lidar_info_get_stamp_nanosec,
    edgefirst_msgs_lidar_info_t,
    u32,
    0,
    |v| v.0.stamp().nanosec
);
lidar_string_getter!(edgefirst_msgs_lidar_info_get_frame_id, frame_id);
lidar_string_getter!(edgefirst_msgs_lidar_info_get_family, family);
lidar_string_getter!(edgefirst_msgs_lidar_info_get_model, model);
lidar_string_getter!(edgefirst_msgs_lidar_info_get_serial, serial);
lidar_string_getter!(edgefirst_msgs_lidar_info_get_firmware, firmware);
lidar_getter!(
    edgefirst_msgs_lidar_info_get_parameter_names_len,
    parameter_names_len,
    u32,
    0
);
indexed_string_getter!(
    edgefirst_msgs_lidar_info_get_parameter_name,
    edgefirst_msgs_lidar_info_t,
    |v| v.0.parameter_names()
);
lidar_getter!(
    edgefirst_msgs_lidar_info_get_parameter_values_len,
    parameter_values_len,
    u32,
    0
);
indexed_string_getter!(
    edgefirst_msgs_lidar_info_get_parameter_value,
    edgefirst_msgs_lidar_info_t,
    |v| v.0.parameter_values()
);
lidar_getter!(edgefirst_msgs_lidar_info_get_time_sync, time_sync, u8, 0);
lidar_getter!(edgefirst_msgs_lidar_info_get_scan_rate, scan_rate, f32, 0.0);
lidar_getter!(
    edgefirst_msgs_lidar_info_get_scan_duration,
    scan_duration,
    f32,
    0.0
);
lidar_getter!(edgefirst_msgs_lidar_info_get_points, points, u32, 0);
lidar_getter!(edgefirst_msgs_lidar_info_get_columns, columns, u32, 0);
lidar_getter!(edgefirst_msgs_lidar_info_get_rows, rows, u32, 0);
lidar_getter!(edgefirst_msgs_lidar_info_get_returns, returns, u8, 0);
lidar_getter!(edgefirst_msgs_lidar_info_get_range_min, range_min, f32, 0.0);
lidar_getter!(edgefirst_msgs_lidar_info_get_range_max, range_max, f32, 0.0);
lidar_getter!(
    edgefirst_msgs_lidar_info_get_azimuth_min,
    azimuth_min,
    f32,
    0.0
);
lidar_getter!(
    edgefirst_msgs_lidar_info_get_azimuth_max,
    azimuth_max,
    f32,
    0.0
);
lidar_getter!(
    edgefirst_msgs_lidar_info_get_elevation_min,
    elevation_min,
    f32,
    0.0
);
lidar_getter!(
    edgefirst_msgs_lidar_info_get_elevation_max,
    elevation_max,
    f32,
    0.0
);
lidar_getter!(
    edgefirst_msgs_lidar_info_get_azimuth_step,
    azimuth_step,
    f32,
    0.0
);
slice_getter!(
    edgefirst_msgs_lidar_info_get_elevation_low,
    edgefirst_msgs_lidar_info_t,
    f32,
    |v| v.0.elevation_low()
);
slice_getter!(
    edgefirst_msgs_lidar_info_get_elevation_high,
    edgefirst_msgs_lidar_info_t,
    f32,
    |v| v.0.elevation_high()
);
as_cdr!(
    edgefirst_msgs_lidar_info_as_cdr,
    edgefirst_msgs_lidar_info_t,
    |v| v.0.as_cdr()
);

// ── LidarInfo builder ───────────────────────────────────────────────

struct LidarInfoBuilderOwned {
    stamp: Time,
    frame_id: String,
    family: String,
    model: String,
    serial: String,
    firmware: String,
    parameter_names: Vec<String>,
    parameter_values: Vec<String>,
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
    elevation_low: BorrowedSeq<f32>,
    elevation_high: BorrowedSeq<f32>,
}

impl LidarInfoBuilderOwned {
    fn new() -> Self {
        Self {
            stamp: Time::new(0, 0),
            frame_id: String::new(),
            family: String::new(),
            model: String::new(),
            serial: String::new(),
            firmware: String::new(),
            parameter_names: Vec::new(),
            parameter_values: Vec::new(),
            time_sync: 0,
            scan_rate: f32::NAN,
            scan_duration: f32::NAN,
            points: 0,
            columns: 0,
            rows: 0,
            returns: 0,
            range_min: f32::NAN,
            range_max: f32::NAN,
            azimuth_min: f32::NAN,
            azimuth_max: f32::NAN,
            elevation_min: f32::NAN,
            elevation_max: f32::NAN,
            azimuth_step: f32::NAN,
            elevation_low: BorrowedSeq::EMPTY,
            elevation_high: BorrowedSeq::EMPTY,
        }
    }
}

builder_new_free!(
    edgefirst_msgs_lidar_info_builder_t,
    LidarInfoBuilderOwned,
    edgefirst_msgs_lidar_info_builder_new,
    edgefirst_msgs_lidar_info_builder_free
);

macro_rules! lidar_builder_setter {
    ($name:ident, $field:ident, $ty:ty) => {
        builder_setter!($name, edgefirst_msgs_lidar_info_builder_t, $field, $ty);
    };
}

macro_rules! lidar_builder_string_setter {
    ($name:ident, $field:ident) => {
        builder_string_setter!($name, edgefirst_msgs_lidar_info_builder_t, $field);
    };
}

builder_stamp_setter!(
    edgefirst_msgs_lidar_info_builder_set_stamp,
    edgefirst_msgs_lidar_info_builder_t,
    stamp
);
lidar_builder_string_setter!(edgefirst_msgs_lidar_info_builder_set_frame_id, frame_id);
lidar_builder_string_setter!(edgefirst_msgs_lidar_info_builder_set_family, family);
lidar_builder_string_setter!(edgefirst_msgs_lidar_info_builder_set_model, model);
lidar_builder_string_setter!(edgefirst_msgs_lidar_info_builder_set_serial, serial);
lidar_builder_string_setter!(edgefirst_msgs_lidar_info_builder_set_firmware, firmware);
builder_strings_setter!(
    edgefirst_msgs_lidar_info_builder_set_parameter_names,
    edgefirst_msgs_lidar_info_builder_t,
    parameter_names
);
builder_strings_setter!(
    edgefirst_msgs_lidar_info_builder_set_parameter_values,
    edgefirst_msgs_lidar_info_builder_t,
    parameter_values
);
lidar_builder_setter!(
    edgefirst_msgs_lidar_info_builder_set_time_sync,
    time_sync,
    u8
);
lidar_builder_setter!(
    edgefirst_msgs_lidar_info_builder_set_scan_rate,
    scan_rate,
    f32
);
lidar_builder_setter!(
    edgefirst_msgs_lidar_info_builder_set_scan_duration,
    scan_duration,
    f32
);
lidar_builder_setter!(edgefirst_msgs_lidar_info_builder_set_points, points, u32);
lidar_builder_setter!(edgefirst_msgs_lidar_info_builder_set_columns, columns, u32);
lidar_builder_setter!(edgefirst_msgs_lidar_info_builder_set_rows, rows, u32);
lidar_builder_setter!(edgefirst_msgs_lidar_info_builder_set_returns, returns, u8);
lidar_builder_setter!(
    edgefirst_msgs_lidar_info_builder_set_range_min,
    range_min,
    f32
);
lidar_builder_setter!(
    edgefirst_msgs_lidar_info_builder_set_range_max,
    range_max,
    f32
);
lidar_builder_setter!(
    edgefirst_msgs_lidar_info_builder_set_azimuth_min,
    azimuth_min,
    f32
);
lidar_builder_setter!(
    edgefirst_msgs_lidar_info_builder_set_azimuth_max,
    azimuth_max,
    f32
);
lidar_builder_setter!(
    edgefirst_msgs_lidar_info_builder_set_elevation_min,
    elevation_min,
    f32
);
lidar_builder_setter!(
    edgefirst_msgs_lidar_info_builder_set_elevation_max,
    elevation_max,
    f32
);
lidar_builder_setter!(
    edgefirst_msgs_lidar_info_builder_set_azimuth_step,
    azimuth_step,
    f32
);
builder_seq_setter!(
    edgefirst_msgs_lidar_info_builder_set_elevation_low,
    edgefirst_msgs_lidar_info_builder_t,
    elevation_low,
    f32
);
builder_seq_setter!(
    edgefirst_msgs_lidar_info_builder_set_elevation_high,
    edgefirst_msgs_lidar_info_builder_t,
    elevation_high,
    f32
);

fn lidar_info_builder<'a>(
    inner: &'a LidarInfoBuilderOwned,
    parameter_names: &'a [&'a str],
    parameter_values: &'a [&'a str],
) -> LidarInfoBuilder<'a> {
    let mut bld = LidarInfo::builder();
    bld.stamp(inner.stamp)
        .frame_id(inner.frame_id.as_str())
        .family(inner.family.as_str())
        .model(inner.model.as_str())
        .serial(inner.serial.as_str())
        .firmware(inner.firmware.as_str())
        .parameter_names(parameter_names)
        .parameter_values(parameter_values)
        .time_sync(inner.time_sync)
        .scan_rate(inner.scan_rate)
        .scan_duration(inner.scan_duration)
        .points(inner.points)
        .columns(inner.columns)
        .rows(inner.rows)
        .returns(inner.returns)
        .range_min(inner.range_min)
        .range_max(inner.range_max)
        .azimuth_min(inner.azimuth_min)
        .azimuth_max(inner.azimuth_max)
        .elevation_min(inner.elevation_min)
        .elevation_max(inner.elevation_max)
        .azimuth_step(inner.azimuth_step)
        .elevation_low(unsafe { inner.elevation_low.as_slice() })
        .elevation_high(unsafe { inner.elevation_high.as_slice() });
    bld
}

#[no_mangle]
pub extern "C" fn edgefirst_msgs_lidar_info_builder_build(
    b: *mut edgefirst_msgs_lidar_info_builder_t,
    out_bytes: *mut *mut u8,
    out_len: *mut usize,
) -> i32 {
    if b.is_null() {
        set_errno(EINVAL);
        return -1;
    }
    let inner = unsafe { &(*b).0 };
    let names: Vec<&str> = inner.parameter_names.iter().map(String::as_str).collect();
    let values: Vec<&str> = inner.parameter_values.iter().map(String::as_str).collect();
    map_build(
        lidar_info_builder(inner, &names, &values).build(),
        LidarInfo::into_cdr,
        out_bytes,
        out_len,
    )
}

#[no_mangle]
pub extern "C" fn edgefirst_msgs_lidar_info_builder_encode_into(
    b: *mut edgefirst_msgs_lidar_info_builder_t,
    buf: *mut u8,
    cap: usize,
    out_len: *mut usize,
) -> i32 {
    if b.is_null() || buf.is_null() || out_len.is_null() {
        set_errno(EINVAL);
        return -1;
    }
    let inner = unsafe { &(*b).0 };
    let names: Vec<&str> = inner.parameter_names.iter().map(String::as_str).collect();
    let values: Vec<&str> = inner.parameter_values.iter().map(String::as_str).collect();
    let dst = unsafe { slice::from_raw_parts_mut(buf, cap) };
    map_encode_into(
        lidar_info_builder(inner, &names, &values).encode_into_slice(dst),
        out_len,
    )
}

// ── LidarInfo in-place setters ──────────────────────────────────────

macro_rules! lidar_in_place_setter {
    ($name:ident, $method:ident, $ty:ty) => {
        in_place_setter!($name, LidarInfo, $method, (v: $ty), v);
    };
}

in_place_setter!(
    edgefirst_msgs_lidar_info_set_stamp,
    LidarInfo,
    set_stamp,
    (sec: i32, nsec: u32),
    Time::new(sec, nsec)
);
lidar_in_place_setter!(edgefirst_msgs_lidar_info_set_time_sync, set_time_sync, u8);
lidar_in_place_setter!(edgefirst_msgs_lidar_info_set_scan_rate, set_scan_rate, f32);
lidar_in_place_setter!(
    edgefirst_msgs_lidar_info_set_scan_duration,
    set_scan_duration,
    f32
);
lidar_in_place_setter!(edgefirst_msgs_lidar_info_set_points, set_points, u32);
lidar_in_place_setter!(edgefirst_msgs_lidar_info_set_columns, set_columns, u32);
lidar_in_place_setter!(edgefirst_msgs_lidar_info_set_rows, set_rows, u32);
lidar_in_place_setter!(edgefirst_msgs_lidar_info_set_returns, set_returns, u8);
lidar_in_place_setter!(edgefirst_msgs_lidar_info_set_range_min, set_range_min, f32);
lidar_in_place_setter!(edgefirst_msgs_lidar_info_set_range_max, set_range_max, f32);
lidar_in_place_setter!(
    edgefirst_msgs_lidar_info_set_azimuth_min,
    set_azimuth_min,
    f32
);
lidar_in_place_setter!(
    edgefirst_msgs_lidar_info_set_azimuth_max,
    set_azimuth_max,
    f32
);
lidar_in_place_setter!(
    edgefirst_msgs_lidar_info_set_elevation_min,
    set_elevation_min,
    f32
);
lidar_in_place_setter!(
    edgefirst_msgs_lidar_info_set_elevation_max,
    set_elevation_max,
    f32
);
lidar_in_place_setter!(
    edgefirst_msgs_lidar_info_set_azimuth_step,
    set_azimuth_step,
    f32
);

// =============================================================================
// ControllerStatus (buffer-backed)
// =============================================================================

fn twist(lx: f64, ly: f64, lz: f64, ax: f64, ay: f64, az: f64) -> Twist {
    Twist {
        linear: Vector3 {
            x: lx,
            y: ly,
            z: lz,
        },
        angular: Vector3 {
            x: ax,
            y: ay,
            z: az,
        },
    }
}

pub struct edgefirst_msgs_controller_status_t {
    inner: ControllerStatus<&'static [u8]>,
    reason: edgefirst_msgs_reason_t,
}

#[no_mangle]
pub extern "C" fn edgefirst_msgs_controller_status_from_cdr(
    data: *const u8,
    len: usize,
) -> *mut edgefirst_msgs_controller_status_t {
    check_null_ret_null!(data);
    let slice = unsafe { slice::from_raw_parts(data, len) };
    match ControllerStatus::from_cdr(unsafe { erase_lifetime(slice) }) {
        Ok(inner) => {
            let reason = edgefirst_msgs_reason_t {
                view: inner.reason_borrowed(),
                owned: false,
            };
            Box::into_raw(Box::new(edgefirst_msgs_controller_status_t {
                inner,
                reason,
            }))
        }
        Err(_) => {
            set_errno(EBADMSG);
            ptr::null_mut()
        }
    }
}

view_free!(
    edgefirst_msgs_controller_status_free,
    edgefirst_msgs_controller_status_t
);

macro_rules! controller_getter {
    ($name:ident, $ty:ty, $default:expr, |$v:ident| $body:expr) => {
        getter!(
            $name,
            edgefirst_msgs_controller_status_t,
            $ty,
            $default,
            |$v| $body
        );
    };
}

/// Getter writing a twist through six output pointers.
macro_rules! controller_twist_getter {
    ($name:ident, $method:ident) => {
        #[no_mangle]
        pub extern "C" fn $name(
            view: *const edgefirst_msgs_controller_status_t,
            lx: *mut f64,
            ly: *mut f64,
            lz: *mut f64,
            ax: *mut f64,
            ay: *mut f64,
            az: *mut f64,
        ) {
            if view.is_null() {
                return;
            }
            let t = unsafe { (*view).inner.$method() };
            unsafe {
                write_xyz(lx, ly, lz, t.linear.x, t.linear.y, t.linear.z);
                write_xyz(ax, ay, az, t.angular.x, t.angular.y, t.angular.z);
            }
        }
    };
}

controller_getter!(
    edgefirst_msgs_controller_status_get_stamp_sec,
    i32,
    0,
    |v| v.inner.stamp().sec
);
controller_getter!(
    edgefirst_msgs_controller_status_get_stamp_nanosec,
    u32,
    0,
    |v| v.inner.stamp().nanosec
);
controller_getter!(
    edgefirst_msgs_controller_status_get_frame_id,
    *const c_char,
    ptr::null(),
    |v| str_as_c(v.inner.frame_id())
);
controller_getter!(
    edgefirst_msgs_controller_status_get_reset_stamp_sec,
    i32,
    0,
    |v| v.inner.reset_stamp().sec
);
controller_getter!(
    edgefirst_msgs_controller_status_get_reset_stamp_nanosec,
    u32,
    0,
    |v| v.inner.reset_stamp().nanosec
);
controller_getter!(edgefirst_msgs_controller_status_get_stops, u32, 0, |v| v
    .inner
    .stops());
controller_getter!(
    edgefirst_msgs_controller_status_get_slowdowns,
    u32,
    0,
    |v| v.inner.slowdowns()
);
controller_getter!(edgefirst_msgs_controller_status_get_waits, u32, 0, |v| v
    .inner
    .waits());
controller_getter!(edgefirst_msgs_controller_status_get_blocks, u32, 0, |v| v
    .inner
    .blocks());
controller_getter!(edgefirst_msgs_controller_status_get_mode, u8, 0, |v| v
    .inner
    .mode());
controller_getter!(edgefirst_msgs_controller_status_get_state, u8, 0, |v| v
    .inner
    .state());
controller_getter!(edgefirst_msgs_controller_status_get_owner, u8, 0, |v| v
    .inner
    .owner());
controller_getter!(
    edgefirst_msgs_controller_status_get_robot_mode,
    u8,
    0,
    |v| v.inner.robot_mode()
);
controller_getter!(edgefirst_msgs_controller_status_get_verdict, u8, 0, |v| v
    .inner
    .verdict());
controller_getter!(
    edgefirst_msgs_controller_status_get_speed_cap_term,
    u8,
    0,
    |v| v.inner.speed_cap_term()
);
controller_getter!(
    edgefirst_msgs_controller_status_get_speed_cap,
    f32,
    0.0,
    |v| v.inner.speed_cap()
);
controller_getter!(
    edgefirst_msgs_controller_status_get_free_distance,
    f32,
    0.0,
    |v| v.inner.free_distance()
);
controller_getter!(
    edgefirst_msgs_controller_status_get_cross_track_error,
    f32,
    0.0,
    |v| v.inner.cross_track_error()
);
controller_getter!(
    edgefirst_msgs_controller_status_get_goal_distance,
    f32,
    0.0,
    |v| v.inner.goal_distance()
);
controller_getter!(
    edgefirst_msgs_controller_status_get_target_bearing,
    f32,
    0.0,
    |v| v.inner.target_bearing()
);
controller_twist_getter!(edgefirst_msgs_controller_status_get_requested, requested);
controller_twist_getter!(edgefirst_msgs_controller_status_get_sent, sent);
controller_twist_getter!(edgefirst_msgs_controller_status_get_measured, measured);

/// Return the reason, borrowed from the ControllerStatus handle. A NULL view
/// sets `errno = EINVAL` and returns NULL.
#[no_mangle]
pub extern "C" fn edgefirst_msgs_controller_status_get_reason(
    view: *const edgefirst_msgs_controller_status_t,
) -> *const edgefirst_msgs_reason_t {
    if view.is_null() {
        set_errno(EINVAL);
        return ptr::null();
    }
    unsafe { &(*view).reason }
}

as_cdr!(
    edgefirst_msgs_controller_status_as_cdr,
    edgefirst_msgs_controller_status_t,
    |v| v.inner.as_cdr()
);

// ── ControllerStatus builder ────────────────────────────────────────

struct ControllerStatusBuilderOwned {
    stamp: Time,
    frame_id: String,
    reset_stamp: Time,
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
    requested: Twist,
    sent: Twist,
    measured: Twist,
    reason: *const edgefirst_msgs_reason_elem_t,
}

impl ControllerStatusBuilderOwned {
    fn new() -> Self {
        let unset = twist(f64::NAN, f64::NAN, f64::NAN, f64::NAN, f64::NAN, f64::NAN);
        Self {
            stamp: Time::new(0, 0),
            frame_id: String::new(),
            reset_stamp: Time::new(0, 0),
            stops: 0,
            slowdowns: 0,
            waits: 0,
            blocks: 0,
            mode: 0,
            state: 0,
            owner: 0,
            robot_mode: 0,
            verdict: 0,
            speed_cap_term: 0,
            speed_cap: f32::NAN,
            free_distance: f32::NAN,
            cross_track_error: f32::NAN,
            goal_distance: f32::NAN,
            target_bearing: f32::NAN,
            requested: unset,
            sent: unset,
            measured: unset,
            reason: ptr::null(),
        }
    }
}

builder_new_free!(
    edgefirst_msgs_controller_status_builder_t,
    ControllerStatusBuilderOwned,
    edgefirst_msgs_controller_status_builder_new,
    edgefirst_msgs_controller_status_builder_free
);

/// Builder setter storing a twist given as six components.
macro_rules! controller_builder_twist_setter {
    ($name:ident, $field:ident) => {
        #[no_mangle]
        pub extern "C" fn $name(
            b: *mut edgefirst_msgs_controller_status_builder_t,
            lx: f64,
            ly: f64,
            lz: f64,
            ax: f64,
            ay: f64,
            az: f64,
        ) {
            if b.is_null() {
                return;
            }
            unsafe {
                (*b).0.$field = twist(lx, ly, lz, ax, ay, az);
            }
        }
    };
}

builder_stamp_setter!(
    edgefirst_msgs_controller_status_builder_set_stamp,
    edgefirst_msgs_controller_status_builder_t,
    stamp
);
builder_string_setter!(
    edgefirst_msgs_controller_status_builder_set_frame_id,
    edgefirst_msgs_controller_status_builder_t,
    frame_id
);
builder_stamp_setter!(
    edgefirst_msgs_controller_status_builder_set_reset_stamp,
    edgefirst_msgs_controller_status_builder_t,
    reset_stamp
);
builder_setter!(
    edgefirst_msgs_controller_status_builder_set_stops,
    edgefirst_msgs_controller_status_builder_t,
    stops,
    u32
);
builder_setter!(
    edgefirst_msgs_controller_status_builder_set_slowdowns,
    edgefirst_msgs_controller_status_builder_t,
    slowdowns,
    u32
);
builder_setter!(
    edgefirst_msgs_controller_status_builder_set_waits,
    edgefirst_msgs_controller_status_builder_t,
    waits,
    u32
);
builder_setter!(
    edgefirst_msgs_controller_status_builder_set_blocks,
    edgefirst_msgs_controller_status_builder_t,
    blocks,
    u32
);
builder_setter!(
    edgefirst_msgs_controller_status_builder_set_mode,
    edgefirst_msgs_controller_status_builder_t,
    mode,
    u8
);
builder_setter!(
    edgefirst_msgs_controller_status_builder_set_state,
    edgefirst_msgs_controller_status_builder_t,
    state,
    u8
);
builder_setter!(
    edgefirst_msgs_controller_status_builder_set_owner,
    edgefirst_msgs_controller_status_builder_t,
    owner,
    u8
);
builder_setter!(
    edgefirst_msgs_controller_status_builder_set_robot_mode,
    edgefirst_msgs_controller_status_builder_t,
    robot_mode,
    u8
);
builder_setter!(
    edgefirst_msgs_controller_status_builder_set_verdict,
    edgefirst_msgs_controller_status_builder_t,
    verdict,
    u8
);
builder_setter!(
    edgefirst_msgs_controller_status_builder_set_speed_cap_term,
    edgefirst_msgs_controller_status_builder_t,
    speed_cap_term,
    u8
);
builder_setter!(
    edgefirst_msgs_controller_status_builder_set_speed_cap,
    edgefirst_msgs_controller_status_builder_t,
    speed_cap,
    f32
);
builder_setter!(
    edgefirst_msgs_controller_status_builder_set_free_distance,
    edgefirst_msgs_controller_status_builder_t,
    free_distance,
    f32
);
builder_setter!(
    edgefirst_msgs_controller_status_builder_set_cross_track_error,
    edgefirst_msgs_controller_status_builder_t,
    cross_track_error,
    f32
);
builder_setter!(
    edgefirst_msgs_controller_status_builder_set_goal_distance,
    edgefirst_msgs_controller_status_builder_t,
    goal_distance,
    f32
);
builder_setter!(
    edgefirst_msgs_controller_status_builder_set_target_bearing,
    edgefirst_msgs_controller_status_builder_t,
    target_bearing,
    f32
);
controller_builder_twist_setter!(
    edgefirst_msgs_controller_status_builder_set_requested,
    requested
);
controller_builder_twist_setter!(edgefirst_msgs_controller_status_builder_set_sent, sent);
controller_builder_twist_setter!(
    edgefirst_msgs_controller_status_builder_set_measured,
    measured
);

/// Set the reason descriptor (BORROWED — `reason` and its `label` must remain
/// valid until the next call of this setter, build, encode_into, or free).
/// NULL selects the unset reason.
#[no_mangle]
pub extern "C" fn edgefirst_msgs_controller_status_builder_set_reason(
    b: *mut edgefirst_msgs_controller_status_builder_t,
    reason: *const edgefirst_msgs_reason_elem_t,
) -> i32 {
    if b.is_null() {
        set_errno(EINVAL);
        return -1;
    }
    unsafe {
        (*b).0.reason = reason;
    }
    0
}

/// Configure a core builder from the FFI builder state. A reason descriptor
/// that fails validation sets `errno = EINVAL`.
fn controller_status_builder(
    inner: &ControllerStatusBuilderOwned,
) -> Result<ControllerStatusBuilder<'_>, ()> {
    let reason = unsafe { reason_ptr_to_view(inner.reason) }?;
    let mut bld = ControllerStatus::builder();
    bld.stamp(inner.stamp)
        .frame_id(inner.frame_id.as_str())
        .reset_stamp(inner.reset_stamp)
        .stops(inner.stops)
        .slowdowns(inner.slowdowns)
        .waits(inner.waits)
        .blocks(inner.blocks)
        .mode(inner.mode)
        .state(inner.state)
        .owner(inner.owner)
        .robot_mode(inner.robot_mode)
        .verdict(inner.verdict)
        .speed_cap_term(inner.speed_cap_term)
        .speed_cap(inner.speed_cap)
        .free_distance(inner.free_distance)
        .cross_track_error(inner.cross_track_error)
        .goal_distance(inner.goal_distance)
        .target_bearing(inner.target_bearing)
        .requested(inner.requested)
        .sent(inner.sent)
        .measured(inner.measured)
        .reason(reason);
    Ok(bld)
}

#[no_mangle]
pub extern "C" fn edgefirst_msgs_controller_status_builder_build(
    b: *mut edgefirst_msgs_controller_status_builder_t,
    out_bytes: *mut *mut u8,
    out_len: *mut usize,
) -> i32 {
    if b.is_null() {
        set_errno(EINVAL);
        return -1;
    }
    match controller_status_builder(unsafe { &(*b).0 }) {
        Ok(bld) => map_build(bld.build(), ControllerStatus::into_cdr, out_bytes, out_len),
        Err(()) => -1,
    }
}

#[no_mangle]
pub extern "C" fn edgefirst_msgs_controller_status_builder_encode_into(
    b: *mut edgefirst_msgs_controller_status_builder_t,
    buf: *mut u8,
    cap: usize,
    out_len: *mut usize,
) -> i32 {
    if b.is_null() || buf.is_null() || out_len.is_null() {
        set_errno(EINVAL);
        return -1;
    }
    let dst = unsafe { slice::from_raw_parts_mut(buf, cap) };
    match controller_status_builder(unsafe { &(*b).0 }) {
        Ok(bld) => map_encode_into(bld.encode_into_slice(dst), out_len),
        Err(()) => -1,
    }
}

// ── ControllerStatus in-place setters ───────────────────────────────

macro_rules! controller_in_place_setter {
    ($name:ident, $method:ident, $ty:ty) => {
        in_place_setter!($name, ControllerStatus, $method, (v: $ty), v);
    };
}

macro_rules! controller_in_place_stamp_setter {
    ($name:ident, $method:ident) => {
        in_place_setter!(
            $name,
            ControllerStatus,
            $method,
            (sec: i32, nsec: u32),
            Time::new(sec, nsec)
        );
    };
}

macro_rules! controller_in_place_twist_setter {
    ($name:ident, $method:ident) => {
        in_place_setter!(
            $name,
            ControllerStatus,
            $method,
            (lx: f64, ly: f64, lz: f64, ax: f64, ay: f64, az: f64),
            twist(lx, ly, lz, ax, ay, az)
        );
    };
}

controller_in_place_stamp_setter!(edgefirst_msgs_controller_status_set_stamp, set_stamp);
controller_in_place_stamp_setter!(
    edgefirst_msgs_controller_status_set_reset_stamp,
    set_reset_stamp
);
controller_in_place_setter!(edgefirst_msgs_controller_status_set_stops, set_stops, u32);
controller_in_place_setter!(
    edgefirst_msgs_controller_status_set_slowdowns,
    set_slowdowns,
    u32
);
controller_in_place_setter!(edgefirst_msgs_controller_status_set_waits, set_waits, u32);
controller_in_place_setter!(edgefirst_msgs_controller_status_set_blocks, set_blocks, u32);
controller_in_place_setter!(edgefirst_msgs_controller_status_set_mode, set_mode, u8);
controller_in_place_setter!(edgefirst_msgs_controller_status_set_state, set_state, u8);
controller_in_place_setter!(edgefirst_msgs_controller_status_set_owner, set_owner, u8);
controller_in_place_setter!(
    edgefirst_msgs_controller_status_set_robot_mode,
    set_robot_mode,
    u8
);
controller_in_place_setter!(
    edgefirst_msgs_controller_status_set_verdict,
    set_verdict,
    u8
);
controller_in_place_setter!(
    edgefirst_msgs_controller_status_set_speed_cap_term,
    set_speed_cap_term,
    u8
);
controller_in_place_setter!(
    edgefirst_msgs_controller_status_set_speed_cap,
    set_speed_cap,
    f32
);
controller_in_place_setter!(
    edgefirst_msgs_controller_status_set_free_distance,
    set_free_distance,
    f32
);
controller_in_place_setter!(
    edgefirst_msgs_controller_status_set_cross_track_error,
    set_cross_track_error,
    f32
);
controller_in_place_setter!(
    edgefirst_msgs_controller_status_set_goal_distance,
    set_goal_distance,
    f32
);
controller_in_place_setter!(
    edgefirst_msgs_controller_status_set_target_bearing,
    set_target_bearing,
    f32
);
controller_in_place_twist_setter!(
    edgefirst_msgs_controller_status_set_requested,
    set_requested
);
controller_in_place_twist_setter!(edgefirst_msgs_controller_status_set_sent, set_sent);
controller_in_place_twist_setter!(edgefirst_msgs_controller_status_set_measured, set_measured);
