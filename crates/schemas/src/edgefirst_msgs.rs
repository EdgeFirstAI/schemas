// SPDX-License-Identifier: Apache-2.0
// Copyright © 2025 Au-Zone Technologies. All Rights Reserved.

//! EdgeFirst custom message types for perception pipelines.
//!
//! CdrFixed: `Date`
//!
//! Buffer-backed: `Mask` (`MaskView`), `LocalTime`,
//! `RadarCube`, `RadarInfo`, `Track`, `DetectBox` (`DetectBoxView`),
//! `Detect`, `Model`, `ModelInfo`, `TensorStamped`, `CameraFrame`
//!
//! Experimental (navigation prototype; may change incompatibly):
//! `Reason` (`ReasonView`), `Target` (`TargetView`), `CostmapStatus`,
//! `PlannerStatus`, `ControllerStatus`, `ObstacleTrack`
//! (`ObstacleTrackView`), `ObstacleTrackArray`, `Passage` (`PassageView`),
//! `PassageArray`, `SurfaceGrid`, `LidarInfo`

use crate::builtin_interfaces::{Duration, Time};
use crate::cdr::*;
use crate::geometry_msgs::{Point, Pose, Quaternion, Twist, Vector3};
use crate::nav_msgs::MapMetaData;
use crate::std_msgs::Header;
// `Tensor` and `TensorFields` are brought into scope by the `pub use` near
// the bottom of this block, which also re-exports them for downstream
// consumers; importing them again here would be a duplicate definition.
use crate::tensor::{scan_tensor, TensorOffsets};

/// Define a stamped tensor wrapper: `std_msgs/Header` + `uint64 seq` + `Tensor`.
///
/// `TensorStamped` and `CameraFrame` are byte-identical and exist as separate
/// types only because the schema name is the contract on the topic. They are
/// generated from one definition so they cannot drift apart.
///
/// `seq` is load-bearing beyond drop detection: as a `uint64` it aligns to 8
/// and occupies 8 bytes, leaving the embedded `Tensor` at an offset congruent
/// to 0 mod 8 regardless of `frame_id` length. That is the position-
/// independence invariant. Do not remove it from either message.
macro_rules! stamped_tensor_message {
    ($msg:ident, $builder:ident, $schema:literal, $doc:literal) => {
        #[doc = $doc]
        #[derive(Clone, Debug)]
        pub struct $msg<B> {
            buf: B,
            /// Absolute offset one past the header (start of `seq` alignment).
            o0: usize,
            toff: TensorOffsets,
        }

        impl<B> $msg<B> {
            pub fn map_buffer<C>(self, f: impl FnOnce(B) -> C) -> $msg<C> {
                $msg {
                    buf: f(self.buf),
                    o0: self.o0,
                    toff: self.toff,
                }
            }
        }

        impl<B: AsRef<[u8]>> $msg<B> {
            pub fn from_cdr(buf: B) -> Result<Self, CdrError> {
                let header = Header::<&[u8]>::from_cdr(buf.as_ref())?;
                let o0 = header.end_offset();
                // seq occupies 8 bytes at the next 8-aligned offset; the
                // tensor begins immediately after, hence always 8-aligned.
                let tensor_base = cdr_align(o0, 8) + 8;
                let toff = scan_tensor(buf.as_ref(), tensor_base)?;
                Ok($msg { buf, o0, toff })
            }

            #[inline]
            pub fn stamp(&self) -> Time {
                rd_time(self.buf.as_ref(), CDR_HEADER_SIZE)
            }
            #[inline]
            pub fn frame_id(&self) -> &str {
                rd_string(self.buf.as_ref(), CDR_HEADER_SIZE + 8).0
            }
            #[inline]
            pub fn seq(&self) -> u64 {
                rd_u64(self.buf.as_ref(), cdr_align(self.o0, 8))
            }

            /// Zero-copy view of the embedded tensor. Reuses the offset table
            /// built during `from_cdr` — no rescan, no allocation.
            #[inline]
            pub fn tensor(&self) -> Tensor<&[u8]> {
                Tensor::from_parts(self.buf.as_ref(), self.toff)
            }

            #[inline]
            pub fn as_cdr(&self) -> &[u8] {
                self.buf.as_ref()
            }
            pub fn to_cdr(&self) -> Vec<u8> {
                self.buf.as_ref().to_vec()
            }
        }

        impl<B> $msg<B> {
            /// The backing buffer container itself, not its bytes.
            ///
            /// See `Tensor::buffer` — this exists so a binding can duplicate a
            /// shareable container and hand out a second view over the same
            /// bytes instead of copying them.
            #[inline]
            pub fn buffer(&self) -> &B {
                &self.buf
            }

            /// Absolute buffer position where the embedded tensor begins.
            #[inline]
            pub fn tensor_base(&self) -> usize {
                self.toff.base
            }
        }

        impl<'a> $msg<&'a [u8]> {
            /// Embedded tensor whose views borrow the backing buffer, not
            /// `self`. Same offset table and same zero rescans as
            /// [`tensor`](Self::tensor); only the lifetime differs.
            ///
            /// Needed by any caller that stores the tensor rather than
            /// reading through it — the C FFI handle keeps a materialized
            /// child tensor for its whole life. See `Tensor::planes_borrowed`
            /// for the same rationale one level down.
            #[inline]
            pub fn tensor_borrowed(&self) -> Tensor<&'a [u8]> {
                Tensor::from_parts(self.buf, self.toff)
            }
        }

        impl<B: AsRef<[u8]> + AsMut<[u8]>> $msg<B> {
            pub fn set_stamp(&mut self, t: Time) -> Result<(), CdrError> {
                let b = self.buf.as_mut();
                wr_i32(b, CDR_HEADER_SIZE, t.sec)?;
                wr_u32(b, CDR_HEADER_SIZE + 4, t.nanosec)
            }
            pub fn set_seq(&mut self, v: u64) -> Result<(), CdrError> {
                let pos = cdr_align(self.o0, 8);
                wr_u64(self.buf.as_mut(), pos, v)
            }
        }

        impl crate::schema_registry::SchemaType for $msg<Vec<u8>> {
            const SCHEMA_NAME: &str = $schema;
        }

        #[doc = concat!("Builder for [`", stringify!($msg), "`].")]
        #[derive(Clone, Debug)]
        pub struct $builder<'a> {
            stamp: Time,
            frame_id: std::borrow::Cow<'a, str>,
            seq: u64,
            tensor: TensorFields<'a>,
        }

        impl<'a> Default for $builder<'a> {
            fn default() -> Self {
                Self {
                    stamp: Time { sec: 0, nanosec: 0 },
                    frame_id: std::borrow::Cow::Borrowed(""),
                    seq: 0,
                    tensor: TensorFields::default(),
                }
            }
        }

        impl<'a> $builder<'a> {
            pub fn new() -> Self {
                Self::default()
            }
            pub fn stamp(&mut self, t: Time) -> &mut Self {
                self.stamp = t;
                self
            }
            pub fn frame_id(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
                self.frame_id = s.into();
                self
            }
            pub fn seq(&mut self, v: u64) -> &mut Self {
                self.seq = v;
                self
            }
            pub fn tensor(&mut self, t: &TensorFields<'a>) -> &mut Self {
                self.tensor = t.clone();
                self
            }

            fn size(&self) -> usize {
                let mut s = CdrSizer::new();
                Time::size_cdr(&mut s);
                s.size_string(&self.frame_id);
                s.size_u64(); // seq
                self.tensor.size_into(&mut s);
                s.size()
            }

            fn write_all(&self, buf: &mut [u8]) -> Result<(), CdrError> {
                let mut w = CdrWriter::new(buf)?;
                self.stamp.write_cdr(&mut w);
                w.write_string(&self.frame_id);
                w.write_u64(self.seq);
                self.tensor.write_into(&mut w);
                w.finish()
            }

            pub fn build(&self) -> Result<$msg<Vec<u8>>, CdrError> {
                self.tensor.validate()?;
                let mut buf = vec![0u8; self.size()];
                self.write_all(&mut buf)?;
                $msg::from_cdr(buf)
            }

            pub fn encode_into_vec(&self, buf: &mut Vec<u8>) -> Result<(), CdrError> {
                self.tensor.validate()?;
                buf.resize(self.size(), 0);
                self.write_all(buf)
            }

            pub fn encode_into_slice(&self, buf: &mut [u8]) -> Result<usize, CdrError> {
                self.tensor.validate()?;
                let need = self.size();
                if buf.len() < need {
                    return Err(CdrError::BufferTooShort {
                        need,
                        have: buf.len(),
                    });
                }
                self.write_all(&mut buf[..need])?;
                Ok(need)
            }
        }

        impl $msg<Vec<u8>> {
            pub fn builder<'a>() -> $builder<'a> {
                $builder::new()
            }
        }
    };
}

stamped_tensor_message!(
    TensorStamped,
    TensorStampedBuilder,
    "edgefirst_msgs/msg/TensorStamped",
    "A `Tensor` with a timestamp and frame of reference — the standalone \
     tensor IPC message. Byte-identical in layout to [`CameraFrame`]."
);

stamped_tensor_message!(
    CameraFrame,
    CameraFrameBuilder,
    "edgefirst_msgs/msg/CameraFrame",
    "A camera frame as a stamped `Tensor`. Byte-identical in layout to \
     [`TensorStamped`]; a distinct type because the schema name is the \
     contract on the topic. Replaces the flat 3.x layout and the removed \
     `DmaBuffer`."
);

pub use crate::tensor::Tensor;
/// Re-exported so `edgefirst_msgs::TensorPlaneView` resolves for downstream
/// code that expects every EdgeFirst message type in this module.
pub use crate::tensor::{TensorBuilder, TensorFields, TensorPlaneIter, TensorPlaneView};

// ── CdrFixed types ──────────────────────────────────────────────────

#[derive(PartialEq, Clone, Copy, Debug)]
pub struct Date {
    pub year: u16,
    pub month: u8,
    pub day: u8,
}

impl CdrFixed for Date {
    const CDR_SIZE: usize = 4; // u16(2) + u8(1) + u8(1)
    fn read_cdr(cursor: &mut CdrCursor<'_>) -> Result<Self, CdrError> {
        Ok(Date {
            year: cursor.read_u16()?,
            month: cursor.read_u8()?,
            day: cursor.read_u8()?,
        })
    }
    fn write_cdr(&self, writer: &mut CdrWriter<'_>) {
        writer.write_u16(self.year);
        writer.write_u8(self.month);
        writer.write_u8(self.day);
    }
    fn size_cdr(sizer: &mut CdrSizer) {
        sizer.size_u16();
        sizer.size_u8();
        sizer.size_u8();
    }
}

// ── Constants ───────────────────────────────────────────────────────

pub mod radar_cube_dimension {
    pub const UNDEFINED: u8 = 0;
    pub const RANGE: u8 = 1;
    pub const DOPPLER: u8 = 2;
    pub const AZIMUTH: u8 = 3;
    pub const ELEVATION: u8 = 4;
    pub const RXCHANNEL: u8 = 5;
    pub const SEQUENCE: u8 = 6;
}

/// Constants for `edgefirst_msgs/msg/ModelInfo`.
///
/// `input_dtype` / `output_dtype` carry the HAL tensor dtype codes
/// (`edgefirst_tensor_abi::EfDtype`, `EF_DTYPE_*` in `edgefirst/tensor.h`).
/// The `DTYPE_*` constants mirror that enum name for name; a test in this
/// crate fails if any value drifts from the HAL declaration.
///
/// The un-prefixed constants (`RAW`, `INT8`, …, `STRING`) are the older
/// ModelInfo-private numbering still carried by `input_type` /
/// `output_type`. They are deprecated and kept only so messages recorded
/// before `input_dtype` / `output_dtype` existed stay decodable.
pub mod model_info {
    pub const DTYPE_U8: u8 = 0;
    pub const DTYPE_I8: u8 = 1;
    pub const DTYPE_U16: u8 = 2;
    pub const DTYPE_I16: u8 = 3;
    pub const DTYPE_U32: u8 = 4;
    pub const DTYPE_I32: u8 = 5;
    pub const DTYPE_U64: u8 = 6;
    pub const DTYPE_I64: u8 = 7;
    pub const DTYPE_F16: u8 = 8;
    pub const DTYPE_F32: u8 = 9;
    pub const DTYPE_F64: u8 = 10;
    /// No HAL dtype applies: the dtype was not reported, or the legacy
    /// field said `RAW` or `STRING`. HAL `DType` has no such code, so this
    /// value sits outside the HAL range and is never a valid `EfDtype`.
    pub const DTYPE_UNKNOWN: u8 = 255;

    #[deprecated(note = "use DTYPE_UNKNOWN with input_dtype/output_dtype")]
    pub const RAW: u8 = 0;
    #[deprecated(note = "use DTYPE_I8 with input_dtype/output_dtype")]
    pub const INT8: u8 = 1;
    #[deprecated(note = "use DTYPE_U8 with input_dtype/output_dtype")]
    pub const UINT8: u8 = 2;
    #[deprecated(note = "use DTYPE_I16 with input_dtype/output_dtype")]
    pub const INT16: u8 = 3;
    #[deprecated(note = "use DTYPE_U16 with input_dtype/output_dtype")]
    pub const UINT16: u8 = 4;
    #[deprecated(note = "use DTYPE_F16 with input_dtype/output_dtype")]
    pub const FLOAT16: u8 = 5;
    #[deprecated(note = "use DTYPE_I32 with input_dtype/output_dtype")]
    pub const INT32: u8 = 6;
    #[deprecated(note = "use DTYPE_U32 with input_dtype/output_dtype")]
    pub const UINT32: u8 = 7;
    #[deprecated(note = "use DTYPE_F32 with input_dtype/output_dtype")]
    pub const FLOAT32: u8 = 8;
    #[deprecated(note = "use DTYPE_I64 with input_dtype/output_dtype")]
    pub const INT64: u8 = 9;
    #[deprecated(note = "use DTYPE_U64 with input_dtype/output_dtype")]
    pub const UINT64: u8 = 10;
    #[deprecated(note = "use DTYPE_F64 with input_dtype/output_dtype")]
    pub const FLOAT64: u8 = 11;
    #[deprecated(note = "use DTYPE_UNKNOWN with input_dtype/output_dtype")]
    pub const STRING: u8 = 12;

    /// Translate a legacy `input_type` / `output_type` value to its HAL
    /// dtype code. `RAW`, `STRING` and unrecognised values map to
    /// [`DTYPE_UNKNOWN`].
    #[allow(deprecated)]
    pub const fn dtype_from_legacy(legacy: u8) -> u8 {
        match legacy {
            INT8 => DTYPE_I8,
            UINT8 => DTYPE_U8,
            INT16 => DTYPE_I16,
            UINT16 => DTYPE_U16,
            FLOAT16 => DTYPE_F16,
            INT32 => DTYPE_I32,
            UINT32 => DTYPE_U32,
            FLOAT32 => DTYPE_F32,
            INT64 => DTYPE_I64,
            UINT64 => DTYPE_U64,
            FLOAT64 => DTYPE_F64,
            _ => DTYPE_UNKNOWN,
        }
    }

    /// Translate a HAL dtype code to the legacy `input_type` /
    /// `output_type` value written alongside it for older readers.
    /// [`DTYPE_UNKNOWN`] and unrecognised codes map to `RAW`.
    #[allow(deprecated)]
    pub const fn legacy_from_dtype(dtype: u8) -> u8 {
        match dtype {
            DTYPE_I8 => INT8,
            DTYPE_U8 => UINT8,
            DTYPE_I16 => INT16,
            DTYPE_U16 => UINT16,
            DTYPE_F16 => FLOAT16,
            DTYPE_I32 => INT32,
            DTYPE_U32 => UINT32,
            DTYPE_F32 => FLOAT32,
            DTYPE_I64 => INT64,
            DTYPE_U64 => UINT64,
            DTYPE_F64 => FLOAT64,
            _ => RAW,
        }
    }
}

// ── Buffer-backed types ─────────────────────────────────────────────

// ── Mask<B> — edgefirst_msgs/msg/Mask ───────────────────────────────
//
// CDR layout:
//   4: height (u32), width (u32), length (u32)
//  16: encoding (string) → offsets[0]
//   ~: mask (byte seq) → offsets[1]
//   ~: boxed (bool)

pub struct Mask<B> {
    buf: B,
    offsets: [usize; 2],
}

impl<B> Mask<B> {
    /// Convert the buffer type without re-parsing the offset table.
    #[inline]
    pub fn map_buffer<C>(self, f: impl FnOnce(B) -> C) -> Mask<C> {
        Mask {
            buf: f(self.buf),
            offsets: self.offsets,
        }
    }
}

impl<B: AsRef<[u8]>> Mask<B> {
    pub fn from_cdr(buf: B) -> Result<Self, CdrError> {
        let mut c = CdrCursor::new(buf.as_ref())?;
        let _ = c.read_u32()?; // height
        let _ = c.read_u32()?; // width
        let _ = c.read_u32()?; // length
        let _ = c.read_string()?; // encoding
        let o0 = c.offset();
        let _ = c.read_bytes()?; // mask
        let o1 = c.offset();
        let _ = c.read_bool()?; // boxed
        Ok(Mask {
            offsets: [o0, o1],
            buf,
        })
    }

    #[inline]
    pub fn height(&self) -> u32 {
        rd_u32(self.buf.as_ref(), CDR_HEADER_SIZE)
    }

    #[inline]
    pub fn width(&self) -> u32 {
        rd_u32(self.buf.as_ref(), CDR_HEADER_SIZE + 4)
    }

    #[inline]
    pub fn length(&self) -> u32 {
        rd_u32(self.buf.as_ref(), CDR_HEADER_SIZE + 8)
    }

    #[inline]
    pub fn encoding(&self) -> &str {
        rd_string(self.buf.as_ref(), CDR_HEADER_SIZE + 12).0
    }

    #[inline]
    pub fn mask_data(&self) -> &[u8] {
        rd_bytes(self.buf.as_ref(), self.offsets[0]).0
    }

    #[inline]
    pub fn boxed(&self) -> bool {
        rd_bool(self.buf.as_ref(), self.offsets[1])
    }

    #[inline]
    pub fn as_cdr(&self) -> &[u8] {
        self.buf.as_ref()
    }

    #[inline]
    pub fn cdr_size(&self) -> usize {
        self.buf.as_ref().len()
    }

    pub fn to_cdr(&self) -> Vec<u8> {
        self.buf.as_ref().to_vec()
    }
}

impl Mask<Vec<u8>> {
    pub fn into_cdr(self) -> Vec<u8> {
        self.buf
    }

    /// Start a new `MaskBuilder` with zero-valued defaults.
    pub fn builder<'a>() -> MaskBuilder<'a> {
        MaskBuilder::new()
    }
}

// ── MaskBuilder<'a> ─────────────────────────────────────────────────

/// Builder for `Mask<Vec<u8>>` with buffer-reuse finalizers.
///
/// `encoding` is `Cow<'a, str>` so string literals borrow and owned strings
/// move in; `mask` borrows from caller memory. All borrows must remain valid
/// until `build()`, `encode_into_vec()`, or `encode_into_slice()` is called.
pub struct MaskBuilder<'a> {
    height: u32,
    width: u32,
    length: u32,
    encoding: std::borrow::Cow<'a, str>,
    mask: &'a [u8],
    boxed: bool,
}

impl<'a> Default for MaskBuilder<'a> {
    fn default() -> Self {
        Self {
            height: 0,
            width: 0,
            length: 0,
            encoding: std::borrow::Cow::Borrowed(""),
            mask: &[],
            boxed: false,
        }
    }
}

impl<'a> MaskBuilder<'a> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn height(&mut self, v: u32) -> &mut Self {
        self.height = v;
        self
    }
    pub fn width(&mut self, v: u32) -> &mut Self {
        self.width = v;
        self
    }
    pub fn length(&mut self, v: u32) -> &mut Self {
        self.length = v;
        self
    }
    pub fn encoding(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.encoding = s.into();
        self
    }
    pub fn mask(&mut self, m: &'a [u8]) -> &mut Self {
        self.mask = m;
        self
    }
    pub fn boxed(&mut self, v: bool) -> &mut Self {
        self.boxed = v;
        self
    }

    fn size(&self) -> usize {
        let mut s = CdrSizer::new();
        s.size_u32(); // height
        s.size_u32(); // width
        s.size_u32(); // length
        s.size_string(&self.encoding);
        s.size_bytes(self.mask.len());
        s.size_bool();
        s.size()
    }

    fn write_into(&self, buf: &mut [u8]) -> Result<(), CdrError> {
        let mut w = CdrWriter::new(buf)?;
        w.write_u32(self.height);
        w.write_u32(self.width);
        w.write_u32(self.length);
        w.write_string(&self.encoding);
        w.write_bytes(self.mask);
        w.write_bool(self.boxed);
        w.finish()
    }

    pub fn build(&self) -> Result<Mask<Vec<u8>>, CdrError> {
        let mut buf = vec![0u8; self.size()];
        self.write_into(&mut buf)?;
        Mask::from_cdr(buf)
    }

    pub fn encode_into_vec(&self, buf: &mut Vec<u8>) -> Result<(), CdrError> {
        buf.resize(self.size(), 0);
        self.write_into(buf)
    }

    pub fn encode_into_slice(&self, buf: &mut [u8]) -> Result<usize, CdrError> {
        let need = self.size();
        if buf.len() < need {
            return Err(CdrError::BufferTooShort {
                need,
                have: buf.len(),
            });
        }
        self.write_into(&mut buf[..need])?;
        Ok(need)
    }
}

impl Mask<&'static [u8]> {
    /// Parse a standalone Mask CDR buffer and return a `'static`-lifetimed view.
    ///
    /// This is an FFI-oriented helper. Unlike the field-by-field copy path via
    /// `Mask::from_cdr(...)` followed by accessor methods, the returned
    /// `MaskView<'static>` borrows directly from the input buffer with the
    /// buffer's native `'static` lifetime — no `mem::transmute` is required at
    /// the FFI layer to widen method-returned references whose lifetimes are
    /// tied to a temporary `&self`.
    ///
    /// The parse is a single pass: `scan_mask_element` consumes the fields
    /// and produces the view directly, so there is no double-validation cost.
    pub fn from_cdr_as_view(buf: &'static [u8]) -> Result<MaskView<'static>, CdrError> {
        let mut c = CdrCursor::new(buf)?;
        scan_mask_element(&mut c)
    }
}

impl<B: AsRef<[u8]> + AsMut<[u8]>> Mask<B> {
    pub fn set_height(&mut self, h: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), CDR_HEADER_SIZE, h)
    }

    pub fn set_width(&mut self, w: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), CDR_HEADER_SIZE + 4, w)
    }

    pub fn set_length(&mut self, l: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), CDR_HEADER_SIZE + 8, l)
    }

    pub fn set_boxed(&mut self, v: bool) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), self.offsets[1], v as u8)
    }
}

/// Zero-copy view of a Mask element within a CDR sequence.
#[derive(Copy, Clone, Debug)]
pub struct MaskView<'a> {
    pub height: u32,
    pub width: u32,
    pub length: u32,
    pub encoding: &'a str,
    pub mask: &'a [u8],
    pub boxed: bool,
}

pub(crate) fn scan_mask_element<'a>(c: &mut CdrCursor<'a>) -> Result<MaskView<'a>, CdrError> {
    let height = c.read_u32()?;
    let width = c.read_u32()?;
    let length = c.read_u32()?;
    let encoding = c.read_string()?;
    let mask = c.read_bytes()?;
    let boxed = c.read_bool()?;
    Ok(MaskView {
        height,
        width,
        length,
        encoding,
        mask,
        boxed,
    })
}

pub(crate) fn write_mask_element(w: &mut CdrWriter<'_>, m: &MaskView<'_>) {
    w.write_u32(m.height);
    w.write_u32(m.width);
    w.write_u32(m.length);
    w.write_string(m.encoding);
    w.write_bytes(m.mask);
    w.write_bool(m.boxed);
}

pub(crate) fn size_mask_element(s: &mut CdrSizer, encoding: &str, mask_len: usize) {
    s.size_u32();
    s.size_u32();
    s.size_u32();
    s.size_string(encoding);
    s.size_bytes(mask_len);
    s.size_bool();
}

// ── LocalTime<B> — edgefirst_msgs/msg/LocalTime ────────────────────
//
// CDR layout: Header → offsets[0], then:
//   Date(4) + pad(2) + Time(8) + timezone(i16) = fixed payload

pub struct LocalTime<B> {
    buf: B,
    offsets: [usize; 1],
}

impl<B> LocalTime<B> {
    /// Convert the buffer type without re-parsing the offset table.
    #[inline]
    pub fn map_buffer<C>(self, f: impl FnOnce(B) -> C) -> LocalTime<C> {
        LocalTime {
            buf: f(self.buf),
            offsets: self.offsets,
        }
    }
}

impl<B: AsRef<[u8]>> LocalTime<B> {
    pub fn from_cdr(buf: B) -> Result<Self, CdrError> {
        let header = Header::<&[u8]>::from_cdr(buf.as_ref())?;
        let o0 = header.end_offset();
        let mut c = CdrCursor::resume(buf.as_ref(), o0);
        Date::read_cdr(&mut c)?;
        Time::read_cdr(&mut c)?;
        c.read_i16()?; // timezone
        Ok(LocalTime { offsets: [o0], buf })
    }

    /// Returns a `Header` view (re-parses CDR prefix; prefer `stamp()`/`frame_id()`).
    pub fn header(&self) -> Header<&[u8]> {
        Header::from_cdr(self.buf.as_ref()).expect("header bytes validated during from_cdr")
    }

    #[inline]
    pub fn stamp(&self) -> Time {
        rd_time(self.buf.as_ref(), CDR_HEADER_SIZE)
    }

    #[inline]
    pub fn frame_id(&self) -> &str {
        rd_string(self.buf.as_ref(), CDR_HEADER_SIZE + 8).0
    }

    pub fn date(&self) -> Date {
        let mut c = CdrCursor::resume(self.buf.as_ref(), self.offsets[0]);
        Date::read_cdr(&mut c).expect("date field validated during from_cdr")
    }

    pub fn time(&self) -> Time {
        let mut c = CdrCursor::resume(self.buf.as_ref(), self.offsets[0]);
        Date::read_cdr(&mut c).expect("date field validated during from_cdr");
        Time::read_cdr(&mut c).expect("time field validated during from_cdr")
    }

    pub fn timezone(&self) -> i16 {
        let mut c = CdrCursor::resume(self.buf.as_ref(), self.offsets[0]);
        Date::read_cdr(&mut c).expect("date field validated during from_cdr");
        Time::read_cdr(&mut c).expect("time field validated during from_cdr");
        c.read_i16()
            .expect("timezone field validated during from_cdr")
    }

    #[inline]
    pub fn as_cdr(&self) -> &[u8] {
        self.buf.as_ref()
    }

    pub fn to_cdr(&self) -> Vec<u8> {
        self.buf.as_ref().to_vec()
    }
}

impl LocalTime<Vec<u8>> {
    pub fn into_cdr(self) -> Vec<u8> {
        self.buf
    }

    /// Start a new `LocalTimeBuilder` with zero-valued defaults.
    pub fn builder<'a>() -> LocalTimeBuilder<'a> {
        LocalTimeBuilder::new()
    }
}

// ── LocalTimeBuilder<'a> ────────────────────────────────────────────

/// Builder for `LocalTime<Vec<u8>>` with buffer-reuse finalizers.
pub struct LocalTimeBuilder<'a> {
    stamp: Time,
    frame_id: std::borrow::Cow<'a, str>,
    date: Date,
    time: Time,
    timezone: i16,
}

impl<'a> Default for LocalTimeBuilder<'a> {
    fn default() -> Self {
        Self {
            stamp: Time { sec: 0, nanosec: 0 },
            frame_id: std::borrow::Cow::Borrowed(""),
            date: Date {
                year: 0,
                month: 0,
                day: 0,
            },
            time: Time { sec: 0, nanosec: 0 },
            timezone: 0,
        }
    }
}

impl<'a> LocalTimeBuilder<'a> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn stamp(&mut self, t: Time) -> &mut Self {
        self.stamp = t;
        self
    }
    pub fn frame_id(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.frame_id = s.into();
        self
    }
    pub fn date(&mut self, d: Date) -> &mut Self {
        self.date = d;
        self
    }
    pub fn time(&mut self, t: Time) -> &mut Self {
        self.time = t;
        self
    }
    pub fn timezone(&mut self, v: i16) -> &mut Self {
        self.timezone = v;
        self
    }

    fn size(&self) -> usize {
        let mut s = CdrSizer::new();
        Time::size_cdr(&mut s);
        s.size_string(&self.frame_id);
        Date::size_cdr(&mut s);
        Time::size_cdr(&mut s);
        s.size_i16();
        s.size()
    }

    fn write_into(&self, buf: &mut [u8]) -> Result<(), CdrError> {
        let mut w = CdrWriter::new(buf)?;
        self.stamp.write_cdr(&mut w);
        w.write_string(&self.frame_id);
        self.date.write_cdr(&mut w);
        self.time.write_cdr(&mut w);
        w.write_i16(self.timezone);
        w.finish()
    }

    pub fn build(&self) -> Result<LocalTime<Vec<u8>>, CdrError> {
        let mut buf = vec![0u8; self.size()];
        self.write_into(&mut buf)?;
        LocalTime::from_cdr(buf)
    }

    pub fn encode_into_vec(&self, buf: &mut Vec<u8>) -> Result<(), CdrError> {
        buf.resize(self.size(), 0);
        self.write_into(buf)
    }

    pub fn encode_into_slice(&self, buf: &mut [u8]) -> Result<usize, CdrError> {
        let need = self.size();
        if buf.len() < need {
            return Err(CdrError::BufferTooShort {
                need,
                have: buf.len(),
            });
        }
        self.write_into(&mut buf[..need])?;
        Ok(need)
    }
}

impl<B: AsRef<[u8]> + AsMut<[u8]>> LocalTime<B> {
    pub fn set_stamp(&mut self, t: Time) -> Result<(), CdrError> {
        let b = self.buf.as_mut();
        wr_i32(b, CDR_HEADER_SIZE, t.sec)?;
        wr_u32(b, CDR_HEADER_SIZE + 4, t.nanosec)
    }

    pub fn set_date(&mut self, d: Date) -> Result<(), CdrError> {
        let b = self.buf.as_mut();
        // Date starts with u16 year — align(2) from offsets[0].
        let p = cdr_align(self.offsets[0], 2);
        wr_u16(b, p, d.year)?;
        wr_u8(b, p + 2, d.month)?;
        wr_u8(b, p + 3, d.day)
    }

    pub fn set_time(&mut self, t: Time) -> Result<(), CdrError> {
        let b = self.buf.as_mut();
        // Date is 4 bytes at 2-aligned position; Time starts with i32
        // and needs 4-alignment — this may require padding after Date.
        let date_start = cdr_align(self.offsets[0], 2);
        let time_start = cdr_align(date_start + 4, 4);
        wr_i32(b, time_start, t.sec)?;
        wr_u32(b, time_start + 4, t.nanosec)
    }

    pub fn set_timezone(&mut self, v: i16) -> Result<(), CdrError> {
        // timezone is i16 after Time (8 bytes, 4-aligned) — needs 2-align.
        let date_start = cdr_align(self.offsets[0], 2);
        let time_start = cdr_align(date_start + 4, 4);
        let tz_pos = cdr_align(time_start + 8, 2);
        wr_i16(self.buf.as_mut(), tz_pos, v)
    }
}

// ── RadarCube<B> — edgefirst_msgs/msg/RadarCube ─────────────────────
//
// CDR layout: Header → offsets[0],
//   timestamp(u64), layout(Vec<u8>) → offsets[1],
//   shape(Vec<u16>) → offsets[2], scales(Vec<f32>) → offsets[3],
//   cube(Vec<i16>) → offsets[4], is_complex(bool)

pub struct RadarCube<B> {
    buf: B,
    offsets: [usize; 5],
}

impl<B> RadarCube<B> {
    /// Convert the buffer type without re-parsing the offset table.
    #[inline]
    pub fn map_buffer<C>(self, f: impl FnOnce(B) -> C) -> RadarCube<C> {
        RadarCube {
            buf: f(self.buf),
            offsets: self.offsets,
        }
    }
}

impl<B: AsRef<[u8]>> RadarCube<B> {
    pub fn from_cdr(buf: B) -> Result<Self, CdrError> {
        let header = Header::<&[u8]>::from_cdr(buf.as_ref())?;
        let o0 = header.end_offset();
        let mut c = CdrCursor::resume(buf.as_ref(), o0);
        c.read_u64()?; // timestamp
        let layout_count = c.read_u32()? as usize;
        c.skip(layout_count)?;
        let o1 = c.offset();
        let shape_count = c.read_u32()? as usize;
        c.skip_seq_2(shape_count)?;
        let o2 = c.offset();
        let scales_count = c.read_u32()? as usize;
        c.skip_seq_4(scales_count)?;
        let o3 = c.offset();
        let cube_count = c.read_u32()? as usize;
        c.skip_seq_2(cube_count)?;
        let o4 = c.offset();
        c.read_bool()?;
        Ok(RadarCube {
            offsets: [o0, o1, o2, o3, o4],
            buf,
        })
    }

    #[inline]
    /// Returns a `Header` view by re-parsing the CDR buffer prefix.
    /// Prefer `stamp()` / `frame_id()` for direct O(1) field access.
    pub fn header(&self) -> Header<&[u8]> {
        Header::from_cdr(self.buf.as_ref()).expect("header bytes validated during from_cdr")
    }
    #[inline]
    pub fn stamp(&self) -> Time {
        rd_time(self.buf.as_ref(), CDR_HEADER_SIZE)
    }
    #[inline]
    pub fn frame_id(&self) -> &str {
        rd_string(self.buf.as_ref(), CDR_HEADER_SIZE + 8).0
    }

    pub fn timestamp(&self) -> u64 {
        let p = cdr_align(self.offsets[0], 8);
        rd_u64(self.buf.as_ref(), p)
    }

    pub fn layout(&self) -> &[u8] {
        let b = self.buf.as_ref();
        let p = align(cdr_align(self.offsets[0], 8) + 8, 4);
        let count = rd_u32(b, p) as usize;
        &b[p + 4..p + 4 + count]
    }

    pub fn shape(&self) -> &[u16] {
        let b = self.buf.as_ref();
        let p = align(self.offsets[1], 4);
        let count = rd_u32(b, p) as usize;
        rd_slice_u16(b, align(p + 4, 2), count)
    }

    pub fn scales(&self) -> &[f32] {
        let b = self.buf.as_ref();
        let p = align(self.offsets[2], 4);
        let count = rd_u32(b, p) as usize;
        rd_slice_f32(b, align(p + 4, 4), count)
    }

    /// Zero-copy view of the radar cube data as `&[i16]`.
    pub fn cube(&self) -> &[i16] {
        let b = self.buf.as_ref();
        let p = align(self.offsets[3], 4);
        let count = rd_u32(b, p) as usize;
        rd_slice_i16(b, align(p + 4, 2), count)
    }

    pub fn cube_raw(&self) -> &[u8] {
        let b = self.buf.as_ref();
        let p = align(self.offsets[3], 4);
        let count = rd_u32(b, p) as usize;
        &b[p + 4..p + 4 + count * 2]
    }

    pub fn cube_len(&self) -> u32 {
        rd_u32(self.buf.as_ref(), align(self.offsets[3], 4))
    }

    pub fn is_complex(&self) -> bool {
        rd_bool(self.buf.as_ref(), self.offsets[4])
    }

    #[inline]
    pub fn as_cdr(&self) -> &[u8] {
        self.buf.as_ref()
    }
    pub fn to_cdr(&self) -> Vec<u8> {
        self.buf.as_ref().to_vec()
    }
}

impl RadarCube<Vec<u8>> {
    pub fn into_cdr(self) -> Vec<u8> {
        self.buf
    }

    /// Start a new `RadarCubeBuilder` with zero-valued defaults.
    pub fn builder<'a>() -> RadarCubeBuilder<'a> {
        RadarCubeBuilder::new()
    }
}

// ── RadarCubeBuilder<'a> ────────────────────────────────────────────

/// Builder for `RadarCube<Vec<u8>>` with buffer-reuse finalizers.
///
/// The variable-length arrays (`layout`, `shape`, `scales`, `cube`) are
/// borrowed from caller memory. All borrows must remain valid until
/// `build()`, `encode_into_vec()`, or `encode_into_slice()` is called.
pub struct RadarCubeBuilder<'a> {
    stamp: Time,
    frame_id: std::borrow::Cow<'a, str>,
    timestamp: u64,
    layout: &'a [u8],
    shape: &'a [u16],
    scales: &'a [f32],
    cube: &'a [i16],
    is_complex: bool,
}

impl<'a> Default for RadarCubeBuilder<'a> {
    fn default() -> Self {
        Self {
            stamp: Time { sec: 0, nanosec: 0 },
            frame_id: std::borrow::Cow::Borrowed(""),
            timestamp: 0,
            layout: &[],
            shape: &[],
            scales: &[],
            cube: &[],
            is_complex: false,
        }
    }
}

impl<'a> RadarCubeBuilder<'a> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn stamp(&mut self, t: Time) -> &mut Self {
        self.stamp = t;
        self
    }
    pub fn frame_id(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.frame_id = s.into();
        self
    }
    pub fn timestamp(&mut self, v: u64) -> &mut Self {
        self.timestamp = v;
        self
    }
    pub fn layout(&mut self, v: &'a [u8]) -> &mut Self {
        self.layout = v;
        self
    }
    pub fn shape(&mut self, v: &'a [u16]) -> &mut Self {
        self.shape = v;
        self
    }
    pub fn scales(&mut self, v: &'a [f32]) -> &mut Self {
        self.scales = v;
        self
    }
    pub fn cube(&mut self, v: &'a [i16]) -> &mut Self {
        self.cube = v;
        self
    }
    pub fn is_complex(&mut self, v: bool) -> &mut Self {
        self.is_complex = v;
        self
    }

    fn size(&self) -> usize {
        let mut s = CdrSizer::new();
        Time::size_cdr(&mut s);
        s.size_string(&self.frame_id);
        s.size_u64();
        s.size_bytes(self.layout.len());
        s.size_u32();
        s.size_seq_2(self.shape.len());
        s.size_u32();
        s.size_seq_4(self.scales.len());
        s.size_u32();
        s.size_seq_2(self.cube.len());
        s.size_bool();
        s.size()
    }

    fn write_into(&self, buf: &mut [u8]) -> Result<(), CdrError> {
        let mut w = CdrWriter::new(buf)?;
        self.stamp.write_cdr(&mut w);
        w.write_string(&self.frame_id);
        w.write_u64(self.timestamp);
        w.write_bytes(self.layout);
        w.write_u32(self.shape.len() as u32);
        w.write_slice_u16(self.shape);
        w.write_u32(self.scales.len() as u32);
        w.write_slice_f32(self.scales);
        w.write_u32(self.cube.len() as u32);
        w.write_slice_i16(self.cube);
        w.write_bool(self.is_complex);
        w.finish()
    }

    pub fn build(&self) -> Result<RadarCube<Vec<u8>>, CdrError> {
        let mut buf = vec![0u8; self.size()];
        self.write_into(&mut buf)?;
        RadarCube::from_cdr(buf)
    }

    pub fn encode_into_vec(&self, buf: &mut Vec<u8>) -> Result<(), CdrError> {
        buf.resize(self.size(), 0);
        self.write_into(buf)
    }

    pub fn encode_into_slice(&self, buf: &mut [u8]) -> Result<usize, CdrError> {
        let need = self.size();
        if buf.len() < need {
            return Err(CdrError::BufferTooShort {
                need,
                have: buf.len(),
            });
        }
        self.write_into(&mut buf[..need])?;
        Ok(need)
    }
}

impl<B: AsRef<[u8]> + AsMut<[u8]>> RadarCube<B> {
    pub fn set_stamp(&mut self, t: Time) -> Result<(), CdrError> {
        let b = self.buf.as_mut();
        wr_i32(b, CDR_HEADER_SIZE, t.sec)?;
        wr_u32(b, CDR_HEADER_SIZE + 4, t.nanosec)
    }

    pub fn set_timestamp(&mut self, v: u64) -> Result<(), CdrError> {
        let p = cdr_align(self.offsets[0], 8);
        wr_u64(self.buf.as_mut(), p, v)
    }

    pub fn set_is_complex(&mut self, v: bool) -> Result<(), CdrError> {
        wr_bool(self.buf.as_mut(), self.offsets[4], v)
    }
}

// ── RadarInfo<B> — edgefirst_msgs/msg/RadarInfo ─────────────────────
//
// CDR layout: Header → offsets[0],
//   center_frequency → offsets[1], frequency_sweep → offsets[2],
//   range_toggle → offsets[3], detection_sensitivity → offsets[4],
//   cube(bool)

pub struct RadarInfo<B> {
    buf: B,
    offsets: [usize; 5],
}

impl<B> RadarInfo<B> {
    /// Convert the buffer type without re-parsing the offset table.
    #[inline]
    pub fn map_buffer<C>(self, f: impl FnOnce(B) -> C) -> RadarInfo<C> {
        RadarInfo {
            buf: f(self.buf),
            offsets: self.offsets,
        }
    }
}

impl<B: AsRef<[u8]>> RadarInfo<B> {
    pub fn from_cdr(buf: B) -> Result<Self, CdrError> {
        let header = Header::<&[u8]>::from_cdr(buf.as_ref())?;
        let o0 = header.end_offset();
        let mut c = CdrCursor::resume(buf.as_ref(), o0);
        let _ = c.read_string()?;
        let o1 = c.offset();
        let _ = c.read_string()?;
        let o2 = c.offset();
        let _ = c.read_string()?;
        let o3 = c.offset();
        let _ = c.read_string()?;
        let o4 = c.offset();
        c.read_bool()?;
        Ok(RadarInfo {
            offsets: [o0, o1, o2, o3, o4],
            buf,
        })
    }

    #[inline]
    /// Returns a `Header` view by re-parsing the CDR buffer prefix.
    /// Prefer `stamp()` / `frame_id()` for direct O(1) field access.
    pub fn header(&self) -> Header<&[u8]> {
        Header::from_cdr(self.buf.as_ref()).expect("header bytes validated during from_cdr")
    }
    #[inline]
    pub fn stamp(&self) -> Time {
        rd_time(self.buf.as_ref(), CDR_HEADER_SIZE)
    }
    #[inline]
    pub fn frame_id(&self) -> &str {
        rd_string(self.buf.as_ref(), CDR_HEADER_SIZE + 8).0
    }
    #[inline]
    pub fn center_frequency(&self) -> &str {
        rd_string(self.buf.as_ref(), self.offsets[0]).0
    }
    #[inline]
    pub fn frequency_sweep(&self) -> &str {
        rd_string(self.buf.as_ref(), self.offsets[1]).0
    }
    #[inline]
    pub fn range_toggle(&self) -> &str {
        rd_string(self.buf.as_ref(), self.offsets[2]).0
    }
    #[inline]
    pub fn detection_sensitivity(&self) -> &str {
        rd_string(self.buf.as_ref(), self.offsets[3]).0
    }
    #[inline]
    pub fn cube(&self) -> bool {
        rd_bool(self.buf.as_ref(), self.offsets[4])
    }

    #[inline]
    pub fn as_cdr(&self) -> &[u8] {
        self.buf.as_ref()
    }
    pub fn to_cdr(&self) -> Vec<u8> {
        self.buf.as_ref().to_vec()
    }
}

impl RadarInfo<Vec<u8>> {
    pub fn into_cdr(self) -> Vec<u8> {
        self.buf
    }

    /// Start a new `RadarInfoBuilder` with zero-valued defaults.
    pub fn builder<'a>() -> RadarInfoBuilder<'a> {
        RadarInfoBuilder::new()
    }
}

// ── RadarInfoBuilder<'a> ────────────────────────────────────────────

/// Builder for `RadarInfo<Vec<u8>>` with buffer-reuse finalizers.
pub struct RadarInfoBuilder<'a> {
    stamp: Time,
    frame_id: std::borrow::Cow<'a, str>,
    center_frequency: std::borrow::Cow<'a, str>,
    frequency_sweep: std::borrow::Cow<'a, str>,
    range_toggle: std::borrow::Cow<'a, str>,
    detection_sensitivity: std::borrow::Cow<'a, str>,
    cube: bool,
}

impl<'a> Default for RadarInfoBuilder<'a> {
    fn default() -> Self {
        Self {
            stamp: Time { sec: 0, nanosec: 0 },
            frame_id: std::borrow::Cow::Borrowed(""),
            center_frequency: std::borrow::Cow::Borrowed(""),
            frequency_sweep: std::borrow::Cow::Borrowed(""),
            range_toggle: std::borrow::Cow::Borrowed(""),
            detection_sensitivity: std::borrow::Cow::Borrowed(""),
            cube: false,
        }
    }
}

impl<'a> RadarInfoBuilder<'a> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn stamp(&mut self, t: Time) -> &mut Self {
        self.stamp = t;
        self
    }
    pub fn frame_id(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.frame_id = s.into();
        self
    }
    pub fn center_frequency(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.center_frequency = s.into();
        self
    }
    pub fn frequency_sweep(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.frequency_sweep = s.into();
        self
    }
    pub fn range_toggle(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.range_toggle = s.into();
        self
    }
    pub fn detection_sensitivity(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.detection_sensitivity = s.into();
        self
    }
    pub fn cube(&mut self, v: bool) -> &mut Self {
        self.cube = v;
        self
    }

    fn size(&self) -> usize {
        let mut s = CdrSizer::new();
        Time::size_cdr(&mut s);
        s.size_string(&self.frame_id);
        s.size_string(&self.center_frequency);
        s.size_string(&self.frequency_sweep);
        s.size_string(&self.range_toggle);
        s.size_string(&self.detection_sensitivity);
        s.size_bool();
        s.size()
    }

    fn write_into(&self, buf: &mut [u8]) -> Result<(), CdrError> {
        let mut w = CdrWriter::new(buf)?;
        self.stamp.write_cdr(&mut w);
        w.write_string(&self.frame_id);
        w.write_string(&self.center_frequency);
        w.write_string(&self.frequency_sweep);
        w.write_string(&self.range_toggle);
        w.write_string(&self.detection_sensitivity);
        w.write_bool(self.cube);
        w.finish()
    }

    pub fn build(&self) -> Result<RadarInfo<Vec<u8>>, CdrError> {
        let mut buf = vec![0u8; self.size()];
        self.write_into(&mut buf)?;
        RadarInfo::from_cdr(buf)
    }

    pub fn encode_into_vec(&self, buf: &mut Vec<u8>) -> Result<(), CdrError> {
        buf.resize(self.size(), 0);
        self.write_into(buf)
    }

    pub fn encode_into_slice(&self, buf: &mut [u8]) -> Result<usize, CdrError> {
        let need = self.size();
        if buf.len() < need {
            return Err(CdrError::BufferTooShort {
                need,
                have: buf.len(),
            });
        }
        self.write_into(&mut buf[..need])?;
        Ok(need)
    }
}

impl<B: AsRef<[u8]> + AsMut<[u8]>> RadarInfo<B> {
    pub fn set_stamp(&mut self, t: Time) -> Result<(), CdrError> {
        let b = self.buf.as_mut();
        wr_i32(b, CDR_HEADER_SIZE, t.sec)?;
        wr_u32(b, CDR_HEADER_SIZE + 4, t.nanosec)
    }

    pub fn set_cube(&mut self, v: bool) -> Result<(), CdrError> {
        wr_bool(self.buf.as_mut(), self.offsets[4], v)
    }
}

// ── Track<B> — edgefirst_msgs/msg/Track ─────────────────────────────
//
// CDR layout: id(string) → offsets[0], lifetime(i32), created(Time)

pub struct Track<B> {
    buf: B,
    offsets: [usize; 1],
}

impl<B> Track<B> {
    /// Convert the buffer type without re-parsing the offset table.
    #[inline]
    pub fn map_buffer<C>(self, f: impl FnOnce(B) -> C) -> Track<C> {
        Track {
            buf: f(self.buf),
            offsets: self.offsets,
        }
    }
}

impl<B: AsRef<[u8]>> Track<B> {
    pub fn from_cdr(buf: B) -> Result<Self, CdrError> {
        let mut c = CdrCursor::new(buf.as_ref())?;
        let _ = c.read_string()?;
        let o0 = c.offset();
        c.read_i32()?;
        Time::read_cdr(&mut c)?;
        Ok(Track { offsets: [o0], buf })
    }

    #[inline]
    pub fn id(&self) -> &str {
        rd_string(self.buf.as_ref(), CDR_HEADER_SIZE).0
    }

    pub fn lifetime(&self) -> i32 {
        rd_i32(self.buf.as_ref(), align(self.offsets[0], 4))
    }

    pub fn created(&self) -> Time {
        rd_time(self.buf.as_ref(), align(self.offsets[0], 4) + 4)
    }

    #[inline]
    pub fn as_cdr(&self) -> &[u8] {
        self.buf.as_ref()
    }
    pub fn to_cdr(&self) -> Vec<u8> {
        self.buf.as_ref().to_vec()
    }
}

impl Track<Vec<u8>> {
    pub fn into_cdr(self) -> Vec<u8> {
        self.buf
    }

    /// Start a new `TrackBuilder` with zero-valued defaults.
    ///
    /// Note: `Track` is a standalone message without a `Header` (no
    /// `stamp`/`frame_id` prefix) — the builder only exposes the three
    /// schema fields `id`, `lifetime`, and `created`.
    pub fn builder<'a>() -> TrackBuilder<'a> {
        TrackBuilder::new()
    }
}

// ── TrackBuilder<'a> ────────────────────────────────────────────────

/// Builder for `Track<Vec<u8>>` with buffer-reuse finalizers.
///
/// `Track` has no `Header` — it is a standalone sequence element-style
/// message whose CDR payload is just `(id, lifetime, created)`.
pub struct TrackBuilder<'a> {
    id: std::borrow::Cow<'a, str>,
    lifetime: i32,
    created: Time,
}

impl<'a> Default for TrackBuilder<'a> {
    fn default() -> Self {
        Self {
            id: std::borrow::Cow::Borrowed(""),
            lifetime: 0,
            created: Time { sec: 0, nanosec: 0 },
        }
    }
}

impl<'a> TrackBuilder<'a> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn id(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.id = s.into();
        self
    }
    pub fn lifetime(&mut self, v: i32) -> &mut Self {
        self.lifetime = v;
        self
    }
    pub fn created(&mut self, t: Time) -> &mut Self {
        self.created = t;
        self
    }

    fn size(&self) -> usize {
        let mut s = CdrSizer::new();
        s.size_string(&self.id);
        s.size_i32();
        Time::size_cdr(&mut s);
        s.size()
    }

    fn write_into(&self, buf: &mut [u8]) -> Result<(), CdrError> {
        let mut w = CdrWriter::new(buf)?;
        w.write_string(&self.id);
        w.write_i32(self.lifetime);
        self.created.write_cdr(&mut w);
        w.finish()
    }

    pub fn build(&self) -> Result<Track<Vec<u8>>, CdrError> {
        let mut buf = vec![0u8; self.size()];
        self.write_into(&mut buf)?;
        Track::from_cdr(buf)
    }

    pub fn encode_into_vec(&self, buf: &mut Vec<u8>) -> Result<(), CdrError> {
        buf.resize(self.size(), 0);
        self.write_into(buf)
    }

    pub fn encode_into_slice(&self, buf: &mut [u8]) -> Result<usize, CdrError> {
        let need = self.size();
        if buf.len() < need {
            return Err(CdrError::BufferTooShort {
                need,
                have: buf.len(),
            });
        }
        self.write_into(&mut buf[..need])?;
        Ok(need)
    }
}

impl<B: AsRef<[u8]> + AsMut<[u8]>> Track<B> {
    pub fn set_lifetime(&mut self, v: i32) -> Result<(), CdrError> {
        wr_i32(self.buf.as_mut(), align(self.offsets[0], 4), v)
    }

    pub fn set_created(&mut self, t: Time) -> Result<(), CdrError> {
        let b = self.buf.as_mut();
        let p = align(self.offsets[0], 4) + 4;
        wr_i32(b, p, t.sec)?;
        wr_u32(b, p + 4, t.nanosec)
    }
}

// ── DetectBox<B> — edgefirst_msgs/msg/Box ───────────────────────────
//
// Named DetectBox to avoid conflict with std::boxed::Box.
// CDR layout: center_x(f32), center_y(f32), width(f32), height(f32),
//   label(string) → offsets[0], score(f32), distance(f32), speed(f32),
//   track.id(string) → offsets[1], track.lifetime(i32), track.created(Time)

pub struct DetectBox<B> {
    buf: B,
    offsets: [usize; 2],
}

impl<B> DetectBox<B> {
    /// Convert the buffer type without re-parsing the offset table.
    #[inline]
    pub fn map_buffer<C>(self, f: impl FnOnce(B) -> C) -> DetectBox<C> {
        DetectBox {
            buf: f(self.buf),
            offsets: self.offsets,
        }
    }
}

/// Zero-copy view of a Box element within a CDR sequence.
#[derive(Copy, Clone, Debug)]
pub struct DetectBoxView<'a> {
    pub center_x: f32,
    pub center_y: f32,
    pub width: f32,
    pub height: f32,
    pub label: &'a str,
    pub score: f32,
    pub distance: f32,
    pub speed: f32,
    pub track_id: &'a str,
    pub track_lifetime: i32,
    pub track_created: Time,
}

pub(crate) fn scan_box_element<'a>(c: &mut CdrCursor<'a>) -> Result<DetectBoxView<'a>, CdrError> {
    let center_x = c.read_f32()?;
    let center_y = c.read_f32()?;
    let width = c.read_f32()?;
    let height = c.read_f32()?;
    let label = c.read_string()?;
    let score = c.read_f32()?;
    let distance = c.read_f32()?;
    let speed = c.read_f32()?;
    let track_id = c.read_string()?;
    let track_lifetime = c.read_i32()?;
    let track_created = Time::read_cdr(c)?;
    Ok(DetectBoxView {
        center_x,
        center_y,
        width,
        height,
        label,
        score,
        distance,
        speed,
        track_id,
        track_lifetime,
        track_created,
    })
}

pub(crate) fn write_box_element(w: &mut CdrWriter<'_>, b: &DetectBoxView<'_>) {
    w.write_f32(b.center_x);
    w.write_f32(b.center_y);
    w.write_f32(b.width);
    w.write_f32(b.height);
    w.write_string(b.label);
    w.write_f32(b.score);
    w.write_f32(b.distance);
    w.write_f32(b.speed);
    w.write_string(b.track_id);
    w.write_i32(b.track_lifetime);
    b.track_created.write_cdr(w);
}

pub(crate) fn size_box_element(s: &mut CdrSizer, label: &str, track_id: &str) {
    s.size_f32();
    s.size_f32();
    s.size_f32();
    s.size_f32(); // center_x/y, width, height
    s.size_string(label);
    s.size_f32();
    s.size_f32();
    s.size_f32(); // score, distance, speed
    s.size_string(track_id);
    s.size_i32();
    Time::size_cdr(s);
}

impl DetectBox<&'static [u8]> {
    /// Parse a standalone DetectBox CDR buffer and return a `'static`-lifetimed
    /// view.
    ///
    /// This is an FFI-oriented helper. Unlike the field-by-field copy path via
    /// `DetectBox::from_cdr(...)` followed by accessor methods, the returned
    /// `DetectBoxView<'static>` borrows directly from the input buffer with the
    /// buffer's native `'static` lifetime — no `mem::transmute` is required at
    /// the FFI layer to widen method-returned references whose lifetimes are
    /// tied to a temporary `&self`.
    ///
    /// The parse is a single pass: `scan_box_element` consumes the fields and
    /// produces the view directly, so there is no double-validation cost.
    pub fn from_cdr_as_view(buf: &'static [u8]) -> Result<DetectBoxView<'static>, CdrError> {
        let mut c = CdrCursor::new(buf)?;
        scan_box_element(&mut c)
    }
}

impl<B: AsRef<[u8]>> DetectBox<B> {
    pub fn from_cdr(buf: B) -> Result<Self, CdrError> {
        let mut c = CdrCursor::new(buf.as_ref())?;
        c.read_f32()?;
        c.read_f32()?;
        c.read_f32()?;
        c.read_f32()?;
        let _ = c.read_string()?;
        let o0 = c.offset();
        c.read_f32()?;
        c.read_f32()?;
        c.read_f32()?;
        let _ = c.read_string()?;
        let o1 = c.offset();
        c.read_i32()?;
        Time::read_cdr(&mut c)?;
        Ok(DetectBox {
            offsets: [o0, o1],
            buf,
        })
    }

    #[inline]
    pub fn center_x(&self) -> f32 {
        rd_f32(self.buf.as_ref(), CDR_HEADER_SIZE)
    }
    #[inline]
    pub fn center_y(&self) -> f32 {
        rd_f32(self.buf.as_ref(), CDR_HEADER_SIZE + 4)
    }
    #[inline]
    pub fn width(&self) -> f32 {
        rd_f32(self.buf.as_ref(), CDR_HEADER_SIZE + 8)
    }
    #[inline]
    pub fn height(&self) -> f32 {
        rd_f32(self.buf.as_ref(), CDR_HEADER_SIZE + 12)
    }

    pub fn label(&self) -> &str {
        rd_string(self.buf.as_ref(), CDR_HEADER_SIZE + 16).0
    }

    pub fn score(&self) -> f32 {
        rd_f32(self.buf.as_ref(), align(self.offsets[0], 4))
    }
    pub fn distance(&self) -> f32 {
        rd_f32(self.buf.as_ref(), align(self.offsets[0], 4) + 4)
    }
    pub fn speed(&self) -> f32 {
        rd_f32(self.buf.as_ref(), align(self.offsets[0], 4) + 8)
    }

    pub fn track_id(&self) -> &str {
        rd_string(self.buf.as_ref(), align(self.offsets[0], 4) + 12).0
    }

    pub fn track_lifetime(&self) -> i32 {
        rd_i32(self.buf.as_ref(), align(self.offsets[1], 4))
    }

    pub fn track_created(&self) -> Time {
        rd_time(self.buf.as_ref(), align(self.offsets[1], 4) + 4)
    }

    #[inline]
    pub fn as_cdr(&self) -> &[u8] {
        self.buf.as_ref()
    }
    pub fn to_cdr(&self) -> Vec<u8> {
        self.buf.as_ref().to_vec()
    }
}

impl DetectBox<Vec<u8>> {
    pub fn into_cdr(self) -> Vec<u8> {
        self.buf
    }

    /// Start a new `DetectBoxBuilder` with zero-valued defaults.
    pub fn builder<'a>() -> DetectBoxBuilder<'a> {
        DetectBoxBuilder::new()
    }
}

// ── DetectBoxBuilder<'a> ────────────────────────────────────────────

/// Builder for `DetectBox<Vec<u8>>` with buffer-reuse finalizers.
///
/// Mirrors `DetectBoxView` — the same shape used inside sequences in
/// `Detect` and `Model`.
pub struct DetectBoxBuilder<'a> {
    center_x: f32,
    center_y: f32,
    width: f32,
    height: f32,
    label: std::borrow::Cow<'a, str>,
    score: f32,
    distance: f32,
    speed: f32,
    track_id: std::borrow::Cow<'a, str>,
    track_lifetime: i32,
    track_created: Time,
}

impl<'a> Default for DetectBoxBuilder<'a> {
    fn default() -> Self {
        Self {
            center_x: 0.0,
            center_y: 0.0,
            width: 0.0,
            height: 0.0,
            label: std::borrow::Cow::Borrowed(""),
            score: 0.0,
            distance: 0.0,
            speed: 0.0,
            track_id: std::borrow::Cow::Borrowed(""),
            track_lifetime: 0,
            track_created: Time { sec: 0, nanosec: 0 },
        }
    }
}

impl<'a> DetectBoxBuilder<'a> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn center_x(&mut self, v: f32) -> &mut Self {
        self.center_x = v;
        self
    }
    pub fn center_y(&mut self, v: f32) -> &mut Self {
        self.center_y = v;
        self
    }
    pub fn width(&mut self, v: f32) -> &mut Self {
        self.width = v;
        self
    }
    pub fn height(&mut self, v: f32) -> &mut Self {
        self.height = v;
        self
    }
    pub fn label(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.label = s.into();
        self
    }
    pub fn score(&mut self, v: f32) -> &mut Self {
        self.score = v;
        self
    }
    pub fn distance(&mut self, v: f32) -> &mut Self {
        self.distance = v;
        self
    }
    pub fn speed(&mut self, v: f32) -> &mut Self {
        self.speed = v;
        self
    }
    pub fn track_id(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.track_id = s.into();
        self
    }
    pub fn track_lifetime(&mut self, v: i32) -> &mut Self {
        self.track_lifetime = v;
        self
    }
    pub fn track_created(&mut self, t: Time) -> &mut Self {
        self.track_created = t;
        self
    }

    fn size(&self) -> usize {
        let mut s = CdrSizer::new();
        size_box_element(&mut s, &self.label, &self.track_id);
        s.size()
    }

    fn write_into(&self, buf: &mut [u8]) -> Result<(), CdrError> {
        let mut w = CdrWriter::new(buf)?;
        let view = DetectBoxView {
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
        };
        write_box_element(&mut w, &view);
        w.finish()
    }

    pub fn build(&self) -> Result<DetectBox<Vec<u8>>, CdrError> {
        let mut buf = vec![0u8; self.size()];
        self.write_into(&mut buf)?;
        DetectBox::from_cdr(buf)
    }

    pub fn encode_into_vec(&self, buf: &mut Vec<u8>) -> Result<(), CdrError> {
        buf.resize(self.size(), 0);
        self.write_into(buf)
    }

    pub fn encode_into_slice(&self, buf: &mut [u8]) -> Result<usize, CdrError> {
        let need = self.size();
        if buf.len() < need {
            return Err(CdrError::BufferTooShort {
                need,
                have: buf.len(),
            });
        }
        self.write_into(&mut buf[..need])?;
        Ok(need)
    }
}

impl<B: AsRef<[u8]> + AsMut<[u8]>> DetectBox<B> {
    pub fn set_center_x(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), CDR_HEADER_SIZE, v)
    }

    pub fn set_center_y(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), CDR_HEADER_SIZE + 4, v)
    }

    pub fn set_width(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), CDR_HEADER_SIZE + 8, v)
    }

    pub fn set_height(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), CDR_HEADER_SIZE + 12, v)
    }

    pub fn set_score(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), align(self.offsets[0], 4), v)
    }

    pub fn set_distance(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), align(self.offsets[0], 4) + 4, v)
    }

    pub fn set_speed(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), align(self.offsets[0], 4) + 8, v)
    }

    pub fn set_track_lifetime(&mut self, v: i32) -> Result<(), CdrError> {
        wr_i32(self.buf.as_mut(), align(self.offsets[1], 4), v)
    }

    pub fn set_track_created(&mut self, t: Time) -> Result<(), CdrError> {
        let b = self.buf.as_mut();
        let p = align(self.offsets[1], 4) + 4;
        wr_i32(b, p, t.sec)?;
        wr_u32(b, p + 4, t.nanosec)
    }
}

// ── Detect<B> — edgefirst_msgs/msg/Detect ───────────────────────────
//
// CDR layout: Header → offsets[0],
//   input_timestamp(Time), model_time(Time), output_time(Time),
//   boxes(Vec<Box>) → offsets[1]

pub struct Detect<B> {
    buf: B,
    offsets: [usize; 2],
}

impl<B> Detect<B> {
    /// Convert the buffer type without re-parsing the offset table.
    #[inline]
    pub fn map_buffer<C>(self, f: impl FnOnce(B) -> C) -> Detect<C> {
        Detect {
            buf: f(self.buf),
            offsets: self.offsets,
        }
    }
}

impl<B: AsRef<[u8]>> Detect<B> {
    pub fn from_cdr(buf: B) -> Result<Self, CdrError> {
        let header = Header::<&[u8]>::from_cdr(buf.as_ref())?;
        let o0 = header.end_offset();
        let mut c = CdrCursor::resume(buf.as_ref(), o0);
        Time::read_cdr(&mut c)?; // input_timestamp
        Time::read_cdr(&mut c)?; // model_time
        Time::read_cdr(&mut c)?; // output_time
        let raw_count = c.read_u32()?;
        let count = c.check_seq_count(raw_count, 24)?;
        for _ in 0..count {
            scan_box_element(&mut c)?;
        }
        let o1 = c.offset();
        Ok(Detect {
            offsets: [o0, o1],
            buf,
        })
    }

    #[inline]
    /// Returns a `Header` view by re-parsing the CDR buffer prefix.
    /// Prefer `stamp()` / `frame_id()` for direct O(1) field access.
    pub fn header(&self) -> Header<&[u8]> {
        Header::from_cdr(self.buf.as_ref()).expect("header bytes validated during from_cdr")
    }
    #[inline]
    pub fn stamp(&self) -> Time {
        rd_time(self.buf.as_ref(), CDR_HEADER_SIZE)
    }
    #[inline]
    pub fn frame_id(&self) -> &str {
        rd_string(self.buf.as_ref(), CDR_HEADER_SIZE + 8).0
    }

    pub fn input_timestamp(&self) -> Time {
        let p = align(self.offsets[0], 4);
        rd_time(self.buf.as_ref(), p)
    }

    pub fn model_time(&self) -> Time {
        rd_time(self.buf.as_ref(), align(self.offsets[0], 4) + 8)
    }

    pub fn output_time(&self) -> Time {
        rd_time(self.buf.as_ref(), align(self.offsets[0], 4) + 16)
    }

    pub fn boxes_len(&self) -> u32 {
        rd_u32(self.buf.as_ref(), align(self.offsets[0], 4) + 24)
    }

    pub fn boxes(&self) -> Vec<DetectBoxView<'_>> {
        let b = self.buf.as_ref();
        let p = align(self.offsets[0], 4) + 24;
        let count = rd_u32(b, p) as usize;
        let mut c = CdrCursor::resume(b, p + 4);
        (0..count)
            .map(|_| scan_box_element(&mut c).expect("box elements validated during from_cdr"))
            .collect()
    }

    #[inline]
    pub fn as_cdr(&self) -> &[u8] {
        self.buf.as_ref()
    }
    pub fn to_cdr(&self) -> Vec<u8> {
        self.buf.as_ref().to_vec()
    }
}

impl Detect<&'static [u8]> {
    /// Parse a Detect message and simultaneously collect the box views
    /// encountered during validation, avoiding a second parse pass in the
    /// FFI layer.
    ///
    /// The views in the returned `Vec` naturally have `'static` lifetime
    /// because they borrow from the `&'static [u8]` buffer. No unsafe
    /// transmute is required.
    ///
    /// Helper used by the FFI layer to avoid the cost of a second walk in
    /// `inner.boxes()` after `from_cdr`.
    pub fn from_cdr_collect_boxes(
        buf: &'static [u8],
    ) -> Result<(Self, Vec<DetectBoxView<'static>>), CdrError> {
        let header = Header::<&[u8]>::from_cdr(buf)?;
        let o0 = header.end_offset();
        let mut c = CdrCursor::resume(buf, o0);
        Time::read_cdr(&mut c)?; // input_timestamp
        Time::read_cdr(&mut c)?; // model_time
        Time::read_cdr(&mut c)?; // output_time
        let raw_count = c.read_u32()?;
        let count = c.check_seq_count(raw_count, 24)?;
        let mut box_views = Vec::with_capacity(count);
        for _ in 0..count {
            box_views.push(scan_box_element(&mut c)?);
        }
        let o1 = c.offset();
        Ok((
            Detect {
                offsets: [o0, o1],
                buf,
            },
            box_views,
        ))
    }
}

impl Detect<Vec<u8>> {
    pub fn into_cdr(self) -> Vec<u8> {
        self.buf
    }

    /// Start a new `DetectBuilder` with zero-valued defaults.
    pub fn builder<'a>() -> DetectBuilder<'a> {
        DetectBuilder::new()
    }
}

// ── DetectBuilder<'a> ───────────────────────────────────────────────

/// Builder for `Detect<Vec<u8>>` with buffer-reuse finalizers.
///
/// `boxes` is borrowed from a caller-owned slice for the lifetime of the
/// builder. Each `DetectBoxView` itself borrows `label` and `track_id`
/// from caller memory — all borrows must remain valid until `build()`,
/// `encode_into_vec()`, or `encode_into_slice()` is called.
pub struct DetectBuilder<'a> {
    stamp: Time,
    frame_id: std::borrow::Cow<'a, str>,
    input_timestamp: Time,
    model_time: Time,
    output_time: Time,
    boxes: &'a [DetectBoxView<'a>],
}

impl<'a> Default for DetectBuilder<'a> {
    fn default() -> Self {
        Self {
            stamp: Time { sec: 0, nanosec: 0 },
            frame_id: std::borrow::Cow::Borrowed(""),
            input_timestamp: Time { sec: 0, nanosec: 0 },
            model_time: Time { sec: 0, nanosec: 0 },
            output_time: Time { sec: 0, nanosec: 0 },
            boxes: &[],
        }
    }
}

impl<'a> DetectBuilder<'a> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn stamp(&mut self, t: Time) -> &mut Self {
        self.stamp = t;
        self
    }
    pub fn frame_id(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.frame_id = s.into();
        self
    }
    pub fn input_timestamp(&mut self, t: Time) -> &mut Self {
        self.input_timestamp = t;
        self
    }
    pub fn model_time(&mut self, t: Time) -> &mut Self {
        self.model_time = t;
        self
    }
    pub fn output_time(&mut self, t: Time) -> &mut Self {
        self.output_time = t;
        self
    }
    pub fn boxes(&mut self, b: &'a [DetectBoxView<'a>]) -> &mut Self {
        self.boxes = b;
        self
    }

    fn size(&self) -> usize {
        let mut s = CdrSizer::new();
        Time::size_cdr(&mut s);
        s.size_string(&self.frame_id);
        Time::size_cdr(&mut s);
        Time::size_cdr(&mut s);
        Time::size_cdr(&mut s);
        s.size_u32();
        for b in self.boxes {
            size_box_element(&mut s, b.label, b.track_id);
        }
        s.size()
    }

    fn write_into(&self, buf: &mut [u8]) -> Result<(), CdrError> {
        let mut w = CdrWriter::new(buf)?;
        self.stamp.write_cdr(&mut w);
        w.write_string(&self.frame_id);
        self.input_timestamp.write_cdr(&mut w);
        self.model_time.write_cdr(&mut w);
        self.output_time.write_cdr(&mut w);
        w.write_u32(self.boxes.len() as u32);
        for b in self.boxes {
            write_box_element(&mut w, b);
        }
        w.finish()
    }

    pub fn build(&self) -> Result<Detect<Vec<u8>>, CdrError> {
        let mut buf = vec![0u8; self.size()];
        self.write_into(&mut buf)?;
        Detect::from_cdr(buf)
    }

    pub fn encode_into_vec(&self, buf: &mut Vec<u8>) -> Result<(), CdrError> {
        buf.resize(self.size(), 0);
        self.write_into(buf)
    }

    pub fn encode_into_slice(&self, buf: &mut [u8]) -> Result<usize, CdrError> {
        let need = self.size();
        if buf.len() < need {
            return Err(CdrError::BufferTooShort {
                need,
                have: buf.len(),
            });
        }
        self.write_into(&mut buf[..need])?;
        Ok(need)
    }
}

impl<B: AsRef<[u8]> + AsMut<[u8]>> Detect<B> {
    pub fn set_stamp(&mut self, t: Time) -> Result<(), CdrError> {
        let b = self.buf.as_mut();
        wr_i32(b, CDR_HEADER_SIZE, t.sec)?;
        wr_u32(b, CDR_HEADER_SIZE + 4, t.nanosec)
    }

    pub fn set_input_timestamp(&mut self, t: Time) -> Result<(), CdrError> {
        let b = self.buf.as_mut();
        let p = align(self.offsets[0], 4);
        wr_i32(b, p, t.sec)?;
        wr_u32(b, p + 4, t.nanosec)
    }

    pub fn set_model_time(&mut self, t: Time) -> Result<(), CdrError> {
        let b = self.buf.as_mut();
        let p = align(self.offsets[0], 4) + 8;
        wr_i32(b, p, t.sec)?;
        wr_u32(b, p + 4, t.nanosec)
    }

    pub fn set_output_time(&mut self, t: Time) -> Result<(), CdrError> {
        let b = self.buf.as_mut();
        let p = align(self.offsets[0], 4) + 16;
        wr_i32(b, p, t.sec)?;
        wr_u32(b, p + 4, t.nanosec)
    }
}

// ── Model<B> — edgefirst_msgs/msg/Model ─────────────────────────────
//
// CDR layout: Header → offsets[0],
//   input_time(Duration), model_time(Duration),
//   output_time(Duration), decode_time(Duration),
//   boxes(Vec<Box>) → offsets[1], masks(Vec<Mask>) → offsets[2]

pub struct Model<B> {
    buf: B,
    offsets: [usize; 3],
}

impl<B> Model<B> {
    /// Convert the buffer type without re-parsing the offset table.
    #[inline]
    pub fn map_buffer<C>(self, f: impl FnOnce(B) -> C) -> Model<C> {
        Model {
            buf: f(self.buf),
            offsets: self.offsets,
        }
    }
}

impl<B: AsRef<[u8]>> Model<B> {
    pub fn from_cdr(buf: B) -> Result<Self, CdrError> {
        let header = Header::<&[u8]>::from_cdr(buf.as_ref())?;
        let o0 = header.end_offset();
        let mut c = CdrCursor::resume(buf.as_ref(), o0);
        Duration::read_cdr(&mut c)?;
        Duration::read_cdr(&mut c)?;
        Duration::read_cdr(&mut c)?;
        Duration::read_cdr(&mut c)?;
        let raw_boxes = c.read_u32()?;
        let boxes_count = c.check_seq_count(raw_boxes, 24)?;
        for _ in 0..boxes_count {
            scan_box_element(&mut c)?;
        }
        let o1 = c.offset();
        let raw_masks = c.read_u32()?;
        let masks_count = c.check_seq_count(raw_masks, 13)?;
        for _ in 0..masks_count {
            scan_mask_element(&mut c)?;
        }
        let o2 = c.offset();
        Ok(Model {
            offsets: [o0, o1, o2],
            buf,
        })
    }

    #[inline]
    /// Returns a `Header` view by re-parsing the CDR buffer prefix.
    /// Prefer `stamp()` / `frame_id()` for direct O(1) field access.
    pub fn header(&self) -> Header<&[u8]> {
        Header::from_cdr(self.buf.as_ref()).expect("header bytes validated during from_cdr")
    }
    #[inline]
    pub fn stamp(&self) -> Time {
        rd_time(self.buf.as_ref(), CDR_HEADER_SIZE)
    }
    #[inline]
    pub fn frame_id(&self) -> &str {
        rd_string(self.buf.as_ref(), CDR_HEADER_SIZE + 8).0
    }

    pub fn input_time(&self) -> Duration {
        rd_duration(self.buf.as_ref(), align(self.offsets[0], 4))
    }

    pub fn model_time(&self) -> Duration {
        rd_duration(self.buf.as_ref(), align(self.offsets[0], 4) + 8)
    }

    pub fn output_time(&self) -> Duration {
        rd_duration(self.buf.as_ref(), align(self.offsets[0], 4) + 16)
    }

    pub fn decode_time(&self) -> Duration {
        rd_duration(self.buf.as_ref(), align(self.offsets[0], 4) + 24)
    }

    pub fn boxes_len(&self) -> u32 {
        rd_u32(self.buf.as_ref(), align(self.offsets[0], 4) + 32)
    }

    pub fn boxes(&self) -> Vec<DetectBoxView<'_>> {
        let b = self.buf.as_ref();
        let p = align(self.offsets[0], 4) + 32;
        let count = rd_u32(b, p) as usize;
        let mut c = CdrCursor::resume(b, p + 4);
        (0..count)
            .map(|_| scan_box_element(&mut c).expect("box elements validated during from_cdr"))
            .collect()
    }

    pub fn masks_len(&self) -> u32 {
        rd_u32(self.buf.as_ref(), align(self.offsets[1], 4))
    }

    pub fn masks(&self) -> Vec<MaskView<'_>> {
        let b = self.buf.as_ref();
        let p = align(self.offsets[1], 4);
        let count = rd_u32(b, p) as usize;
        let mut c = CdrCursor::resume(b, p + 4);
        (0..count)
            .map(|_| scan_mask_element(&mut c).expect("mask elements validated during from_cdr"))
            .collect()
    }

    #[inline]
    pub fn as_cdr(&self) -> &[u8] {
        self.buf.as_ref()
    }
    pub fn to_cdr(&self) -> Vec<u8> {
        self.buf.as_ref().to_vec()
    }
}

impl Model<&'static [u8]> {
    /// Parse a Model message and simultaneously collect the box and mask views
    /// encountered during validation, avoiding a second parse pass in the
    /// FFI layer.
    ///
    /// The views in the returned `Vec`s naturally have `'static` lifetime
    /// because they borrow from the `&'static [u8]` buffer. No unsafe
    /// transmute is required.
    ///
    /// This is a crate-private helper used by the FFI layer to avoid the
    /// cost of a second walk in `inner.boxes()` / `inner.masks()` after
    /// `from_cdr`.
    pub fn from_cdr_collect_children(
        buf: &'static [u8],
    ) -> Result<(Self, Vec<DetectBoxView<'static>>, Vec<MaskView<'static>>), CdrError> {
        let header = Header::<&[u8]>::from_cdr(buf)?;
        let o0 = header.end_offset();
        let mut c = CdrCursor::resume(buf, o0);
        Duration::read_cdr(&mut c)?;
        Duration::read_cdr(&mut c)?;
        Duration::read_cdr(&mut c)?;
        Duration::read_cdr(&mut c)?;
        let raw_boxes = c.read_u32()?;
        let boxes_count = c.check_seq_count(raw_boxes, 24)?;
        let mut box_views = Vec::with_capacity(boxes_count);
        for _ in 0..boxes_count {
            box_views.push(scan_box_element(&mut c)?);
        }
        let o1 = c.offset();
        let raw_masks = c.read_u32()?;
        let masks_count = c.check_seq_count(raw_masks, 13)?;
        let mut mask_views = Vec::with_capacity(masks_count);
        for _ in 0..masks_count {
            mask_views.push(scan_mask_element(&mut c)?);
        }
        let o2 = c.offset();
        Ok((
            Model {
                offsets: [o0, o1, o2],
                buf,
            },
            box_views,
            mask_views,
        ))
    }
}

impl Model<Vec<u8>> {
    pub fn into_cdr(self) -> Vec<u8> {
        self.buf
    }

    /// Start a new `ModelBuilder` with zero-valued defaults.
    pub fn builder<'a>() -> ModelBuilder<'a> {
        ModelBuilder::new()
    }
}

// ── ModelBuilder<'a> ────────────────────────────────────────────────

/// Builder for `Model<Vec<u8>>` with buffer-reuse finalizers.
///
/// `boxes` and `masks` are borrowed from caller-owned slices. Each view
/// inside those slices itself borrows strings/byte-data from caller
/// memory — all borrows must remain valid until `build()`,
/// `encode_into_vec()`, or `encode_into_slice()` is called.
pub struct ModelBuilder<'a> {
    stamp: Time,
    frame_id: std::borrow::Cow<'a, str>,
    input_time: Duration,
    model_time: Duration,
    output_time: Duration,
    decode_time: Duration,
    boxes: &'a [DetectBoxView<'a>],
    masks: &'a [MaskView<'a>],
}

impl<'a> Default for ModelBuilder<'a> {
    fn default() -> Self {
        Self {
            stamp: Time { sec: 0, nanosec: 0 },
            frame_id: std::borrow::Cow::Borrowed(""),
            input_time: Duration { sec: 0, nanosec: 0 },
            model_time: Duration { sec: 0, nanosec: 0 },
            output_time: Duration { sec: 0, nanosec: 0 },
            decode_time: Duration { sec: 0, nanosec: 0 },
            boxes: &[],
            masks: &[],
        }
    }
}

impl<'a> ModelBuilder<'a> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn stamp(&mut self, t: Time) -> &mut Self {
        self.stamp = t;
        self
    }
    pub fn frame_id(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.frame_id = s.into();
        self
    }
    pub fn input_time(&mut self, d: Duration) -> &mut Self {
        self.input_time = d;
        self
    }
    pub fn model_time(&mut self, d: Duration) -> &mut Self {
        self.model_time = d;
        self
    }
    pub fn output_time(&mut self, d: Duration) -> &mut Self {
        self.output_time = d;
        self
    }
    pub fn decode_time(&mut self, d: Duration) -> &mut Self {
        self.decode_time = d;
        self
    }
    pub fn boxes(&mut self, b: &'a [DetectBoxView<'a>]) -> &mut Self {
        self.boxes = b;
        self
    }
    pub fn masks(&mut self, m: &'a [MaskView<'a>]) -> &mut Self {
        self.masks = m;
        self
    }

    fn size(&self) -> usize {
        let mut s = CdrSizer::new();
        Time::size_cdr(&mut s);
        s.size_string(&self.frame_id);
        Duration::size_cdr(&mut s);
        Duration::size_cdr(&mut s);
        Duration::size_cdr(&mut s);
        Duration::size_cdr(&mut s);
        s.size_u32();
        for b in self.boxes {
            size_box_element(&mut s, b.label, b.track_id);
        }
        s.size_u32();
        for m in self.masks {
            size_mask_element(&mut s, m.encoding, m.mask.len());
        }
        s.size()
    }

    fn write_into(&self, buf: &mut [u8]) -> Result<(), CdrError> {
        let mut w = CdrWriter::new(buf)?;
        self.stamp.write_cdr(&mut w);
        w.write_string(&self.frame_id);
        self.input_time.write_cdr(&mut w);
        self.model_time.write_cdr(&mut w);
        self.output_time.write_cdr(&mut w);
        self.decode_time.write_cdr(&mut w);
        w.write_u32(self.boxes.len() as u32);
        for b in self.boxes {
            write_box_element(&mut w, b);
        }
        w.write_u32(self.masks.len() as u32);
        for m in self.masks {
            write_mask_element(&mut w, m);
        }
        w.finish()
    }

    pub fn build(&self) -> Result<Model<Vec<u8>>, CdrError> {
        let mut buf = vec![0u8; self.size()];
        self.write_into(&mut buf)?;
        Model::from_cdr(buf)
    }

    pub fn encode_into_vec(&self, buf: &mut Vec<u8>) -> Result<(), CdrError> {
        buf.resize(self.size(), 0);
        self.write_into(buf)
    }

    pub fn encode_into_slice(&self, buf: &mut [u8]) -> Result<usize, CdrError> {
        let need = self.size();
        if buf.len() < need {
            return Err(CdrError::BufferTooShort {
                need,
                have: buf.len(),
            });
        }
        self.write_into(&mut buf[..need])?;
        Ok(need)
    }
}

impl<B: AsRef<[u8]> + AsMut<[u8]>> Model<B> {
    pub fn set_stamp(&mut self, t: Time) -> Result<(), CdrError> {
        let b = self.buf.as_mut();
        wr_i32(b, CDR_HEADER_SIZE, t.sec)?;
        wr_u32(b, CDR_HEADER_SIZE + 4, t.nanosec)
    }

    pub fn set_input_time(&mut self, d: Duration) -> Result<(), CdrError> {
        let b = self.buf.as_mut();
        let p = align(self.offsets[0], 4);
        wr_i32(b, p, d.sec)?;
        wr_u32(b, p + 4, d.nanosec)
    }

    pub fn set_model_time(&mut self, d: Duration) -> Result<(), CdrError> {
        let b = self.buf.as_mut();
        let p = align(self.offsets[0], 4) + 8;
        wr_i32(b, p, d.sec)?;
        wr_u32(b, p + 4, d.nanosec)
    }

    pub fn set_output_time(&mut self, d: Duration) -> Result<(), CdrError> {
        let b = self.buf.as_mut();
        let p = align(self.offsets[0], 4) + 16;
        wr_i32(b, p, d.sec)?;
        wr_u32(b, p + 4, d.nanosec)
    }

    pub fn set_decode_time(&mut self, d: Duration) -> Result<(), CdrError> {
        let b = self.buf.as_mut();
        let p = align(self.offsets[0], 4) + 24;
        wr_i32(b, p, d.sec)?;
        wr_u32(b, p + 4, d.nanosec)
    }
}

// ── ModelInfo<B> — edgefirst_msgs/msg/ModelInfo ─────────────────────
//
// CDR layout: Header → offsets[0],
//   input_shape(Vec<u32>) → offsets[1], input_type(u8),
//   output_shape(Vec<u32>) → offsets[2], output_type(u8),
//   labels(Vec<String>) → offsets[3],
//   model_type(string) → offsets[4], model_format(string) → offsets[5],
//   model_name(string) → dtype_at,
//   input_dtype(u8), output_dtype(u8)   [absent in older recordings]

/// `edgefirst_msgs/msg/ModelInfo` — model metadata.
///
/// The I/O element types travel twice: `input_dtype` / `output_dtype` carry
/// HAL dtype codes ([`model_info`]`::DTYPE_*`), and the deprecated
/// `input_type` / `output_type` carry the older ModelInfo-private numbering.
/// Messages recorded before the dtype fields existed end after
/// `model_name`; for those, [`ModelInfo::input_dtype`] and
/// [`ModelInfo::output_dtype`] translate the legacy fields.
pub struct ModelInfo<B> {
    buf: B,
    offsets: [usize; 6],
    /// Offset of `input_dtype`, or `None` when the message predates it.
    dtype_at: Option<usize>,
}

impl<B> ModelInfo<B> {
    /// Convert the buffer type without re-parsing the offset table.
    #[inline]
    pub fn map_buffer<C>(self, f: impl FnOnce(B) -> C) -> ModelInfo<C> {
        ModelInfo {
            buf: f(self.buf),
            offsets: self.offsets,
            dtype_at: self.dtype_at,
        }
    }
}

impl<B: AsRef<[u8]>> ModelInfo<B> {
    pub fn from_cdr(buf: B) -> Result<Self, CdrError> {
        let header = Header::<&[u8]>::from_cdr(buf.as_ref())?;
        let o0 = header.end_offset();
        let mut c = CdrCursor::resume(buf.as_ref(), o0);
        let is_count = c.read_u32()? as usize;
        c.skip_seq_4(is_count)?;
        let o1 = c.offset();
        c.read_u8()?; // input_type
        let os_count = c.read_u32()? as usize;
        c.skip_seq_4(os_count)?;
        let o2 = c.offset();
        c.read_u8()?; // output_type
        let raw_lab = c.read_u32()?;
        let lab_count = c.check_seq_count(raw_lab, 5)?;
        for _ in 0..lab_count {
            c.read_string()?;
        }
        let o3 = c.offset();
        let _ = c.read_string()?;
        let o4 = c.offset();
        let _ = c.read_string()?;
        let o5 = c.offset();
        let _ = c.read_string()?;
        let o6 = c.offset();
        // Messages encoded before input_dtype / output_dtype existed end
        // here. The encapsulation header has no options bits set (anything
        // else is rejected above), so bytes past model_name are message data:
        // any byte there means both dtype fields are present. Bytes after
        // them are later fields and are ignored.
        let have = buf.as_ref().len();
        let dtype_at = match have - o6 {
            0 => None,
            1 => return Err(CdrError::BufferTooShort { need: o6 + 2, have }),
            _ => Some(o6),
        };
        Ok(ModelInfo {
            offsets: [o0, o1, o2, o3, o4, o5],
            dtype_at,
            buf,
        })
    }

    #[inline]
    /// Returns a `Header` view by re-parsing the CDR buffer prefix.
    /// Prefer `stamp()` / `frame_id()` for direct O(1) field access.
    pub fn header(&self) -> Header<&[u8]> {
        Header::from_cdr(self.buf.as_ref()).expect("header bytes validated during from_cdr")
    }
    #[inline]
    pub fn stamp(&self) -> Time {
        rd_time(self.buf.as_ref(), CDR_HEADER_SIZE)
    }
    #[inline]
    pub fn frame_id(&self) -> &str {
        rd_string(self.buf.as_ref(), CDR_HEADER_SIZE + 8).0
    }

    pub fn input_shape(&self) -> &[u32] {
        let b = self.buf.as_ref();
        let p = align(self.offsets[0], 4);
        let count = rd_u32(b, p) as usize;
        rd_slice_u32(b, p + 4, count)
    }

    /// Legacy element type of the input tensor(s), in the deprecated
    /// ModelInfo numbering (`model_info::RAW` … `model_info::STRING`).
    #[deprecated(note = "use input_dtype, which returns a HAL dtype code")]
    pub fn input_type(&self) -> u8 {
        rd_u8(self.buf.as_ref(), self.offsets[1])
    }

    pub fn output_shape(&self) -> &[u32] {
        let b = self.buf.as_ref();
        let p = align(self.offsets[1] + 1, 4);
        let count = rd_u32(b, p) as usize;
        rd_slice_u32(b, p + 4, count)
    }

    /// Legacy element type of the output tensor(s), in the deprecated
    /// ModelInfo numbering (`model_info::RAW` … `model_info::STRING`).
    #[deprecated(note = "use output_dtype, which returns a HAL dtype code")]
    pub fn output_type(&self) -> u8 {
        rd_u8(self.buf.as_ref(), self.offsets[2])
    }

    /// HAL dtype code of the input tensor(s) (`model_info::DTYPE_*`).
    ///
    /// Read from `input_dtype` when the message carries it, otherwise
    /// translated from the legacy `input_type`. Returns
    /// `model_info::DTYPE_UNKNOWN` when no HAL dtype applies.
    pub fn input_dtype(&self) -> u8 {
        match self.dtype_at {
            Some(p) => rd_u8(self.buf.as_ref(), p),
            None => model_info::dtype_from_legacy(rd_u8(self.buf.as_ref(), self.offsets[1])),
        }
    }

    /// HAL dtype code of the output tensor(s) (`model_info::DTYPE_*`).
    ///
    /// Read from `output_dtype` when the message carries it, otherwise
    /// translated from the legacy `output_type`. Returns
    /// `model_info::DTYPE_UNKNOWN` when no HAL dtype applies.
    pub fn output_dtype(&self) -> u8 {
        match self.dtype_at {
            Some(p) => rd_u8(self.buf.as_ref(), p + 1),
            None => model_info::dtype_from_legacy(rd_u8(self.buf.as_ref(), self.offsets[2])),
        }
    }

    /// Whether the message carries `input_dtype` / `output_dtype` on the
    /// wire. `false` for messages encoded before those fields existed.
    #[inline]
    pub fn has_dtype_fields(&self) -> bool {
        self.dtype_at.is_some()
    }

    pub fn labels(&self) -> Vec<&str> {
        let mut c = CdrCursor::resume(self.buf.as_ref(), self.offsets[2] + 1);
        let count = c.read_u32().expect("label data validated during from_cdr") as usize;
        (0..count)
            .map(|_| {
                c.read_string()
                    .expect("label data validated during from_cdr")
            })
            .collect()
    }

    pub fn labels_len(&self) -> u32 {
        let mut c = CdrCursor::resume(self.buf.as_ref(), self.offsets[2] + 1);
        c.read_u32().expect("label data validated during from_cdr")
    }

    #[inline]
    pub fn model_type(&self) -> &str {
        rd_string(self.buf.as_ref(), self.offsets[3]).0
    }
    #[inline]
    pub fn model_format(&self) -> &str {
        rd_string(self.buf.as_ref(), self.offsets[4]).0
    }
    #[inline]
    pub fn model_name(&self) -> &str {
        rd_string(self.buf.as_ref(), self.offsets[5]).0
    }

    #[inline]
    pub fn as_cdr(&self) -> &[u8] {
        self.buf.as_ref()
    }
    pub fn to_cdr(&self) -> Vec<u8> {
        self.buf.as_ref().to_vec()
    }
}

impl ModelInfo<Vec<u8>> {
    pub fn into_cdr(self) -> Vec<u8> {
        self.buf
    }

    /// Start a new `ModelInfoBuilder` with zero-valued defaults.
    pub fn builder<'a>() -> ModelInfoBuilder<'a> {
        ModelInfoBuilder::new()
    }
}

// ── ModelInfoBuilder<'a> ────────────────────────────────────────────

/// Builder for `ModelInfo<Vec<u8>>` with buffer-reuse finalizers.
///
/// `labels` is borrowed as `&'a [&'a str]` so string literals or caller-
/// owned string slices flow through without copy.
///
/// The builder always writes both the HAL-coded `input_dtype` /
/// `output_dtype` and the legacy `input_type` / `output_type`. A dtype set
/// with [`input_dtype`](Self::input_dtype) determines both fields; a value
/// set only through the deprecated [`input_type`](Self::input_type) is
/// translated to fill the dtype field. Neither set yields
/// `model_info::DTYPE_UNKNOWN` and legacy `RAW`.
pub struct ModelInfoBuilder<'a> {
    stamp: Time,
    frame_id: std::borrow::Cow<'a, str>,
    input_shape: &'a [u32],
    input_type: Option<u8>,
    input_dtype: Option<u8>,
    output_shape: &'a [u32],
    output_type: Option<u8>,
    output_dtype: Option<u8>,
    labels: &'a [&'a str],
    model_type: std::borrow::Cow<'a, str>,
    model_format: std::borrow::Cow<'a, str>,
    model_name: std::borrow::Cow<'a, str>,
}

impl<'a> Default for ModelInfoBuilder<'a> {
    fn default() -> Self {
        Self {
            stamp: Time { sec: 0, nanosec: 0 },
            frame_id: std::borrow::Cow::Borrowed(""),
            input_shape: &[],
            input_type: None,
            input_dtype: None,
            output_shape: &[],
            output_type: None,
            output_dtype: None,
            labels: &[],
            model_type: std::borrow::Cow::Borrowed(""),
            model_format: std::borrow::Cow::Borrowed(""),
            model_name: std::borrow::Cow::Borrowed(""),
        }
    }
}

/// Resolve the (dtype, legacy) pair written for one tensor direction.
#[allow(deprecated)]
fn model_info_resolve_dtype(dtype: Option<u8>, legacy: Option<u8>) -> (u8, u8) {
    match (dtype, legacy) {
        (Some(d), _) => (d, model_info::legacy_from_dtype(d)),
        (None, Some(l)) => (model_info::dtype_from_legacy(l), l),
        (None, None) => (model_info::DTYPE_UNKNOWN, model_info::RAW),
    }
}

impl<'a> ModelInfoBuilder<'a> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn stamp(&mut self, t: Time) -> &mut Self {
        self.stamp = t;
        self
    }
    pub fn frame_id(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.frame_id = s.into();
        self
    }
    pub fn input_shape(&mut self, v: &'a [u32]) -> &mut Self {
        self.input_shape = v;
        self
    }
    /// Set the legacy `input_type` (deprecated ModelInfo numbering).
    /// Ignored when [`input_dtype`](Self::input_dtype) is also set.
    #[deprecated(note = "use input_dtype with a model_info::DTYPE_* code")]
    pub fn input_type(&mut self, v: u8) -> &mut Self {
        self.input_type = Some(v);
        self
    }
    /// Set the input HAL dtype code (`model_info::DTYPE_*`).
    pub fn input_dtype(&mut self, v: u8) -> &mut Self {
        self.input_dtype = Some(v);
        self
    }
    pub fn output_shape(&mut self, v: &'a [u32]) -> &mut Self {
        self.output_shape = v;
        self
    }
    /// Set the legacy `output_type` (deprecated ModelInfo numbering).
    /// Ignored when [`output_dtype`](Self::output_dtype) is also set.
    #[deprecated(note = "use output_dtype with a model_info::DTYPE_* code")]
    pub fn output_type(&mut self, v: u8) -> &mut Self {
        self.output_type = Some(v);
        self
    }
    /// Set the output HAL dtype code (`model_info::DTYPE_*`).
    pub fn output_dtype(&mut self, v: u8) -> &mut Self {
        self.output_dtype = Some(v);
        self
    }
    pub fn labels(&mut self, v: &'a [&'a str]) -> &mut Self {
        self.labels = v;
        self
    }
    pub fn model_type(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.model_type = s.into();
        self
    }
    pub fn model_format(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.model_format = s.into();
        self
    }
    pub fn model_name(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.model_name = s.into();
        self
    }

    fn size(&self) -> usize {
        let mut s = CdrSizer::new();
        Time::size_cdr(&mut s);
        s.size_string(&self.frame_id);
        s.size_u32();
        s.size_seq_4(self.input_shape.len());
        s.size_u8();
        s.size_u32();
        s.size_seq_4(self.output_shape.len());
        s.size_u8();
        s.size_u32();
        for l in self.labels {
            s.size_string(l);
        }
        s.size_string(&self.model_type);
        s.size_string(&self.model_format);
        s.size_string(&self.model_name);
        s.size_u8(); // input_dtype
        s.size_u8(); // output_dtype
        s.size()
    }

    fn write_into(&self, buf: &mut [u8]) -> Result<(), CdrError> {
        let (in_dtype, in_legacy) = model_info_resolve_dtype(self.input_dtype, self.input_type);
        let (out_dtype, out_legacy) = model_info_resolve_dtype(self.output_dtype, self.output_type);
        let mut w = CdrWriter::new(buf)?;
        self.stamp.write_cdr(&mut w);
        w.write_string(&self.frame_id);
        w.write_u32(self.input_shape.len() as u32);
        w.write_slice_u32(self.input_shape);
        w.write_u8(in_legacy);
        w.write_u32(self.output_shape.len() as u32);
        w.write_slice_u32(self.output_shape);
        w.write_u8(out_legacy);
        w.write_u32(self.labels.len() as u32);
        for l in self.labels {
            w.write_string(l);
        }
        w.write_string(&self.model_type);
        w.write_string(&self.model_format);
        w.write_string(&self.model_name);
        w.write_u8(in_dtype);
        w.write_u8(out_dtype);
        w.finish()
    }

    pub fn build(&self) -> Result<ModelInfo<Vec<u8>>, CdrError> {
        let mut buf = vec![0u8; self.size()];
        self.write_into(&mut buf)?;
        ModelInfo::from_cdr(buf)
    }

    pub fn encode_into_vec(&self, buf: &mut Vec<u8>) -> Result<(), CdrError> {
        buf.resize(self.size(), 0);
        self.write_into(buf)
    }

    pub fn encode_into_slice(&self, buf: &mut [u8]) -> Result<usize, CdrError> {
        let need = self.size();
        if buf.len() < need {
            return Err(CdrError::BufferTooShort {
                need,
                have: buf.len(),
            });
        }
        self.write_into(&mut buf[..need])?;
        Ok(need)
    }
}

impl<B: AsRef<[u8]> + AsMut<[u8]>> ModelInfo<B> {
    pub fn set_stamp(&mut self, t: Time) -> Result<(), CdrError> {
        let b = self.buf.as_mut();
        wr_i32(b, CDR_HEADER_SIZE, t.sec)?;
        wr_u32(b, CDR_HEADER_SIZE + 4, t.nanosec)
    }

    /// Set the legacy `input_type` in place, also updating `input_dtype`
    /// when the message carries it.
    #[deprecated(note = "use set_input_dtype with a model_info::DTYPE_* code")]
    pub fn set_input_type(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), self.offsets[1], v)?;
        match self.dtype_at {
            Some(p) => wr_u8(self.buf.as_mut(), p, model_info::dtype_from_legacy(v)),
            None => Ok(()),
        }
    }

    /// Set the legacy `output_type` in place, also updating `output_dtype`
    /// when the message carries it.
    #[deprecated(note = "use set_output_dtype with a model_info::DTYPE_* code")]
    pub fn set_output_type(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), self.offsets[2], v)?;
        match self.dtype_at {
            Some(p) => wr_u8(self.buf.as_mut(), p + 1, model_info::dtype_from_legacy(v)),
            None => Ok(()),
        }
    }

    /// Set the input HAL dtype code in place. Writes `input_dtype` when the
    /// message carries it and always rewrites the legacy `input_type`, so
    /// messages without the dtype fields still round-trip the value.
    pub fn set_input_dtype(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(
            self.buf.as_mut(),
            self.offsets[1],
            model_info::legacy_from_dtype(v),
        )?;
        match self.dtype_at {
            Some(p) => wr_u8(self.buf.as_mut(), p, v),
            None => Ok(()),
        }
    }

    /// Set the output HAL dtype code in place. Writes `output_dtype` when
    /// the message carries it and always rewrites the legacy `output_type`,
    /// so messages without the dtype fields still round-trip the value.
    pub fn set_output_dtype(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(
            self.buf.as_mut(),
            self.offsets[2],
            model_info::legacy_from_dtype(v),
        )?;
        match self.dtype_at {
            Some(p) => wr_u8(self.buf.as_mut(), p + 1, v),
            None => Ok(()),
        }
    }
}

// ── Vibration<B> ────────────────────────────────────────────────────
//
// CDR layout: Header → pad to 8 → offsets[0] (Vector3 vibration start),
//   Vector3 vibration (24 bytes),
//   float32 band_lower_hz, float32 band_upper_hz,
//   uint8 measurement_type, uint8 unit,
//   pad to 4 → uint32 count + uint32[] clipping.
//
// offsets contains a single cached value:
//   offsets[0] = aligned start of `vibration`.
//
// All remaining fields are accessed at fixed compile-time-constant
// deltas from offsets[0] (including the clipping sequence count/data)
// because fields are ordered by descending alignment, sidestepping the
// EDGEAI-1243 class of bug entirely.

/// `measurement_type` enum values for [`Vibration`].
pub mod vibration_measurement {
    pub const UNKNOWN: u8 = 0;
    pub const RMS: u8 = 1;
    pub const PEAK: u8 = 2;
    pub const PEAK_TO_PEAK: u8 = 3;
}

/// `unit` enum values for [`Vibration`].
pub mod vibration_unit {
    pub const UNKNOWN: u8 = 0;
    pub const ACCEL_M_PER_S2: u8 = 1;
    pub const ACCEL_G: u8 = 2;
    pub const VELOCITY_MM_PER_S: u8 = 3;
    pub const DISPLACEMENT_UM: u8 = 4;
    pub const VELOCITY_IN_PER_S: u8 = 5;
    pub const DISPLACEMENT_MIL: u8 = 6;
}

pub struct Vibration<B> {
    buf: B,
    // offsets[0]: Vector3 `vibration` start (8-aligned after Header).
    //
    // Fields laid out by descending alignment (Vector3 → f32 → u8 → seq),
    // so every subsequent field sits at a compile-time-constant delta
    // from offsets[0]:
    //
    //   vibration           offsets[0]       (24 B)
    //   band_lower_hz       offsets[0] + 24  (f32)
    //   band_upper_hz       offsets[0] + 28  (f32)
    //   measurement_type    offsets[0] + 32  (u8)
    //   unit                offsets[0] + 33  (u8)
    //   [ 2 bytes constant pad to 4-align ]
    //   clipping seq-count  offsets[0] + 36  (u32)
    //
    // The 2-byte pad between `unit` and `clipping` is invariant because
    // offsets[0] is 8-aligned (hence 4-aligned relative to CDR payload
    // start). No position-dependent padding anywhere.
    offsets: [usize; 1],
}

impl<B> Vibration<B> {
    /// Convert the buffer type without re-parsing the offset table.
    #[inline]
    pub fn map_buffer<C>(self, f: impl FnOnce(B) -> C) -> Vibration<C> {
        Vibration {
            buf: f(self.buf),
            offsets: self.offsets,
        }
    }
}

impl<B: AsRef<[u8]>> Vibration<B> {
    pub fn from_cdr(buf: B) -> Result<Self, CdrError> {
        use crate::geometry_msgs::Vector3;
        let header = crate::std_msgs::Header::<&[u8]>::from_cdr(buf.as_ref())?;
        let pre = header.end_offset();
        let mut c = CdrCursor::resume(buf.as_ref(), pre);
        c.align(8);
        let o0 = c.offset();
        Vector3::read_cdr(&mut c)?;
        c.read_f32()?; // band_lower_hz
        c.read_f32()?; // band_upper_hz
        c.read_u8()?; // measurement_type
        c.read_u8()?; // unit
        c.align(4);
        // u32 = 4 bytes each; hardening check against pathological counts.
        let raw = c.read_u32()?;
        let n = c.check_seq_count(raw, 4)?;
        for _ in 0..n {
            c.read_u32()?;
        }
        Ok(Vibration { offsets: [o0], buf })
    }

    /// Returns a `Header` view by re-parsing the CDR buffer prefix.
    pub fn header(&self) -> crate::std_msgs::Header<&[u8]> {
        crate::std_msgs::Header::from_cdr(self.buf.as_ref())
            .expect("header bytes validated during from_cdr")
    }
    pub fn stamp(&self) -> crate::builtin_interfaces::Time {
        rd_time(self.buf.as_ref(), CDR_HEADER_SIZE)
    }
    pub fn frame_id(&self) -> &str {
        rd_string(self.buf.as_ref(), CDR_HEADER_SIZE + 8).0
    }
    pub fn vibration(&self) -> crate::geometry_msgs::Vector3 {
        let mut c = CdrCursor::resume(self.buf.as_ref(), self.offsets[0]);
        crate::geometry_msgs::Vector3::read_cdr(&mut c)
            .expect("vibration validated during from_cdr")
    }
    pub fn band_lower_hz(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[0] + 24)
    }
    pub fn band_upper_hz(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[0] + 28)
    }
    pub fn measurement_type(&self) -> u8 {
        rd_u8(self.buf.as_ref(), self.offsets[0] + 32)
    }
    pub fn unit(&self) -> u8 {
        rd_u8(self.buf.as_ref(), self.offsets[0] + 33)
    }
    pub fn clipping_len(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[0] + 36)
    }
    /// Byte offset of the `clipping` sequence (u32 count, then elements).
    /// Exposed for allocation-free decoders (e.g. FFI).
    pub fn clipping_seq_offset(&self) -> usize {
        self.offsets[0] + 36
    }
    pub fn clipping(&self) -> Vec<u32> {
        let mut c = CdrCursor::resume(self.buf.as_ref(), self.offsets[0] + 36);
        let n = c
            .read_u32()
            .expect("clipping length validated during from_cdr") as usize;
        let mut out = Vec::with_capacity(n);
        for _ in 0..n {
            out.push(
                c.read_u32()
                    .expect("clipping element validated during from_cdr"),
            );
        }
        out
    }
    pub fn as_cdr(&self) -> &[u8] {
        self.buf.as_ref()
    }
    pub fn to_cdr(&self) -> Vec<u8> {
        self.buf.as_ref().to_vec()
    }
}

impl Vibration<Vec<u8>> {
    pub fn into_cdr(self) -> Vec<u8> {
        self.buf
    }

    /// Start a new `VibrationBuilder` with zero-valued defaults.
    pub fn builder<'a>() -> VibrationBuilder<'a> {
        VibrationBuilder::new()
    }
}

// ── VibrationBuilder<'a> ────────────────────────────────────────────

/// Builder for `Vibration<Vec<u8>>` with buffer-reuse finalizers.
///
/// `clipping` is borrowed from a caller-owned slice of 32-bit sample
/// indices; the borrow must remain valid until `build()`,
/// `encode_into_vec()`, or `encode_into_slice()` is called.
pub struct VibrationBuilder<'a> {
    stamp: crate::builtin_interfaces::Time,
    frame_id: std::borrow::Cow<'a, str>,
    measurement_type: u8,
    unit: u8,
    band_lower_hz: f32,
    band_upper_hz: f32,
    vibration: crate::geometry_msgs::Vector3,
    clipping: &'a [u32],
}

impl<'a> Default for VibrationBuilder<'a> {
    fn default() -> Self {
        Self {
            stamp: crate::builtin_interfaces::Time { sec: 0, nanosec: 0 },
            frame_id: std::borrow::Cow::Borrowed(""),
            measurement_type: 0,
            unit: 0,
            band_lower_hz: 0.0,
            band_upper_hz: 0.0,
            vibration: crate::geometry_msgs::Vector3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            clipping: &[],
        }
    }
}

impl<'a> VibrationBuilder<'a> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn stamp(&mut self, t: crate::builtin_interfaces::Time) -> &mut Self {
        self.stamp = t;
        self
    }
    pub fn frame_id(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.frame_id = s.into();
        self
    }
    pub fn measurement_type(&mut self, v: u8) -> &mut Self {
        self.measurement_type = v;
        self
    }
    pub fn unit(&mut self, v: u8) -> &mut Self {
        self.unit = v;
        self
    }
    pub fn band_lower_hz(&mut self, v: f32) -> &mut Self {
        self.band_lower_hz = v;
        self
    }
    pub fn band_upper_hz(&mut self, v: f32) -> &mut Self {
        self.band_upper_hz = v;
        self
    }
    pub fn vibration(&mut self, v: crate::geometry_msgs::Vector3) -> &mut Self {
        self.vibration = v;
        self
    }
    pub fn clipping(&mut self, v: &'a [u32]) -> &mut Self {
        self.clipping = v;
        self
    }

    fn size(&self) -> usize {
        use crate::builtin_interfaces::Time;
        use crate::geometry_msgs::Vector3;
        let mut s = CdrSizer::new();
        Time::size_cdr(&mut s);
        s.size_string(&self.frame_id);
        s.align(8);
        Vector3::size_cdr(&mut s);
        s.size_f32();
        s.size_f32();
        s.size_u8();
        s.size_u8();
        s.align(4);
        s.size_u32();
        for _ in self.clipping {
            s.size_u32();
        }
        s.size()
    }

    fn write_into(&self, buf: &mut [u8]) -> Result<(), CdrError> {
        let mut w = CdrWriter::new(buf)?;
        self.stamp.write_cdr(&mut w);
        w.write_string(&self.frame_id);
        self.vibration.write_cdr(&mut w);
        w.write_f32(self.band_lower_hz);
        w.write_f32(self.band_upper_hz);
        w.write_u8(self.measurement_type);
        w.write_u8(self.unit);
        w.write_u32(self.clipping.len() as u32);
        for v in self.clipping {
            w.write_u32(*v);
        }
        w.finish()
    }

    pub fn build(&self) -> Result<Vibration<Vec<u8>>, CdrError> {
        let mut buf = vec![0u8; self.size()];
        self.write_into(&mut buf)?;
        Vibration::from_cdr(buf)
    }

    pub fn encode_into_vec(&self, buf: &mut Vec<u8>) -> Result<(), CdrError> {
        buf.resize(self.size(), 0);
        self.write_into(buf)
    }

    pub fn encode_into_slice(&self, buf: &mut [u8]) -> Result<usize, CdrError> {
        let need = self.size();
        if buf.len() < need {
            return Err(CdrError::BufferTooShort {
                need,
                have: buf.len(),
            });
        }
        self.write_into(&mut buf[..need])?;
        Ok(need)
    }
}

impl<B: AsRef<[u8]> + AsMut<[u8]>> Vibration<B> {
    pub fn set_stamp(&mut self, t: crate::builtin_interfaces::Time) -> Result<(), CdrError> {
        let b = self.buf.as_mut();
        wr_i32(b, CDR_HEADER_SIZE, t.sec)?;
        wr_u32(b, CDR_HEADER_SIZE + 4, t.nanosec)
    }

    pub fn set_vibration(&mut self, v: crate::geometry_msgs::Vector3) -> Result<(), CdrError> {
        let b = self.buf.as_mut();
        let p = self.offsets[0];
        wr_f64(b, p, v.x)?;
        wr_f64(b, p + 8, v.y)?;
        wr_f64(b, p + 16, v.z)
    }

    pub fn set_band_lower_hz(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[0] + 24, v)
    }

    pub fn set_band_upper_hz(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[0] + 28, v)
    }

    pub fn set_measurement_type(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), self.offsets[0] + 32, v)
    }

    pub fn set_unit(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), self.offsets[0] + 33, v)
    }
}

// ── Shared helpers for the navigation types ─────────────────────────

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

const NAN_TWIST: Twist = Twist {
    linear: NAN_VECTOR3,
    angular: NAN_VECTOR3,
};

const ZERO_TIME: Time = Time { sec: 0, nanosec: 0 };

/// Read three consecutive `f64` values starting at `pos`.
#[inline]
fn rd_xyz(b: &[u8], pos: usize) -> (f64, f64, f64) {
    (rd_f64(b, pos), rd_f64(b, pos + 8), rd_f64(b, pos + 16))
}

/// Write three consecutive `f64` values starting at `pos`.
#[inline]
fn wr_xyz(b: &mut [u8], pos: usize, x: f64, y: f64, z: f64) -> Result<(), CdrError> {
    wr_f64(b, pos, x)?;
    wr_f64(b, pos + 8, y)?;
    wr_f64(b, pos + 16, z)
}

/// Read a `Twist` (six consecutive `f64` values) starting at `pos`.
#[inline]
fn rd_twist(b: &[u8], pos: usize) -> Twist {
    let (lx, ly, lz) = rd_xyz(b, pos);
    let (ax, ay, az) = rd_xyz(b, pos + 24);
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

/// Write a `Twist` (six consecutive `f64` values) starting at `pos`.
#[inline]
fn wr_twist(b: &mut [u8], pos: usize, t: Twist) -> Result<(), CdrError> {
    wr_xyz(b, pos, t.linear.x, t.linear.y, t.linear.z)?;
    wr_xyz(b, pos + 24, t.angular.x, t.angular.y, t.angular.z)
}

/// Write a `Time` (i32 + u32) at `pos`.
#[inline]
fn wr_time(b: &mut [u8], pos: usize, t: Time) -> Result<(), CdrError> {
    wr_i32(b, pos, t.sec)?;
    wr_u32(b, pos + 4, t.nanosec)
}

/// Read four consecutive `f32` values starting at `pos`.
#[inline]
fn rd_f32x4(b: &[u8], pos: usize) -> [f32; 4] {
    [
        rd_f32(b, pos),
        rd_f32(b, pos + 4),
        rd_f32(b, pos + 8),
        rd_f32(b, pos + 12),
    ]
}

/// Write four consecutive `f32` values starting at `pos`.
#[inline]
fn wr_f32x4(b: &mut [u8], pos: usize, v: [f32; 4]) -> Result<(), CdrError> {
    for (i, x) in v.into_iter().enumerate() {
        wr_f32(b, pos + i * 4, x)?;
    }
    Ok(())
}

// ── PointSeq<'a> ────────────────────────────────────────────────────

/// A sequence of `geometry_msgs/Point` values.
///
/// Holds either a caller-owned slice or the elements of a CDR sequence read
/// in place. Decoded messages return the in-place form; builders accept
/// either. Convert a slice with `PointSeq::from(&points[..])`.
#[derive(Copy, Clone, Debug)]
pub struct PointSeq<'a>(PointSeqRepr<'a>);

#[derive(Copy, Clone, Debug)]
enum PointSeqRepr<'a> {
    Points(&'a [Point]),
    /// Little-endian `f64` triples, 24 bytes per point.
    Cdr(&'a [u8]),
}

impl<'a> PointSeq<'a> {
    /// An empty sequence.
    pub const EMPTY: PointSeq<'static> = PointSeq(PointSeqRepr::Points(&[]));

    /// Wrap a caller-owned slice of points.
    #[inline]
    pub const fn new(points: &'a [Point]) -> Self {
        PointSeq(PointSeqRepr::Points(points))
    }

    /// Number of points.
    #[inline]
    pub fn len(&self) -> usize {
        match self.0 {
            PointSeqRepr::Points(p) => p.len(),
            PointSeqRepr::Cdr(b) => b.len() / Point::CDR_SIZE,
        }
    }

    /// Returns true if the sequence holds no points.
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// The point at `index`, or `None` when `index` is out of range.
    #[inline]
    pub fn get(&self, index: usize) -> Option<Point> {
        match self.0 {
            PointSeqRepr::Points(p) => p.get(index).copied(),
            PointSeqRepr::Cdr(b) => (index < b.len() / Point::CDR_SIZE).then(|| {
                let (x, y, z) = rd_xyz(b, index * Point::CDR_SIZE);
                Point { x, y, z }
            }),
        }
    }

    /// Iterate over the points without allocating.
    #[inline]
    pub fn iter(&self) -> PointSeqIter<'a> {
        PointSeqIter {
            seq: *self,
            next: 0,
        }
    }

    /// Collect the points into a `Vec`.
    pub fn to_vec(&self) -> Vec<Point> {
        self.iter().collect()
    }
}

impl Default for PointSeq<'_> {
    fn default() -> Self {
        PointSeq::EMPTY
    }
}

impl<'a> From<&'a [Point]> for PointSeq<'a> {
    fn from(points: &'a [Point]) -> Self {
        PointSeq::new(points)
    }
}

impl<'a, const N: usize> From<&'a [Point; N]> for PointSeq<'a> {
    fn from(points: &'a [Point; N]) -> Self {
        PointSeq::new(points)
    }
}

impl<'a> From<&'a Vec<Point>> for PointSeq<'a> {
    fn from(points: &'a Vec<Point>) -> Self {
        PointSeq::new(points)
    }
}

impl<'a> IntoIterator for PointSeq<'a> {
    type Item = Point;
    type IntoIter = PointSeqIter<'a>;

    fn into_iter(self) -> PointSeqIter<'a> {
        self.iter()
    }
}

impl<'a> IntoIterator for &PointSeq<'a> {
    type Item = Point;
    type IntoIter = PointSeqIter<'a>;

    fn into_iter(self) -> PointSeqIter<'a> {
        self.iter()
    }
}

/// Allocation-free iterator over a [`PointSeq`].
#[derive(Clone, Debug)]
pub struct PointSeqIter<'a> {
    seq: PointSeq<'a>,
    next: usize,
}

impl Iterator for PointSeqIter<'_> {
    type Item = Point;

    fn next(&mut self) -> Option<Point> {
        let p = self.seq.get(self.next)?;
        self.next += 1;
        Some(p)
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        let n = self.seq.len() - self.next;
        (n, Some(n))
    }
}

impl ExactSizeIterator for PointSeqIter<'_> {}

/// Read a `Point[]` sequence (u32 count, then 24-byte elements) as a
/// [`PointSeq`] over the buffer.
fn scan_point_seq<'a>(c: &mut CdrCursor<'a>) -> Result<PointSeq<'a>, CdrError> {
    let raw = c.read_u32()?;
    let count = c.check_seq_count(raw, Point::CDR_SIZE)?;
    if count > 0 {
        c.align(8);
    }
    Ok(PointSeq(PointSeqRepr::Cdr(
        c.read_raw(count * Point::CDR_SIZE)?,
    )))
}

fn write_point_seq(w: &mut CdrWriter<'_>, points: &PointSeq<'_>) {
    w.write_u32(points.len() as u32);
    for p in points {
        p.write_cdr(w);
    }
}

fn size_point_seq(s: &mut CdrSizer, count: usize) {
    s.size_u32();
    s.size_seq_8(count * 3);
}

/// Read a `float32[]` sequence (u32 count, then elements) as a slice over
/// the buffer.
fn scan_f32_seq<'a>(c: &mut CdrCursor<'a>) -> Result<&'a [f32], CdrError> {
    let raw = c.read_u32()?;
    let count = c.check_seq_count(raw, 4)?;
    Ok(rd_slice_f32(c.read_raw(count * 4)?, 0, count))
}

fn write_f32_seq(w: &mut CdrWriter<'_>, values: &[f32]) {
    w.write_u32(values.len() as u32);
    w.write_slice_f32(values);
}

fn size_f32_seq(s: &mut CdrSizer, count: usize) {
    s.size_u32();
    s.size_seq_4(count);
}

/// Read a `string[]` sequence, checking every element.
fn scan_string_seq(c: &mut CdrCursor<'_>) -> Result<(), CdrError> {
    let raw = c.read_u32()?;
    let count = c.check_seq_count(raw, 5)?;
    for _ in 0..count {
        c.read_string()?;
    }
    Ok(())
}

/// Collect a validated `string[]` sequence whose count is at `pos`.
fn rd_string_seq(b: &[u8], pos: usize) -> Vec<&str> {
    let mut c = CdrCursor::resume(b, pos);
    let count = c
        .read_u32()
        .expect("string sequence validated during from_cdr") as usize;
    (0..count)
        .map(|_| {
            c.read_string()
                .expect("string sequence validated during from_cdr")
        })
        .collect()
}

fn write_string_seq(w: &mut CdrWriter<'_>, values: &[&str]) {
    w.write_u32(values.len() as u32);
    for v in values {
        w.write_string(v);
    }
}

fn size_string_seq(s: &mut CdrSizer, values: &[&str]) {
    s.size_u32();
    for v in values {
        s.size_string(v);
    }
}

// ── Reason<B> — edgefirst_msgs/msg/Reason ───────────────────────────
//
// CDR layout, standalone:
//
//   code        CDR_HEADER_SIZE + 0  (u16)
//   subject     CDR_HEADER_SIZE + 2  (u8)
//   motion      CDR_HEADER_SIZE + 3  (u8)
//   side        CDR_HEADER_SIZE + 4  (u8)
//   label       CDR_HEADER_SIZE + 8  (string)
//   → pad to 4 → offsets[0]:
//   subject_id  offsets[0]           (u32)
//   → pad to 8 → offsets[1]:
//   position    offsets[1] + 0       (Point, 24 B)
//   distance    offsets[1] + 24      (f32)
//   along       offsets[1] + 28      (f32)
//   time_in     offsets[1] + 32      (f32)
//   time_out    offsets[1] + 36      (f32)
//   eta         offsets[1] + 40      (f32)
//   value       offsets[1] + 44      (f32)
//   limit       offsets[1] + 48      (f32)
//
// Nested in another message the same fields follow one another from the
// position the parent gives, with the same padding rules. A Reason ends on
// a 4-byte boundary.

/// Constants for [`Reason`] fields.
///
/// **Experimental:** values may change until the schema is finalized. The
/// number of a `CODE_*` value never changes.
pub mod reason {
    /// No reason; every other field is unset.
    pub const CODE_NONE: u16 = 0;

    /// Planner: the goal is not a position on the floor; refused.
    pub const CODE_GOAL_NOT_FINITE: u16 = 1;
    /// Planner, fixed mount: the goal is outside the grid; refused.
    pub const CODE_GOAL_OUTSIDE_GRID: u16 = 2;
    /// Planner, fixed mount: the goal is outside the floor the sensors see;
    /// refused.
    pub const CODE_GOAL_OUTSIDE_VIEW: u16 = 3;
    /// Planner: the footprint does not fit at the goal. `value` is the
    /// distance in metres to the suggested goal.
    pub const CODE_GOAL_BLOCKED: u16 = 4;
    /// Planner: the last goal or target sent was in a frame the planner
    /// cannot place.
    pub const CODE_GOAL_FRAME_UNKNOWN: u16 = 5;
    /// Planner, moving base: the goal is off the grid. `value` is the
    /// distance in metres from the path's end to the goal.
    pub const CODE_GOAL_BEYOND_GRID: u16 = 6;
    /// Planner: within the standoff of the target. `value` is the distance
    /// to the target and `limit` the standoff, in metres.
    pub const CODE_AT_STANDOFF: u16 = 7;

    /// Planner: the kept path failed its check; the subject is what blocks
    /// it.
    pub const CODE_PATH_BLOCKED: u16 = 20;
    /// Planner: no way as wide as the footprint reaches the goal. `value` is
    /// the widest gap and `limit` the width needed, in metres.
    pub const CODE_NO_OPENING: u16 = 21;
    /// Planner: the footprint is not clear at the start.
    pub const CODE_START_BLOCKED: u16 = 22;
    /// Planner: the costmap reports its view obstructed.
    pub const CODE_VIEW_OBSTRUCTED: u16 = 23;
    /// Planner: the path stops short of the goal at floor not seen. `value`
    /// is the distance short in metres.
    pub const CODE_UNSEEN_FLOOR: u16 = 24;
    /// Planner: no grid, or the last is past its deadline. `value` is its
    /// age in seconds.
    pub const CODE_NO_GRID: u16 = 25;
    /// Planner: the grid cannot be planned on. `value` is its cells and
    /// `limit` the cells allowed.
    pub const CODE_GRID_REFUSED: u16 = 26;
    /// Planner: a tracked obstacle is predicted in the corridor when the
    /// base reaches it. `value` is the overlap and `limit` the margin, in
    /// seconds.
    pub const CODE_COLLISION_PREDICTED: u16 = 27;
    /// Planner: the path stops at a passage that is not open. `value` is
    /// the time waited at it and `limit` the wait limit, in seconds.
    pub const CODE_PASSAGE_CLOSED: u16 = 28;

    /// Planner: the goal was set or moved.
    pub const CODE_NEW_GOAL: u16 = 40;
    /// Planner: another way was adopted; the subject is what it goes round.
    /// `value` is the extra distance in metres.
    pub const CODE_REROUTED: u16 = 41;
    /// Planner: a cheaper path replaced the kept one. `value` is the cost
    /// saved and `limit` the hold margin, in percent.
    pub const CODE_SHORTER_FOUND: u16 = 42;
    /// Planner: a path exists where none did.
    pub const CODE_OPENED: u16 = 43;
    /// Planner: the path was cut back to the part still clear. `value` is
    /// the distance removed in metres.
    pub const CODE_CUT_BACK: u16 = 44;
    /// Planner: the goal or target was cleared.
    pub const CODE_GOAL_CLEARED: u16 = 45;
    /// Planner: the grid's frame changed or its map began again, and the
    /// goal was placed afresh.
    pub const CODE_FRAME_CHANGED: u16 = 46;
    /// Planner: the base left the path and a path was planned from where it
    /// is. `value` is the distance and `limit` the hold distance, in metres.
    pub const CODE_OFF_PATH: u16 = 47;
    /// Planner: with no goal, the path was renewed as the base neared its
    /// end.
    pub const CODE_EXTENDED: u16 = 48;
    /// Planner: a target was taken, or one with another id replaced it.
    pub const CODE_TARGET_SET: u16 = 49;
    /// Planner: the path was planned again because the target moved.
    /// `value` is the distance moved and `limit` the tolerance, in metres.
    pub const CODE_TARGET_MOVED: u16 = 50;
    /// Planner: a passage on the way opened and the path leads through it.
    pub const CODE_PASSAGE_OPENED: u16 = 51;

    /// Planner: a tracked obstacle is predicted to reach the corridor.
    pub const CODE_WILL_ENTER: u16 = 60;
    /// Planner: a tracked obstacle is in the corridor now.
    pub const CODE_IN_CORRIDOR: u16 = 61;
    /// Planner: a tracked obstacle will have left before the base arrives.
    /// `value` is the time to spare and `limit` the margin, in seconds.
    pub const CODE_WILL_CLEAR: u16 = 62;
    /// Planner: a different path was found and not taken. `value` is the
    /// cost saved and `limit` the hold margin, in percent.
    pub const CODE_HELD: u16 = 63;
    /// Planner: the path avoids or pays for a class of surface. `value` is
    /// its cost and `limit` the cost of free floor.
    pub const CODE_SURFACE_COST: u16 = 64;
    /// Planner: arriving later lets a tracked obstacle pass, so the path is
    /// kept. `value` is the delay needed and `limit` the yield limit, in
    /// seconds.
    pub const CODE_YIELD: u16 = 65;
    /// Planner: the target is not observed and the path leads to its
    /// estimated position. `value` is the time in seconds since it was
    /// observed.
    pub const CODE_TARGET_HIDDEN: u16 = 66;
    /// Planner: the target is no longer estimated and the path leads to its
    /// last estimate. `value` is the time in seconds since it was observed.
    pub const CODE_TARGET_LOST: u16 = 67;
    /// Planner: no message about the target has arrived. `value` is the
    /// time in seconds since the last.
    pub const CODE_TARGET_SILENT: u16 = 68;
    /// Planner: the path crosses floor not seen. `value` is the length in
    /// metres of the path before it.
    pub const CODE_UNSEEN_AHEAD: u16 = 69;
    /// Planner: the path is longer than the cheapest so the target's
    /// position stays in view. `value` is the extra length in metres.
    pub const CODE_KEEPING_VIEW: u16 = 70;
    /// Planner: the path leads through a passage. `value` is the width open
    /// and `limit` the width needed, in metres.
    pub const CODE_PASSAGE_AHEAD: u16 = 71;

    /// Controller: the swept footprint reaches an obstacle. `value` is the
    /// free distance and `limit` the stopping distance, in metres.
    pub const CODE_OBSTACLE_AHEAD: u16 = 80;
    /// Controller: a turn on the spot would swing the footprint into an
    /// obstacle.
    pub const CODE_TURN_BLOCKED: u16 = 81;
    /// Controller: the sweep comes within the margin of a track's predicted
    /// position.
    pub const CODE_DYNAMIC_MARGIN: u16 = 82;
    /// Controller: the command moves into floor the sensors cannot see.
    pub const CODE_UNSEEN_DIRECTION: u16 = 83;
    /// Controller: obstacle data missing or past its deadline. `value` is
    /// its age in seconds.
    pub const CODE_DATA_STALE: u16 = 84;
    /// Controller: no pose to drive by.
    pub const CODE_NO_POSE: u16 = 85;
    /// Controller: a source sent a command that is not finite.
    pub const CODE_BAD_COMMAND: u16 = 86;
    /// Controller: an operator's stop is held.
    pub const CODE_OPERATOR_STOP: u16 = 87;
    /// Controller: stopped short of where a tracked obstacle crosses the
    /// path.
    pub const CODE_WAITING: u16 = 88;
    /// Controller: too little progress towards the goal in the progress
    /// window.
    pub const CODE_NO_PROGRESS: u16 = 89;
    /// Controller: at the goal.
    pub const CODE_ARRIVED: u16 = 90;
    /// Controller: the motion controller is not in its automatic mode.
    pub const CODE_NOT_IN_AUTO: u16 = 91;
    /// Controller: the follower is below its top speed. `value` is the cap
    /// in m/s.
    pub const CODE_SPEED_CAPPED: u16 = 92;
    /// Controller: slowing so a tracked obstacle has left the path first.
    /// `value` is the delay and `limit` the yield limit, in seconds.
    pub const CODE_YIELDING: u16 = 93;
    /// Controller: the turn is limited so the target's position stays in
    /// the sensors' view. `value` is its bearing and `limit` half the view,
    /// in degrees.
    pub const CODE_TURN_LIMITED: u16 = 94;
    /// Controller: at the standoff from the target. `value` is the distance
    /// to the target and `limit` the standoff, in metres.
    pub const CODE_HOLDING: u16 = 95;
    /// Controller: stopped short of a passage that is not open. `value` is
    /// the time stopped and `limit` the wait limit, in seconds.
    pub const CODE_AT_PASSAGE: u16 = 96;
    /// Controller: the base is driven from its transmitter while the
    /// motion controller is in its automatic mode.
    pub const CODE_MANUAL_OVERRIDE: u16 = 97;
    /// Controller: the goal is not driven to while the service is in
    /// `MODE_PREVIEW`.
    pub const CODE_PREVIEW: u16 = 98;

    /// Costmap: the service started or was reset.
    pub const CODE_MAP_STARTED: u16 = 100;
    /// Costmap: poses arrived and the map began in their fixed frame.
    pub const CODE_POSES_STARTED: u16 = 101;
    /// Costmap: scans arrived with no pose. `value` is the time without a
    /// pose and `limit` the limit, in seconds.
    pub const CODE_POSES_LOST: u16 = 102;
    /// Costmap: the source of poses began again with another origin in the
    /// same frame.
    pub const CODE_POSES_RESTARTED: u16 = 103;

    pub const SUBJECT_NONE: u8 = 0;
    /// An object standing on the floor.
    pub const SUBJECT_OBSTACLE: u8 = 1;
    /// A class of floor surface.
    pub const SUBJECT_SURFACE: u8 = 2;
    /// Floor missing: a drop or a hole.
    pub const SUBJECT_VOID: u8 = 3;
    /// Floor never observed.
    pub const SUBJECT_UNSEEN: u8 = 4;
    /// Floor hidden behind an obstacle.
    pub const SUBJECT_HIDDEN: u8 = 5;
    /// The edge of the grid.
    pub const SUBJECT_GRID_EDGE: u8 = 6;
    /// An input: missing, late or obstructed.
    pub const SUBJECT_SENSOR: u8 = 7;
    /// The target the planner holds.
    pub const SUBJECT_TARGET: u8 = 8;
    /// A door, a gate or another passage.
    pub const SUBJECT_PASSAGE: u8 = 9;

    pub const MOTION_UNKNOWN: u8 = 0;
    pub const MOTION_STATIONARY: u8 = 1;
    /// Closing on the path.
    pub const MOTION_TOWARDS: u8 = 2;
    pub const MOTION_AWAY: u8 = 3;
    /// Will enter the path and leave it.
    pub const MOTION_CROSSING: u8 = 4;
    /// Moving the way the path leads.
    pub const MOTION_ALONG: u8 = 5;
    /// Moving against the way the path leads.
    pub const MOTION_AGAINST: u8 = 6;

    pub const SIDE_UNKNOWN: u8 = 0;
    pub const SIDE_LEFT: u8 = 1;
    pub const SIDE_RIGHT: u8 = 2;
    /// On the path.
    pub const SIDE_AHEAD: u8 = 3;
}

/// Smallest encoded size of a Reason, used to bound sequence counts.
const REASON_MIN_LEN: usize = 68;

/// Bytes from the start of `position` to the end of a Reason.
const REASON_TAIL_LEN: usize = 52;

/// `edgefirst_msgs/msg/Reason`: why a navigation service is in a state or
/// changed its output.
///
/// **Experimental:** a draft schema for testing the navigation prototype.
/// Fields, constants and the CDR layout are likely to change, including
/// breaking changes, until the schema is finalized.
///
/// A `code()` of [`reason::CODE_NONE`] is no reason. Unset text is `""`,
/// unset scalars are NaN, unset enums and `subject_id()` are 0. `position()`
/// is in the frame of the header of the message that carries the reason.
pub struct Reason<B> {
    buf: B,
    offsets: [usize; 2],
}

impl<B> Reason<B> {
    /// Convert the buffer type without re-parsing the offset table.
    #[inline]
    pub fn map_buffer<C>(self, f: impl FnOnce(B) -> C) -> Reason<C> {
        Reason {
            buf: f(self.buf),
            offsets: self.offsets,
        }
    }
}

/// Zero-copy view of a Reason nested in another message.
///
/// Also the input the builders of those messages take. `Default` is the
/// unset reason: [`reason::CODE_NONE`], empty label, zero enums and
/// `subject_id`, NaN position and scalars.
#[derive(Copy, Clone, Debug)]
pub struct ReasonView<'a> {
    /// One of the [`reason`] `CODE_*` values.
    pub code: u16,
    /// One of the [`reason`] `SUBJECT_*` values.
    pub subject: u8,
    /// One of the [`reason`] `MOTION_*` values.
    pub motion: u8,
    /// One of the [`reason`] `SIDE_*` values.
    pub side: u8,
    /// Label of the subject's class.
    pub label: &'a str,
    /// Identity of the subject: the `ObstacleTrack` id for
    /// [`reason::SUBJECT_OBSTACLE`], the `Target` id for
    /// [`reason::SUBJECT_TARGET`], the `Passage` id for
    /// [`reason::SUBJECT_PASSAGE`]; 0 when unset.
    pub subject_id: u32,
    /// Position of the subject.
    pub position: Point,
    /// Distance in metres from the base to the subject along the floor.
    pub distance: f32,
    /// Distance in metres along the published path from its start.
    pub along: f32,
    /// Seconds until the subject reaches the path's corridor.
    pub time_in: f32,
    /// Seconds until the subject has left the path's corridor.
    pub time_out: f32,
    /// Seconds until the base reaches the point `along` the path.
    pub eta: f32,
    /// Magnitude of the code, in the unit the code names.
    pub value: f32,
    /// Threshold `value` was compared with.
    pub limit: f32,
}

impl Default for ReasonView<'_> {
    fn default() -> Self {
        ReasonView {
            code: reason::CODE_NONE,
            subject: reason::SUBJECT_NONE,
            motion: reason::MOTION_UNKNOWN,
            side: reason::SIDE_UNKNOWN,
            label: "",
            subject_id: 0,
            position: NAN_POINT,
            distance: f32::NAN,
            along: f32::NAN,
            time_in: f32::NAN,
            time_out: f32::NAN,
            eta: f32::NAN,
            value: f32::NAN,
            limit: f32::NAN,
        }
    }
}

pub(crate) fn scan_reason_element<'a>(c: &mut CdrCursor<'a>) -> Result<ReasonView<'a>, CdrError> {
    let code = c.read_u16()?;
    let subject = c.read_u8()?;
    let motion = c.read_u8()?;
    let side = c.read_u8()?;
    let label = c.read_string()?;
    let subject_id = c.read_u32()?;
    let position = Point::read_cdr(c)?;
    let distance = c.read_f32()?;
    let along = c.read_f32()?;
    let time_in = c.read_f32()?;
    let time_out = c.read_f32()?;
    let eta = c.read_f32()?;
    let value = c.read_f32()?;
    let limit = c.read_f32()?;
    Ok(ReasonView {
        code,
        subject,
        motion,
        side,
        label,
        subject_id,
        position,
        distance,
        along,
        time_in,
        time_out,
        eta,
        value,
        limit,
    })
}

pub(crate) fn write_reason_element(w: &mut CdrWriter<'_>, r: &ReasonView<'_>) {
    w.write_u16(r.code);
    w.write_u8(r.subject);
    w.write_u8(r.motion);
    w.write_u8(r.side);
    w.write_string(r.label);
    w.write_u32(r.subject_id);
    r.position.write_cdr(w);
    w.write_f32(r.distance);
    w.write_f32(r.along);
    w.write_f32(r.time_in);
    w.write_f32(r.time_out);
    w.write_f32(r.eta);
    w.write_f32(r.value);
    w.write_f32(r.limit);
}

pub(crate) fn size_reason_element(s: &mut CdrSizer, label: &str) {
    s.size_u16();
    s.size_u8();
    s.size_u8();
    s.size_u8();
    s.size_string(label);
    s.size_u32();
    Point::size_cdr(s);
    s.size_raw(REASON_TAIL_LEN - Point::CDR_SIZE);
}

/// Read a validated Reason that starts at `pos`.
fn rd_reason(b: &[u8], pos: usize) -> ReasonView<'_> {
    scan_reason_element(&mut CdrCursor::resume(b, pos)).expect("reason validated during from_cdr")
}

impl<'a> Reason<&'a [u8]> {
    /// Parse a standalone Reason CDR buffer into a view that borrows `buf`.
    ///
    /// # Errors
    /// Returns a [`CdrError`] if the buffer is truncated or malformed.
    pub fn from_cdr_as_view(buf: &'a [u8]) -> Result<ReasonView<'a>, CdrError> {
        let mut c = CdrCursor::new(buf)?;
        scan_reason_element(&mut c)
    }
}

impl<B: AsRef<[u8]>> Reason<B> {
    /// Wraps a CDR buffer, validating that every field is present.
    ///
    /// # Errors
    /// Returns a [`CdrError`] if the buffer is truncated or malformed.
    pub fn from_cdr(buf: B) -> Result<Self, CdrError> {
        let mut c = CdrCursor::new(buf.as_ref())?;
        c.read_u16()?;
        c.read_u8()?;
        c.read_u8()?;
        c.read_u8()?;
        let _ = c.read_string()?;
        c.align(4);
        let o0 = c.offset();
        c.read_u32()?;
        c.align(8);
        let o1 = c.offset();
        c.skip(REASON_TAIL_LEN)?;
        Ok(Reason {
            offsets: [o0, o1],
            buf,
        })
    }

    /// One of the [`reason`] `CODE_*` values.
    #[inline]
    pub fn code(&self) -> u16 {
        rd_u16(self.buf.as_ref(), CDR_HEADER_SIZE)
    }
    /// One of the [`reason`] `SUBJECT_*` values.
    #[inline]
    pub fn subject(&self) -> u8 {
        rd_u8(self.buf.as_ref(), CDR_HEADER_SIZE + 2)
    }
    /// One of the [`reason`] `MOTION_*` values.
    #[inline]
    pub fn motion(&self) -> u8 {
        rd_u8(self.buf.as_ref(), CDR_HEADER_SIZE + 3)
    }
    /// One of the [`reason`] `SIDE_*` values.
    #[inline]
    pub fn side(&self) -> u8 {
        rd_u8(self.buf.as_ref(), CDR_HEADER_SIZE + 4)
    }
    /// Label of the subject's class; `""` when unset.
    pub fn label(&self) -> &str {
        rd_string(self.buf.as_ref(), CDR_HEADER_SIZE + 8).0
    }
    /// Identity of the subject: the `ObstacleTrack` id for
    /// [`reason::SUBJECT_OBSTACLE`], the `Target` id for
    /// [`reason::SUBJECT_TARGET`], the `Passage` id for
    /// [`reason::SUBJECT_PASSAGE`]; 0 when unset.
    pub fn subject_id(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[0])
    }
    /// Position of the subject; NaN when unset.
    pub fn position(&self) -> Point {
        let (x, y, z) = rd_xyz(self.buf.as_ref(), self.offsets[1]);
        Point { x, y, z }
    }
    /// Distance in metres from the base to the subject; NaN when unset.
    pub fn distance(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[1] + 24)
    }
    /// Distance in metres along the published path; NaN when unset.
    pub fn along(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[1] + 28)
    }
    /// Seconds until the subject reaches the corridor; NaN when unset.
    pub fn time_in(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[1] + 32)
    }
    /// Seconds until the subject has left the corridor; NaN when unset.
    pub fn time_out(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[1] + 36)
    }
    /// Seconds until the base reaches the point `along` the path; NaN when
    /// unset.
    pub fn eta(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[1] + 40)
    }
    /// Magnitude of the code, in the unit the code names; NaN when unset.
    pub fn value(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[1] + 44)
    }
    /// Threshold `value()` was compared with; NaN when unset.
    pub fn limit(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[1] + 48)
    }

    /// Every field as a [`ReasonView`] borrowing this message.
    pub fn as_view(&self) -> ReasonView<'_> {
        rd_reason(self.buf.as_ref(), CDR_HEADER_SIZE)
    }

    #[inline]
    pub fn as_cdr(&self) -> &[u8] {
        self.buf.as_ref()
    }
    pub fn to_cdr(&self) -> Vec<u8> {
        self.buf.as_ref().to_vec()
    }
}

impl Reason<Vec<u8>> {
    pub fn into_cdr(self) -> Vec<u8> {
        self.buf
    }

    /// Start a new [`ReasonBuilder`]. Every field defaults to its unset
    /// value, as [`ReasonView::default`].
    pub fn builder<'a>() -> ReasonBuilder<'a> {
        ReasonBuilder::new()
    }
}

// ── ReasonBuilder<'a> ───────────────────────────────────────────────

/// Builder for `Reason<Vec<u8>>` with buffer-reuse finalizers.
pub struct ReasonBuilder<'a> {
    code: u16,
    subject: u8,
    motion: u8,
    side: u8,
    label: std::borrow::Cow<'a, str>,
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

impl<'a> Default for ReasonBuilder<'a> {
    fn default() -> Self {
        Self {
            code: reason::CODE_NONE,
            subject: reason::SUBJECT_NONE,
            motion: reason::MOTION_UNKNOWN,
            side: reason::SIDE_UNKNOWN,
            label: std::borrow::Cow::Borrowed(""),
            subject_id: 0,
            position: NAN_POINT,
            distance: f32::NAN,
            along: f32::NAN,
            time_in: f32::NAN,
            time_out: f32::NAN,
            eta: f32::NAN,
            value: f32::NAN,
            limit: f32::NAN,
        }
    }
}

impl<'a> ReasonBuilder<'a> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn code(&mut self, v: u16) -> &mut Self {
        self.code = v;
        self
    }
    pub fn subject(&mut self, v: u8) -> &mut Self {
        self.subject = v;
        self
    }
    pub fn motion(&mut self, v: u8) -> &mut Self {
        self.motion = v;
        self
    }
    pub fn side(&mut self, v: u8) -> &mut Self {
        self.side = v;
        self
    }
    pub fn label(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.label = s.into();
        self
    }
    pub fn subject_id(&mut self, v: u32) -> &mut Self {
        self.subject_id = v;
        self
    }
    pub fn position(&mut self, p: Point) -> &mut Self {
        self.position = p;
        self
    }
    pub fn distance(&mut self, v: f32) -> &mut Self {
        self.distance = v;
        self
    }
    pub fn along(&mut self, v: f32) -> &mut Self {
        self.along = v;
        self
    }
    pub fn time_in(&mut self, v: f32) -> &mut Self {
        self.time_in = v;
        self
    }
    pub fn time_out(&mut self, v: f32) -> &mut Self {
        self.time_out = v;
        self
    }
    pub fn eta(&mut self, v: f32) -> &mut Self {
        self.eta = v;
        self
    }
    pub fn value(&mut self, v: f32) -> &mut Self {
        self.value = v;
        self
    }
    pub fn limit(&mut self, v: f32) -> &mut Self {
        self.limit = v;
        self
    }

    /// The fields set so far as a [`ReasonView`] borrowing this builder.
    pub fn as_view(&self) -> ReasonView<'_> {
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

    fn size(&self) -> usize {
        let mut s = CdrSizer::new();
        size_reason_element(&mut s, &self.label);
        s.size()
    }

    fn write_into(&self, buf: &mut [u8]) -> Result<(), CdrError> {
        let mut w = CdrWriter::new(buf)?;
        write_reason_element(&mut w, &self.as_view());
        w.finish()
    }

    pub fn build(&self) -> Result<Reason<Vec<u8>>, CdrError> {
        let mut buf = vec![0u8; self.size()];
        self.write_into(&mut buf)?;
        Reason::from_cdr(buf)
    }

    pub fn encode_into_vec(&self, buf: &mut Vec<u8>) -> Result<(), CdrError> {
        buf.resize(self.size(), 0);
        self.write_into(buf)
    }

    pub fn encode_into_slice(&self, buf: &mut [u8]) -> Result<usize, CdrError> {
        let need = self.size();
        if buf.len() < need {
            return Err(CdrError::BufferTooShort {
                need,
                have: buf.len(),
            });
        }
        self.write_into(&mut buf[..need])?;
        Ok(need)
    }
}

impl<B: AsRef<[u8]> + AsMut<[u8]>> Reason<B> {
    pub fn set_code(&mut self, v: u16) -> Result<(), CdrError> {
        wr_u16(self.buf.as_mut(), CDR_HEADER_SIZE, v)
    }
    pub fn set_subject(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), CDR_HEADER_SIZE + 2, v)
    }
    pub fn set_motion(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), CDR_HEADER_SIZE + 3, v)
    }
    pub fn set_side(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), CDR_HEADER_SIZE + 4, v)
    }
    pub fn set_subject_id(&mut self, v: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), self.offsets[0], v)
    }
    pub fn set_position(&mut self, p: Point) -> Result<(), CdrError> {
        wr_xyz(self.buf.as_mut(), self.offsets[1], p.x, p.y, p.z)
    }
    pub fn set_distance(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[1] + 24, v)
    }
    pub fn set_along(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[1] + 28, v)
    }
    pub fn set_time_in(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[1] + 32, v)
    }
    pub fn set_time_out(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[1] + 36, v)
    }
    pub fn set_eta(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[1] + 40, v)
    }
    pub fn set_value(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[1] + 44, v)
    }
    pub fn set_limit(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[1] + 48, v)
    }
}

// ── Target<B> — edgefirst_msgs/msg/Target ───────────────────────────
//
// CDR layout, standalone: Header → pad to 4 → offsets[0]:
//
//   id                   offsets[0] + 0   (u32)
//   state                offsets[0] + 4   (u8)
//   sources              offsets[0] + 5   (u8)
//   label                offsets[0] + 8   (string)
//   → pad to 4 → offsets[1]:
//   confidence           offsets[1] + 0   (f32)
//   track_id             offsets[1] + 4   (u32)
//   → pad to 8 → offsets[2]:
//   position             offsets[2] + 0   (Point, 24 B)
//   velocity             offsets[2] + 24  (Vector3, 24 B)
//   position_covariance  offsets[2] + 48  (f32[4])
//   radius               offsets[2] + 64  (f32)
//   standoff             offsets[2] + 68  (f32)
//   unseen               offsets[2] + 72  (f32)
//
// Nested in another message the same fields follow one another from the
// position the parent gives, with the same padding rules. A Target ends on
// a 4-byte boundary.

/// Constants for [`Target`] fields.
///
/// **Experimental:** values may change until the schema is finalized.
pub mod target {
    /// No target; a receiver drops the one it holds.
    pub const STATE_NONE: u8 = 0;
    /// Observed.
    pub const STATE_OBSERVED: u8 = 1;
    /// Not observed; position and velocity are estimates.
    pub const STATE_PREDICTED: u8 = 2;
    /// No longer estimated; position is the last estimate.
    pub const STATE_LOST: u8 = 3;

    /// `sources` bit: LiDAR.
    pub const SOURCE_LIDAR: u8 = 1;
    /// `sources` bit: camera.
    pub const SOURCE_CAMERA: u8 = 2;
    /// `sources` bit: radar.
    pub const SOURCE_RADAR: u8 = 4;
    /// `sources` bit: a fiducial marker.
    pub const SOURCE_MARKER: u8 = 8;
    /// `sources` bit: a radio tag.
    pub const SOURCE_RADIO: u8 = 16;
    /// `sources` bit: chosen by a person.
    pub const SOURCE_OPERATOR: u8 = 32;
}

/// Bytes from the start of `position` to the end of a Target.
const TARGET_TAIL_LEN: usize = 76;

/// `edgefirst_msgs/msg/Target`: something for the robot to go to and stay
/// near.
///
/// **Experimental:** a draft schema for testing the navigation prototype.
/// Fields, constants and the CDR layout are likely to change, including
/// breaking changes, until the schema is finalized.
///
/// `stamp()` is the time the position is for. `position()` and `velocity()`
/// are on the floor, in the frame named by `frame_id()`. Unknown scalars are
/// NaN; an unknown label is `""`; an unknown `track_id()` is 0.
pub struct Target<B> {
    buf: B,
    offsets: [usize; 3],
}

impl<B> Target<B> {
    /// Convert the buffer type without re-parsing the offset table.
    #[inline]
    pub fn map_buffer<C>(self, f: impl FnOnce(B) -> C) -> Target<C> {
        Target {
            buf: f(self.buf),
            offsets: self.offsets,
        }
    }
}

/// Zero-copy view of a Target nested in another message.
///
/// Also the input the builders of those messages take. `Default` is no
/// target: zero stamp, empty frame id and label, [`target::STATE_NONE`],
/// zero `id`, `sources` and `track_id`, NaN for every other scalar.
#[derive(Copy, Clone, Debug)]
pub struct TargetView<'a> {
    /// Time the position is for.
    pub stamp: Time,
    /// Frame of `position` and `velocity`.
    pub frame_id: &'a str,
    /// Identity of the target, chosen by its publisher.
    pub id: u32,
    /// One of the [`target`] `STATE_*` values.
    pub state: u8,
    /// Bitmask of [`target`] `SOURCE_*` values.
    pub sources: u8,
    /// Label of the target's class.
    pub label: &'a str,
    /// Confidence from 0 to 1 that the estimate is of the intended target.
    pub confidence: f32,
    /// `ObstacleTrack` id of the target; 0 when unknown.
    pub track_id: u32,
    /// Position of the centre of the target.
    pub position: Point,
    /// Velocity in m/s.
    pub velocity: Vector3,
    /// Covariance of position in x and y, 2 by 2, row-major, in m².
    pub position_covariance: [f32; 4],
    /// Radius in metres of the target on the floor.
    pub radius: f32,
    /// Distance in metres to keep from `position`; 0 to go to it, NaN for
    /// the receiver's setting.
    pub standoff: f32,
    /// Seconds since the target was last observed; 0 while observed.
    pub unseen: f32,
}

impl Default for TargetView<'_> {
    fn default() -> Self {
        TargetView {
            stamp: ZERO_TIME,
            frame_id: "",
            id: 0,
            state: target::STATE_NONE,
            sources: 0,
            label: "",
            confidence: f32::NAN,
            track_id: 0,
            position: NAN_POINT,
            velocity: NAN_VECTOR3,
            position_covariance: [f32::NAN; 4],
            radius: f32::NAN,
            standoff: f32::NAN,
            unseen: f32::NAN,
        }
    }
}

pub(crate) fn scan_target_element<'a>(c: &mut CdrCursor<'a>) -> Result<TargetView<'a>, CdrError> {
    let stamp = Time::read_cdr(c)?;
    let frame_id = c.read_string()?;
    let id = c.read_u32()?;
    let state = c.read_u8()?;
    let sources = c.read_u8()?;
    let label = c.read_string()?;
    let confidence = c.read_f32()?;
    let track_id = c.read_u32()?;
    let position = Point::read_cdr(c)?;
    let velocity = Vector3::read_cdr(c)?;
    let position_covariance = scan_f32x4(c)?;
    let radius = c.read_f32()?;
    let standoff = c.read_f32()?;
    let unseen = c.read_f32()?;
    Ok(TargetView {
        stamp,
        frame_id,
        id,
        state,
        sources,
        label,
        confidence,
        track_id,
        position,
        velocity,
        position_covariance,
        radius,
        standoff,
        unseen,
    })
}

pub(crate) fn write_target_element(w: &mut CdrWriter<'_>, t: &TargetView<'_>) {
    t.stamp.write_cdr(w);
    w.write_string(t.frame_id);
    w.write_u32(t.id);
    w.write_u8(t.state);
    w.write_u8(t.sources);
    w.write_string(t.label);
    w.write_f32(t.confidence);
    w.write_u32(t.track_id);
    t.position.write_cdr(w);
    t.velocity.write_cdr(w);
    for v in t.position_covariance {
        w.write_f32(v);
    }
    w.write_f32(t.radius);
    w.write_f32(t.standoff);
    w.write_f32(t.unseen);
}

pub(crate) fn size_target_element(s: &mut CdrSizer, frame_id: &str, label: &str) {
    Time::size_cdr(s);
    s.size_string(frame_id);
    s.size_u32();
    s.size_u8();
    s.size_u8();
    s.size_string(label);
    s.size_f32();
    s.size_u32();
    Point::size_cdr(s);
    s.size_raw(TARGET_TAIL_LEN - Point::CDR_SIZE);
}

/// Read a validated Target that starts at `pos`.
fn rd_target(b: &[u8], pos: usize) -> TargetView<'_> {
    scan_target_element(&mut CdrCursor::resume(b, pos)).expect("target validated during from_cdr")
}

impl<'a> Target<&'a [u8]> {
    /// Parse a standalone Target CDR buffer into a view that borrows `buf`.
    ///
    /// # Errors
    /// Returns a [`CdrError`] if the buffer is truncated or malformed.
    pub fn from_cdr_as_view(buf: &'a [u8]) -> Result<TargetView<'a>, CdrError> {
        let mut c = CdrCursor::new(buf)?;
        scan_target_element(&mut c)
    }
}

impl<B: AsRef<[u8]>> Target<B> {
    /// Wraps a CDR buffer, validating that every field is present.
    ///
    /// # Errors
    /// Returns a [`CdrError`] if the buffer is truncated or malformed.
    pub fn from_cdr(buf: B) -> Result<Self, CdrError> {
        let header = Header::<&[u8]>::from_cdr(buf.as_ref())?;
        let mut c = CdrCursor::resume(buf.as_ref(), header.end_offset());
        c.align(4);
        let o0 = c.offset();
        c.read_u32()?;
        c.read_u8()?;
        c.read_u8()?;
        let _ = c.read_string()?;
        c.align(4);
        let o1 = c.offset();
        c.read_f32()?;
        c.read_u32()?;
        c.align(8);
        let o2 = c.offset();
        c.skip(TARGET_TAIL_LEN)?;
        Ok(Target {
            offsets: [o0, o1, o2],
            buf,
        })
    }

    pub fn header(&self) -> Header<&[u8]> {
        Header::from_cdr(self.buf.as_ref()).expect("header bytes validated during from_cdr")
    }
    /// Time the position is for.
    pub fn stamp(&self) -> Time {
        rd_time(self.buf.as_ref(), CDR_HEADER_SIZE)
    }
    /// Frame of `position()` and `velocity()`.
    pub fn frame_id(&self) -> &str {
        rd_string(self.buf.as_ref(), CDR_HEADER_SIZE + 8).0
    }
    /// Identity of the target, chosen by its publisher.
    pub fn id(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[0])
    }
    /// One of the [`target`] `STATE_*` values.
    pub fn state(&self) -> u8 {
        rd_u8(self.buf.as_ref(), self.offsets[0] + 4)
    }
    /// Bitmask of [`target`] `SOURCE_*` values.
    pub fn sources(&self) -> u8 {
        rd_u8(self.buf.as_ref(), self.offsets[0] + 5)
    }
    /// Label of the target's class; `""` when unknown.
    pub fn label(&self) -> &str {
        rd_string(self.buf.as_ref(), self.offsets[0] + 8).0
    }
    /// Confidence from 0 to 1 that the estimate is of the intended target.
    pub fn confidence(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[1])
    }
    /// `ObstacleTrack` id of the target; 0 when unknown.
    pub fn track_id(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[1] + 4)
    }
    /// Position of the centre of the target.
    pub fn position(&self) -> Point {
        let (x, y, z) = rd_xyz(self.buf.as_ref(), self.offsets[2]);
        Point { x, y, z }
    }
    /// Velocity in m/s.
    pub fn velocity(&self) -> Vector3 {
        let (x, y, z) = rd_xyz(self.buf.as_ref(), self.offsets[2] + 24);
        Vector3 { x, y, z }
    }
    /// Covariance of position in x and y, 2 by 2, row-major, in m².
    pub fn position_covariance(&self) -> [f32; 4] {
        rd_f32x4(self.buf.as_ref(), self.offsets[2] + 48)
    }
    /// Radius in metres of the target on the floor.
    pub fn radius(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[2] + 64)
    }
    /// Distance in metres to keep from `position()`; 0 to go to it, NaN for
    /// the receiver's setting.
    pub fn standoff(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[2] + 68)
    }
    /// Seconds since the target was last observed; 0 while observed.
    pub fn unseen(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[2] + 72)
    }

    /// Every field as a [`TargetView`] borrowing this message.
    pub fn as_view(&self) -> TargetView<'_> {
        rd_target(self.buf.as_ref(), CDR_HEADER_SIZE)
    }

    #[inline]
    pub fn as_cdr(&self) -> &[u8] {
        self.buf.as_ref()
    }
    pub fn to_cdr(&self) -> Vec<u8> {
        self.buf.as_ref().to_vec()
    }
}

impl Target<Vec<u8>> {
    pub fn into_cdr(self) -> Vec<u8> {
        self.buf
    }

    /// Start a new [`TargetBuilder`]. Every field defaults to its unset
    /// value, as [`TargetView::default`].
    pub fn builder<'a>() -> TargetBuilder<'a> {
        TargetBuilder::new()
    }
}

// ── TargetBuilder<'a> ───────────────────────────────────────────────

/// Builder for `Target<Vec<u8>>` with buffer-reuse finalizers.
pub struct TargetBuilder<'a> {
    stamp: Time,
    frame_id: std::borrow::Cow<'a, str>,
    id: u32,
    state: u8,
    sources: u8,
    label: std::borrow::Cow<'a, str>,
    confidence: f32,
    track_id: u32,
    position: Point,
    velocity: Vector3,
    position_covariance: [f32; 4],
    radius: f32,
    standoff: f32,
    unseen: f32,
}

impl<'a> Default for TargetBuilder<'a> {
    fn default() -> Self {
        Self {
            stamp: ZERO_TIME,
            frame_id: std::borrow::Cow::Borrowed(""),
            id: 0,
            state: target::STATE_NONE,
            sources: 0,
            label: std::borrow::Cow::Borrowed(""),
            confidence: f32::NAN,
            track_id: 0,
            position: NAN_POINT,
            velocity: NAN_VECTOR3,
            position_covariance: [f32::NAN; 4],
            radius: f32::NAN,
            standoff: f32::NAN,
            unseen: f32::NAN,
        }
    }
}

impl<'a> TargetBuilder<'a> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn stamp(&mut self, t: Time) -> &mut Self {
        self.stamp = t;
        self
    }
    pub fn frame_id(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.frame_id = s.into();
        self
    }
    pub fn id(&mut self, v: u32) -> &mut Self {
        self.id = v;
        self
    }
    pub fn state(&mut self, v: u8) -> &mut Self {
        self.state = v;
        self
    }
    pub fn sources(&mut self, v: u8) -> &mut Self {
        self.sources = v;
        self
    }
    pub fn label(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.label = s.into();
        self
    }
    pub fn confidence(&mut self, v: f32) -> &mut Self {
        self.confidence = v;
        self
    }
    pub fn track_id(&mut self, v: u32) -> &mut Self {
        self.track_id = v;
        self
    }
    pub fn position(&mut self, p: Point) -> &mut Self {
        self.position = p;
        self
    }
    pub fn velocity(&mut self, v: Vector3) -> &mut Self {
        self.velocity = v;
        self
    }
    pub fn position_covariance(&mut self, v: [f32; 4]) -> &mut Self {
        self.position_covariance = v;
        self
    }
    pub fn radius(&mut self, v: f32) -> &mut Self {
        self.radius = v;
        self
    }
    pub fn standoff(&mut self, v: f32) -> &mut Self {
        self.standoff = v;
        self
    }
    pub fn unseen(&mut self, v: f32) -> &mut Self {
        self.unseen = v;
        self
    }

    /// The fields set so far as a [`TargetView`] borrowing this builder.
    pub fn as_view(&self) -> TargetView<'_> {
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

    fn size(&self) -> usize {
        let mut s = CdrSizer::new();
        size_target_element(&mut s, &self.frame_id, &self.label);
        s.size()
    }

    fn write_into(&self, buf: &mut [u8]) -> Result<(), CdrError> {
        let mut w = CdrWriter::new(buf)?;
        write_target_element(&mut w, &self.as_view());
        w.finish()
    }

    pub fn build(&self) -> Result<Target<Vec<u8>>, CdrError> {
        let mut buf = vec![0u8; self.size()];
        self.write_into(&mut buf)?;
        Target::from_cdr(buf)
    }

    pub fn encode_into_vec(&self, buf: &mut Vec<u8>) -> Result<(), CdrError> {
        buf.resize(self.size(), 0);
        self.write_into(buf)
    }

    pub fn encode_into_slice(&self, buf: &mut [u8]) -> Result<usize, CdrError> {
        let need = self.size();
        if buf.len() < need {
            return Err(CdrError::BufferTooShort {
                need,
                have: buf.len(),
            });
        }
        self.write_into(&mut buf[..need])?;
        Ok(need)
    }
}

impl<B: AsRef<[u8]> + AsMut<[u8]>> Target<B> {
    pub fn set_stamp(&mut self, t: Time) -> Result<(), CdrError> {
        wr_time(self.buf.as_mut(), CDR_HEADER_SIZE, t)
    }
    pub fn set_id(&mut self, v: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), self.offsets[0], v)
    }
    pub fn set_state(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), self.offsets[0] + 4, v)
    }
    pub fn set_sources(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), self.offsets[0] + 5, v)
    }
    pub fn set_confidence(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[1], v)
    }
    pub fn set_track_id(&mut self, v: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), self.offsets[1] + 4, v)
    }
    pub fn set_position(&mut self, p: Point) -> Result<(), CdrError> {
        wr_xyz(self.buf.as_mut(), self.offsets[2], p.x, p.y, p.z)
    }
    pub fn set_velocity(&mut self, v: Vector3) -> Result<(), CdrError> {
        wr_xyz(self.buf.as_mut(), self.offsets[2] + 24, v.x, v.y, v.z)
    }
    pub fn set_position_covariance(&mut self, v: [f32; 4]) -> Result<(), CdrError> {
        wr_f32x4(self.buf.as_mut(), self.offsets[2] + 48, v)
    }
    pub fn set_radius(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[2] + 64, v)
    }
    pub fn set_standoff(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[2] + 68, v)
    }
    pub fn set_unseen(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[2] + 72, v)
    }
}

// ── CostmapStatus<B> — edgefirst_msgs/msg/CostmapStatus ─────────────
//
// CDR layout: Header → pad to 4 → offsets[0], then at constant deltas:
//
//   reset_stamp        +0   (Time, 8 B)
//   scans_processed    +8   (u32)
//   scans_skipped      +12  (u32)
//   scans_dropped      +16  (u32)
//   class_misses       +20  (u32)
//   conflicts          +24  (u32)
//   flags              +28  (u32)
//   trusted_range      +32  (f32)
//   pose_source        +36  (u8)
//   source_mode        +37  (u8)
//   lidar_health       +38  (u8)
//   camera_health      +39  (u8)
//   imu_health         +40  (u8)
//   map_stamp          +44  (Time, 8 B)
//   last_change        +52  (Reason, variable)
//
// then offsets[1], at constant deltas:
//
//   last_change_stamp  +0   (Time, 8 B)
//   blind_range        +8   (f32)
//   tracks             +12  (u32)

/// Constants for [`CostmapStatus`] fields.
///
/// **Experimental:** values may change until the schema is finalized.
pub mod costmap_status {
    /// `flags` bit: pose extrapolated from the last pose and twist.
    pub const FLAG_POSE_EXTRAPOLATED: u32 = 1;
    /// `flags` bit: grid built from this scan alone, with no accumulation.
    pub const FLAG_SINGLE_SCAN: u32 = 2;
    /// `flags` bit: this scan was used with class unknown.
    pub const FLAG_CLASS_MISS: u32 = 4;
    /// `flags` bit: something near the sensor hides much of its view.
    pub const FLAG_OBSTRUCTED: u32 = 8;

    pub const POSE_SOURCE_UNKNOWN: u8 = 0;
    pub const POSE_SOURCE_ODOMETRY: u8 = 1;
    pub const POSE_SOURCE_EXTERNAL: u8 = 2;
    pub const POSE_SOURCE_STATIC: u8 = 3;
    pub const POSE_SOURCE_NONE: u8 = 4;

    pub const SOURCE_UNKNOWN: u8 = 0;
    pub const SOURCE_LIDAR_CAMERA: u8 = 1;
    pub const SOURCE_LIDAR: u8 = 2;
    pub const SOURCE_CAMERA: u8 = 3;
    pub const SOURCE_NONE: u8 = 4;

    pub const HEALTH_UNKNOWN: u8 = 0;
    pub const HEALTH_OK: u8 = 1;
    pub const HEALTH_STALE: u8 = 2;
    pub const HEALTH_MISSING: u8 = 3;
}

/// `edgefirst_msgs/msg/CostmapStatus`: counters and state published by the
/// costmap service with each grid.
///
/// **Experimental:** a draft schema for testing the navigation prototype.
/// Fields, constants and the CDR layout are likely to change, including
/// breaking changes, until the schema is finalized.
///
/// `stamp()` is the stamp of the source scan. Counters count from
/// `reset_stamp()`. Unknown scalars are NaN; unknown enums are 0. A reason
/// with code [`reason::CODE_NONE`] is no reason.
pub struct CostmapStatus<B> {
    buf: B,
    offsets: [usize; 2],
}

/// Bytes from `reset_stamp` to the start of `last_change`.
const COSTMAP_STATUS_FIXED_LEN: usize = 52;

impl<B> CostmapStatus<B> {
    /// Convert the buffer type without re-parsing the offset table.
    #[inline]
    pub fn map_buffer<C>(self, f: impl FnOnce(B) -> C) -> CostmapStatus<C> {
        CostmapStatus {
            buf: f(self.buf),
            offsets: self.offsets,
        }
    }
}

impl<B: AsRef<[u8]>> CostmapStatus<B> {
    /// Wraps a CDR buffer, validating that every field is present.
    ///
    /// # Errors
    /// Returns a [`CdrError`] if the buffer is truncated or malformed.
    pub fn from_cdr(buf: B) -> Result<Self, CdrError> {
        let header = Header::<&[u8]>::from_cdr(buf.as_ref())?;
        let mut c = CdrCursor::resume(buf.as_ref(), header.end_offset());
        c.align(4);
        let o0 = c.offset();
        c.skip(COSTMAP_STATUS_FIXED_LEN)?;
        scan_reason_element(&mut c)?;
        let o1 = c.offset();
        Time::read_cdr(&mut c)?;
        c.read_f32()?;
        c.read_u32()?;
        Ok(CostmapStatus {
            offsets: [o0, o1],
            buf,
        })
    }

    pub fn header(&self) -> Header<&[u8]> {
        Header::from_cdr(self.buf.as_ref()).expect("header bytes validated during from_cdr")
    }
    pub fn stamp(&self) -> Time {
        rd_time(self.buf.as_ref(), CDR_HEADER_SIZE)
    }
    pub fn frame_id(&self) -> &str {
        rd_string(self.buf.as_ref(), CDR_HEADER_SIZE + 8).0
    }
    pub fn reset_stamp(&self) -> Time {
        rd_time(self.buf.as_ref(), self.offsets[0])
    }
    pub fn scans_processed(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[0] + 8)
    }
    pub fn scans_skipped(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[0] + 12)
    }
    pub fn scans_dropped(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[0] + 16)
    }
    pub fn class_misses(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[0] + 20)
    }
    pub fn conflicts(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[0] + 24)
    }
    /// Bitmask of [`costmap_status`] `FLAG_*` values.
    pub fn flags(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[0] + 28)
    }
    /// Trusted range in metres; NaN when unknown.
    pub fn trusted_range(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[0] + 32)
    }
    /// One of the [`costmap_status`] `POSE_SOURCE_*` values.
    pub fn pose_source(&self) -> u8 {
        rd_u8(self.buf.as_ref(), self.offsets[0] + 36)
    }
    /// One of the [`costmap_status`] `SOURCE_*` values.
    pub fn source_mode(&self) -> u8 {
        rd_u8(self.buf.as_ref(), self.offsets[0] + 37)
    }
    /// One of the [`costmap_status`] `HEALTH_*` values.
    pub fn lidar_health(&self) -> u8 {
        rd_u8(self.buf.as_ref(), self.offsets[0] + 38)
    }
    /// One of the [`costmap_status`] `HEALTH_*` values.
    pub fn camera_health(&self) -> u8 {
        rd_u8(self.buf.as_ref(), self.offsets[0] + 39)
    }
    /// One of the [`costmap_status`] `HEALTH_*` values.
    pub fn imu_health(&self) -> u8 {
        rd_u8(self.buf.as_ref(), self.offsets[0] + 40)
    }
    /// Time the map the grid is cut from began.
    pub fn map_stamp(&self) -> Time {
        rd_time(self.buf.as_ref(), self.offsets[0] + 44)
    }
    /// Why the map last began again.
    pub fn last_change(&self) -> ReasonView<'_> {
        rd_reason(
            self.buf.as_ref(),
            self.offsets[0] + COSTMAP_STATUS_FIXED_LEN,
        )
    }
    /// Stamp of the scan on which the map last began again.
    pub fn last_change_stamp(&self) -> Time {
        rd_time(self.buf.as_ref(), self.offsets[1])
    }
    /// Distance in metres from the base inside which the floor is below the
    /// LiDAR's view; NaN when unknown.
    pub fn blind_range(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[1] + 8)
    }
    /// Tracks published for this scan.
    pub fn tracks(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[1] + 12)
    }
    pub fn as_cdr(&self) -> &[u8] {
        self.buf.as_ref()
    }
    pub fn to_cdr(&self) -> Vec<u8> {
        self.buf.as_ref().to_vec()
    }
}

impl<'a> CostmapStatus<&'a [u8]> {
    /// [`last_change`](Self::last_change) as a view that borrows the backing
    /// buffer instead of `self`.
    pub fn last_change_borrowed(&self) -> ReasonView<'a> {
        rd_reason(self.buf, self.offsets[0] + COSTMAP_STATUS_FIXED_LEN)
    }
}

impl CostmapStatus<Vec<u8>> {
    pub fn into_cdr(self) -> Vec<u8> {
        self.buf
    }

    /// Start a new [`CostmapStatusBuilder`]. Counters, flags, enums and
    /// stamps default to zero; `trusted_range` and `blind_range` default to
    /// NaN; `last_change` defaults to no reason.
    pub fn builder<'a>() -> CostmapStatusBuilder<'a> {
        CostmapStatusBuilder::new()
    }
}

// ── CostmapStatusBuilder<'a> ────────────────────────────────────────

/// Builder for `CostmapStatus<Vec<u8>>` with buffer-reuse finalizers.
///
/// The label of `last_change` is borrowed from caller memory and must remain
/// valid until `build()`, `encode_into_vec()`, or `encode_into_slice()` is
/// called.
pub struct CostmapStatusBuilder<'a> {
    stamp: Time,
    frame_id: std::borrow::Cow<'a, str>,
    reset_stamp: Time,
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
    map_stamp: Time,
    last_change: ReasonView<'a>,
    last_change_stamp: Time,
    blind_range: f32,
    tracks: u32,
}

impl<'a> Default for CostmapStatusBuilder<'a> {
    fn default() -> Self {
        Self {
            stamp: ZERO_TIME,
            frame_id: std::borrow::Cow::Borrowed(""),
            reset_stamp: ZERO_TIME,
            scans_processed: 0,
            scans_skipped: 0,
            scans_dropped: 0,
            class_misses: 0,
            conflicts: 0,
            flags: 0,
            trusted_range: f32::NAN,
            pose_source: 0,
            source_mode: 0,
            lidar_health: 0,
            camera_health: 0,
            imu_health: 0,
            map_stamp: ZERO_TIME,
            last_change: ReasonView::default(),
            last_change_stamp: ZERO_TIME,
            blind_range: f32::NAN,
            tracks: 0,
        }
    }
}

impl<'a> CostmapStatusBuilder<'a> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn stamp(&mut self, t: Time) -> &mut Self {
        self.stamp = t;
        self
    }
    pub fn frame_id(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.frame_id = s.into();
        self
    }
    pub fn reset_stamp(&mut self, t: Time) -> &mut Self {
        self.reset_stamp = t;
        self
    }
    pub fn scans_processed(&mut self, v: u32) -> &mut Self {
        self.scans_processed = v;
        self
    }
    pub fn scans_skipped(&mut self, v: u32) -> &mut Self {
        self.scans_skipped = v;
        self
    }
    pub fn scans_dropped(&mut self, v: u32) -> &mut Self {
        self.scans_dropped = v;
        self
    }
    pub fn class_misses(&mut self, v: u32) -> &mut Self {
        self.class_misses = v;
        self
    }
    pub fn conflicts(&mut self, v: u32) -> &mut Self {
        self.conflicts = v;
        self
    }
    pub fn flags(&mut self, v: u32) -> &mut Self {
        self.flags = v;
        self
    }
    pub fn trusted_range(&mut self, v: f32) -> &mut Self {
        self.trusted_range = v;
        self
    }
    pub fn pose_source(&mut self, v: u8) -> &mut Self {
        self.pose_source = v;
        self
    }
    pub fn source_mode(&mut self, v: u8) -> &mut Self {
        self.source_mode = v;
        self
    }
    pub fn lidar_health(&mut self, v: u8) -> &mut Self {
        self.lidar_health = v;
        self
    }
    pub fn camera_health(&mut self, v: u8) -> &mut Self {
        self.camera_health = v;
        self
    }
    pub fn imu_health(&mut self, v: u8) -> &mut Self {
        self.imu_health = v;
        self
    }
    pub fn map_stamp(&mut self, t: Time) -> &mut Self {
        self.map_stamp = t;
        self
    }
    pub fn last_change(&mut self, r: ReasonView<'a>) -> &mut Self {
        self.last_change = r;
        self
    }
    pub fn last_change_stamp(&mut self, t: Time) -> &mut Self {
        self.last_change_stamp = t;
        self
    }
    pub fn blind_range(&mut self, v: f32) -> &mut Self {
        self.blind_range = v;
        self
    }
    pub fn tracks(&mut self, v: u32) -> &mut Self {
        self.tracks = v;
        self
    }

    fn size(&self) -> usize {
        let mut s = CdrSizer::new();
        Time::size_cdr(&mut s);
        s.size_string(&self.frame_id);
        s.align(4);
        s.size_raw(COSTMAP_STATUS_FIXED_LEN);
        size_reason_element(&mut s, self.last_change.label);
        Time::size_cdr(&mut s);
        s.size_f32();
        s.size_u32();
        s.size()
    }

    fn write_into(&self, buf: &mut [u8]) -> Result<(), CdrError> {
        let mut w = CdrWriter::new(buf)?;
        self.stamp.write_cdr(&mut w);
        w.write_string(&self.frame_id);
        self.reset_stamp.write_cdr(&mut w);
        w.write_u32(self.scans_processed);
        w.write_u32(self.scans_skipped);
        w.write_u32(self.scans_dropped);
        w.write_u32(self.class_misses);
        w.write_u32(self.conflicts);
        w.write_u32(self.flags);
        w.write_f32(self.trusted_range);
        w.write_u8(self.pose_source);
        w.write_u8(self.source_mode);
        w.write_u8(self.lidar_health);
        w.write_u8(self.camera_health);
        w.write_u8(self.imu_health);
        self.map_stamp.write_cdr(&mut w);
        write_reason_element(&mut w, &self.last_change);
        self.last_change_stamp.write_cdr(&mut w);
        w.write_f32(self.blind_range);
        w.write_u32(self.tracks);
        w.finish()
    }

    pub fn build(&self) -> Result<CostmapStatus<Vec<u8>>, CdrError> {
        let mut buf = vec![0u8; self.size()];
        self.write_into(&mut buf)?;
        CostmapStatus::from_cdr(buf)
    }

    pub fn encode_into_vec(&self, buf: &mut Vec<u8>) -> Result<(), CdrError> {
        buf.resize(self.size(), 0);
        self.write_into(buf)
    }

    pub fn encode_into_slice(&self, buf: &mut [u8]) -> Result<usize, CdrError> {
        let need = self.size();
        if buf.len() < need {
            return Err(CdrError::BufferTooShort {
                need,
                have: buf.len(),
            });
        }
        self.write_into(&mut buf[..need])?;
        Ok(need)
    }
}

impl<B: AsRef<[u8]> + AsMut<[u8]>> CostmapStatus<B> {
    pub fn set_stamp(&mut self, t: Time) -> Result<(), CdrError> {
        wr_time(self.buf.as_mut(), CDR_HEADER_SIZE, t)
    }
    pub fn set_reset_stamp(&mut self, t: Time) -> Result<(), CdrError> {
        wr_time(self.buf.as_mut(), self.offsets[0], t)
    }
    pub fn set_scans_processed(&mut self, v: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), self.offsets[0] + 8, v)
    }
    pub fn set_scans_skipped(&mut self, v: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), self.offsets[0] + 12, v)
    }
    pub fn set_scans_dropped(&mut self, v: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), self.offsets[0] + 16, v)
    }
    pub fn set_class_misses(&mut self, v: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), self.offsets[0] + 20, v)
    }
    pub fn set_conflicts(&mut self, v: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), self.offsets[0] + 24, v)
    }
    pub fn set_flags(&mut self, v: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), self.offsets[0] + 28, v)
    }
    pub fn set_trusted_range(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[0] + 32, v)
    }
    pub fn set_pose_source(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), self.offsets[0] + 36, v)
    }
    pub fn set_source_mode(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), self.offsets[0] + 37, v)
    }
    pub fn set_lidar_health(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), self.offsets[0] + 38, v)
    }
    pub fn set_camera_health(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), self.offsets[0] + 39, v)
    }
    pub fn set_imu_health(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), self.offsets[0] + 40, v)
    }
    pub fn set_map_stamp(&mut self, t: Time) -> Result<(), CdrError> {
        wr_time(self.buf.as_mut(), self.offsets[0] + 44, t)
    }
    pub fn set_last_change_stamp(&mut self, t: Time) -> Result<(), CdrError> {
        wr_time(self.buf.as_mut(), self.offsets[1], t)
    }
    pub fn set_blind_range(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[1] + 8, v)
    }
    pub fn set_tracks(&mut self, v: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), self.offsets[1] + 12, v)
    }
}

// ── PlannerStatus<B> — edgefirst_msgs/msg/PlannerStatus ─────────────
//
// CDR layout: Header → pad to 4 → offsets[0], then at constant deltas:
//
//   reset_stamp        +0   (Time, 8 B)
//   plans              +8   (u32)
//   failed_checks      +12  (u32)
//   inputs_skipped     +16  (u32)
//   changes            +20  (u32)
//   reroutes           +24  (u32)
//   holds              +28  (u32)
//   state              +32  (u8)
//   length             +36  (f32)
//   cost               +40  (f32)
//   known_free_length  +44  (f32)
//   speed_limit        +48  (f32)
//   speed_limit_term   +52  (u8)
//   time_to_collision  +56  (f32)
//   cause              +60  (Reason, variable)
//
// then offsets[1]: last_change (Reason, variable)
//
// then offsets[2], at constant deltas:
//
//   last_change_stamp  +0   (Time, 8 B)
//   advisories         +8   (u32 count, then Reason elements)
//
// then pad to 8 → offsets[3], at constant deltas:
//
//   suggested_goal     +0   (Point, 24 B)
//   target             +24  (Target, variable)

/// Constants for [`PlannerStatus`] fields.
///
/// **Experimental:** values may change until the schema is finalized.
pub mod planner_status {
    pub const STATE_UNKNOWN: u8 = 0;
    /// No goal set; planning toward the best exit.
    pub const STATE_NO_GOAL: u8 = 1;
    /// Goal set; no plan computed yet.
    pub const STATE_PLANNING: u8 = 2;
    /// The plan is clear on the latest grid.
    pub const STATE_FOLLOWING: u8 = 3;
    /// The plan failed a check; the part still clear is published.
    pub const STATE_REPLANNING: u8 = 4;
    /// A completed field found no path.
    pub const STATE_NO_PATH: u8 = 5;
    /// The goal cannot be reached now and stays set.
    pub const STATE_GOAL_BLOCKED: u8 = 6;
    /// The goal was refused; nothing changes until another is set.
    pub const STATE_GOAL_REFUSED: u8 = 7;
    /// Within the standoff of the target; no path is needed.
    pub const STATE_AT_TARGET: u8 = 8;

    pub const TERM_NONE: u8 = 0;
    pub const TERM_STOPPING_DISTANCE: u8 = 1;
    pub const TERM_TIME_TO_COLLISION: u8 = 2;
    pub const TERM_CLEARANCE: u8 = 3;
    pub const TERM_CURVATURE: u8 = 4;
    /// Arriving later lets a tracked obstacle pass.
    pub const TERM_YIELD: u8 = 5;
    /// Stopping within the part of the path on floor known to be free.
    pub const TERM_SEEN_FLOOR: u8 = 6;
    /// The target's speed, near the standoff.
    pub const TERM_TARGET: u8 = 7;
    /// Passing through a passage.
    pub const TERM_PASSAGE: u8 = 8;
}

/// `edgefirst_msgs/msg/PlannerStatus`: counters and state published by the
/// planner service each planning cycle.
///
/// **Experimental:** a draft schema for testing the navigation prototype.
/// Fields, constants and the CDR layout are likely to change, including
/// breaking changes, until the schema is finalized.
///
/// `stamp()` is the stamp of the scan behind the grid the plan was last
/// checked against. Counters count from `reset_stamp()`. Unknown scalars are
/// NaN; unknown enums are 0. A reason with code [`reason::CODE_NONE`] is no
/// reason. Positions are in the frame named by `frame_id()`.
pub struct PlannerStatus<B> {
    buf: B,
    offsets: [usize; 4],
}

/// Bytes from `reset_stamp` to the start of `cause`.
const PLANNER_STATUS_FIXED_LEN: usize = 60;

impl<B> PlannerStatus<B> {
    /// Convert the buffer type without re-parsing the offset table.
    #[inline]
    pub fn map_buffer<C>(self, f: impl FnOnce(B) -> C) -> PlannerStatus<C> {
        PlannerStatus {
            buf: f(self.buf),
            offsets: self.offsets,
        }
    }
}

/// Collect the validated `advisories` sequence whose count is at `pos`.
fn rd_advisories(b: &[u8], pos: usize) -> Vec<ReasonView<'_>> {
    let count = rd_u32(b, pos) as usize;
    let mut c = CdrCursor::resume(b, pos + 4);
    (0..count)
        .map(|_| scan_reason_element(&mut c).expect("advisories validated during from_cdr"))
        .collect()
}

impl<B: AsRef<[u8]>> PlannerStatus<B> {
    /// Wraps a CDR buffer, validating that every field is present.
    ///
    /// # Errors
    /// Returns a [`CdrError`] if the buffer is truncated or malformed.
    pub fn from_cdr(buf: B) -> Result<Self, CdrError> {
        let header = Header::<&[u8]>::from_cdr(buf.as_ref())?;
        let mut c = CdrCursor::resume(buf.as_ref(), header.end_offset());
        c.align(4);
        let o0 = c.offset();
        c.skip(PLANNER_STATUS_FIXED_LEN)?;
        scan_reason_element(&mut c)?;
        let o1 = c.offset();
        scan_reason_element(&mut c)?;
        let o2 = c.offset();
        Time::read_cdr(&mut c)?;
        let raw = c.read_u32()?;
        let count = c.check_seq_count(raw, REASON_MIN_LEN)?;
        for _ in 0..count {
            scan_reason_element(&mut c)?;
        }
        c.align(8);
        let o3 = c.offset();
        Point::read_cdr(&mut c)?;
        scan_target_element(&mut c)?;
        Ok(PlannerStatus {
            offsets: [o0, o1, o2, o3],
            buf,
        })
    }

    pub fn header(&self) -> Header<&[u8]> {
        Header::from_cdr(self.buf.as_ref()).expect("header bytes validated during from_cdr")
    }
    pub fn stamp(&self) -> Time {
        rd_time(self.buf.as_ref(), CDR_HEADER_SIZE)
    }
    pub fn frame_id(&self) -> &str {
        rd_string(self.buf.as_ref(), CDR_HEADER_SIZE + 8).0
    }
    pub fn reset_stamp(&self) -> Time {
        rd_time(self.buf.as_ref(), self.offsets[0])
    }
    pub fn plans(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[0] + 8)
    }
    pub fn failed_checks(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[0] + 12)
    }
    pub fn inputs_skipped(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[0] + 16)
    }
    /// Changes of the published path.
    pub fn changes(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[0] + 20)
    }
    /// Changes of the published path with the code
    /// [`reason::CODE_REROUTED`].
    pub fn reroutes(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[0] + 24)
    }
    /// Paths found and not taken because the current one was kept.
    pub fn holds(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[0] + 28)
    }
    /// One of the [`planner_status`] `STATE_*` values.
    pub fn state(&self) -> u8 {
        rd_u8(self.buf.as_ref(), self.offsets[0] + 32)
    }
    /// Length of the published path in metres; NaN when there is no path.
    pub fn length(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[0] + 36)
    }
    /// Cost of the published path in metres of free floor; NaN when there
    /// is no path.
    pub fn cost(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[0] + 40)
    }
    /// Known-free length of the plan in metres; NaN when unknown.
    pub fn known_free_length(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[0] + 44)
    }
    /// Advisory speed limit in m/s; NaN when none was computed.
    pub fn speed_limit(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[0] + 48)
    }
    /// One of the [`planner_status`] `TERM_*` values.
    pub fn speed_limit_term(&self) -> u8 {
        rd_u8(self.buf.as_ref(), self.offsets[0] + 52)
    }
    /// Time to collision in seconds; NaN when none was computed.
    pub fn time_to_collision(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[0] + 56)
    }
    /// Why the state is not [`planner_status::STATE_FOLLOWING`].
    pub fn cause(&self) -> ReasonView<'_> {
        rd_reason(
            self.buf.as_ref(),
            self.offsets[0] + PLANNER_STATUS_FIXED_LEN,
        )
    }
    /// Why the published path last changed.
    pub fn last_change(&self) -> ReasonView<'_> {
        rd_reason(self.buf.as_ref(), self.offsets[1])
    }
    /// Stamp of the scan behind the grid on which the published path last
    /// changed.
    pub fn last_change_stamp(&self) -> Time {
        rd_time(self.buf.as_ref(), self.offsets[2])
    }
    /// Number of entries in `advisories`.
    pub fn advisories_len(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[2] + 8)
    }
    /// What may affect the path and has not changed it, soonest first.
    pub fn advisories(&self) -> Vec<ReasonView<'_>> {
        rd_advisories(self.buf.as_ref(), self.offsets[2] + 8)
    }
    /// Nearest position a blocked or refused goal could be moved to; NaN
    /// when there is none.
    pub fn suggested_goal(&self) -> Point {
        let (x, y, z) = rd_xyz(self.buf.as_ref(), self.offsets[3]);
        Point { x, y, z }
    }
    /// The target the planner holds, as last received, placed in the frame
    /// named by `frame_id()`; its `state` is [`target::STATE_NONE`] when
    /// there is none.
    pub fn target(&self) -> TargetView<'_> {
        rd_target(self.buf.as_ref(), self.offsets[3] + Point::CDR_SIZE)
    }
    pub fn as_cdr(&self) -> &[u8] {
        self.buf.as_ref()
    }
    pub fn to_cdr(&self) -> Vec<u8> {
        self.buf.as_ref().to_vec()
    }
}

impl<'a> PlannerStatus<&'a [u8]> {
    /// [`cause`](Self::cause) as a view that borrows the backing buffer
    /// instead of `self`.
    pub fn cause_borrowed(&self) -> ReasonView<'a> {
        rd_reason(self.buf, self.offsets[0] + PLANNER_STATUS_FIXED_LEN)
    }

    /// [`last_change`](Self::last_change) as a view that borrows the backing
    /// buffer instead of `self`.
    pub fn last_change_borrowed(&self) -> ReasonView<'a> {
        rd_reason(self.buf, self.offsets[1])
    }

    /// [`advisories`](Self::advisories) as views that borrow the backing
    /// buffer instead of `self`.
    pub fn advisories_borrowed(&self) -> Vec<ReasonView<'a>> {
        rd_advisories(self.buf, self.offsets[2] + 8)
    }

    /// [`target`](Self::target) as a view that borrows the backing buffer
    /// instead of `self`.
    pub fn target_borrowed(&self) -> TargetView<'a> {
        rd_target(self.buf, self.offsets[3] + Point::CDR_SIZE)
    }
}

impl PlannerStatus<Vec<u8>> {
    pub fn into_cdr(self) -> Vec<u8> {
        self.buf
    }

    /// Start a new [`PlannerStatusBuilder`]. Counters, enums and stamps
    /// default to zero; lengths, costs, limits, times and `suggested_goal`
    /// default to NaN; `cause` and `last_change` default to no reason;
    /// `advisories` defaults to empty; `target` defaults to no target.
    pub fn builder<'a>() -> PlannerStatusBuilder<'a> {
        PlannerStatusBuilder::new()
    }
}

// ── PlannerStatusBuilder<'a> ────────────────────────────────────────

/// Builder for `PlannerStatus<Vec<u8>>` with buffer-reuse finalizers.
///
/// `advisories` is borrowed from a caller-owned slice, every [`ReasonView`]
/// borrows its `label` from caller memory, and the [`TargetView`] borrows
/// its `frame_id` and `label`. All borrows must remain valid until
/// `build()`, `encode_into_vec()`, or `encode_into_slice()` is called.
pub struct PlannerStatusBuilder<'a> {
    stamp: Time,
    frame_id: std::borrow::Cow<'a, str>,
    reset_stamp: Time,
    plans: u32,
    failed_checks: u32,
    inputs_skipped: u32,
    changes: u32,
    reroutes: u32,
    holds: u32,
    state: u8,
    length: f32,
    cost: f32,
    known_free_length: f32,
    speed_limit: f32,
    speed_limit_term: u8,
    time_to_collision: f32,
    cause: ReasonView<'a>,
    last_change: ReasonView<'a>,
    last_change_stamp: Time,
    advisories: &'a [ReasonView<'a>],
    suggested_goal: Point,
    target: TargetView<'a>,
}

impl<'a> Default for PlannerStatusBuilder<'a> {
    fn default() -> Self {
        Self {
            stamp: ZERO_TIME,
            frame_id: std::borrow::Cow::Borrowed(""),
            reset_stamp: ZERO_TIME,
            plans: 0,
            failed_checks: 0,
            inputs_skipped: 0,
            changes: 0,
            reroutes: 0,
            holds: 0,
            state: 0,
            length: f32::NAN,
            cost: f32::NAN,
            known_free_length: f32::NAN,
            speed_limit: f32::NAN,
            speed_limit_term: 0,
            time_to_collision: f32::NAN,
            cause: ReasonView::default(),
            last_change: ReasonView::default(),
            last_change_stamp: ZERO_TIME,
            advisories: &[],
            suggested_goal: NAN_POINT,
            target: TargetView::default(),
        }
    }
}

impl<'a> PlannerStatusBuilder<'a> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn stamp(&mut self, t: Time) -> &mut Self {
        self.stamp = t;
        self
    }
    pub fn frame_id(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.frame_id = s.into();
        self
    }
    pub fn reset_stamp(&mut self, t: Time) -> &mut Self {
        self.reset_stamp = t;
        self
    }
    pub fn plans(&mut self, v: u32) -> &mut Self {
        self.plans = v;
        self
    }
    pub fn failed_checks(&mut self, v: u32) -> &mut Self {
        self.failed_checks = v;
        self
    }
    pub fn inputs_skipped(&mut self, v: u32) -> &mut Self {
        self.inputs_skipped = v;
        self
    }
    pub fn changes(&mut self, v: u32) -> &mut Self {
        self.changes = v;
        self
    }
    pub fn reroutes(&mut self, v: u32) -> &mut Self {
        self.reroutes = v;
        self
    }
    pub fn holds(&mut self, v: u32) -> &mut Self {
        self.holds = v;
        self
    }
    pub fn state(&mut self, v: u8) -> &mut Self {
        self.state = v;
        self
    }
    pub fn length(&mut self, v: f32) -> &mut Self {
        self.length = v;
        self
    }
    pub fn cost(&mut self, v: f32) -> &mut Self {
        self.cost = v;
        self
    }
    pub fn known_free_length(&mut self, v: f32) -> &mut Self {
        self.known_free_length = v;
        self
    }
    pub fn speed_limit(&mut self, v: f32) -> &mut Self {
        self.speed_limit = v;
        self
    }
    pub fn speed_limit_term(&mut self, v: u8) -> &mut Self {
        self.speed_limit_term = v;
        self
    }
    pub fn time_to_collision(&mut self, v: f32) -> &mut Self {
        self.time_to_collision = v;
        self
    }
    pub fn cause(&mut self, r: ReasonView<'a>) -> &mut Self {
        self.cause = r;
        self
    }
    pub fn last_change(&mut self, r: ReasonView<'a>) -> &mut Self {
        self.last_change = r;
        self
    }
    pub fn last_change_stamp(&mut self, t: Time) -> &mut Self {
        self.last_change_stamp = t;
        self
    }
    /// Set `advisories`, soonest first. The schema allows at most 8.
    pub fn advisories(&mut self, r: &'a [ReasonView<'a>]) -> &mut Self {
        self.advisories = r;
        self
    }
    pub fn suggested_goal(&mut self, p: Point) -> &mut Self {
        self.suggested_goal = p;
        self
    }
    pub fn target(&mut self, t: TargetView<'a>) -> &mut Self {
        self.target = t;
        self
    }

    fn size(&self) -> usize {
        let mut s = CdrSizer::new();
        Time::size_cdr(&mut s);
        s.size_string(&self.frame_id);
        s.align(4);
        s.size_raw(PLANNER_STATUS_FIXED_LEN);
        size_reason_element(&mut s, self.cause.label);
        size_reason_element(&mut s, self.last_change.label);
        Time::size_cdr(&mut s);
        s.size_u32();
        for r in self.advisories {
            size_reason_element(&mut s, r.label);
        }
        Point::size_cdr(&mut s);
        size_target_element(&mut s, self.target.frame_id, self.target.label);
        s.size()
    }

    fn write_into(&self, buf: &mut [u8]) -> Result<(), CdrError> {
        let mut w = CdrWriter::new(buf)?;
        self.stamp.write_cdr(&mut w);
        w.write_string(&self.frame_id);
        self.reset_stamp.write_cdr(&mut w);
        w.write_u32(self.plans);
        w.write_u32(self.failed_checks);
        w.write_u32(self.inputs_skipped);
        w.write_u32(self.changes);
        w.write_u32(self.reroutes);
        w.write_u32(self.holds);
        w.write_u8(self.state);
        w.write_f32(self.length);
        w.write_f32(self.cost);
        w.write_f32(self.known_free_length);
        w.write_f32(self.speed_limit);
        w.write_u8(self.speed_limit_term);
        w.write_f32(self.time_to_collision);
        write_reason_element(&mut w, &self.cause);
        write_reason_element(&mut w, &self.last_change);
        self.last_change_stamp.write_cdr(&mut w);
        w.write_u32(self.advisories.len() as u32);
        for r in self.advisories {
            write_reason_element(&mut w, r);
        }
        self.suggested_goal.write_cdr(&mut w);
        write_target_element(&mut w, &self.target);
        w.finish()
    }

    pub fn build(&self) -> Result<PlannerStatus<Vec<u8>>, CdrError> {
        let mut buf = vec![0u8; self.size()];
        self.write_into(&mut buf)?;
        PlannerStatus::from_cdr(buf)
    }

    pub fn encode_into_vec(&self, buf: &mut Vec<u8>) -> Result<(), CdrError> {
        buf.resize(self.size(), 0);
        self.write_into(buf)
    }

    pub fn encode_into_slice(&self, buf: &mut [u8]) -> Result<usize, CdrError> {
        let need = self.size();
        if buf.len() < need {
            return Err(CdrError::BufferTooShort {
                need,
                have: buf.len(),
            });
        }
        self.write_into(&mut buf[..need])?;
        Ok(need)
    }
}

impl<B: AsRef<[u8]> + AsMut<[u8]>> PlannerStatus<B> {
    pub fn set_stamp(&mut self, t: Time) -> Result<(), CdrError> {
        wr_time(self.buf.as_mut(), CDR_HEADER_SIZE, t)
    }
    pub fn set_reset_stamp(&mut self, t: Time) -> Result<(), CdrError> {
        wr_time(self.buf.as_mut(), self.offsets[0], t)
    }
    pub fn set_plans(&mut self, v: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), self.offsets[0] + 8, v)
    }
    pub fn set_failed_checks(&mut self, v: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), self.offsets[0] + 12, v)
    }
    pub fn set_inputs_skipped(&mut self, v: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), self.offsets[0] + 16, v)
    }
    pub fn set_changes(&mut self, v: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), self.offsets[0] + 20, v)
    }
    pub fn set_reroutes(&mut self, v: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), self.offsets[0] + 24, v)
    }
    pub fn set_holds(&mut self, v: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), self.offsets[0] + 28, v)
    }
    pub fn set_state(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), self.offsets[0] + 32, v)
    }
    pub fn set_length(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[0] + 36, v)
    }
    pub fn set_cost(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[0] + 40, v)
    }
    pub fn set_known_free_length(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[0] + 44, v)
    }
    pub fn set_speed_limit(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[0] + 48, v)
    }
    pub fn set_speed_limit_term(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), self.offsets[0] + 52, v)
    }
    pub fn set_time_to_collision(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[0] + 56, v)
    }
    pub fn set_last_change_stamp(&mut self, t: Time) -> Result<(), CdrError> {
        wr_time(self.buf.as_mut(), self.offsets[2], t)
    }
    pub fn set_suggested_goal(&mut self, p: Point) -> Result<(), CdrError> {
        wr_xyz(self.buf.as_mut(), self.offsets[3], p.x, p.y, p.z)
    }
}

// ── ControllerStatus<B> — edgefirst_msgs/msg/ControllerStatus ───────
//
// CDR layout: Header → pad to 4 → offsets[0], then at constant deltas:
//
//   reset_stamp        +0   (Time, 8 B)
//   stops              +8   (u32)
//   slowdowns          +12  (u32)
//   waits              +16  (u32)
//   blocks             +20  (u32)
//   mode               +24  (u8)
//   state              +25  (u8)
//   owner              +26  (u8)
//   robot_mode         +27  (u8)
//   verdict            +28  (u8)
//   speed_cap_term     +29  (u8)
//   speed_cap          +32  (f32)
//   free_distance      +36  (f32)
//   cross_track_error  +40  (f32)
//   goal_distance      +44  (f32)
//   target_bearing     +48  (f32)
//
// then pad to 8 → offsets[1], at constant deltas:
//
//   requested          +0    (Twist, 48 B)
//   sent               +48   (Twist, 48 B)
//   measured           +96   (Twist, 48 B)
//   reason             +144  (Reason, variable)

/// Constants for [`ControllerStatus`] fields.
///
/// **Experimental:** values may change until the schema is finalized.
pub mod controller_status {
    pub const MODE_UNKNOWN: u8 = 0;
    /// Watches the command the robot executes and can only stop it.
    pub const MODE_WATCH: u8 = 1;
    /// Publishes the robot's commands.
    pub const MODE_DRIVE: u8 = 2;
    /// Reads the goal and the path and publishes no commands.
    pub const MODE_PREVIEW: u8 = 3;

    pub const STATE_UNKNOWN: u8 = 0;
    /// No goal, or not told to go.
    pub const STATE_IDLE: u8 = 1;
    /// Driving along the published path.
    pub const STATE_FOLLOWING: u8 = 2;
    /// Slowing or stopped short so a tracked obstacle passes.
    pub const STATE_YIELDING: u8 = 3;
    /// Stopped: held by the guard, no progress, or no path.
    pub const STATE_BLOCKED: u8 = 4;
    /// Within the tolerance of the goal.
    pub const STATE_ARRIVED: u8 = 5;
    /// Another source owns the robot, or the robot is not in its automatic
    /// mode.
    pub const STATE_PAUSED: u8 = 6;
    /// At the standoff from the target, until it moves.
    pub const STATE_HOLDING: u8 = 7;
    /// Stopped short of a passage until it opens.
    pub const STATE_AT_PASSAGE: u8 = 8;

    pub const OWNER_NONE: u8 = 0;
    /// The path follower.
    pub const OWNER_NAVIGATION: u8 = 1;
    /// A follow application's own commands.
    pub const OWNER_FOLLOW: u8 = 2;
    /// Remote driving.
    pub const OWNER_TELEOP: u8 = 3;
    /// An operator's stop is held.
    pub const OWNER_OPERATOR_STOP: u8 = 4;

    pub const ROBOT_MODE_UNKNOWN: u8 = 0;
    /// Driven by its transmitter.
    pub const ROBOT_MODE_MANUAL: u8 = 1;
    /// Takes commands from the host.
    pub const ROBOT_MODE_AUTO: u8 = 2;
    /// Decelerated to zero and held.
    pub const ROBOT_MODE_HOLD: u8 = 3;
    /// Emergency stop latched.
    pub const ROBOT_MODE_ESTOP: u8 = 4;

    pub const VERDICT_UNKNOWN: u8 = 0;
    /// Passed unchanged.
    pub const VERDICT_ADMIT: u8 = 1;
    /// Scaled down.
    pub const VERDICT_SLOWED: u8 = 2;
    /// Replaced by a stop.
    pub const VERDICT_STOPPED: u8 = 3;

    pub const TERM_NONE: u8 = 0;
    /// The motion controller's own limit.
    pub const TERM_ROBOT_LIMIT: u8 = 1;
    /// The planner's `speed_limit`.
    pub const TERM_PLANNER: u8 = 2;
    pub const TERM_CURVATURE: u8 = 3;
    pub const TERM_CLEARANCE: u8 = 4;
    /// Nearing the end of the path.
    pub const TERM_APPROACH: u8 = 5;
    /// The guard's free distance.
    pub const TERM_GUARD: u8 = 6;
    /// The target's speed, near the standoff.
    pub const TERM_TARGET: u8 = 7;
    /// Stopping within the part of the path on floor known to be free.
    pub const TERM_SEEN_FLOOR: u8 = 8;
    /// Passing through a passage.
    pub const TERM_PASSAGE: u8 = 9;
}

/// `edgefirst_msgs/msg/ControllerStatus`: counters and state published by
/// the controller service each control cycle.
///
/// **Experimental:** a draft schema for testing the navigation prototype.
/// Fields, constants and the CDR layout are likely to change, including
/// breaking changes, until the schema is finalized.
///
/// `stamp()` is the time of the control cycle. `frame_id()` names the frame
/// of the robot's base, in which the twists are expressed. Counters count
/// from `reset_stamp()`. Unknown scalars are NaN; unknown enums are 0. A
/// reason with code [`reason::CODE_NONE`] is no reason.
pub struct ControllerStatus<B> {
    buf: B,
    offsets: [usize; 2],
}

/// Bytes from `reset_stamp` to the end of `target_bearing`.
const CONTROLLER_STATUS_FIXED_LEN: usize = 52;

/// Bytes from `requested` to the start of `reason`.
const CONTROLLER_STATUS_TWISTS_LEN: usize = 144;

impl<B> ControllerStatus<B> {
    /// Convert the buffer type without re-parsing the offset table.
    #[inline]
    pub fn map_buffer<C>(self, f: impl FnOnce(B) -> C) -> ControllerStatus<C> {
        ControllerStatus {
            buf: f(self.buf),
            offsets: self.offsets,
        }
    }
}

impl<B: AsRef<[u8]>> ControllerStatus<B> {
    /// Wraps a CDR buffer, validating that every field is present.
    ///
    /// # Errors
    /// Returns a [`CdrError`] if the buffer is truncated or malformed.
    pub fn from_cdr(buf: B) -> Result<Self, CdrError> {
        let header = Header::<&[u8]>::from_cdr(buf.as_ref())?;
        let mut c = CdrCursor::resume(buf.as_ref(), header.end_offset());
        c.align(4);
        let o0 = c.offset();
        c.skip(CONTROLLER_STATUS_FIXED_LEN)?;
        c.align(8);
        let o1 = c.offset();
        c.skip(CONTROLLER_STATUS_TWISTS_LEN)?;
        scan_reason_element(&mut c)?;
        Ok(ControllerStatus {
            offsets: [o0, o1],
            buf,
        })
    }

    pub fn header(&self) -> Header<&[u8]> {
        Header::from_cdr(self.buf.as_ref()).expect("header bytes validated during from_cdr")
    }
    pub fn stamp(&self) -> Time {
        rd_time(self.buf.as_ref(), CDR_HEADER_SIZE)
    }
    pub fn frame_id(&self) -> &str {
        rd_string(self.buf.as_ref(), CDR_HEADER_SIZE + 8).0
    }
    pub fn reset_stamp(&self) -> Time {
        rd_time(self.buf.as_ref(), self.offsets[0])
    }
    /// Commands stopped by the guard.
    pub fn stops(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[0] + 8)
    }
    /// Commands slowed by the guard.
    pub fn slowdowns(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[0] + 12)
    }
    /// Times the robot stopped short to let a tracked obstacle pass.
    pub fn waits(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[0] + 16)
    }
    /// Times the supervisor entered [`controller_status::STATE_BLOCKED`].
    pub fn blocks(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[0] + 20)
    }
    /// One of the [`controller_status`] `MODE_*` values.
    pub fn mode(&self) -> u8 {
        rd_u8(self.buf.as_ref(), self.offsets[0] + 24)
    }
    /// One of the [`controller_status`] `STATE_*` values.
    pub fn state(&self) -> u8 {
        rd_u8(self.buf.as_ref(), self.offsets[0] + 25)
    }
    /// One of the [`controller_status`] `OWNER_*` values.
    pub fn owner(&self) -> u8 {
        rd_u8(self.buf.as_ref(), self.offsets[0] + 26)
    }
    /// One of the [`controller_status`] `ROBOT_MODE_*` values.
    pub fn robot_mode(&self) -> u8 {
        rd_u8(self.buf.as_ref(), self.offsets[0] + 27)
    }
    /// One of the [`controller_status`] `VERDICT_*` values.
    pub fn verdict(&self) -> u8 {
        rd_u8(self.buf.as_ref(), self.offsets[0] + 28)
    }
    /// One of the [`controller_status`] `TERM_*` values.
    pub fn speed_cap_term(&self) -> u8 {
        rd_u8(self.buf.as_ref(), self.offsets[0] + 29)
    }
    /// Speed in m/s the follower is held to; NaN when there is none.
    pub fn speed_cap(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[0] + 32)
    }
    /// Distance in metres the swept footprint is clear for; NaN when
    /// unknown.
    pub fn free_distance(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[0] + 36)
    }
    /// Distance in metres of the base from the path; NaN when there is no
    /// path.
    pub fn cross_track_error(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[0] + 40)
    }
    /// Distance in metres from the base to the goal; NaN when there is no
    /// goal.
    pub fn goal_distance(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[0] + 44)
    }
    /// Bearing in radians of the target's position from the way the base
    /// faces, positive to the left; NaN when there is no target.
    pub fn target_bearing(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[0] + 48)
    }
    /// Command asked for by the owner; NaN when there is none.
    pub fn requested(&self) -> Twist {
        rd_twist(self.buf.as_ref(), self.offsets[1])
    }
    /// Command sent to the robot; NaN when there is none.
    pub fn sent(&self) -> Twist {
        rd_twist(self.buf.as_ref(), self.offsets[1] + 48)
    }
    /// Motion the robot reports; NaN when unknown.
    pub fn measured(&self) -> Twist {
        rd_twist(self.buf.as_ref(), self.offsets[1] + 96)
    }
    /// Why the latest command was stopped or slowed, or why the state is
    /// not [`controller_status::STATE_FOLLOWING`].
    pub fn reason(&self) -> ReasonView<'_> {
        rd_reason(
            self.buf.as_ref(),
            self.offsets[1] + CONTROLLER_STATUS_TWISTS_LEN,
        )
    }
    pub fn as_cdr(&self) -> &[u8] {
        self.buf.as_ref()
    }
    pub fn to_cdr(&self) -> Vec<u8> {
        self.buf.as_ref().to_vec()
    }
}

impl<'a> ControllerStatus<&'a [u8]> {
    /// [`reason`](Self::reason) as a view that borrows the backing buffer
    /// instead of `self`.
    pub fn reason_borrowed(&self) -> ReasonView<'a> {
        rd_reason(self.buf, self.offsets[1] + CONTROLLER_STATUS_TWISTS_LEN)
    }
}

impl ControllerStatus<Vec<u8>> {
    pub fn into_cdr(self) -> Vec<u8> {
        self.buf
    }

    /// Start a new [`ControllerStatusBuilder`]. Counters, enums and stamps
    /// default to zero; speeds, distances, `target_bearing` and every
    /// component of the three twists default to NaN; `reason` defaults to
    /// no reason.
    pub fn builder<'a>() -> ControllerStatusBuilder<'a> {
        ControllerStatusBuilder::new()
    }
}

// ── ControllerStatusBuilder<'a> ─────────────────────────────────────

/// Builder for `ControllerStatus<Vec<u8>>` with buffer-reuse finalizers.
///
/// The label of `reason` is borrowed from caller memory and must remain
/// valid until `build()`, `encode_into_vec()`, or `encode_into_slice()` is
/// called.
pub struct ControllerStatusBuilder<'a> {
    stamp: Time,
    frame_id: std::borrow::Cow<'a, str>,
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
    reason: ReasonView<'a>,
}

impl<'a> Default for ControllerStatusBuilder<'a> {
    fn default() -> Self {
        Self {
            stamp: ZERO_TIME,
            frame_id: std::borrow::Cow::Borrowed(""),
            reset_stamp: ZERO_TIME,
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
            requested: NAN_TWIST,
            sent: NAN_TWIST,
            measured: NAN_TWIST,
            reason: ReasonView::default(),
        }
    }
}

impl<'a> ControllerStatusBuilder<'a> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn stamp(&mut self, t: Time) -> &mut Self {
        self.stamp = t;
        self
    }
    pub fn frame_id(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.frame_id = s.into();
        self
    }
    pub fn reset_stamp(&mut self, t: Time) -> &mut Self {
        self.reset_stamp = t;
        self
    }
    pub fn stops(&mut self, v: u32) -> &mut Self {
        self.stops = v;
        self
    }
    pub fn slowdowns(&mut self, v: u32) -> &mut Self {
        self.slowdowns = v;
        self
    }
    pub fn waits(&mut self, v: u32) -> &mut Self {
        self.waits = v;
        self
    }
    pub fn blocks(&mut self, v: u32) -> &mut Self {
        self.blocks = v;
        self
    }
    pub fn mode(&mut self, v: u8) -> &mut Self {
        self.mode = v;
        self
    }
    pub fn state(&mut self, v: u8) -> &mut Self {
        self.state = v;
        self
    }
    pub fn owner(&mut self, v: u8) -> &mut Self {
        self.owner = v;
        self
    }
    pub fn robot_mode(&mut self, v: u8) -> &mut Self {
        self.robot_mode = v;
        self
    }
    pub fn verdict(&mut self, v: u8) -> &mut Self {
        self.verdict = v;
        self
    }
    pub fn speed_cap_term(&mut self, v: u8) -> &mut Self {
        self.speed_cap_term = v;
        self
    }
    pub fn speed_cap(&mut self, v: f32) -> &mut Self {
        self.speed_cap = v;
        self
    }
    pub fn free_distance(&mut self, v: f32) -> &mut Self {
        self.free_distance = v;
        self
    }
    pub fn cross_track_error(&mut self, v: f32) -> &mut Self {
        self.cross_track_error = v;
        self
    }
    pub fn goal_distance(&mut self, v: f32) -> &mut Self {
        self.goal_distance = v;
        self
    }
    pub fn target_bearing(&mut self, v: f32) -> &mut Self {
        self.target_bearing = v;
        self
    }
    pub fn requested(&mut self, t: Twist) -> &mut Self {
        self.requested = t;
        self
    }
    pub fn sent(&mut self, t: Twist) -> &mut Self {
        self.sent = t;
        self
    }
    pub fn measured(&mut self, t: Twist) -> &mut Self {
        self.measured = t;
        self
    }
    pub fn reason(&mut self, r: ReasonView<'a>) -> &mut Self {
        self.reason = r;
        self
    }

    fn size(&self) -> usize {
        let mut s = CdrSizer::new();
        Time::size_cdr(&mut s);
        s.size_string(&self.frame_id);
        s.align(4);
        s.size_raw(CONTROLLER_STATUS_FIXED_LEN);
        Twist::size_cdr(&mut s);
        Twist::size_cdr(&mut s);
        Twist::size_cdr(&mut s);
        size_reason_element(&mut s, self.reason.label);
        s.size()
    }

    fn write_into(&self, buf: &mut [u8]) -> Result<(), CdrError> {
        let mut w = CdrWriter::new(buf)?;
        self.stamp.write_cdr(&mut w);
        w.write_string(&self.frame_id);
        self.reset_stamp.write_cdr(&mut w);
        w.write_u32(self.stops);
        w.write_u32(self.slowdowns);
        w.write_u32(self.waits);
        w.write_u32(self.blocks);
        w.write_u8(self.mode);
        w.write_u8(self.state);
        w.write_u8(self.owner);
        w.write_u8(self.robot_mode);
        w.write_u8(self.verdict);
        w.write_u8(self.speed_cap_term);
        w.write_f32(self.speed_cap);
        w.write_f32(self.free_distance);
        w.write_f32(self.cross_track_error);
        w.write_f32(self.goal_distance);
        w.write_f32(self.target_bearing);
        self.requested.write_cdr(&mut w);
        self.sent.write_cdr(&mut w);
        self.measured.write_cdr(&mut w);
        write_reason_element(&mut w, &self.reason);
        w.finish()
    }

    pub fn build(&self) -> Result<ControllerStatus<Vec<u8>>, CdrError> {
        let mut buf = vec![0u8; self.size()];
        self.write_into(&mut buf)?;
        ControllerStatus::from_cdr(buf)
    }

    pub fn encode_into_vec(&self, buf: &mut Vec<u8>) -> Result<(), CdrError> {
        buf.resize(self.size(), 0);
        self.write_into(buf)
    }

    pub fn encode_into_slice(&self, buf: &mut [u8]) -> Result<usize, CdrError> {
        let need = self.size();
        if buf.len() < need {
            return Err(CdrError::BufferTooShort {
                need,
                have: buf.len(),
            });
        }
        self.write_into(&mut buf[..need])?;
        Ok(need)
    }
}

impl<B: AsRef<[u8]> + AsMut<[u8]>> ControllerStatus<B> {
    pub fn set_stamp(&mut self, t: Time) -> Result<(), CdrError> {
        wr_time(self.buf.as_mut(), CDR_HEADER_SIZE, t)
    }
    pub fn set_reset_stamp(&mut self, t: Time) -> Result<(), CdrError> {
        wr_time(self.buf.as_mut(), self.offsets[0], t)
    }
    pub fn set_stops(&mut self, v: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), self.offsets[0] + 8, v)
    }
    pub fn set_slowdowns(&mut self, v: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), self.offsets[0] + 12, v)
    }
    pub fn set_waits(&mut self, v: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), self.offsets[0] + 16, v)
    }
    pub fn set_blocks(&mut self, v: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), self.offsets[0] + 20, v)
    }
    pub fn set_mode(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), self.offsets[0] + 24, v)
    }
    pub fn set_state(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), self.offsets[0] + 25, v)
    }
    pub fn set_owner(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), self.offsets[0] + 26, v)
    }
    pub fn set_robot_mode(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), self.offsets[0] + 27, v)
    }
    pub fn set_verdict(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), self.offsets[0] + 28, v)
    }
    pub fn set_speed_cap_term(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), self.offsets[0] + 29, v)
    }
    pub fn set_speed_cap(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[0] + 32, v)
    }
    pub fn set_free_distance(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[0] + 36, v)
    }
    pub fn set_cross_track_error(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[0] + 40, v)
    }
    pub fn set_goal_distance(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[0] + 44, v)
    }
    pub fn set_target_bearing(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[0] + 48, v)
    }
    pub fn set_requested(&mut self, t: Twist) -> Result<(), CdrError> {
        wr_twist(self.buf.as_mut(), self.offsets[1], t)
    }
    pub fn set_sent(&mut self, t: Twist) -> Result<(), CdrError> {
        wr_twist(self.buf.as_mut(), self.offsets[1] + 48, t)
    }
    pub fn set_measured(&mut self, t: Twist) -> Result<(), CdrError> {
        wr_twist(self.buf.as_mut(), self.offsets[1] + 96, t)
    }
}

// ── ObstacleTrack<B> — edgefirst_msgs/msg/ObstacleTrack ─────────────
//
// CDR layout, standalone:
//
//   id                   CDR_HEADER_SIZE + 0   (u32)
//   camera_track_id      CDR_HEADER_SIZE + 4   (u32)
//   state                CDR_HEADER_SIZE + 8   (u8)
//   sources              CDR_HEADER_SIZE + 9   (u8)
//   dynamic              CDR_HEADER_SIZE + 10  (bool)
//   label                CDR_HEADER_SIZE + 12  (string)
//   → pad to 4 → offsets[0]:
//   confidence           offsets[0]            (f32)
//   → pad to 8 → offsets[1]:
//   position             offsets[1] + 0        (Point, 24 B)
//   velocity             offsets[1] + 24       (Vector3, 24 B)
//   position_covariance  offsets[1] + 48       (f32[4])
//   velocity_covariance  offsets[1] + 64       (f32[4])
//   radius               offsets[1] + 80       (f32)
//   expected_radius      offsets[1] + 84       (f32)
//   length               offsets[1] + 88       (f32)
//   width                offsets[1] + 92       (f32)
//   heading              offsets[1] + 96       (f32)
//   height               offsets[1] + 100      (f32)
//   points               offsets[1] + 104      (u32)
//   age                  offsets[1] + 108      (f32)
//   unseen               offsets[1] + 112      (f32)
//   prediction_step      offsets[1] + 116      (f32)
//   prediction           offsets[1] + 120      (u32 count, pad to 8, then Point elements at +128)
//   → offsets[2]:
//   prediction_sigma     offsets[2]            (u32 count, then f32 elements)
//
// Nested in a sequence the same fields follow one another from a 4-byte
// boundary, with the same padding rules.

/// Constants for [`ObstacleTrack`] fields.
///
/// **Experimental:** values may change until the schema is finalized.
pub mod obstacle_track {
    pub const STATE_UNKNOWN: u8 = 0;
    /// Seen too few times to be relied on.
    pub const STATE_TENTATIVE: u8 = 1;
    pub const STATE_CONFIRMED: u8 = 2;
    /// Not matched in the latest scans; position predicted.
    pub const STATE_COASTING: u8 = 3;

    /// `sources` bit: LiDAR.
    pub const SOURCE_LIDAR: u8 = 1;
    /// `sources` bit: camera.
    pub const SOURCE_CAMERA: u8 = 2;
    /// `sources` bit: radar.
    pub const SOURCE_RADAR: u8 = 4;
}

/// Smallest encoded size of an ObstacleTrack, used to bound sequence counts.
const OBSTACLE_TRACK_MIN_LEN: usize = 152;

/// Bytes from the start of `position` to the count of `prediction`.
const OBSTACLE_TRACK_FIXED_LEN: usize = 120;

/// `edgefirst_msgs/msg/ObstacleTrack`: one object on the floor followed from
/// scan to scan.
///
/// **Experimental:** a draft schema for testing the navigation prototype.
/// Fields, constants and the CDR layout are likely to change, including
/// breaking changes, until the schema is finalized.
///
/// Positions and velocities are in the frame of the header of the
/// [`ObstacleTrackArray`] that carries the track; the z of a position is the
/// height of the floor there. Unknown scalars are NaN; unknown enums are 0;
/// an unknown label is `""`.
pub struct ObstacleTrack<B> {
    buf: B,
    offsets: [usize; 3],
}

impl<B> ObstacleTrack<B> {
    /// Convert the buffer type without re-parsing the offset table.
    #[inline]
    pub fn map_buffer<C>(self, f: impl FnOnce(B) -> C) -> ObstacleTrack<C> {
        ObstacleTrack {
            buf: f(self.buf),
            offsets: self.offsets,
        }
    }
}

/// Zero-copy view of an ObstacleTrack element within a CDR sequence.
///
/// Also the input [`ObstacleTrackArrayBuilder`] takes. `Default` is the
/// unknown track: zero ids, enums, `points` and `prediction_step`, `dynamic`
/// false, empty label and sequences, NaN for every other scalar.
#[derive(Copy, Clone, Debug)]
pub struct ObstacleTrackView<'a> {
    /// Identity of the track.
    pub id: u32,
    /// The vision model's track of the same object; 0 when there is none.
    pub camera_track_id: u32,
    /// One of the [`obstacle_track`] `STATE_*` values.
    pub state: u8,
    /// Bitmask of [`obstacle_track`] `SOURCE_*` values.
    pub sources: u8,
    /// True when the object is expected to move.
    pub dynamic: bool,
    /// Label of the object's class.
    pub label: &'a str,
    /// Share of the track's points that carried the label, 0 to 1.
    pub confidence: f32,
    /// Position of the centre of the track.
    pub position: Point,
    /// Velocity in m/s.
    pub velocity: Vector3,
    /// Covariance of position in x and y, 2 by 2, row-major, in m².
    pub position_covariance: [f32; 4],
    /// Covariance of velocity in x and y, 2 by 2, row-major, in (m/s)².
    pub velocity_covariance: [f32; 4],
    /// Radius in metres of the circle on the floor that holds the object.
    pub radius: f32,
    /// Radius in metres the object's class is expected to have.
    pub expected_radius: f32,
    /// Length in metres, along `heading`, of the box on the floor that
    /// holds the object; NaN when unknown.
    pub length: f32,
    /// Width in metres, across `heading`, of the box on the floor that
    /// holds the object; NaN when unknown.
    pub width: f32,
    /// Direction of the box's length, in radians about z from the frame's
    /// x axis towards its y axis; NaN when unknown.
    pub heading: f32,
    /// Height in metres of the top of the object above the floor.
    pub height: f32,
    /// Obstacle points of this scan within the radius.
    pub points: u32,
    /// Seconds since the track began.
    pub age: f32,
    /// Seconds since the track was last matched to a measurement.
    pub unseen: f32,
    /// Seconds between the entries of `prediction`; 0 when there is none.
    pub prediction_step: f32,
    /// Predicted positions after 1, 2, 3 … steps. The schema allows at
    /// most 16.
    pub prediction: PointSeq<'a>,
    /// Standard deviation in metres of each predicted position.
    pub prediction_sigma: &'a [f32],
}

impl Default for ObstacleTrackView<'_> {
    fn default() -> Self {
        ObstacleTrackView {
            id: 0,
            camera_track_id: 0,
            state: obstacle_track::STATE_UNKNOWN,
            sources: 0,
            dynamic: false,
            label: "",
            confidence: f32::NAN,
            position: NAN_POINT,
            velocity: NAN_VECTOR3,
            position_covariance: [f32::NAN; 4],
            velocity_covariance: [f32::NAN; 4],
            radius: f32::NAN,
            expected_radius: f32::NAN,
            length: f32::NAN,
            width: f32::NAN,
            heading: f32::NAN,
            height: f32::NAN,
            points: 0,
            age: f32::NAN,
            unseen: f32::NAN,
            prediction_step: 0.0,
            prediction: PointSeq::EMPTY,
            prediction_sigma: &[],
        }
    }
}

fn scan_f32x4(c: &mut CdrCursor<'_>) -> Result<[f32; 4], CdrError> {
    Ok([c.read_f32()?, c.read_f32()?, c.read_f32()?, c.read_f32()?])
}

pub(crate) fn scan_obstacle_track_element<'a>(
    c: &mut CdrCursor<'a>,
) -> Result<ObstacleTrackView<'a>, CdrError> {
    let id = c.read_u32()?;
    let camera_track_id = c.read_u32()?;
    let state = c.read_u8()?;
    let sources = c.read_u8()?;
    let dynamic = c.read_bool()?;
    let label = c.read_string()?;
    let confidence = c.read_f32()?;
    let position = Point::read_cdr(c)?;
    let velocity = Vector3::read_cdr(c)?;
    let position_covariance = scan_f32x4(c)?;
    let velocity_covariance = scan_f32x4(c)?;
    let radius = c.read_f32()?;
    let expected_radius = c.read_f32()?;
    let length = c.read_f32()?;
    let width = c.read_f32()?;
    let heading = c.read_f32()?;
    let height = c.read_f32()?;
    let points = c.read_u32()?;
    let age = c.read_f32()?;
    let unseen = c.read_f32()?;
    let prediction_step = c.read_f32()?;
    let prediction = scan_point_seq(c)?;
    let prediction_sigma = scan_f32_seq(c)?;
    Ok(ObstacleTrackView {
        id,
        camera_track_id,
        state,
        sources,
        dynamic,
        label,
        confidence,
        position,
        velocity,
        position_covariance,
        velocity_covariance,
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
        prediction,
        prediction_sigma,
    })
}

pub(crate) fn write_obstacle_track_element(w: &mut CdrWriter<'_>, t: &ObstacleTrackView<'_>) {
    w.write_u32(t.id);
    w.write_u32(t.camera_track_id);
    w.write_u8(t.state);
    w.write_u8(t.sources);
    w.write_bool(t.dynamic);
    w.write_string(t.label);
    w.write_f32(t.confidence);
    t.position.write_cdr(w);
    t.velocity.write_cdr(w);
    for v in t.position_covariance {
        w.write_f32(v);
    }
    for v in t.velocity_covariance {
        w.write_f32(v);
    }
    w.write_f32(t.radius);
    w.write_f32(t.expected_radius);
    w.write_f32(t.length);
    w.write_f32(t.width);
    w.write_f32(t.heading);
    w.write_f32(t.height);
    w.write_u32(t.points);
    w.write_f32(t.age);
    w.write_f32(t.unseen);
    w.write_f32(t.prediction_step);
    write_point_seq(w, &t.prediction);
    write_f32_seq(w, t.prediction_sigma);
}

pub(crate) fn size_obstacle_track_element(
    s: &mut CdrSizer,
    label: &str,
    prediction_len: usize,
    prediction_sigma_len: usize,
) {
    s.size_u32();
    s.size_u32();
    s.size_u8();
    s.size_u8();
    s.size_bool();
    s.size_string(label);
    s.size_f32();
    Point::size_cdr(s);
    s.size_raw(OBSTACLE_TRACK_FIXED_LEN - Point::CDR_SIZE);
    size_point_seq(s, prediction_len);
    size_f32_seq(s, prediction_sigma_len);
}

impl<'a> ObstacleTrack<&'a [u8]> {
    /// Parse a standalone ObstacleTrack CDR buffer into a view that borrows
    /// `buf`.
    ///
    /// # Errors
    /// Returns a [`CdrError`] if the buffer is truncated or malformed.
    pub fn from_cdr_as_view(buf: &'a [u8]) -> Result<ObstacleTrackView<'a>, CdrError> {
        let mut c = CdrCursor::new(buf)?;
        scan_obstacle_track_element(&mut c)
    }
}

impl<B: AsRef<[u8]>> ObstacleTrack<B> {
    /// Wraps a CDR buffer, validating that every field is present.
    ///
    /// # Errors
    /// Returns a [`CdrError`] if the buffer is truncated or malformed.
    pub fn from_cdr(buf: B) -> Result<Self, CdrError> {
        let mut c = CdrCursor::new(buf.as_ref())?;
        c.read_u32()?;
        c.read_u32()?;
        c.read_u8()?;
        c.read_u8()?;
        c.read_bool()?;
        let _ = c.read_string()?;
        c.align(4);
        let o0 = c.offset();
        c.read_f32()?;
        c.align(8);
        let o1 = c.offset();
        c.skip(OBSTACLE_TRACK_FIXED_LEN)?;
        scan_point_seq(&mut c)?;
        let o2 = c.offset();
        let raw = c.read_u32()?;
        let count = c.check_seq_count(raw, 4)?;
        c.skip_seq_4(count)?;
        Ok(ObstacleTrack {
            offsets: [o0, o1, o2],
            buf,
        })
    }

    /// Identity of the track.
    #[inline]
    pub fn id(&self) -> u32 {
        rd_u32(self.buf.as_ref(), CDR_HEADER_SIZE)
    }
    /// The vision model's track of the same object; 0 when there is none.
    #[inline]
    pub fn camera_track_id(&self) -> u32 {
        rd_u32(self.buf.as_ref(), CDR_HEADER_SIZE + 4)
    }
    /// One of the [`obstacle_track`] `STATE_*` values.
    #[inline]
    pub fn state(&self) -> u8 {
        rd_u8(self.buf.as_ref(), CDR_HEADER_SIZE + 8)
    }
    /// Bitmask of [`obstacle_track`] `SOURCE_*` values.
    #[inline]
    pub fn sources(&self) -> u8 {
        rd_u8(self.buf.as_ref(), CDR_HEADER_SIZE + 9)
    }
    /// True when the object is expected to move.
    #[inline]
    pub fn dynamic(&self) -> bool {
        rd_bool(self.buf.as_ref(), CDR_HEADER_SIZE + 10)
    }
    /// Label of the object's class; `""` when unknown.
    pub fn label(&self) -> &str {
        rd_string(self.buf.as_ref(), CDR_HEADER_SIZE + 12).0
    }
    /// Share of the track's points that carried the label, 0 to 1.
    pub fn confidence(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[0])
    }
    /// Position of the centre of the track.
    pub fn position(&self) -> Point {
        let (x, y, z) = rd_xyz(self.buf.as_ref(), self.offsets[1]);
        Point { x, y, z }
    }
    /// Velocity in m/s; NaN until known.
    pub fn velocity(&self) -> Vector3 {
        let (x, y, z) = rd_xyz(self.buf.as_ref(), self.offsets[1] + 24);
        Vector3 { x, y, z }
    }
    /// Covariance of position in x and y, 2 by 2, row-major, in m².
    pub fn position_covariance(&self) -> [f32; 4] {
        rd_f32x4(self.buf.as_ref(), self.offsets[1] + 48)
    }
    /// Covariance of velocity in x and y, 2 by 2, row-major, in (m/s)².
    pub fn velocity_covariance(&self) -> [f32; 4] {
        rd_f32x4(self.buf.as_ref(), self.offsets[1] + 64)
    }
    /// Radius in metres of the circle on the floor that holds the object.
    pub fn radius(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[1] + 80)
    }
    /// Radius in metres the object's class is expected to have.
    pub fn expected_radius(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[1] + 84)
    }
    /// Length in metres, along `heading()`, of the box on the floor that
    /// holds the object; NaN when unknown.
    pub fn length(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[1] + 88)
    }
    /// Width in metres, across `heading()`, of the box on the floor that
    /// holds the object; NaN when unknown.
    pub fn width(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[1] + 92)
    }
    /// Direction of the box's length, in radians about z from the frame's
    /// x axis towards its y axis; NaN when unknown.
    pub fn heading(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[1] + 96)
    }
    /// Height in metres of the top of the object above the floor.
    pub fn height(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[1] + 100)
    }
    /// Obstacle points of this scan within the radius.
    pub fn points(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[1] + 104)
    }
    /// Seconds since the track began.
    pub fn age(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[1] + 108)
    }
    /// Seconds since the track was last matched to a measurement.
    pub fn unseen(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[1] + 112)
    }
    /// Seconds between the entries of `prediction()`; 0 when there is none.
    pub fn prediction_step(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[1] + 116)
    }
    /// Number of entries in `prediction()`.
    pub fn prediction_len(&self) -> u32 {
        rd_u32(
            self.buf.as_ref(),
            self.offsets[1] + OBSTACLE_TRACK_FIXED_LEN,
        )
    }
    /// Predicted positions after 1, 2, 3 … steps.
    pub fn prediction(&self) -> PointSeq<'_> {
        let b = self.buf.as_ref();
        let start = self.offsets[1] + OBSTACLE_TRACK_FIXED_LEN + 8;
        let count = rd_u32(b, self.offsets[1] + OBSTACLE_TRACK_FIXED_LEN) as usize;
        PointSeq(PointSeqRepr::Cdr(
            &b[start..start + count * Point::CDR_SIZE],
        ))
    }
    /// Standard deviation in metres of each predicted position.
    pub fn prediction_sigma(&self) -> &[f32] {
        let b = self.buf.as_ref();
        let count = rd_u32(b, self.offsets[2]) as usize;
        rd_slice_f32(b, self.offsets[2] + 4, count)
    }

    /// Every field as an [`ObstacleTrackView`] borrowing this message.
    pub fn as_view(&self) -> ObstacleTrackView<'_> {
        scan_obstacle_track_element(&mut CdrCursor::resume(self.buf.as_ref(), CDR_HEADER_SIZE))
            .expect("track validated during from_cdr")
    }

    #[inline]
    pub fn as_cdr(&self) -> &[u8] {
        self.buf.as_ref()
    }
    pub fn to_cdr(&self) -> Vec<u8> {
        self.buf.as_ref().to_vec()
    }
}

impl ObstacleTrack<Vec<u8>> {
    pub fn into_cdr(self) -> Vec<u8> {
        self.buf
    }

    /// Start a new [`ObstacleTrackBuilder`]. Every field defaults to its
    /// unknown value, as [`ObstacleTrackView::default`].
    pub fn builder<'a>() -> ObstacleTrackBuilder<'a> {
        ObstacleTrackBuilder::new()
    }
}

// ── ObstacleTrackBuilder<'a> ────────────────────────────────────────

/// Builder for `ObstacleTrack<Vec<u8>>` with buffer-reuse finalizers.
///
/// `prediction` and `prediction_sigma` are borrowed from caller-owned
/// slices, which must remain valid until `build()`, `encode_into_vec()`, or
/// `encode_into_slice()` is called.
pub struct ObstacleTrackBuilder<'a> {
    id: u32,
    camera_track_id: u32,
    state: u8,
    sources: u8,
    dynamic: bool,
    label: std::borrow::Cow<'a, str>,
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
    prediction: PointSeq<'a>,
    prediction_sigma: &'a [f32],
}

impl<'a> Default for ObstacleTrackBuilder<'a> {
    fn default() -> Self {
        Self {
            id: 0,
            camera_track_id: 0,
            state: obstacle_track::STATE_UNKNOWN,
            sources: 0,
            dynamic: false,
            label: std::borrow::Cow::Borrowed(""),
            confidence: f32::NAN,
            position: NAN_POINT,
            velocity: NAN_VECTOR3,
            position_covariance: [f32::NAN; 4],
            velocity_covariance: [f32::NAN; 4],
            radius: f32::NAN,
            expected_radius: f32::NAN,
            length: f32::NAN,
            width: f32::NAN,
            heading: f32::NAN,
            height: f32::NAN,
            points: 0,
            age: f32::NAN,
            unseen: f32::NAN,
            prediction_step: 0.0,
            prediction: PointSeq::EMPTY,
            prediction_sigma: &[],
        }
    }
}

impl<'a> ObstacleTrackBuilder<'a> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn id(&mut self, v: u32) -> &mut Self {
        self.id = v;
        self
    }
    pub fn camera_track_id(&mut self, v: u32) -> &mut Self {
        self.camera_track_id = v;
        self
    }
    pub fn state(&mut self, v: u8) -> &mut Self {
        self.state = v;
        self
    }
    pub fn sources(&mut self, v: u8) -> &mut Self {
        self.sources = v;
        self
    }
    pub fn dynamic(&mut self, v: bool) -> &mut Self {
        self.dynamic = v;
        self
    }
    pub fn label(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.label = s.into();
        self
    }
    pub fn confidence(&mut self, v: f32) -> &mut Self {
        self.confidence = v;
        self
    }
    pub fn position(&mut self, p: Point) -> &mut Self {
        self.position = p;
        self
    }
    pub fn velocity(&mut self, v: Vector3) -> &mut Self {
        self.velocity = v;
        self
    }
    pub fn position_covariance(&mut self, v: [f32; 4]) -> &mut Self {
        self.position_covariance = v;
        self
    }
    pub fn velocity_covariance(&mut self, v: [f32; 4]) -> &mut Self {
        self.velocity_covariance = v;
        self
    }
    pub fn radius(&mut self, v: f32) -> &mut Self {
        self.radius = v;
        self
    }
    pub fn expected_radius(&mut self, v: f32) -> &mut Self {
        self.expected_radius = v;
        self
    }
    pub fn length(&mut self, v: f32) -> &mut Self {
        self.length = v;
        self
    }
    pub fn width(&mut self, v: f32) -> &mut Self {
        self.width = v;
        self
    }
    pub fn heading(&mut self, v: f32) -> &mut Self {
        self.heading = v;
        self
    }
    pub fn height(&mut self, v: f32) -> &mut Self {
        self.height = v;
        self
    }
    pub fn points(&mut self, v: u32) -> &mut Self {
        self.points = v;
        self
    }
    pub fn age(&mut self, v: f32) -> &mut Self {
        self.age = v;
        self
    }
    pub fn unseen(&mut self, v: f32) -> &mut Self {
        self.unseen = v;
        self
    }
    pub fn prediction_step(&mut self, v: f32) -> &mut Self {
        self.prediction_step = v;
        self
    }
    /// Set `prediction` from a slice of points or a [`PointSeq`]. The
    /// schema allows at most 16.
    pub fn prediction(&mut self, v: impl Into<PointSeq<'a>>) -> &mut Self {
        self.prediction = v.into();
        self
    }
    pub fn prediction_sigma(&mut self, v: &'a [f32]) -> &mut Self {
        self.prediction_sigma = v;
        self
    }

    /// The fields set so far as an [`ObstacleTrackView`] borrowing this
    /// builder.
    pub fn as_view(&self) -> ObstacleTrackView<'_> {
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
            prediction: self.prediction,
            prediction_sigma: self.prediction_sigma,
        }
    }

    fn size(&self) -> usize {
        let mut s = CdrSizer::new();
        size_obstacle_track_element(
            &mut s,
            &self.label,
            self.prediction.len(),
            self.prediction_sigma.len(),
        );
        s.size()
    }

    fn write_into(&self, buf: &mut [u8]) -> Result<(), CdrError> {
        let mut w = CdrWriter::new(buf)?;
        write_obstacle_track_element(&mut w, &self.as_view());
        w.finish()
    }

    pub fn build(&self) -> Result<ObstacleTrack<Vec<u8>>, CdrError> {
        let mut buf = vec![0u8; self.size()];
        self.write_into(&mut buf)?;
        ObstacleTrack::from_cdr(buf)
    }

    pub fn encode_into_vec(&self, buf: &mut Vec<u8>) -> Result<(), CdrError> {
        buf.resize(self.size(), 0);
        self.write_into(buf)
    }

    pub fn encode_into_slice(&self, buf: &mut [u8]) -> Result<usize, CdrError> {
        let need = self.size();
        if buf.len() < need {
            return Err(CdrError::BufferTooShort {
                need,
                have: buf.len(),
            });
        }
        self.write_into(&mut buf[..need])?;
        Ok(need)
    }
}

impl<B: AsRef<[u8]> + AsMut<[u8]>> ObstacleTrack<B> {
    pub fn set_id(&mut self, v: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), CDR_HEADER_SIZE, v)
    }
    pub fn set_camera_track_id(&mut self, v: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), CDR_HEADER_SIZE + 4, v)
    }
    pub fn set_state(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), CDR_HEADER_SIZE + 8, v)
    }
    pub fn set_sources(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), CDR_HEADER_SIZE + 9, v)
    }
    pub fn set_dynamic(&mut self, v: bool) -> Result<(), CdrError> {
        wr_bool(self.buf.as_mut(), CDR_HEADER_SIZE + 10, v)
    }
    pub fn set_confidence(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[0], v)
    }
    pub fn set_position(&mut self, p: Point) -> Result<(), CdrError> {
        wr_xyz(self.buf.as_mut(), self.offsets[1], p.x, p.y, p.z)
    }
    pub fn set_velocity(&mut self, v: Vector3) -> Result<(), CdrError> {
        wr_xyz(self.buf.as_mut(), self.offsets[1] + 24, v.x, v.y, v.z)
    }
    pub fn set_position_covariance(&mut self, v: [f32; 4]) -> Result<(), CdrError> {
        wr_f32x4(self.buf.as_mut(), self.offsets[1] + 48, v)
    }
    pub fn set_velocity_covariance(&mut self, v: [f32; 4]) -> Result<(), CdrError> {
        wr_f32x4(self.buf.as_mut(), self.offsets[1] + 64, v)
    }
    pub fn set_radius(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[1] + 80, v)
    }
    pub fn set_expected_radius(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[1] + 84, v)
    }
    pub fn set_length(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[1] + 88, v)
    }
    pub fn set_width(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[1] + 92, v)
    }
    pub fn set_heading(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[1] + 96, v)
    }
    pub fn set_height(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[1] + 100, v)
    }
    pub fn set_points(&mut self, v: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), self.offsets[1] + 104, v)
    }
    pub fn set_age(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[1] + 108, v)
    }
    pub fn set_unseen(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[1] + 112, v)
    }
    pub fn set_prediction_step(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[1] + 116, v)
    }
}

// ── ObstacleTrackArray<B> — edgefirst_msgs/msg/ObstacleTrackArray ───
//
// CDR layout: Header → pad to 4 → offsets[0]:
//   tracks (u32 count, then ObstacleTrack elements)

/// `edgefirst_msgs/msg/ObstacleTrackArray`: the tracks of one scan.
///
/// **Experimental:** a draft schema for testing the navigation prototype.
/// Fields, constants and the CDR layout are likely to change, including
/// breaking changes, until the schema is finalized.
///
/// `stamp()` is the stamp of the source scan. `frame_id()` is the frame the
/// tracks are expressed in.
pub struct ObstacleTrackArray<B> {
    buf: B,
    offsets: [usize; 1],
}

impl<B> ObstacleTrackArray<B> {
    /// Convert the buffer type without re-parsing the offset table.
    #[inline]
    pub fn map_buffer<C>(self, f: impl FnOnce(B) -> C) -> ObstacleTrackArray<C> {
        ObstacleTrackArray {
            buf: f(self.buf),
            offsets: self.offsets,
        }
    }
}

/// Collect the validated `tracks` sequence whose count is at `pos`.
fn rd_tracks(b: &[u8], pos: usize) -> Vec<ObstacleTrackView<'_>> {
    let count = rd_u32(b, pos) as usize;
    let mut c = CdrCursor::resume(b, pos + 4);
    (0..count)
        .map(|_| scan_obstacle_track_element(&mut c).expect("tracks validated during from_cdr"))
        .collect()
}

impl<B: AsRef<[u8]>> ObstacleTrackArray<B> {
    /// Wraps a CDR buffer, validating that every field is present.
    ///
    /// # Errors
    /// Returns a [`CdrError`] if the buffer is truncated or malformed.
    pub fn from_cdr(buf: B) -> Result<Self, CdrError> {
        let header = Header::<&[u8]>::from_cdr(buf.as_ref())?;
        let mut c = CdrCursor::resume(buf.as_ref(), header.end_offset());
        c.align(4);
        let o0 = c.offset();
        let raw = c.read_u32()?;
        let count = c.check_seq_count(raw, OBSTACLE_TRACK_MIN_LEN)?;
        for _ in 0..count {
            scan_obstacle_track_element(&mut c)?;
        }
        Ok(ObstacleTrackArray { offsets: [o0], buf })
    }

    /// Returns a `Header` view by re-parsing the CDR buffer prefix.
    pub fn header(&self) -> Header<&[u8]> {
        Header::from_cdr(self.buf.as_ref()).expect("header bytes validated during from_cdr")
    }
    pub fn stamp(&self) -> Time {
        rd_time(self.buf.as_ref(), CDR_HEADER_SIZE)
    }
    pub fn frame_id(&self) -> &str {
        rd_string(self.buf.as_ref(), CDR_HEADER_SIZE + 8).0
    }
    /// Number of entries in `tracks()`.
    pub fn tracks_len(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[0])
    }
    /// Tracks of this scan.
    pub fn tracks(&self) -> Vec<ObstacleTrackView<'_>> {
        rd_tracks(self.buf.as_ref(), self.offsets[0])
    }

    #[inline]
    pub fn as_cdr(&self) -> &[u8] {
        self.buf.as_ref()
    }
    pub fn to_cdr(&self) -> Vec<u8> {
        self.buf.as_ref().to_vec()
    }
}

impl<'a> ObstacleTrackArray<&'a [u8]> {
    /// [`tracks`](Self::tracks) as views that borrow the backing buffer
    /// instead of `self`.
    pub fn tracks_borrowed(&self) -> Vec<ObstacleTrackView<'a>> {
        rd_tracks(self.buf, self.offsets[0])
    }
}

impl ObstacleTrackArray<Vec<u8>> {
    pub fn into_cdr(self) -> Vec<u8> {
        self.buf
    }

    /// Start a new [`ObstacleTrackArrayBuilder`] with a zero stamp, an empty
    /// `frame_id` and no tracks.
    pub fn builder<'a>() -> ObstacleTrackArrayBuilder<'a> {
        ObstacleTrackArrayBuilder::new()
    }
}

// ── ObstacleTrackArrayBuilder<'a> ───────────────────────────────────

/// Builder for `ObstacleTrackArray<Vec<u8>>` with buffer-reuse finalizers.
///
/// `tracks` is borrowed from a caller-owned slice, and every
/// [`ObstacleTrackView`] borrows its `label`, `prediction` and
/// `prediction_sigma` from caller memory. All borrows must remain valid
/// until `build()`, `encode_into_vec()`, or `encode_into_slice()` is called.
pub struct ObstacleTrackArrayBuilder<'a> {
    stamp: Time,
    frame_id: std::borrow::Cow<'a, str>,
    tracks: &'a [ObstacleTrackView<'a>],
}

impl<'a> Default for ObstacleTrackArrayBuilder<'a> {
    fn default() -> Self {
        Self {
            stamp: ZERO_TIME,
            frame_id: std::borrow::Cow::Borrowed(""),
            tracks: &[],
        }
    }
}

impl<'a> ObstacleTrackArrayBuilder<'a> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn stamp(&mut self, t: Time) -> &mut Self {
        self.stamp = t;
        self
    }
    pub fn frame_id(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.frame_id = s.into();
        self
    }
    /// Set `tracks`. The schema allows at most 64.
    pub fn tracks(&mut self, t: &'a [ObstacleTrackView<'a>]) -> &mut Self {
        self.tracks = t;
        self
    }

    fn size(&self) -> usize {
        let mut s = CdrSizer::new();
        Time::size_cdr(&mut s);
        s.size_string(&self.frame_id);
        s.size_u32();
        for t in self.tracks {
            size_obstacle_track_element(
                &mut s,
                t.label,
                t.prediction.len(),
                t.prediction_sigma.len(),
            );
        }
        s.size()
    }

    fn write_into(&self, buf: &mut [u8]) -> Result<(), CdrError> {
        let mut w = CdrWriter::new(buf)?;
        self.stamp.write_cdr(&mut w);
        w.write_string(&self.frame_id);
        w.write_u32(self.tracks.len() as u32);
        for t in self.tracks {
            write_obstacle_track_element(&mut w, t);
        }
        w.finish()
    }

    pub fn build(&self) -> Result<ObstacleTrackArray<Vec<u8>>, CdrError> {
        let mut buf = vec![0u8; self.size()];
        self.write_into(&mut buf)?;
        ObstacleTrackArray::from_cdr(buf)
    }

    pub fn encode_into_vec(&self, buf: &mut Vec<u8>) -> Result<(), CdrError> {
        buf.resize(self.size(), 0);
        self.write_into(buf)
    }

    pub fn encode_into_slice(&self, buf: &mut [u8]) -> Result<usize, CdrError> {
        let need = self.size();
        if buf.len() < need {
            return Err(CdrError::BufferTooShort {
                need,
                have: buf.len(),
            });
        }
        self.write_into(&mut buf[..need])?;
        Ok(need)
    }
}

impl<B: AsRef<[u8]> + AsMut<[u8]>> ObstacleTrackArray<B> {
    pub fn set_stamp(&mut self, t: Time) -> Result<(), CdrError> {
        wr_time(self.buf.as_mut(), CDR_HEADER_SIZE, t)
    }
}

// ── Passage<B> — edgefirst_msgs/msg/Passage ─────────────────────────
//
// CDR layout, standalone:
//
//   id            CDR_HEADER_SIZE + 0   (u32)
//   kind          CDR_HEADER_SIZE + 4   (u8)
//   state         CDR_HEADER_SIZE + 5   (u8)
//   sources       CDR_HEADER_SIZE + 6   (u8)
//   opens         CDR_HEADER_SIZE + 7   (u8)
//   label         CDR_HEADER_SIZE + 8   (string)
//   → pad to 4 → offsets[0]:
//   confidence    offsets[0]            (f32)
//   → pad to 8 → offsets[1]:
//   start         offsets[1] + 0        (Point, 24 B)
//   end           offsets[1] + 24       (Point, 24 B)
//   clear_width   offsets[1] + 48       (f32)
//   swing         offsets[1] + 52       (f32)
//   angle         offsets[1] + 56       (f32)
//   unseen        offsets[1] + 60       (f32)
//   since_change  offsets[1] + 64       (f32)
//
// Nested in a sequence the same fields follow one another from a 4-byte
// boundary, with the same padding rules.

/// Constants for [`Passage`] fields.
///
/// **Experimental:** values may change until the schema is finalized.
pub mod passage {
    pub const KIND_UNKNOWN: u8 = 0;
    /// Nothing closes it.
    pub const KIND_OPENING: u8 = 1;
    /// One leaf hinged at `start`.
    pub const KIND_SWING: u8 = 2;
    /// Leaves hinged at `start` and at `end`.
    pub const KIND_DOUBLE_SWING: u8 = 3;
    /// One panel slides from `end` towards `start`.
    pub const KIND_SLIDING: u8 = 4;
    /// Panels slide apart from the middle.
    pub const KIND_DOUBLE_SLIDING: u8 = 5;
    /// Rises clear of the floor: a shutter, an overhead door or a barrier
    /// arm.
    pub const KIND_RISING: u8 = 6;
    pub const KIND_REVOLVING: u8 = 7;

    pub const STATE_UNKNOWN: u8 = 0;
    pub const STATE_CLOSED: u8 = 1;
    pub const STATE_OPENING: u8 = 2;
    pub const STATE_OPEN: u8 = 3;
    pub const STATE_CLOSING: u8 = 4;
    /// At rest, neither closed nor fully open.
    pub const STATE_PARTLY_OPEN: u8 = 5;

    /// `sources` bit: LiDAR.
    pub const SOURCE_LIDAR: u8 = 1;
    /// `sources` bit: camera.
    pub const SOURCE_CAMERA: u8 = 2;
    /// `sources` bit: radar.
    pub const SOURCE_RADAR: u8 = 4;
    /// `sources` bit: a fiducial marker.
    pub const SOURCE_MARKER: u8 = 8;
    /// `sources` bit: a radio tag.
    pub const SOURCE_RADIO: u8 = 16;
    /// `sources` bit: given by a person.
    pub const SOURCE_OPERATOR: u8 = 32;
    /// `sources` bit: a map of the site.
    pub const SOURCE_MAP: u8 = 64;
    /// `sources` bit: the passage's own controller.
    pub const SOURCE_CONTROLLER: u8 = 128;

    pub const OPENS_UNKNOWN: u8 = 0;
    /// By itself when something nears it.
    pub const OPENS_ON_APPROACH: u8 = 1;
    /// When a service asks its controller.
    pub const OPENS_ON_REQUEST: u8 = 2;
    /// The robot pushes it open.
    pub const OPENS_BY_PUSH: u8 = 3;
    /// A person opens it.
    pub const OPENS_BY_PERSON: u8 = 4;
    /// Not to be used.
    pub const OPENS_NEVER: u8 = 5;
}

/// Smallest encoded size of a Passage, used to bound sequence counts.
const PASSAGE_MIN_LEN: usize = 88;

/// Bytes from the start of `start` to the end of a Passage.
const PASSAGE_TAIL_LEN: usize = 68;

/// `edgefirst_msgs/msg/Passage`: a way through that can be open or closed.
///
/// **Experimental:** a draft schema for testing the navigation prototype.
/// Fields, constants and the CDR layout are likely to change, including
/// breaking changes, until the schema is finalized.
///
/// `start()` and `end()` are on the floor, in the frame of the header of the
/// [`PassageArray`] that carries the passage. Unknown scalars are NaN;
/// unknown enums are 0; an unknown label is `""`.
pub struct Passage<B> {
    buf: B,
    offsets: [usize; 2],
}

impl<B> Passage<B> {
    /// Convert the buffer type without re-parsing the offset table.
    #[inline]
    pub fn map_buffer<C>(self, f: impl FnOnce(B) -> C) -> Passage<C> {
        Passage {
            buf: f(self.buf),
            offsets: self.offsets,
        }
    }
}

/// Zero-copy view of a Passage element within a CDR sequence.
///
/// Also the input [`PassageArrayBuilder`] takes. `Default` is the unknown
/// passage: zero `id`, enums and `sources`, empty label, NaN for every
/// other scalar.
#[derive(Copy, Clone, Debug)]
pub struct PassageView<'a> {
    /// Identity of the passage, chosen by its publisher.
    pub id: u32,
    /// One of the [`passage`] `KIND_*` values.
    pub kind: u8,
    /// One of the [`passage`] `STATE_*` values.
    pub state: u8,
    /// Bitmask of [`passage`] `SOURCE_*` values.
    pub sources: u8,
    /// One of the [`passage`] `OPENS_*` values.
    pub opens: u8,
    /// Label of the passage's class.
    pub label: &'a str,
    /// Confidence from 0 to 1 that there is a passage here.
    pub confidence: f32,
    /// One end of the opening.
    pub start: Point,
    /// The other end of the opening.
    pub end: Point,
    /// Width in metres open now.
    pub clear_width: f32,
    /// Angle in radians a leaf turns about its hinge from closed to fully
    /// open, positive when the leaf at `start` opens to the left of the
    /// line from `start` to `end`; 0 when no leaf swings.
    pub swing: f32,
    /// Angle in radians a leaf is turned from closed now, signed as
    /// `swing`.
    pub angle: f32,
    /// Seconds since the passage was last observed.
    pub unseen: f32,
    /// Seconds since `state` last changed.
    pub since_change: f32,
}

impl Default for PassageView<'_> {
    fn default() -> Self {
        PassageView {
            id: 0,
            kind: passage::KIND_UNKNOWN,
            state: passage::STATE_UNKNOWN,
            sources: 0,
            opens: passage::OPENS_UNKNOWN,
            label: "",
            confidence: f32::NAN,
            start: NAN_POINT,
            end: NAN_POINT,
            clear_width: f32::NAN,
            swing: f32::NAN,
            angle: f32::NAN,
            unseen: f32::NAN,
            since_change: f32::NAN,
        }
    }
}

pub(crate) fn scan_passage_element<'a>(c: &mut CdrCursor<'a>) -> Result<PassageView<'a>, CdrError> {
    let id = c.read_u32()?;
    let kind = c.read_u8()?;
    let state = c.read_u8()?;
    let sources = c.read_u8()?;
    let opens = c.read_u8()?;
    let label = c.read_string()?;
    let confidence = c.read_f32()?;
    let start = Point::read_cdr(c)?;
    let end = Point::read_cdr(c)?;
    let clear_width = c.read_f32()?;
    let swing = c.read_f32()?;
    let angle = c.read_f32()?;
    let unseen = c.read_f32()?;
    let since_change = c.read_f32()?;
    Ok(PassageView {
        id,
        kind,
        state,
        sources,
        opens,
        label,
        confidence,
        start,
        end,
        clear_width,
        swing,
        angle,
        unseen,
        since_change,
    })
}

pub(crate) fn write_passage_element(w: &mut CdrWriter<'_>, p: &PassageView<'_>) {
    w.write_u32(p.id);
    w.write_u8(p.kind);
    w.write_u8(p.state);
    w.write_u8(p.sources);
    w.write_u8(p.opens);
    w.write_string(p.label);
    w.write_f32(p.confidence);
    p.start.write_cdr(w);
    p.end.write_cdr(w);
    w.write_f32(p.clear_width);
    w.write_f32(p.swing);
    w.write_f32(p.angle);
    w.write_f32(p.unseen);
    w.write_f32(p.since_change);
}

pub(crate) fn size_passage_element(s: &mut CdrSizer, label: &str) {
    s.size_u32();
    s.size_u8();
    s.size_u8();
    s.size_u8();
    s.size_u8();
    s.size_string(label);
    s.size_f32();
    Point::size_cdr(s);
    s.size_raw(PASSAGE_TAIL_LEN - Point::CDR_SIZE);
}

impl<'a> Passage<&'a [u8]> {
    /// Parse a standalone Passage CDR buffer into a view that borrows `buf`.
    ///
    /// # Errors
    /// Returns a [`CdrError`] if the buffer is truncated or malformed.
    pub fn from_cdr_as_view(buf: &'a [u8]) -> Result<PassageView<'a>, CdrError> {
        let mut c = CdrCursor::new(buf)?;
        scan_passage_element(&mut c)
    }
}

impl<B: AsRef<[u8]>> Passage<B> {
    /// Wraps a CDR buffer, validating that every field is present.
    ///
    /// # Errors
    /// Returns a [`CdrError`] if the buffer is truncated or malformed.
    pub fn from_cdr(buf: B) -> Result<Self, CdrError> {
        let mut c = CdrCursor::new(buf.as_ref())?;
        c.read_u32()?;
        c.read_u8()?;
        c.read_u8()?;
        c.read_u8()?;
        c.read_u8()?;
        let _ = c.read_string()?;
        c.align(4);
        let o0 = c.offset();
        c.read_f32()?;
        c.align(8);
        let o1 = c.offset();
        c.skip(PASSAGE_TAIL_LEN)?;
        Ok(Passage {
            offsets: [o0, o1],
            buf,
        })
    }

    /// Identity of the passage, chosen by its publisher.
    #[inline]
    pub fn id(&self) -> u32 {
        rd_u32(self.buf.as_ref(), CDR_HEADER_SIZE)
    }
    /// One of the [`passage`] `KIND_*` values.
    #[inline]
    pub fn kind(&self) -> u8 {
        rd_u8(self.buf.as_ref(), CDR_HEADER_SIZE + 4)
    }
    /// One of the [`passage`] `STATE_*` values.
    #[inline]
    pub fn state(&self) -> u8 {
        rd_u8(self.buf.as_ref(), CDR_HEADER_SIZE + 5)
    }
    /// Bitmask of [`passage`] `SOURCE_*` values.
    #[inline]
    pub fn sources(&self) -> u8 {
        rd_u8(self.buf.as_ref(), CDR_HEADER_SIZE + 6)
    }
    /// One of the [`passage`] `OPENS_*` values.
    #[inline]
    pub fn opens(&self) -> u8 {
        rd_u8(self.buf.as_ref(), CDR_HEADER_SIZE + 7)
    }
    /// Label of the passage's class; `""` when unknown.
    pub fn label(&self) -> &str {
        rd_string(self.buf.as_ref(), CDR_HEADER_SIZE + 8).0
    }
    /// Confidence from 0 to 1 that there is a passage here.
    pub fn confidence(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[0])
    }
    /// One end of the opening.
    pub fn start(&self) -> Point {
        let (x, y, z) = rd_xyz(self.buf.as_ref(), self.offsets[1]);
        Point { x, y, z }
    }
    /// The other end of the opening.
    pub fn end(&self) -> Point {
        let (x, y, z) = rd_xyz(self.buf.as_ref(), self.offsets[1] + 24);
        Point { x, y, z }
    }
    /// Width in metres open now.
    pub fn clear_width(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[1] + 48)
    }
    /// Angle in radians a leaf turns about its hinge from closed to fully
    /// open, positive when the leaf at `start()` opens to the left of the
    /// line from `start()` to `end()`; 0 when no leaf swings.
    pub fn swing(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[1] + 52)
    }
    /// Angle in radians a leaf is turned from closed now, signed as
    /// `swing()`.
    pub fn angle(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[1] + 56)
    }
    /// Seconds since the passage was last observed.
    pub fn unseen(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[1] + 60)
    }
    /// Seconds since `state()` last changed.
    pub fn since_change(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[1] + 64)
    }

    /// Every field as a [`PassageView`] borrowing this message.
    pub fn as_view(&self) -> PassageView<'_> {
        scan_passage_element(&mut CdrCursor::resume(self.buf.as_ref(), CDR_HEADER_SIZE))
            .expect("passage validated during from_cdr")
    }

    #[inline]
    pub fn as_cdr(&self) -> &[u8] {
        self.buf.as_ref()
    }
    pub fn to_cdr(&self) -> Vec<u8> {
        self.buf.as_ref().to_vec()
    }
}

impl Passage<Vec<u8>> {
    pub fn into_cdr(self) -> Vec<u8> {
        self.buf
    }

    /// Start a new [`PassageBuilder`]. Every field defaults to its unknown
    /// value, as [`PassageView::default`].
    pub fn builder<'a>() -> PassageBuilder<'a> {
        PassageBuilder::new()
    }
}

// ── PassageBuilder<'a> ──────────────────────────────────────────────

/// Builder for `Passage<Vec<u8>>` with buffer-reuse finalizers.
pub struct PassageBuilder<'a> {
    id: u32,
    kind: u8,
    state: u8,
    sources: u8,
    opens: u8,
    label: std::borrow::Cow<'a, str>,
    confidence: f32,
    start: Point,
    end: Point,
    clear_width: f32,
    swing: f32,
    angle: f32,
    unseen: f32,
    since_change: f32,
}

impl<'a> Default for PassageBuilder<'a> {
    fn default() -> Self {
        Self {
            id: 0,
            kind: passage::KIND_UNKNOWN,
            state: passage::STATE_UNKNOWN,
            sources: 0,
            opens: passage::OPENS_UNKNOWN,
            label: std::borrow::Cow::Borrowed(""),
            confidence: f32::NAN,
            start: NAN_POINT,
            end: NAN_POINT,
            clear_width: f32::NAN,
            swing: f32::NAN,
            angle: f32::NAN,
            unseen: f32::NAN,
            since_change: f32::NAN,
        }
    }
}

impl<'a> PassageBuilder<'a> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn id(&mut self, v: u32) -> &mut Self {
        self.id = v;
        self
    }
    pub fn kind(&mut self, v: u8) -> &mut Self {
        self.kind = v;
        self
    }
    pub fn state(&mut self, v: u8) -> &mut Self {
        self.state = v;
        self
    }
    pub fn sources(&mut self, v: u8) -> &mut Self {
        self.sources = v;
        self
    }
    pub fn opens(&mut self, v: u8) -> &mut Self {
        self.opens = v;
        self
    }
    pub fn label(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.label = s.into();
        self
    }
    pub fn confidence(&mut self, v: f32) -> &mut Self {
        self.confidence = v;
        self
    }
    pub fn start(&mut self, p: Point) -> &mut Self {
        self.start = p;
        self
    }
    pub fn end(&mut self, p: Point) -> &mut Self {
        self.end = p;
        self
    }
    pub fn clear_width(&mut self, v: f32) -> &mut Self {
        self.clear_width = v;
        self
    }
    pub fn swing(&mut self, v: f32) -> &mut Self {
        self.swing = v;
        self
    }
    pub fn angle(&mut self, v: f32) -> &mut Self {
        self.angle = v;
        self
    }
    pub fn unseen(&mut self, v: f32) -> &mut Self {
        self.unseen = v;
        self
    }
    pub fn since_change(&mut self, v: f32) -> &mut Self {
        self.since_change = v;
        self
    }

    /// The fields set so far as a [`PassageView`] borrowing this builder.
    pub fn as_view(&self) -> PassageView<'_> {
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

    fn size(&self) -> usize {
        let mut s = CdrSizer::new();
        size_passage_element(&mut s, &self.label);
        s.size()
    }

    fn write_into(&self, buf: &mut [u8]) -> Result<(), CdrError> {
        let mut w = CdrWriter::new(buf)?;
        write_passage_element(&mut w, &self.as_view());
        w.finish()
    }

    pub fn build(&self) -> Result<Passage<Vec<u8>>, CdrError> {
        let mut buf = vec![0u8; self.size()];
        self.write_into(&mut buf)?;
        Passage::from_cdr(buf)
    }

    pub fn encode_into_vec(&self, buf: &mut Vec<u8>) -> Result<(), CdrError> {
        buf.resize(self.size(), 0);
        self.write_into(buf)
    }

    pub fn encode_into_slice(&self, buf: &mut [u8]) -> Result<usize, CdrError> {
        let need = self.size();
        if buf.len() < need {
            return Err(CdrError::BufferTooShort {
                need,
                have: buf.len(),
            });
        }
        self.write_into(&mut buf[..need])?;
        Ok(need)
    }
}

impl<B: AsRef<[u8]> + AsMut<[u8]>> Passage<B> {
    pub fn set_id(&mut self, v: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), CDR_HEADER_SIZE, v)
    }
    pub fn set_kind(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), CDR_HEADER_SIZE + 4, v)
    }
    pub fn set_state(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), CDR_HEADER_SIZE + 5, v)
    }
    pub fn set_sources(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), CDR_HEADER_SIZE + 6, v)
    }
    pub fn set_opens(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), CDR_HEADER_SIZE + 7, v)
    }
    pub fn set_confidence(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[0], v)
    }
    pub fn set_start(&mut self, p: Point) -> Result<(), CdrError> {
        wr_xyz(self.buf.as_mut(), self.offsets[1], p.x, p.y, p.z)
    }
    pub fn set_end(&mut self, p: Point) -> Result<(), CdrError> {
        wr_xyz(self.buf.as_mut(), self.offsets[1] + 24, p.x, p.y, p.z)
    }
    pub fn set_clear_width(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[1] + 48, v)
    }
    pub fn set_swing(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[1] + 52, v)
    }
    pub fn set_angle(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[1] + 56, v)
    }
    pub fn set_unseen(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[1] + 60, v)
    }
    pub fn set_since_change(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[1] + 64, v)
    }
}

// ── PassageArray<B> — edgefirst_msgs/msg/PassageArray ───────────────
//
// CDR layout: Header → offsets[0]:
//   source (string)
// → pad to 4 → offsets[1]:
//   passages (u32 count, then Passage elements)

/// `edgefirst_msgs/msg/PassageArray`: every passage one source knows.
///
/// **Experimental:** a draft schema for testing the navigation prototype.
/// Fields, constants and the CDR layout are likely to change, including
/// breaking changes, until the schema is finalized.
///
/// `stamp()` is the time the states are for. `frame_id()` is the frame the
/// passages are expressed in. The `id` of a passage is unique within
/// `source()`.
pub struct PassageArray<B> {
    buf: B,
    offsets: [usize; 2],
}

impl<B> PassageArray<B> {
    /// Convert the buffer type without re-parsing the offset table.
    #[inline]
    pub fn map_buffer<C>(self, f: impl FnOnce(B) -> C) -> PassageArray<C> {
        PassageArray {
            buf: f(self.buf),
            offsets: self.offsets,
        }
    }
}

/// Collect the validated `passages` sequence whose count is at `pos`.
fn rd_passages(b: &[u8], pos: usize) -> Vec<PassageView<'_>> {
    let count = rd_u32(b, pos) as usize;
    let mut c = CdrCursor::resume(b, pos + 4);
    (0..count)
        .map(|_| scan_passage_element(&mut c).expect("passages validated during from_cdr"))
        .collect()
}

impl<B: AsRef<[u8]>> PassageArray<B> {
    /// Wraps a CDR buffer, validating that every field is present.
    ///
    /// # Errors
    /// Returns a [`CdrError`] if the buffer is truncated or malformed.
    pub fn from_cdr(buf: B) -> Result<Self, CdrError> {
        let header = Header::<&[u8]>::from_cdr(buf.as_ref())?;
        let o0 = header.end_offset();
        let mut c = CdrCursor::resume(buf.as_ref(), o0);
        let _ = c.read_string()?;
        c.align(4);
        let o1 = c.offset();
        let raw = c.read_u32()?;
        let count = c.check_seq_count(raw, PASSAGE_MIN_LEN)?;
        for _ in 0..count {
            scan_passage_element(&mut c)?;
        }
        Ok(PassageArray {
            offsets: [o0, o1],
            buf,
        })
    }

    /// Returns a `Header` view by re-parsing the CDR buffer prefix.
    pub fn header(&self) -> Header<&[u8]> {
        Header::from_cdr(self.buf.as_ref()).expect("header bytes validated during from_cdr")
    }
    pub fn stamp(&self) -> Time {
        rd_time(self.buf.as_ref(), CDR_HEADER_SIZE)
    }
    pub fn frame_id(&self) -> &str {
        rd_string(self.buf.as_ref(), CDR_HEADER_SIZE + 8).0
    }
    /// Name of the publisher.
    pub fn source(&self) -> &str {
        rd_string(self.buf.as_ref(), self.offsets[0]).0
    }
    /// Number of entries in `passages()`.
    pub fn passages_len(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[1])
    }
    /// Passages the source knows.
    pub fn passages(&self) -> Vec<PassageView<'_>> {
        rd_passages(self.buf.as_ref(), self.offsets[1])
    }

    #[inline]
    pub fn as_cdr(&self) -> &[u8] {
        self.buf.as_ref()
    }
    pub fn to_cdr(&self) -> Vec<u8> {
        self.buf.as_ref().to_vec()
    }
}

impl<'a> PassageArray<&'a [u8]> {
    /// [`passages`](Self::passages) as views that borrow the backing buffer
    /// instead of `self`.
    pub fn passages_borrowed(&self) -> Vec<PassageView<'a>> {
        rd_passages(self.buf, self.offsets[1])
    }
}

impl PassageArray<Vec<u8>> {
    pub fn into_cdr(self) -> Vec<u8> {
        self.buf
    }

    /// Start a new [`PassageArrayBuilder`] with a zero stamp, an empty
    /// `frame_id`, an empty `source` and no passages.
    pub fn builder<'a>() -> PassageArrayBuilder<'a> {
        PassageArrayBuilder::new()
    }
}

// ── PassageArrayBuilder<'a> ─────────────────────────────────────────

/// Builder for `PassageArray<Vec<u8>>` with buffer-reuse finalizers.
///
/// `passages` is borrowed from a caller-owned slice, and every
/// [`PassageView`] borrows its `label` from caller memory. All borrows must
/// remain valid until `build()`, `encode_into_vec()`, or
/// `encode_into_slice()` is called.
pub struct PassageArrayBuilder<'a> {
    stamp: Time,
    frame_id: std::borrow::Cow<'a, str>,
    source: std::borrow::Cow<'a, str>,
    passages: &'a [PassageView<'a>],
}

impl<'a> Default for PassageArrayBuilder<'a> {
    fn default() -> Self {
        Self {
            stamp: ZERO_TIME,
            frame_id: std::borrow::Cow::Borrowed(""),
            source: std::borrow::Cow::Borrowed(""),
            passages: &[],
        }
    }
}

impl<'a> PassageArrayBuilder<'a> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn stamp(&mut self, t: Time) -> &mut Self {
        self.stamp = t;
        self
    }
    pub fn frame_id(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.frame_id = s.into();
        self
    }
    pub fn source(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.source = s.into();
        self
    }
    /// Set `passages`. The schema allows at most 256.
    pub fn passages(&mut self, p: &'a [PassageView<'a>]) -> &mut Self {
        self.passages = p;
        self
    }

    fn size(&self) -> usize {
        let mut s = CdrSizer::new();
        Time::size_cdr(&mut s);
        s.size_string(&self.frame_id);
        s.size_string(&self.source);
        s.size_u32();
        for p in self.passages {
            size_passage_element(&mut s, p.label);
        }
        s.size()
    }

    fn write_into(&self, buf: &mut [u8]) -> Result<(), CdrError> {
        let mut w = CdrWriter::new(buf)?;
        self.stamp.write_cdr(&mut w);
        w.write_string(&self.frame_id);
        w.write_string(&self.source);
        w.write_u32(self.passages.len() as u32);
        for p in self.passages {
            write_passage_element(&mut w, p);
        }
        w.finish()
    }

    pub fn build(&self) -> Result<PassageArray<Vec<u8>>, CdrError> {
        let mut buf = vec![0u8; self.size()];
        self.write_into(&mut buf)?;
        PassageArray::from_cdr(buf)
    }

    pub fn encode_into_vec(&self, buf: &mut Vec<u8>) -> Result<(), CdrError> {
        buf.resize(self.size(), 0);
        self.write_into(buf)
    }

    pub fn encode_into_slice(&self, buf: &mut [u8]) -> Result<usize, CdrError> {
        let need = self.size();
        if buf.len() < need {
            return Err(CdrError::BufferTooShort {
                need,
                have: buf.len(),
            });
        }
        self.write_into(&mut buf[..need])?;
        Ok(need)
    }
}

impl<B: AsRef<[u8]> + AsMut<[u8]>> PassageArray<B> {
    pub fn set_stamp(&mut self, t: Time) -> Result<(), CdrError> {
        wr_time(self.buf.as_mut(), CDR_HEADER_SIZE, t)
    }
}

// ── SurfaceGrid<B> — edgefirst_msgs/msg/SurfaceGrid ─────────────────
//
// CDR layout: Header → offsets[0]:
//   info    (MapMetaData, 76 or 80 B by its start position)
//   → offsets[1]: labels (u32 count, then strings)
//   → pad to 4 → offsets[2]: cost (u32 count, then bytes)
//   → pad to 4 → offsets[3]: data (u32 count, then bytes)

/// Constants for [`SurfaceGrid`] fields.
///
/// **Experimental:** values may change until the schema is finalized.
pub mod surface_grid {
    /// `cost` value: as free floor.
    pub const COST_FREE: u8 = 0;
    /// `cost` value: not to be crossed.
    pub const COST_IMPASSABLE: u8 = 100;

    /// `data` value: the cell's class is unknown.
    pub const CLASS_UNKNOWN: u8 = 255;
}

/// `edgefirst_msgs/msg/SurfaceGrid`: the class of floor surface in each cell
/// of a costmap grid.
///
/// **Experimental:** a draft schema for testing the navigation prototype.
/// Fields, constants and the CDR layout are likely to change, including
/// breaking changes, until the schema is finalized.
///
/// `stamp()` is the stamp of the source scan. `frame_id()` is the frame the
/// grid is expressed in. `labels()` and `cost()` have the same length, and
/// each `data()` byte indexes them or is [`surface_grid::CLASS_UNKNOWN`].
pub struct SurfaceGrid<B> {
    buf: B,
    offsets: [usize; 4],
}

impl<B> SurfaceGrid<B> {
    /// Convert the buffer type without re-parsing the offset table.
    #[inline]
    pub fn map_buffer<C>(self, f: impl FnOnce(B) -> C) -> SurfaceGrid<C> {
        SurfaceGrid {
            buf: f(self.buf),
            offsets: self.offsets,
        }
    }
}

impl<B: AsRef<[u8]>> SurfaceGrid<B> {
    /// Wraps a CDR buffer, validating that every field is present.
    ///
    /// # Errors
    /// Returns a [`CdrError`] if the buffer is truncated or malformed.
    pub fn from_cdr(buf: B) -> Result<Self, CdrError> {
        let header = Header::<&[u8]>::from_cdr(buf.as_ref())?;
        let o0 = header.end_offset();
        let mut c = CdrCursor::resume(buf.as_ref(), o0);
        MapMetaData::read_cdr(&mut c)?;
        let o1 = c.offset();
        scan_string_seq(&mut c)?;
        c.align(4);
        let o2 = c.offset();
        c.read_bytes()?;
        c.align(4);
        let o3 = c.offset();
        c.read_bytes()?;
        Ok(SurfaceGrid {
            offsets: [o0, o1, o2, o3],
            buf,
        })
    }

    /// Returns a `Header` view by re-parsing the CDR buffer prefix.
    pub fn header(&self) -> Header<&[u8]> {
        Header::from_cdr(self.buf.as_ref()).expect("header bytes validated during from_cdr")
    }
    pub fn stamp(&self) -> Time {
        rd_time(self.buf.as_ref(), CDR_HEADER_SIZE)
    }
    pub fn frame_id(&self) -> &str {
        rd_string(self.buf.as_ref(), CDR_HEADER_SIZE + 8).0
    }
    /// Cells of the grid.
    pub fn info(&self) -> MapMetaData {
        let mut c = CdrCursor::resume(self.buf.as_ref(), self.offsets[0]);
        MapMetaData::read_cdr(&mut c).expect("info validated during from_cdr")
    }
    /// Number of entries in `labels()`.
    pub fn labels_len(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[1])
    }
    /// Labels of the surface classes.
    pub fn labels(&self) -> Vec<&str> {
        rd_string_seq(self.buf.as_ref(), self.offsets[1])
    }
    /// Cost of crossing each class, indexed as `labels()`.
    pub fn cost(&self) -> &[u8] {
        rd_bytes(self.buf.as_ref(), self.offsets[2]).0
    }
    /// Index into `labels()` of each cell's class, row-major from the grid's
    /// origin.
    pub fn data(&self) -> &[u8] {
        rd_bytes(self.buf.as_ref(), self.offsets[3]).0
    }

    #[inline]
    pub fn as_cdr(&self) -> &[u8] {
        self.buf.as_ref()
    }
    pub fn to_cdr(&self) -> Vec<u8> {
        self.buf.as_ref().to_vec()
    }
}

impl SurfaceGrid<Vec<u8>> {
    pub fn into_cdr(self) -> Vec<u8> {
        self.buf
    }

    /// Start a new [`SurfaceGridBuilder`] with a zero stamp, an empty
    /// `frame_id`, a zero `info` and empty sequences.
    pub fn builder<'a>() -> SurfaceGridBuilder<'a> {
        SurfaceGridBuilder::new()
    }
}

// ── SurfaceGridBuilder<'a> ──────────────────────────────────────────

/// Builder for `SurfaceGrid<Vec<u8>>` with buffer-reuse finalizers.
///
/// `labels`, `cost` and `data` are borrowed from caller-owned slices, which
/// must remain valid until `build()`, `encode_into_vec()`, or
/// `encode_into_slice()` is called.
pub struct SurfaceGridBuilder<'a> {
    stamp: Time,
    frame_id: std::borrow::Cow<'a, str>,
    info: MapMetaData,
    labels: &'a [&'a str],
    cost: &'a [u8],
    data: &'a [u8],
}

impl<'a> Default for SurfaceGridBuilder<'a> {
    fn default() -> Self {
        Self {
            stamp: ZERO_TIME,
            frame_id: std::borrow::Cow::Borrowed(""),
            info: MapMetaData {
                map_load_time: ZERO_TIME,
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
            labels: &[],
            cost: &[],
            data: &[],
        }
    }
}

impl<'a> SurfaceGridBuilder<'a> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn stamp(&mut self, t: Time) -> &mut Self {
        self.stamp = t;
        self
    }
    pub fn frame_id(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.frame_id = s.into();
        self
    }
    pub fn info(&mut self, info: MapMetaData) -> &mut Self {
        self.info = info;
        self
    }
    /// Set `labels`. The schema allows at most 255.
    pub fn labels(&mut self, v: &'a [&'a str]) -> &mut Self {
        self.labels = v;
        self
    }
    /// Set `cost`, one entry for each label.
    pub fn cost(&mut self, v: &'a [u8]) -> &mut Self {
        self.cost = v;
        self
    }
    pub fn data(&mut self, v: &'a [u8]) -> &mut Self {
        self.data = v;
        self
    }

    fn size(&self) -> usize {
        let mut s = CdrSizer::new();
        Time::size_cdr(&mut s);
        s.size_string(&self.frame_id);
        MapMetaData::size_cdr(&mut s);
        size_string_seq(&mut s, self.labels);
        s.size_bytes(self.cost.len());
        s.size_bytes(self.data.len());
        s.size()
    }

    fn write_into(&self, buf: &mut [u8]) -> Result<(), CdrError> {
        let mut w = CdrWriter::new(buf)?;
        self.stamp.write_cdr(&mut w);
        w.write_string(&self.frame_id);
        self.info.write_cdr(&mut w);
        write_string_seq(&mut w, self.labels);
        w.write_bytes(self.cost);
        w.write_bytes(self.data);
        w.finish()
    }

    pub fn build(&self) -> Result<SurfaceGrid<Vec<u8>>, CdrError> {
        let mut buf = vec![0u8; self.size()];
        self.write_into(&mut buf)?;
        SurfaceGrid::from_cdr(buf)
    }

    pub fn encode_into_vec(&self, buf: &mut Vec<u8>) -> Result<(), CdrError> {
        buf.resize(self.size(), 0);
        self.write_into(buf)
    }

    pub fn encode_into_slice(&self, buf: &mut [u8]) -> Result<usize, CdrError> {
        let need = self.size();
        if buf.len() < need {
            return Err(CdrError::BufferTooShort {
                need,
                have: buf.len(),
            });
        }
        self.write_into(&mut buf[..need])?;
        Ok(need)
    }
}

impl<B: AsRef<[u8]> + AsMut<[u8]>> SurfaceGrid<B> {
    pub fn set_stamp(&mut self, t: Time) -> Result<(), CdrError> {
        wr_time(self.buf.as_mut(), CDR_HEADER_SIZE, t)
    }
}

// ── LidarInfo<B> — edgefirst_msgs/msg/LidarInfo ─────────────────────
//
// CDR layout: Header → offsets[0]:
//   family            offsets[0]  (string)
//   model             offsets[1]  (string)
//   serial            offsets[2]  (string)
//   firmware          offsets[3]  (string)
//   parameter_names   offsets[4]  (u32 count, then strings)
//   parameter_values  offsets[5]  (u32 count, then strings)
//   time_sync         offsets[6]  (u8)
//
// then pad to 4 → offsets[7], at constant deltas:
//
//   scan_rate         +0   (f32)
//   scan_duration     +4   (f32)
//   points            +8   (u32)
//   columns           +12  (u32)
//   rows              +16  (u32)
//   returns           +20  (u8)
//   range_min         +24  (f32)
//   range_max         +28  (f32)
//   azimuth_min       +32  (f32)
//   azimuth_max       +36  (f32)
//   elevation_min     +40  (f32)
//   elevation_max     +44  (f32)
//   azimuth_step      +48  (f32)
//   elevation_low     +52  (u32 count, then f32 elements)
//
// then offsets[8]: elevation_high (u32 count, then f32 elements)
//
// offsets[0] to offsets[5] are positions before padding to 4.

/// Constants for [`LidarInfo`] fields.
///
/// **Experimental:** values may change until the schema is finalized.
pub mod lidar_info {
    pub const TIME_SYNC_UNKNOWN: u8 = 0;
    /// The host's clock at arrival.
    pub const TIME_SYNC_NONE: u8 = 1;
    pub const TIME_SYNC_PTP: u8 = 2;
    pub const TIME_SYNC_GPTP: u8 = 3;
}

/// Bytes from `scan_rate` to the count of `elevation_low`.
const LIDAR_INFO_FIXED_LEN: usize = 52;

/// `edgefirst_msgs/msg/LidarInfo`: what a LiDAR is, how it is configured and
/// what it is known to do.
///
/// **Experimental:** a draft schema for testing the navigation prototype.
/// Fields, constants and the CDR layout are likely to change, including
/// breaking changes, until the schema is finalized.
///
/// `frame_id()` is the frame of the sensor's points. Angles are in radians
/// in that frame: azimuth about z from x towards y, elevation up from the
/// x-y plane. Unknown text is `""`, unknown scalars are NaN, unknown counts
/// and enums are 0.
pub struct LidarInfo<B> {
    buf: B,
    offsets: [usize; 9],
}

impl<B> LidarInfo<B> {
    /// Convert the buffer type without re-parsing the offset table.
    #[inline]
    pub fn map_buffer<C>(self, f: impl FnOnce(B) -> C) -> LidarInfo<C> {
        LidarInfo {
            buf: f(self.buf),
            offsets: self.offsets,
        }
    }
}

impl<B: AsRef<[u8]>> LidarInfo<B> {
    /// Wraps a CDR buffer, validating that every field is present.
    ///
    /// # Errors
    /// Returns a [`CdrError`] if the buffer is truncated or malformed.
    pub fn from_cdr(buf: B) -> Result<Self, CdrError> {
        let header = Header::<&[u8]>::from_cdr(buf.as_ref())?;
        let o0 = header.end_offset();
        let mut c = CdrCursor::resume(buf.as_ref(), o0);
        let _ = c.read_string()?;
        let o1 = c.offset();
        let _ = c.read_string()?;
        let o2 = c.offset();
        let _ = c.read_string()?;
        let o3 = c.offset();
        let _ = c.read_string()?;
        let o4 = c.offset();
        scan_string_seq(&mut c)?;
        let o5 = c.offset();
        scan_string_seq(&mut c)?;
        let o6 = c.offset();
        c.read_u8()?;
        c.align(4);
        let o7 = c.offset();
        c.skip(LIDAR_INFO_FIXED_LEN)?;
        let raw = c.read_u32()?;
        let count = c.check_seq_count(raw, 4)?;
        c.skip_seq_4(count)?;
        let o8 = c.offset();
        let raw = c.read_u32()?;
        let count = c.check_seq_count(raw, 4)?;
        c.skip_seq_4(count)?;
        Ok(LidarInfo {
            offsets: [o0, o1, o2, o3, o4, o5, o6, o7, o8],
            buf,
        })
    }

    /// Returns a `Header` view by re-parsing the CDR buffer prefix.
    pub fn header(&self) -> Header<&[u8]> {
        Header::from_cdr(self.buf.as_ref()).expect("header bytes validated during from_cdr")
    }
    pub fn stamp(&self) -> Time {
        rd_time(self.buf.as_ref(), CDR_HEADER_SIZE)
    }
    pub fn frame_id(&self) -> &str {
        rd_string(self.buf.as_ref(), CDR_HEADER_SIZE + 8).0
    }
    /// Family of the device; `""` when unknown.
    pub fn family(&self) -> &str {
        rd_string(self.buf.as_ref(), self.offsets[0]).0
    }
    /// Model of the device; `""` when unknown.
    pub fn model(&self) -> &str {
        rd_string(self.buf.as_ref(), self.offsets[1]).0
    }
    /// Serial number of the device; `""` when unknown.
    pub fn serial(&self) -> &str {
        rd_string(self.buf.as_ref(), self.offsets[2]).0
    }
    /// Firmware version of the device; `""` when unknown.
    pub fn firmware(&self) -> &str {
        rd_string(self.buf.as_ref(), self.offsets[3]).0
    }
    /// Number of entries in `parameter_names()`.
    pub fn parameter_names_len(&self) -> u32 {
        rd_u32(self.buf.as_ref(), align(self.offsets[4], 4))
    }
    /// Names of the parameters set on the device or read from it.
    pub fn parameter_names(&self) -> Vec<&str> {
        rd_string_seq(self.buf.as_ref(), self.offsets[4])
    }
    /// Number of entries in `parameter_values()`.
    pub fn parameter_values_len(&self) -> u32 {
        rd_u32(self.buf.as_ref(), align(self.offsets[5], 4))
    }
    /// Value of each parameter as text, in the order of
    /// `parameter_names()`.
    pub fn parameter_values(&self) -> Vec<&str> {
        rd_string_seq(self.buf.as_ref(), self.offsets[5])
    }
    /// One of the [`lidar_info`] `TIME_SYNC_*` values.
    pub fn time_sync(&self) -> u8 {
        rd_u8(self.buf.as_ref(), self.offsets[6])
    }
    /// Scans per second; NaN when unknown.
    pub fn scan_rate(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[7])
    }
    /// Seconds from the first point of a scan to its last; NaN when unknown.
    pub fn scan_duration(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[7] + 4)
    }
    /// Most points a scan holds; 0 when unknown.
    pub fn points(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[7] + 8)
    }
    /// Points in a row of an organized scan; 0 when the scan is not
    /// organized.
    pub fn columns(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[7] + 12)
    }
    /// Rows of an organized scan; 0 when the scan is not organized.
    pub fn rows(&self) -> u32 {
        rd_u32(self.buf.as_ref(), self.offsets[7] + 16)
    }
    /// Returns kept for each ray; 0 when unknown.
    pub fn returns(&self) -> u8 {
        rd_u8(self.buf.as_ref(), self.offsets[7] + 20)
    }
    /// Nearest range measured, in metres; NaN when unknown.
    pub fn range_min(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[7] + 24)
    }
    /// Farthest range measured, in metres; NaN when unknown.
    pub fn range_max(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[7] + 28)
    }
    /// Lower bound of the horizontal field of view; NaN when unknown.
    pub fn azimuth_min(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[7] + 32)
    }
    /// Upper bound of the horizontal field of view; NaN when unknown.
    pub fn azimuth_max(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[7] + 36)
    }
    /// Lower bound of the vertical field of view where it is widest; NaN
    /// when unknown.
    pub fn elevation_min(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[7] + 40)
    }
    /// Upper bound of the vertical field of view where it is widest; NaN
    /// when unknown.
    pub fn elevation_max(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[7] + 44)
    }
    /// Angle between the entries of `elevation_low()` and
    /// `elevation_high()`; 0 when the field of view is a rectangle and both
    /// are empty; NaN when unknown.
    pub fn azimuth_step(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[7] + 48)
    }
    /// Lowest ray at `azimuth_min()`, `azimuth_min() + azimuth_step()`, and
    /// so on.
    pub fn elevation_low(&self) -> &[f32] {
        let b = self.buf.as_ref();
        let p = self.offsets[7] + LIDAR_INFO_FIXED_LEN;
        rd_slice_f32(b, p + 4, rd_u32(b, p) as usize)
    }
    /// Highest ray at the azimuths of `elevation_low()`.
    pub fn elevation_high(&self) -> &[f32] {
        let b = self.buf.as_ref();
        let p = self.offsets[8];
        rd_slice_f32(b, p + 4, rd_u32(b, p) as usize)
    }

    #[inline]
    pub fn as_cdr(&self) -> &[u8] {
        self.buf.as_ref()
    }
    pub fn to_cdr(&self) -> Vec<u8> {
        self.buf.as_ref().to_vec()
    }
}

impl LidarInfo<Vec<u8>> {
    pub fn into_cdr(self) -> Vec<u8> {
        self.buf
    }

    /// Start a new [`LidarInfoBuilder`]. Text and sequences default to
    /// empty; counts, enums and the stamp default to zero; every other
    /// scalar defaults to NaN.
    pub fn builder<'a>() -> LidarInfoBuilder<'a> {
        LidarInfoBuilder::new()
    }
}

// ── LidarInfoBuilder<'a> ────────────────────────────────────────────

/// Builder for `LidarInfo<Vec<u8>>` with buffer-reuse finalizers.
///
/// `parameter_names`, `parameter_values`, `elevation_low` and
/// `elevation_high` are borrowed from caller-owned slices, which must remain
/// valid until `build()`, `encode_into_vec()`, or `encode_into_slice()` is
/// called.
pub struct LidarInfoBuilder<'a> {
    stamp: Time,
    frame_id: std::borrow::Cow<'a, str>,
    family: std::borrow::Cow<'a, str>,
    model: std::borrow::Cow<'a, str>,
    serial: std::borrow::Cow<'a, str>,
    firmware: std::borrow::Cow<'a, str>,
    parameter_names: &'a [&'a str],
    parameter_values: &'a [&'a str],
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
    elevation_low: &'a [f32],
    elevation_high: &'a [f32],
}

impl<'a> Default for LidarInfoBuilder<'a> {
    fn default() -> Self {
        Self {
            stamp: ZERO_TIME,
            frame_id: std::borrow::Cow::Borrowed(""),
            family: std::borrow::Cow::Borrowed(""),
            model: std::borrow::Cow::Borrowed(""),
            serial: std::borrow::Cow::Borrowed(""),
            firmware: std::borrow::Cow::Borrowed(""),
            parameter_names: &[],
            parameter_values: &[],
            time_sync: lidar_info::TIME_SYNC_UNKNOWN,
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
            elevation_low: &[],
            elevation_high: &[],
        }
    }
}

impl<'a> LidarInfoBuilder<'a> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn stamp(&mut self, t: Time) -> &mut Self {
        self.stamp = t;
        self
    }
    pub fn frame_id(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.frame_id = s.into();
        self
    }
    pub fn family(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.family = s.into();
        self
    }
    pub fn model(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.model = s.into();
        self
    }
    pub fn serial(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.serial = s.into();
        self
    }
    pub fn firmware(&mut self, s: impl Into<std::borrow::Cow<'a, str>>) -> &mut Self {
        self.firmware = s.into();
        self
    }
    pub fn parameter_names(&mut self, v: &'a [&'a str]) -> &mut Self {
        self.parameter_names = v;
        self
    }
    /// Set `parameter_values`, one entry for each name, in the same order.
    pub fn parameter_values(&mut self, v: &'a [&'a str]) -> &mut Self {
        self.parameter_values = v;
        self
    }
    pub fn time_sync(&mut self, v: u8) -> &mut Self {
        self.time_sync = v;
        self
    }
    pub fn scan_rate(&mut self, v: f32) -> &mut Self {
        self.scan_rate = v;
        self
    }
    pub fn scan_duration(&mut self, v: f32) -> &mut Self {
        self.scan_duration = v;
        self
    }
    pub fn points(&mut self, v: u32) -> &mut Self {
        self.points = v;
        self
    }
    pub fn columns(&mut self, v: u32) -> &mut Self {
        self.columns = v;
        self
    }
    pub fn rows(&mut self, v: u32) -> &mut Self {
        self.rows = v;
        self
    }
    pub fn returns(&mut self, v: u8) -> &mut Self {
        self.returns = v;
        self
    }
    pub fn range_min(&mut self, v: f32) -> &mut Self {
        self.range_min = v;
        self
    }
    pub fn range_max(&mut self, v: f32) -> &mut Self {
        self.range_max = v;
        self
    }
    pub fn azimuth_min(&mut self, v: f32) -> &mut Self {
        self.azimuth_min = v;
        self
    }
    pub fn azimuth_max(&mut self, v: f32) -> &mut Self {
        self.azimuth_max = v;
        self
    }
    pub fn elevation_min(&mut self, v: f32) -> &mut Self {
        self.elevation_min = v;
        self
    }
    pub fn elevation_max(&mut self, v: f32) -> &mut Self {
        self.elevation_max = v;
        self
    }
    pub fn azimuth_step(&mut self, v: f32) -> &mut Self {
        self.azimuth_step = v;
        self
    }
    /// Set `elevation_low`. The schema allows at most 360.
    pub fn elevation_low(&mut self, v: &'a [f32]) -> &mut Self {
        self.elevation_low = v;
        self
    }
    /// Set `elevation_high`, one entry for each of `elevation_low`.
    pub fn elevation_high(&mut self, v: &'a [f32]) -> &mut Self {
        self.elevation_high = v;
        self
    }

    fn size(&self) -> usize {
        let mut s = CdrSizer::new();
        Time::size_cdr(&mut s);
        s.size_string(&self.frame_id);
        s.size_string(&self.family);
        s.size_string(&self.model);
        s.size_string(&self.serial);
        s.size_string(&self.firmware);
        size_string_seq(&mut s, self.parameter_names);
        size_string_seq(&mut s, self.parameter_values);
        s.size_u8();
        s.align(4);
        s.size_raw(LIDAR_INFO_FIXED_LEN);
        size_f32_seq(&mut s, self.elevation_low.len());
        size_f32_seq(&mut s, self.elevation_high.len());
        s.size()
    }

    fn write_into(&self, buf: &mut [u8]) -> Result<(), CdrError> {
        let mut w = CdrWriter::new(buf)?;
        self.stamp.write_cdr(&mut w);
        w.write_string(&self.frame_id);
        w.write_string(&self.family);
        w.write_string(&self.model);
        w.write_string(&self.serial);
        w.write_string(&self.firmware);
        write_string_seq(&mut w, self.parameter_names);
        write_string_seq(&mut w, self.parameter_values);
        w.write_u8(self.time_sync);
        w.write_f32(self.scan_rate);
        w.write_f32(self.scan_duration);
        w.write_u32(self.points);
        w.write_u32(self.columns);
        w.write_u32(self.rows);
        w.write_u8(self.returns);
        w.write_f32(self.range_min);
        w.write_f32(self.range_max);
        w.write_f32(self.azimuth_min);
        w.write_f32(self.azimuth_max);
        w.write_f32(self.elevation_min);
        w.write_f32(self.elevation_max);
        w.write_f32(self.azimuth_step);
        write_f32_seq(&mut w, self.elevation_low);
        write_f32_seq(&mut w, self.elevation_high);
        w.finish()
    }

    pub fn build(&self) -> Result<LidarInfo<Vec<u8>>, CdrError> {
        let mut buf = vec![0u8; self.size()];
        self.write_into(&mut buf)?;
        LidarInfo::from_cdr(buf)
    }

    pub fn encode_into_vec(&self, buf: &mut Vec<u8>) -> Result<(), CdrError> {
        buf.resize(self.size(), 0);
        self.write_into(buf)
    }

    pub fn encode_into_slice(&self, buf: &mut [u8]) -> Result<usize, CdrError> {
        let need = self.size();
        if buf.len() < need {
            return Err(CdrError::BufferTooShort {
                need,
                have: buf.len(),
            });
        }
        self.write_into(&mut buf[..need])?;
        Ok(need)
    }
}

impl<B: AsRef<[u8]> + AsMut<[u8]>> LidarInfo<B> {
    pub fn set_stamp(&mut self, t: Time) -> Result<(), CdrError> {
        wr_time(self.buf.as_mut(), CDR_HEADER_SIZE, t)
    }
    pub fn set_time_sync(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), self.offsets[6], v)
    }
    pub fn set_scan_rate(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[7], v)
    }
    pub fn set_scan_duration(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[7] + 4, v)
    }
    pub fn set_points(&mut self, v: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), self.offsets[7] + 8, v)
    }
    pub fn set_columns(&mut self, v: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), self.offsets[7] + 12, v)
    }
    pub fn set_rows(&mut self, v: u32) -> Result<(), CdrError> {
        wr_u32(self.buf.as_mut(), self.offsets[7] + 16, v)
    }
    pub fn set_returns(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), self.offsets[7] + 20, v)
    }
    pub fn set_range_min(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[7] + 24, v)
    }
    pub fn set_range_max(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[7] + 28, v)
    }
    pub fn set_azimuth_min(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[7] + 32, v)
    }
    pub fn set_azimuth_max(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[7] + 36, v)
    }
    pub fn set_elevation_min(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[7] + 40, v)
    }
    pub fn set_elevation_max(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[7] + 44, v)
    }
    pub fn set_azimuth_step(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[7] + 48, v)
    }
}

// ── Registry ────────────────────────────────────────────────────────

/// Check if a type name is supported by this module.
pub fn is_type_supported(type_name: &str) -> bool {
    matches!(
        type_name,
        "Box"
            | "CameraFrame"
            | "ControllerStatus"
            | "CostmapStatus"
            | "Date"
            | "Detect"
            | "LidarInfo"
            | "LocalTime"
            | "Mask"
            | "Model"
            | "ModelInfo"
            | "ObstacleTrack"
            | "ObstacleTrackArray"
            | "Passage"
            | "PassageArray"
            | "PlannerStatus"
            | "RadarCube"
            | "RadarInfo"
            | "Reason"
            | "SurfaceGrid"
            | "Target"
            | "Tensor"
            | "TensorPlane"
            | "TensorStamped"
            | "Track"
            | "Vibration"
    )
}

/// List all type schema names in this module.
pub fn list_types() -> &'static [&'static str] {
    &[
        "edgefirst_msgs/msg/Box",
        "edgefirst_msgs/msg/CameraFrame",
        "edgefirst_msgs/msg/ControllerStatus",
        "edgefirst_msgs/msg/CostmapStatus",
        "edgefirst_msgs/msg/Date",
        "edgefirst_msgs/msg/Detect",
        "edgefirst_msgs/msg/LidarInfo",
        "edgefirst_msgs/msg/LocalTime",
        "edgefirst_msgs/msg/Mask",
        "edgefirst_msgs/msg/Model",
        "edgefirst_msgs/msg/ModelInfo",
        "edgefirst_msgs/msg/ObstacleTrack",
        "edgefirst_msgs/msg/ObstacleTrackArray",
        "edgefirst_msgs/msg/Passage",
        "edgefirst_msgs/msg/PassageArray",
        "edgefirst_msgs/msg/PlannerStatus",
        "edgefirst_msgs/msg/RadarCube",
        "edgefirst_msgs/msg/RadarInfo",
        "edgefirst_msgs/msg/Reason",
        "edgefirst_msgs/msg/SurfaceGrid",
        "edgefirst_msgs/msg/Target",
        "edgefirst_msgs/msg/Tensor",
        "edgefirst_msgs/msg/TensorPlane",
        "edgefirst_msgs/msg/TensorStamped",
        "edgefirst_msgs/msg/Track",
        "edgefirst_msgs/msg/Vibration",
    ]
}

// SchemaType implementations
use crate::schema_registry::SchemaType;

impl SchemaType for Date {
    const SCHEMA_NAME: &str = "edgefirst_msgs/msg/Date";
}

impl SchemaType for CostmapStatus<Vec<u8>> {
    const SCHEMA_NAME: &str = "edgefirst_msgs/msg/CostmapStatus";
}

impl SchemaType for PlannerStatus<Vec<u8>> {
    const SCHEMA_NAME: &str = "edgefirst_msgs/msg/PlannerStatus";
}

impl SchemaType for ControllerStatus<Vec<u8>> {
    const SCHEMA_NAME: &str = "edgefirst_msgs/msg/ControllerStatus";
}

impl SchemaType for Reason<Vec<u8>> {
    const SCHEMA_NAME: &str = "edgefirst_msgs/msg/Reason";
}

impl SchemaType for Target<Vec<u8>> {
    const SCHEMA_NAME: &str = "edgefirst_msgs/msg/Target";
}

impl SchemaType for ObstacleTrack<Vec<u8>> {
    const SCHEMA_NAME: &str = "edgefirst_msgs/msg/ObstacleTrack";
}

impl SchemaType for ObstacleTrackArray<Vec<u8>> {
    const SCHEMA_NAME: &str = "edgefirst_msgs/msg/ObstacleTrackArray";
}

impl SchemaType for Passage<Vec<u8>> {
    const SCHEMA_NAME: &str = "edgefirst_msgs/msg/Passage";
}

impl SchemaType for PassageArray<Vec<u8>> {
    const SCHEMA_NAME: &str = "edgefirst_msgs/msg/PassageArray";
}

impl SchemaType for SurfaceGrid<Vec<u8>> {
    const SCHEMA_NAME: &str = "edgefirst_msgs/msg/SurfaceGrid";
}

impl SchemaType for LidarInfo<Vec<u8>> {
    const SCHEMA_NAME: &str = "edgefirst_msgs/msg/LidarInfo";
}

#[cfg(test)]
mod tests {
    use super::*;

    use edgefirst_tensor_abi::{EfDtype, EfStorageKind};

    /// Tensor codes from the HAL tensor ABI, their only authority.
    const U8: u32 = EfDtype::U8 as u32;
    const I16: u32 = EfDtype::I16 as u32;
    const DMA_BUF: u32 = EfStorageKind::DmaBuf as u32;
    use crate::builtin_interfaces::Time;
    use crate::cdr::{decode_fixed, encode_fixed};

    #[test]
    fn date_roundtrip() {
        let cases = [
            (2025, 1, 27, "typical"),
            (2000, 12, 31, "end of year"),
            (1970, 1, 1, "unix epoch"),
        ];
        for (year, month, day, name) in cases {
            let date = Date { year, month, day };
            let bytes = encode_fixed(&date).unwrap();
            let decoded: Date = decode_fixed(&bytes).unwrap();
            assert_eq!(date, decoded, "failed for case: {}", name);
        }
    }

    #[test]
    fn mask_roundtrip() {
        let mask = Mask::builder()
            .height(480)
            .width(640)
            .length(0)
            .encoding("")
            .mask(&vec![0u8; 480 * 640])
            .boxed(false)
            .build()
            .unwrap();
        assert_eq!(mask.height(), 480);
        assert_eq!(mask.width(), 640);
        assert_eq!(mask.length(), 0);
        assert_eq!(mask.encoding(), "");
        assert_eq!(mask.mask_data().len(), 480 * 640);
        assert!(!mask.boxed());

        let bytes = mask.to_cdr();
        let decoded = Mask::from_cdr(bytes).unwrap();
        assert_eq!(decoded.height(), 480);
        assert_eq!(decoded.width(), 640);

        // Compressed mask
        let compressed = Mask::builder()
            .height(1080)
            .width(1920)
            .length(5)
            .encoding("zstd")
            .mask(&[1, 2, 3, 4, 5])
            .boxed(true)
            .build()
            .unwrap();
        assert_eq!(compressed.encoding(), "zstd");
        assert_eq!(compressed.mask_data(), &[1, 2, 3, 4, 5]);
        assert!(compressed.boxed());

        let bytes = compressed.to_cdr();
        let decoded = Mask::from_cdr(bytes).unwrap();
        assert_eq!(decoded.encoding(), "zstd");
        assert!(decoded.boxed());
    }

    #[test]
    fn camera_frame_registered_in_type_list() {
        assert!(is_type_supported("CameraFrame"));
        assert!(!is_type_supported("CameraPlane"));
        assert!(list_types().contains(&"edgefirst_msgs/msg/CameraFrame"));
        assert!(!list_types().contains(&"edgefirst_msgs/msg/CameraPlane"));
    }

    #[test]
    fn local_time_roundtrip() {
        let lt = LocalTime::builder()
            .stamp(Time::new(0, 0))
            .frame_id("clock")
            .date(Date {
                year: 2025,
                month: 1,
                day: 27,
            })
            .time(Time::new(43200, 0))
            .timezone(-300)
            .build()
            .unwrap();
        assert_eq!(lt.frame_id(), "clock");
        assert_eq!(
            lt.date(),
            Date {
                year: 2025,
                month: 1,
                day: 27
            }
        );
        assert_eq!(lt.time(), Time::new(43200, 0));
        assert_eq!(lt.timezone(), -300);

        let bytes = lt.to_cdr();
        let decoded = LocalTime::from_cdr(bytes).unwrap();
        assert_eq!(
            decoded.date(),
            Date {
                year: 2025,
                month: 1,
                day: 27
            }
        );
        assert_eq!(decoded.timezone(), -300);
    }

    #[test]
    fn radar_cube_roundtrip() {
        let cube = RadarCube::builder()
            .stamp(Time::new(1234567890, 123456789))
            .frame_id("radar")
            .timestamp(1234567890123456)
            .layout(&[6, 1, 5, 2])
            .shape(&[16, 256, 4, 64])
            .scales(&[1.0, 2.5, 1.0, 0.5])
            .cube(&[100, 200, -100, -200])
            .is_complex(true)
            .build()
            .unwrap();
        assert_eq!(cube.stamp(), Time::new(1234567890, 123456789));
        assert_eq!(cube.frame_id(), "radar");
        assert_eq!(cube.timestamp(), 1234567890123456);
        assert_eq!(cube.layout(), &[6, 1, 5, 2]);
        assert_eq!(cube.shape(), vec![16, 256, 4, 64]);
        assert_eq!(cube.scales(), vec![1.0, 2.5, 1.0, 0.5]);
        assert!(cube.is_complex());

        let bytes = cube.to_cdr();
        let decoded = RadarCube::from_cdr(bytes).unwrap();
        assert_eq!(decoded.timestamp(), 1234567890123456);
        assert_eq!(decoded.layout(), &[6, 1, 5, 2]);
        assert!(decoded.is_complex());
    }

    #[test]
    fn radar_info_roundtrip() {
        let info = RadarInfo::builder()
            .stamp(Time::new(0, 0))
            .frame_id("radar")
            .center_frequency("77GHz")
            .frequency_sweep("short")
            .range_toggle("off")
            .detection_sensitivity("high")
            .cube(true)
            .build()
            .unwrap();
        assert_eq!(info.center_frequency(), "77GHz");
        assert_eq!(info.frequency_sweep(), "short");
        assert_eq!(info.range_toggle(), "off");
        assert_eq!(info.detection_sensitivity(), "high");
        assert!(info.cube());

        let bytes = info.to_cdr();
        let decoded = RadarInfo::from_cdr(bytes).unwrap();
        assert_eq!(decoded.center_frequency(), "77GHz");
        assert!(decoded.cube());
    }

    #[test]
    fn detect_roundtrip() {
        // Empty detections
        let empty = Detect::builder()
            .stamp(Time::new(0, 0))
            .frame_id("")
            .input_timestamp(Time::new(0, 0))
            .model_time(Time::new(0, 0))
            .output_time(Time::new(0, 0))
            .boxes(&[])
            .build()
            .unwrap();
        assert_eq!(empty.boxes_len(), 0);

        let bytes = empty.to_cdr();
        let decoded = Detect::from_cdr(bytes).unwrap();
        assert_eq!(decoded.boxes_len(), 0);

        // With detections
        let boxes = [DetectBoxView {
            center_x: 0.5,
            center_y: 0.5,
            width: 0.1,
            height: 0.2,
            label: "car",
            score: 0.98,
            distance: 10.0,
            speed: 5.0,
            track_id: "t1",
            track_lifetime: 5,
            track_created: Time::new(95, 0),
        }];
        let detect = Detect::builder()
            .stamp(Time::new(100, 500_000_000))
            .frame_id("camera")
            .input_timestamp(Time::new(100, 400_000_000))
            .model_time(Time::new(0, 50_000_000))
            .output_time(Time::new(100, 500_000_000))
            .boxes(&boxes)
            .build()
            .unwrap();
        assert_eq!(detect.boxes_len(), 1);
        let b = detect.boxes();
        assert_eq!(b[0].label, "car");
        assert_eq!(b[0].score, 0.98);

        let bytes = detect.to_cdr();
        let decoded = Detect::from_cdr(bytes).unwrap();
        assert_eq!(decoded.boxes_len(), 1);
        let b = decoded.boxes();
        assert_eq!(b[0].label, "car");
    }

    #[test]
    fn detect_multi_box_varying_strings() {
        let boxes = [
            DetectBoxView {
                center_x: 0.1,
                center_y: 0.2,
                width: 0.5,
                height: 0.6,
                label: "a",
                score: 0.95,
                distance: 5.0,
                speed: 1.0,
                track_id: "t",
                track_lifetime: 1,
                track_created: Time::new(1, 0),
            },
            DetectBoxView {
                center_x: 0.3,
                center_y: 0.4,
                width: 0.2,
                height: 0.3,
                label: "person",
                score: 0.87,
                distance: 12.0,
                speed: 3.0,
                track_id: "track_long_id",
                track_lifetime: 10,
                track_created: Time::new(2, 0),
            },
            DetectBoxView {
                center_x: 0.7,
                center_y: 0.8,
                width: 0.1,
                height: 0.1,
                label: "ab",
                score: 0.50,
                distance: 0.0,
                speed: 0.0,
                track_id: "abc",
                track_lifetime: 0,
                track_created: Time::new(0, 0),
            },
        ];
        let detect = Detect::builder()
            .stamp(Time::new(100, 0))
            .frame_id("camera")
            .input_timestamp(Time::new(99, 0))
            .model_time(Time::new(0, 50_000_000))
            .output_time(Time::new(100, 0))
            .boxes(&boxes)
            .build()
            .unwrap();
        assert_eq!(detect.boxes_len(), 3);
        let decoded_boxes = detect.boxes();
        assert_eq!(decoded_boxes[0].label, "a");
        assert_eq!(decoded_boxes[0].track_id, "t");
        assert_eq!(decoded_boxes[1].label, "person");
        assert_eq!(decoded_boxes[1].track_id, "track_long_id");
        assert_eq!(decoded_boxes[2].label, "ab");
        assert_eq!(decoded_boxes[2].track_id, "abc");

        let bytes = detect.to_cdr();
        let decoded = Detect::from_cdr(bytes).unwrap();
        assert_eq!(decoded.boxes_len(), 3);
        let b = decoded.boxes();
        assert_eq!(b[0].label, "a");
        assert_eq!(b[0].track_id, "t");
        assert_eq!(b[0].score, 0.95);
        assert_eq!(b[1].label, "person");
        assert_eq!(b[1].track_id, "track_long_id");
        assert_eq!(b[1].track_lifetime, 10);
        assert_eq!(b[2].label, "ab");
        assert_eq!(b[2].track_id, "abc");
    }

    #[test]
    fn model_roundtrip() {
        let model = Model::builder()
            .stamp(Time::new(0, 0))
            .frame_id("model")
            .input_time(Duration::new(0, 1_000_000))
            .model_time(Duration::new(0, 5_000_000))
            .output_time(Duration::new(0, 500_000))
            .decode_time(Duration::new(0, 2_000_000))
            .boxes(&[])
            .masks(&[])
            .build()
            .unwrap();
        assert_eq!(model.input_time(), Duration::new(0, 1_000_000));
        assert_eq!(model.boxes_len(), 0);
        assert_eq!(model.masks_len(), 0);

        let bytes = model.to_cdr();
        let decoded = Model::from_cdr(bytes).unwrap();
        assert_eq!(decoded.input_time(), Duration::new(0, 1_000_000));
    }

    #[test]
    fn model_info_roundtrip() {
        let info = ModelInfo::builder()
            .stamp(Time::new(0, 0))
            .frame_id("")
            .input_shape(&[1, 3, 640, 640])
            .input_dtype(model_info::DTYPE_F32)
            .output_shape(&[1, 25200, 85])
            .output_dtype(model_info::DTYPE_F32)
            .labels(&["person", "car"])
            .model_type("yolov8")
            .model_format("onnx")
            .model_name("yolov8n")
            .build()
            .unwrap();
        assert_eq!(info.input_shape(), vec![1, 3, 640, 640]);
        assert_eq!(info.input_dtype(), model_info::DTYPE_F32);
        assert_eq!(info.output_shape(), vec![1, 25200, 85]);
        assert_eq!(info.output_dtype(), model_info::DTYPE_F32);
        assert_eq!(info.labels(), vec!["person", "car"]);
        assert_eq!(info.model_type(), "yolov8");
        assert_eq!(info.model_format(), "onnx");
        assert_eq!(info.model_name(), "yolov8n");

        let bytes = info.to_cdr();
        let decoded = ModelInfo::from_cdr(bytes).unwrap();
        assert_eq!(decoded.input_shape(), vec![1, 3, 640, 640]);
        assert_eq!(decoded.labels(), vec!["person", "car"]);
        assert_eq!(decoded.model_name(), "yolov8n");
    }

    #[test]
    fn model_info_dtype_precedence_and_legacy_mirror() {
        #[allow(deprecated)]
        let info = ModelInfo::builder()
            .input_type(model_info::INT16)
            .input_dtype(model_info::DTYPE_U8)
            .output_type(model_info::FLOAT64)
            .build()
            .unwrap();
        assert!(info.has_dtype_fields());
        assert_eq!(info.input_dtype(), model_info::DTYPE_U8);
        assert_eq!(info.output_dtype(), model_info::DTYPE_F64);
        #[allow(deprecated)]
        {
            assert_eq!(info.input_type(), model_info::UINT8);
            assert_eq!(info.output_type(), model_info::FLOAT64);
        }
    }

    #[test]
    fn model_info_empty_labels() {
        let info = ModelInfo::builder()
            .stamp(Time::new(1, 0))
            .frame_id("cam")
            .input_shape(&[1, 3, 224, 224])
            .input_dtype(model_info::DTYPE_F32)
            .output_shape(&[1, 10])
            .output_dtype(model_info::DTYPE_F32)
            .labels(&[])
            .model_type("classifier")
            .model_format("onnx")
            .model_name("mobilenet")
            .build()
            .unwrap();
        assert_eq!(info.labels(), Vec::<&str>::new());
        assert_eq!(info.input_shape(), &[1, 3, 224, 224]);
        assert_eq!(info.output_shape(), &[1, 10]);
        assert_eq!(info.model_type(), "classifier");
        assert_eq!(info.model_format(), "onnx");
        assert_eq!(info.model_name(), "mobilenet");

        let bytes = info.to_cdr();
        let decoded = ModelInfo::from_cdr(bytes).unwrap();
        assert_eq!(decoded.labels(), Vec::<&str>::new());
        assert_eq!(decoded.model_type(), "classifier");
        assert_eq!(decoded.model_name(), "mobilenet");
    }

    #[test]
    fn model_info_single_empty_label() {
        let info = ModelInfo::builder()
            .stamp(Time::new(0, 0))
            .frame_id("")
            .input_shape(&[1])
            .input_dtype(model_info::DTYPE_U8)
            .output_shape(&[1])
            .output_dtype(model_info::DTYPE_U8)
            .labels(&[""])
            .model_type("det")
            .model_format("tflite")
            .model_name("m")
            .build()
            .unwrap();
        assert_eq!(info.labels(), vec![""]);

        let bytes = info.to_cdr();
        let decoded = ModelInfo::from_cdr(bytes).unwrap();
        assert_eq!(decoded.labels(), vec![""]);
        assert_eq!(decoded.model_type(), "det");
    }

    #[test]
    fn model_info_alignment_stressing_labels() {
        let info = ModelInfo::builder()
            .stamp(Time::new(0, 0))
            .frame_id("f")
            .input_shape(&[1, 3, 320, 320])
            .input_dtype(model_info::DTYPE_F32)
            .output_shape(&[1, 100, 6])
            .output_dtype(model_info::DTYPE_F32)
            .labels(&["a", "ab", "abc", "abcd", "abcde"])
            .model_type("object_detection")
            .model_format("DeepViewRT")
            .model_name("yolov8n")
            .build()
            .unwrap();
        assert_eq!(info.labels(), vec!["a", "ab", "abc", "abcd", "abcde"]);
        assert_eq!(info.input_shape(), &[1, 3, 320, 320]);
        assert_eq!(info.model_type(), "object_detection");

        let bytes = info.to_cdr();
        let decoded = ModelInfo::from_cdr(bytes).unwrap();
        assert_eq!(decoded.labels(), vec!["a", "ab", "abc", "abcd", "abcde"]);
        assert_eq!(decoded.input_shape(), &[1, 3, 320, 320]);
        assert_eq!(decoded.model_type(), "object_detection");
        assert_eq!(decoded.model_name(), "yolov8n");
    }

    #[test]
    fn model_info_many_labels() {
        let label_strs: Vec<String> = (0..80).map(|i| format!("class_{i}")).collect();
        let labels: Vec<&str> = label_strs.iter().map(|s| s.as_str()).collect();
        let info = ModelInfo::builder()
            .stamp(Time::new(0, 0))
            .frame_id("cam0")
            .input_shape(&[1, 3, 640, 640])
            .input_dtype(model_info::DTYPE_F32)
            .output_shape(&[1, 84, 8400])
            .output_dtype(model_info::DTYPE_F32)
            .labels(&labels)
            .model_type("object_detection")
            .model_format("DeepViewRT")
            .model_name("yolov8n")
            .build()
            .unwrap();
        assert_eq!(info.labels().len(), 80);
        assert_eq!(info.labels()[0], "class_0");
        assert_eq!(info.labels()[79], "class_79");

        let bytes = info.to_cdr();
        let decoded = ModelInfo::from_cdr(bytes).unwrap();
        assert_eq!(decoded.labels().len(), 80);
        assert_eq!(decoded.labels()[0], "class_0");
        assert_eq!(decoded.labels()[79], "class_79");
        assert_eq!(decoded.model_name(), "yolov8n");
    }

    #[test]
    fn model_info_empty_shapes() {
        let info = ModelInfo::builder()
            .stamp(Time::new(0, 0))
            .frame_id("")
            .input_shape(&[])
            .input_dtype(model_info::DTYPE_U8)
            .output_shape(&[])
            .output_dtype(model_info::DTYPE_U8)
            .labels(&["label"])
            .model_type("type")
            .model_format("format")
            .model_name("name")
            .build()
            .unwrap();
        assert_eq!(info.input_shape(), &[] as &[u32]);
        assert_eq!(info.output_shape(), &[] as &[u32]);
        assert_eq!(info.labels(), vec!["label"]);

        let bytes = info.to_cdr();
        let decoded = ModelInfo::from_cdr(bytes).unwrap();
        assert_eq!(decoded.input_shape(), &[] as &[u32]);
        assert_eq!(decoded.output_shape(), &[] as &[u32]);
        assert_eq!(decoded.labels(), vec!["label"]);
    }

    #[test]
    fn track_roundtrip() {
        let track = Track::builder()
            .id("t1")
            .lifetime(5)
            .created(Time::new(95, 0))
            .build()
            .unwrap();
        assert_eq!(track.id(), "t1");
        assert_eq!(track.lifetime(), 5);
        assert_eq!(track.created(), Time::new(95, 0));

        let bytes = track.to_cdr();
        let decoded = Track::from_cdr(bytes).unwrap();
        assert_eq!(decoded.id(), "t1");
        assert_eq!(decoded.lifetime(), 5);
    }

    #[test]
    fn detect_box_roundtrip() {
        let b = DetectBox::builder()
            .center_x(0.5)
            .center_y(0.5)
            .width(0.1)
            .height(0.2)
            .label("car")
            .score(0.98)
            .distance(10.0)
            .speed(5.0)
            .track_id("t1")
            .track_lifetime(5)
            .track_created(Time::new(95, 0))
            .build()
            .unwrap();
        assert_eq!(b.center_x(), 0.5);
        assert_eq!(b.label(), "car");
        assert_eq!(b.score(), 0.98);
        assert_eq!(b.track_id(), "t1");

        let bytes = b.to_cdr();
        let decoded = DetectBox::from_cdr(bytes).unwrap();
        assert_eq!(decoded.label(), "car");
        assert_eq!(decoded.track_id(), "t1");
    }

    #[test]
    fn detect_box_empty_strings() {
        let b = DetectBox::builder()
            .center_x(0.5)
            .center_y(0.5)
            .width(0.1)
            .height(0.2)
            .label("")
            .score(0.0)
            .distance(0.0)
            .speed(0.0)
            .track_id("")
            .track_lifetime(0)
            .track_created(Time::new(0, 0))
            .build()
            .unwrap();
        assert_eq!(b.label(), "");
        assert_eq!(b.track_id(), "");
        assert_eq!(b.center_x(), 0.5);

        let bytes = b.to_cdr();
        let decoded = DetectBox::from_cdr(bytes).unwrap();
        assert_eq!(decoded.label(), "");
        assert_eq!(decoded.track_id(), "");
        assert_eq!(decoded.score(), 0.0);
    }

    /// Verify that `Detect::from_cdr_collect_boxes` produces box views with
    /// fields identical to those returned by the two-pass
    /// `Detect::from_cdr(…).boxes()` path.
    #[test]
    fn detect_from_cdr_collect_boxes_matches_boxes() {
        static BYTES: &[u8] =
            include_bytes!("../../../testdata/cdr/edgefirst_msgs/Detect_multi.cdr");

        // Path 1: legacy two-pass (from_cdr then .boxes()).
        let detect_ref = Detect::from_cdr(BYTES).expect("reference decode");
        let boxes_ref = detect_ref.boxes();

        // Path 2: single-pass collect helper.
        let (detect_new, boxes_new) =
            Detect::from_cdr_collect_boxes(BYTES).expect("collect decode");

        // Parent-level fields must agree.
        assert_eq!(detect_ref.stamp().sec, detect_new.stamp().sec);
        assert_eq!(detect_ref.stamp().nanosec, detect_new.stamp().nanosec);
        assert_eq!(detect_ref.frame_id(), detect_new.frame_id());
        assert_eq!(detect_ref.boxes_len(), detect_new.boxes_len());

        // Both paths must yield the same number of box views.
        assert_eq!(boxes_ref.len(), boxes_new.len());

        // Every field in every box must be identical.
        for (i, (a, b)) in boxes_ref.iter().zip(boxes_new.iter()).enumerate() {
            assert_eq!(a.center_x, b.center_x, "box[{i}].center_x");
            assert_eq!(a.center_y, b.center_y, "box[{i}].center_y");
            assert_eq!(a.width, b.width, "box[{i}].width");
            assert_eq!(a.height, b.height, "box[{i}].height");
            assert_eq!(a.label, b.label, "box[{i}].label");
            assert_eq!(a.score, b.score, "box[{i}].score");
            assert_eq!(a.distance, b.distance, "box[{i}].distance");
            assert_eq!(a.speed, b.speed, "box[{i}].speed");
            assert_eq!(a.track_id, b.track_id, "box[{i}].track_id");
            assert_eq!(
                a.track_lifetime, b.track_lifetime,
                "box[{i}].track_lifetime"
            );
            assert_eq!(
                a.track_created.sec, b.track_created.sec,
                "box[{i}].track_created.sec"
            );
            assert_eq!(
                a.track_created.nanosec, b.track_created.nanosec,
                "box[{i}].track_created.nanosec"
            );
        }
    }

    /// Verify that `Model::from_cdr_collect_children` produces box and mask
    /// views with fields identical to those returned by the two-pass
    /// `Model::from_cdr(…).boxes()` / `.masks()` path.
    #[test]
    fn model_from_cdr_collect_children_matches_boxes_and_masks() {
        static BYTES: &[u8] = include_bytes!("../../../testdata/cdr/edgefirst_msgs/Model.cdr");

        // Path 1: legacy two-pass.
        let model_ref = Model::from_cdr(BYTES).expect("reference decode");
        let boxes_ref = model_ref.boxes();
        let masks_ref = model_ref.masks();

        // Path 2: single-pass collect helper.
        let (model_new, boxes_new, masks_new) =
            Model::from_cdr_collect_children(BYTES).expect("collect decode");

        // Parent-level fields must agree.
        assert_eq!(model_ref.stamp().sec, model_new.stamp().sec);
        assert_eq!(model_ref.stamp().nanosec, model_new.stamp().nanosec);
        assert_eq!(model_ref.frame_id(), model_new.frame_id());
        assert_eq!(model_ref.boxes_len(), model_new.boxes_len());
        assert_eq!(model_ref.masks_len(), model_new.masks_len());

        // Box views.
        assert_eq!(boxes_ref.len(), boxes_new.len());
        for (i, (a, b)) in boxes_ref.iter().zip(boxes_new.iter()).enumerate() {
            assert_eq!(a.center_x, b.center_x, "box[{i}].center_x");
            assert_eq!(a.center_y, b.center_y, "box[{i}].center_y");
            assert_eq!(a.width, b.width, "box[{i}].width");
            assert_eq!(a.height, b.height, "box[{i}].height");
            assert_eq!(a.label, b.label, "box[{i}].label");
            assert_eq!(a.score, b.score, "box[{i}].score");
            assert_eq!(a.distance, b.distance, "box[{i}].distance");
            assert_eq!(a.speed, b.speed, "box[{i}].speed");
            assert_eq!(a.track_id, b.track_id, "box[{i}].track_id");
            assert_eq!(
                a.track_lifetime, b.track_lifetime,
                "box[{i}].track_lifetime"
            );
            assert_eq!(
                a.track_created.sec, b.track_created.sec,
                "box[{i}].track_created.sec"
            );
            assert_eq!(
                a.track_created.nanosec, b.track_created.nanosec,
                "box[{i}].track_created.nanosec"
            );
        }

        // Mask views.
        assert_eq!(masks_ref.len(), masks_new.len());
        for (i, (a, b)) in masks_ref.iter().zip(masks_new.iter()).enumerate() {
            assert_eq!(a.height, b.height, "mask[{i}].height");
            assert_eq!(a.width, b.width, "mask[{i}].width");
            assert_eq!(a.length, b.length, "mask[{i}].length");
            assert_eq!(a.encoding, b.encoding, "mask[{i}].encoding");
            assert_eq!(a.mask, b.mask, "mask[{i}].mask");
            assert_eq!(a.boxed, b.boxed, "mask[{i}].boxed");
        }
    }

    #[test]
    fn registry_lists_tensor_message_set() {
        assert!(is_type_supported("Tensor"));
        assert!(is_type_supported("TensorPlane"));
        assert!(is_type_supported("TensorStamped"));
        assert!(is_type_supported("CameraFrame"));
        // Removed in 4.0.0.
        assert!(!is_type_supported("CameraPlane"));
        assert!(!is_type_supported("DmaBuffer"));

        let types = list_types();
        for name in [
            "edgefirst_msgs/msg/Tensor",
            "edgefirst_msgs/msg/TensorPlane",
            "edgefirst_msgs/msg/TensorStamped",
            "edgefirst_msgs/msg/CameraFrame",
        ] {
            assert!(types.contains(&name), "missing {name}");
        }
        assert!(!types.contains(&"edgefirst_msgs/msg/CameraPlane"));
        assert!(!types.contains(&"edgefirst_msgs/msg/DmaBuffer"));
    }

    #[test]
    fn registry_list_is_sorted_and_unique() {
        let types = list_types();
        let mut sorted = types.to_vec();
        sorted.sort_unstable();
        sorted.dedup();
        assert_eq!(
            sorted.as_slice(),
            types,
            "list_types must be sorted and unique"
        );
    }

    fn sample_tensor_fields<'a>(
        shape: &'a [u64],
        planes: &'a [crate::tensor::TensorPlaneView<'a>],
    ) -> crate::tensor::TensorFields<'a> {
        crate::tensor::TensorFields {
            storage_kind: DMA_BUF,
            pid: 4242,
            dtype: U8,
            shape,
            planes,
            format: std::borrow::Cow::Borrowed("NV12"),
            color_space: std::borrow::Cow::Borrowed("bt709"),
            ..Default::default()
        }
    }

    #[test]
    fn camera_frame_roundtrips_with_embedded_tensor() {
        let shape: [u64; 2] = [1080, 1920];
        let planes = [crate::tensor::TensorPlaneView {
            handle: 9,
            offset: 0,
            stride: 1920,
            size: 1920 * 1080,
            used: 1920 * 1080,
            modifier: 0,
            handle_bytes: &[],
            data: &[],
        }];
        let fields = sample_tensor_fields(&shape, &planes);

        let cf = CameraFrame::builder()
            .stamp(Time { sec: 7, nanosec: 8 })
            .frame_id("cam0")
            .seq(42)
            .tensor(&fields)
            .build()
            .unwrap();

        let v = CameraFrame::<&[u8]>::from_cdr(cf.as_cdr()).unwrap();
        assert_eq!(v.stamp(), Time { sec: 7, nanosec: 8 });
        assert_eq!(v.frame_id(), "cam0");
        assert_eq!(v.seq(), 42);

        let t = v.tensor();
        assert_eq!(t.storage_kind(), DMA_BUF);
        assert_eq!(t.pid(), 4242);
        assert_eq!(t.shape().collect::<Vec<_>>(), vec![1080u64, 1920]);
        assert_eq!(t.format(), "NV12");
        assert_eq!(t.num_planes(), 1);
        assert_eq!(t.plane_at(0).unwrap().handle, 9);
    }

    #[test]
    fn tensor_stamped_roundtrips() {
        let shape: [u64; 1] = [128];
        let fields = crate::tensor::TensorFields {
            dtype: I16,
            shape: &shape,
            ..Default::default()
        };
        let ts = TensorStamped::builder()
            .stamp(Time { sec: 1, nanosec: 2 })
            .frame_id("npu0")
            .seq(5)
            .tensor(&fields)
            .build()
            .unwrap();

        let v = TensorStamped::<&[u8]>::from_cdr(ts.as_cdr()).unwrap();
        assert_eq!(v.frame_id(), "npu0");
        assert_eq!(v.seq(), 5);
        assert_eq!(v.tensor().dtype(), I16);
        assert_eq!(v.tensor().shape().collect::<Vec<_>>(), vec![128u64]);
    }

    #[test]
    fn wrappers_are_byte_identical_for_the_same_content() {
        // TensorStamped and CameraFrame have the same layout; only the schema
        // name differs. This is what makes reinterpreting one as the other free.
        let shape: [u64; 1] = [4];
        let fields = crate::tensor::TensorFields {
            dtype: U8,
            shape: &shape,
            ..Default::default()
        };
        let cf = CameraFrame::builder()
            .stamp(Time { sec: 3, nanosec: 4 })
            .frame_id("x")
            .seq(11)
            .tensor(&fields)
            .build()
            .unwrap();
        let ts = TensorStamped::builder()
            .stamp(Time { sec: 3, nanosec: 4 })
            .frame_id("x")
            .seq(11)
            .tensor(&fields)
            .build()
            .unwrap();
        assert_eq!(cf.as_cdr(), ts.as_cdr());
    }

    #[test]
    fn in_place_scalar_setters_do_not_resize() {
        let shape: [u64; 1] = [4];
        let fields = crate::tensor::TensorFields {
            dtype: U8,
            shape: &shape,
            ..Default::default()
        };
        let mut cf = CameraFrame::builder()
            .frame_id("cam0")
            .seq(1)
            .tensor(&fields)
            .build()
            .unwrap();
        let len = cf.as_cdr().len();

        cf.set_seq(99).unwrap();
        cf.set_stamp(Time { sec: 5, nanosec: 6 }).unwrap();
        assert_eq!(cf.as_cdr().len(), len);

        let v = CameraFrame::<&[u8]>::from_cdr(cf.as_cdr()).unwrap();
        assert_eq!(v.seq(), 99);
        assert_eq!(v.stamp(), Time { sec: 5, nanosec: 6 });
    }

    #[test]
    fn camera_frame_builder_encode_into_vec_reuses_the_buffer() {
        // stamped_tensor_message!'s encode_into_vec/encode_into_slice are only
        // ever reached through .build() elsewhere in this file; this test
        // calls them directly, mirroring TensorBuilder's
        // encode_into_vec_reuses_the_buffer in src/tensor.rs.
        let shape: [u64; 1] = [4];
        let fields = crate::tensor::TensorFields {
            dtype: U8,
            shape: &shape,
            ..Default::default()
        };
        let mut buf = Vec::new();
        CameraFrame::builder()
            .frame_id("cam0")
            .seq(1)
            .tensor(&fields)
            .encode_into_vec(&mut buf)
            .unwrap();
        let first_len = buf.len();
        let cap = buf.capacity();

        CameraFrame::builder()
            .frame_id("cam0")
            .seq(2)
            .tensor(&fields)
            .encode_into_vec(&mut buf)
            .unwrap();
        assert_eq!(buf.len(), first_len);
        assert_eq!(buf.capacity(), cap, "re-encoding must not reallocate");

        let v = CameraFrame::<&[u8]>::from_cdr(&buf[..]).unwrap();
        assert_eq!(v.seq(), 2);
        assert_eq!(v.tensor().shape().collect::<Vec<_>>(), vec![4u64]);
    }

    #[test]
    fn camera_frame_builder_encode_into_slice_rejects_too_small_buffer() {
        let shape: [u64; 1] = [4];
        let fields = crate::tensor::TensorFields {
            dtype: U8,
            shape: &shape,
            ..Default::default()
        };
        let builder = {
            let mut b = CameraFrame::builder();
            b.frame_id("cam0").seq(1).tensor(&fields);
            b
        };

        let mut too_small = vec![0u8; 4];
        match builder.encode_into_slice(&mut too_small) {
            Err(CdrError::BufferTooShort { need, have }) => {
                assert!(need > have);
            }
            other => panic!("expected BufferTooShort, got {other:?}"),
        }

        let mut big_enough = vec![0u8; 256];
        let n = builder.encode_into_slice(&mut big_enough).unwrap();
        let v = CameraFrame::<&[u8]>::from_cdr(&big_enough[..n]).unwrap();
        assert_eq!(v.seq(), 1);
        assert_eq!(v.tensor().shape().collect::<Vec<_>>(), vec![4u64]);
    }

    fn sample_reason(label: &str) -> ReasonView<'_> {
        ReasonView {
            code: reason::CODE_WILL_ENTER,
            subject: reason::SUBJECT_OBSTACLE,
            motion: reason::MOTION_TOWARDS,
            side: reason::SIDE_RIGHT,
            label,
            subject_id: 9,
            position: Point {
                x: 1.0,
                y: 2.0,
                z: 0.0,
            },
            distance: 1.5,
            along: 2.5,
            time_in: 3.5,
            time_out: 4.5,
            eta: 5.5,
            value: 6.5,
            limit: 7.5,
        }
    }

    fn assert_reason_is_sample(r: &ReasonView<'_>, label: &str) {
        assert_eq!(r.code, reason::CODE_WILL_ENTER);
        assert_eq!(r.subject, reason::SUBJECT_OBSTACLE);
        assert_eq!(r.motion, reason::MOTION_TOWARDS);
        assert_eq!(r.side, reason::SIDE_RIGHT);
        assert_eq!(r.label, label);
        assert_eq!(r.subject_id, 9);
        assert_eq!(
            r.position,
            Point {
                x: 1.0,
                y: 2.0,
                z: 0.0
            }
        );
        assert_eq!(r.distance, 1.5);
        assert_eq!(r.along, 2.5);
        assert_eq!(r.time_in, 3.5);
        assert_eq!(r.time_out, 4.5);
        assert_eq!(r.eta, 5.5);
        assert_eq!(r.value, 6.5);
        assert_eq!(r.limit, 7.5);
    }

    fn assert_reason_is_unset(r: &ReasonView<'_>) {
        assert_eq!(r.code, reason::CODE_NONE);
        assert_eq!(r.subject, reason::SUBJECT_NONE);
        assert_eq!(r.motion, reason::MOTION_UNKNOWN);
        assert_eq!(r.side, reason::SIDE_UNKNOWN);
        assert_eq!(r.label, "");
        assert_eq!(r.subject_id, 0);
        assert!(r.position.x.is_nan() && r.position.y.is_nan() && r.position.z.is_nan());
        for v in [
            r.distance, r.along, r.time_in, r.time_out, r.eta, r.value, r.limit,
        ] {
            assert!(v.is_nan());
        }
    }

    #[test]
    fn point_seq_reads_slices_and_cdr_bytes_alike() {
        let points = [
            Point {
                x: 1.0,
                y: 2.0,
                z: 3.0,
            },
            Point {
                x: -4.0,
                y: 5.5,
                z: f64::NAN,
            },
        ];
        let from_slice = PointSeq::from(&points);
        let built = ObstacleTrack::builder()
            .prediction(from_slice)
            .build()
            .unwrap();
        let from_cdr = built.prediction();
        for seq in [from_slice, from_cdr] {
            assert_eq!(seq.len(), 2);
            assert!(!seq.is_empty());
            assert_eq!(seq.get(0), Some(points[0]));
            assert_eq!(seq.get(1).unwrap().y, 5.5);
            assert!(seq.get(1).unwrap().z.is_nan());
            assert_eq!(seq.get(2), None);
            let mut it = seq.iter();
            assert_eq!(it.len(), 2);
            assert_eq!(it.next(), Some(points[0]));
            assert_eq!(it.len(), 1);
            assert!(it.next().is_some());
            assert_eq!(it.next(), None);
            assert_eq!(seq.into_iter().count(), 2);
            assert_eq!(seq.to_vec()[0], points[0]);
        }

        let rebuilt = ObstacleTrack::builder()
            .prediction(from_cdr)
            .build()
            .unwrap();
        assert_eq!(rebuilt.as_cdr(), built.as_cdr());

        let owned = points.to_vec();
        assert_eq!(PointSeq::from(&owned).len(), 2);
        assert_eq!(PointSeq::from(&points[..1]).len(), 1);
        assert!(PointSeq::default().is_empty());
        assert_eq!(PointSeq::EMPTY.get(0), None);
    }

    #[test]
    fn reason_builder_defaults_to_the_unset_reason() {
        let m = Reason::builder().build().unwrap();
        assert_reason_is_unset(&m.as_view());
        assert_reason_is_unset(&Reason::builder().as_view());
        assert_reason_is_unset(&ReasonView::default());
    }

    #[test]
    fn reason_in_place_setters() {
        for label in ["", "a", "ab", "abc", "abcd", "abcde"] {
            let mut m = Reason::builder().label(label).build().unwrap();
            m.set_code(reason::CODE_WILL_ENTER).unwrap();
            m.set_subject(reason::SUBJECT_OBSTACLE).unwrap();
            m.set_motion(reason::MOTION_TOWARDS).unwrap();
            m.set_side(reason::SIDE_RIGHT).unwrap();
            m.set_subject_id(9).unwrap();
            m.set_position(Point {
                x: 1.0,
                y: 2.0,
                z: 0.0,
            })
            .unwrap();
            m.set_distance(1.5).unwrap();
            m.set_along(2.5).unwrap();
            m.set_time_in(3.5).unwrap();
            m.set_time_out(4.5).unwrap();
            m.set_eta(5.5).unwrap();
            m.set_value(6.5).unwrap();
            m.set_limit(7.5).unwrap();
            let v = Reason::from_cdr(m.to_cdr()).unwrap();
            assert_reason_is_sample(&v.as_view(), label);
            assert_eq!(v.code(), reason::CODE_WILL_ENTER);
            assert_eq!(v.label(), label);
            assert_eq!(v.subject_id(), 9);
            assert_eq!(v.position().y, 2.0);
            assert_eq!(v.limit(), 7.5);

            let mut b = Reason::builder();
            b.code(reason::CODE_WILL_ENTER)
                .subject(reason::SUBJECT_OBSTACLE)
                .motion(reason::MOTION_TOWARDS)
                .side(reason::SIDE_RIGHT)
                .label(label)
                .subject_id(9)
                .position(Point {
                    x: 1.0,
                    y: 2.0,
                    z: 0.0,
                })
                .distance(1.5)
                .along(2.5)
                .time_in(3.5)
                .time_out(4.5)
                .eta(5.5)
                .value(6.5)
                .limit(7.5);
            assert_reason_is_sample(&b.as_view(), label);
            assert_eq!(b.build().unwrap().as_cdr(), m.as_cdr());
        }
    }

    fn sample_target<'a>(frame_id: &'a str, label: &'a str) -> TargetView<'a> {
        TargetView {
            stamp: Time::new(30, 40),
            frame_id,
            id: 5,
            state: target::STATE_OBSERVED,
            sources: target::SOURCE_LIDAR | target::SOURCE_RADIO,
            label,
            confidence: 0.75,
            track_id: 12,
            position: Point {
                x: 4.0,
                y: -1.0,
                z: 0.0,
            },
            velocity: Vector3 {
                x: 0.25,
                y: 0.5,
                z: 0.0,
            },
            position_covariance: [1.0, 2.0, 3.0, 4.0],
            radius: 0.5,
            standoff: 1.25,
            unseen: 0.125,
        }
    }

    fn assert_target_is_sample(t: &TargetView<'_>, frame_id: &str, label: &str) {
        assert_eq!(t.stamp, Time::new(30, 40));
        assert_eq!(t.frame_id, frame_id);
        assert_eq!(t.id, 5);
        assert_eq!(t.state, target::STATE_OBSERVED);
        assert_eq!(t.sources, target::SOURCE_LIDAR | target::SOURCE_RADIO);
        assert_eq!(t.label, label);
        assert_eq!(t.confidence, 0.75);
        assert_eq!(t.track_id, 12);
        assert_eq!(
            t.position,
            Point {
                x: 4.0,
                y: -1.0,
                z: 0.0
            }
        );
        assert_eq!(
            t.velocity,
            Vector3 {
                x: 0.25,
                y: 0.5,
                z: 0.0
            }
        );
        assert_eq!(t.position_covariance, [1.0, 2.0, 3.0, 4.0]);
        assert_eq!(t.radius, 0.5);
        assert_eq!(t.standoff, 1.25);
        assert_eq!(t.unseen, 0.125);
    }

    fn assert_target_is_unset(t: &TargetView<'_>) {
        assert_eq!(t.stamp, Time::new(0, 0));
        assert_eq!(t.frame_id, "");
        assert_eq!(t.id, 0);
        assert_eq!(t.state, target::STATE_NONE);
        assert_eq!(t.sources, 0);
        assert_eq!(t.label, "");
        assert_eq!(t.track_id, 0);
        assert!(t.position.x.is_nan() && t.position.y.is_nan() && t.position.z.is_nan());
        assert!(t.velocity.x.is_nan() && t.velocity.y.is_nan() && t.velocity.z.is_nan());
        assert!(t.position_covariance.iter().all(|v| v.is_nan()));
        for v in [t.confidence, t.radius, t.standoff, t.unseen] {
            assert!(v.is_nan());
        }
    }

    #[test]
    fn target_builder_defaults_to_no_target() {
        let m = Target::builder().build().unwrap();
        assert_target_is_unset(&m.as_view());
        assert_target_is_unset(&Target::builder().as_view());
        assert_target_is_unset(&TargetView::default());
    }

    #[test]
    fn target_in_place_setters() {
        for frame_id in ["", "a", "odom", "base_link"] {
            for label in ["", "a", "ab", "abc", "abcd", "abcde"] {
                let mut m = Target::builder()
                    .frame_id(frame_id)
                    .label(label)
                    .build()
                    .unwrap();
                m.set_stamp(Time::new(30, 40)).unwrap();
                m.set_id(5).unwrap();
                m.set_state(target::STATE_OBSERVED).unwrap();
                m.set_sources(target::SOURCE_LIDAR | target::SOURCE_RADIO)
                    .unwrap();
                m.set_confidence(0.75).unwrap();
                m.set_track_id(12).unwrap();
                m.set_position(Point {
                    x: 4.0,
                    y: -1.0,
                    z: 0.0,
                })
                .unwrap();
                m.set_velocity(Vector3 {
                    x: 0.25,
                    y: 0.5,
                    z: 0.0,
                })
                .unwrap();
                m.set_position_covariance([1.0, 2.0, 3.0, 4.0]).unwrap();
                m.set_radius(0.5).unwrap();
                m.set_standoff(1.25).unwrap();
                m.set_unseen(0.125).unwrap();
                let v = Target::from_cdr(m.to_cdr()).unwrap();
                assert_target_is_sample(&v.as_view(), frame_id, label);
                assert_eq!(v.stamp(), Time::new(30, 40));
                assert_eq!(v.frame_id(), frame_id);
                assert_eq!(v.id(), 5);
                assert_eq!(v.state(), target::STATE_OBSERVED);
                assert_eq!(v.sources(), target::SOURCE_LIDAR | target::SOURCE_RADIO);
                assert_eq!(v.label(), label);
                assert_eq!(v.confidence(), 0.75);
                assert_eq!(v.track_id(), 12);
                assert_eq!(v.position().x, 4.0);
                assert_eq!(v.velocity().y, 0.5);
                assert_eq!(v.position_covariance(), [1.0, 2.0, 3.0, 4.0]);
                assert_eq!(v.radius(), 0.5);
                assert_eq!(v.standoff(), 1.25);
                assert_eq!(v.unseen(), 0.125);

                let want = sample_target(frame_id, label);
                let mut b = Target::builder();
                b.stamp(want.stamp)
                    .frame_id(want.frame_id)
                    .id(want.id)
                    .state(want.state)
                    .sources(want.sources)
                    .label(want.label)
                    .confidence(want.confidence)
                    .track_id(want.track_id)
                    .position(want.position)
                    .velocity(want.velocity)
                    .position_covariance(want.position_covariance)
                    .radius(want.radius)
                    .standoff(want.standoff)
                    .unseen(want.unseen);
                assert_target_is_sample(&b.as_view(), frame_id, label);
                assert_eq!(b.build().unwrap().as_cdr(), m.as_cdr());
            }
        }
    }

    #[test]
    fn target_builder_encodes_into_reused_buffers() {
        let mut b = Target::builder();
        b.frame_id("odom").label("person").id(3).standoff(1.0);
        let want = b.build().unwrap().into_cdr();
        let mut dirty = [0xAAu8; 256];
        let n = b.encode_into_slice(&mut dirty).unwrap();
        assert_eq!(&dirty[..n], &want[..]);
        let mut vec = vec![0xAAu8; 256];
        b.encode_into_vec(&mut vec).unwrap();
        assert_eq!(vec, want);
        assert!(b.encode_into_slice(&mut [0u8; 8]).is_err());
    }

    #[test]
    fn planner_status_carries_a_target() {
        for frame_id in ["", "a", "odom", "base_link"] {
            for label in ["", "a", "ab", "abc", "abcd"] {
                let m = PlannerStatus::builder()
                    .frame_id(frame_id)
                    .state(planner_status::STATE_AT_TARGET)
                    .speed_limit_term(planner_status::TERM_TARGET)
                    .target(sample_target(frame_id, label))
                    .build()
                    .unwrap();
                let v = PlannerStatus::from_cdr(m.as_cdr()).unwrap();
                assert_eq!(v.state(), planner_status::STATE_AT_TARGET);
                assert_eq!(v.speed_limit_term(), planner_status::TERM_TARGET);
                assert_target_is_sample(&v.target(), frame_id, label);
                assert_target_is_sample(&v.target_borrowed(), frame_id, label);

                let standalone = Target::builder()
                    .stamp(Time::new(30, 40))
                    .frame_id(frame_id)
                    .id(5)
                    .state(target::STATE_OBSERVED)
                    .sources(target::SOURCE_LIDAR | target::SOURCE_RADIO)
                    .label(label)
                    .confidence(0.75)
                    .track_id(12)
                    .position(v.target().position)
                    .velocity(v.target().velocity)
                    .position_covariance([1.0, 2.0, 3.0, 4.0])
                    .radius(0.5)
                    .standoff(1.25)
                    .unseen(0.125)
                    .build()
                    .unwrap();
                assert_eq!(
                    &m.as_cdr()[v.offsets[3] + Point::CDR_SIZE..],
                    &standalone.as_cdr()[CDR_HEADER_SIZE..]
                );
            }
        }
    }

    #[test]
    fn costmap_status_builder_defaults_unknown_scalars_to_nan() {
        let m = CostmapStatus::builder().build().unwrap();
        assert!(m.trusted_range().is_nan());
        assert_eq!(m.flags(), 0);
        assert_eq!(m.pose_source(), costmap_status::POSE_SOURCE_UNKNOWN);
        assert_eq!(m.lidar_health(), costmap_status::HEALTH_UNKNOWN);
        assert_eq!(m.map_stamp(), Time::new(0, 0));
        assert_reason_is_unset(&m.last_change());
        assert_eq!(m.last_change_stamp(), Time::new(0, 0));
        assert!(m.blind_range().is_nan());
        assert_eq!(m.tracks(), 0);
    }

    #[test]
    fn costmap_status_in_place_setters() {
        for label in ["", "a", "ab", "abc", "abcd"] {
            let mut m = CostmapStatus::builder()
                .frame_id("base_footprint")
                .last_change(sample_reason(label))
                .build()
                .unwrap();
            m.set_stamp(Time::new(10, 20)).unwrap();
            m.set_reset_stamp(Time::new(1, 2)).unwrap();
            m.set_scans_processed(100).unwrap();
            m.set_scans_skipped(2).unwrap();
            m.set_scans_dropped(3).unwrap();
            m.set_class_misses(4).unwrap();
            m.set_conflicts(5).unwrap();
            m.set_flags(costmap_status::FLAG_SINGLE_SCAN).unwrap();
            m.set_trusted_range(6.5).unwrap();
            m.set_pose_source(costmap_status::POSE_SOURCE_EXTERNAL)
                .unwrap();
            m.set_source_mode(costmap_status::SOURCE_LIDAR).unwrap();
            m.set_lidar_health(costmap_status::HEALTH_OK).unwrap();
            m.set_camera_health(costmap_status::HEALTH_MISSING).unwrap();
            m.set_imu_health(costmap_status::HEALTH_STALE).unwrap();
            m.set_map_stamp(Time::new(3, 4)).unwrap();
            m.set_last_change_stamp(Time::new(5, 6)).unwrap();
            m.set_blind_range(0.75).unwrap();
            m.set_tracks(11).unwrap();
            let v = CostmapStatus::from_cdr(m.to_cdr()).unwrap();
            assert_eq!(v.stamp(), Time::new(10, 20));
            assert_eq!(v.frame_id(), "base_footprint");
            assert_eq!(v.reset_stamp(), Time::new(1, 2));
            assert_eq!(v.scans_processed(), 100);
            assert_eq!(v.scans_skipped(), 2);
            assert_eq!(v.scans_dropped(), 3);
            assert_eq!(v.class_misses(), 4);
            assert_eq!(v.conflicts(), 5);
            assert_eq!(v.flags(), costmap_status::FLAG_SINGLE_SCAN);
            assert_eq!(v.trusted_range(), 6.5);
            assert_eq!(v.pose_source(), costmap_status::POSE_SOURCE_EXTERNAL);
            assert_eq!(v.source_mode(), costmap_status::SOURCE_LIDAR);
            assert_eq!(v.lidar_health(), costmap_status::HEALTH_OK);
            assert_eq!(v.camera_health(), costmap_status::HEALTH_MISSING);
            assert_eq!(v.imu_health(), costmap_status::HEALTH_STALE);
            assert_eq!(v.map_stamp(), Time::new(3, 4));
            assert_reason_is_sample(&v.last_change(), label);
            assert_eq!(v.last_change_stamp(), Time::new(5, 6));
            assert_eq!(v.blind_range(), 0.75);
            assert_eq!(v.tracks(), 11);
        }
    }

    #[test]
    fn planner_status_builder_defaults_unknown_scalars_to_nan() {
        let m = PlannerStatus::builder().build().unwrap();
        assert!(m.known_free_length().is_nan());
        assert!(m.speed_limit().is_nan());
        assert!(m.time_to_collision().is_nan());
        assert_eq!(m.state(), planner_status::STATE_UNKNOWN);
        assert_eq!(m.speed_limit_term(), planner_status::TERM_NONE);
        assert_eq!(m.changes(), 0);
        assert_eq!(m.reroutes(), 0);
        assert_eq!(m.holds(), 0);
        assert!(m.length().is_nan());
        assert!(m.cost().is_nan());
        assert_reason_is_unset(&m.cause());
        assert_reason_is_unset(&m.last_change());
        assert_eq!(m.last_change_stamp(), Time::new(0, 0));
        assert_eq!(m.advisories_len(), 0);
        assert!(m.advisories().is_empty());
        let goal = m.suggested_goal();
        assert!(goal.x.is_nan() && goal.y.is_nan() && goal.z.is_nan());
        assert_target_is_unset(&m.target());
    }

    #[test]
    fn planner_status_in_place_setters() {
        for label in ["", "a", "ab", "abc", "abcd"] {
            let advisories = [sample_reason(label), ReasonView::default()];
            let mut m = PlannerStatus::builder()
                .frame_id("odom")
                .cause(sample_reason(label))
                .last_change(sample_reason("x"))
                .advisories(&advisories)
                .target(sample_target("odom", label))
                .build()
                .unwrap();
            m.set_stamp(Time::new(10, 20)).unwrap();
            m.set_reset_stamp(Time::new(1, 2)).unwrap();
            m.set_plans(7).unwrap();
            m.set_failed_checks(8).unwrap();
            m.set_inputs_skipped(9).unwrap();
            m.set_changes(10).unwrap();
            m.set_reroutes(11).unwrap();
            m.set_holds(12).unwrap();
            m.set_state(planner_status::STATE_GOAL_REFUSED).unwrap();
            m.set_length(4.5).unwrap();
            m.set_cost(5.5).unwrap();
            m.set_known_free_length(2.5).unwrap();
            m.set_speed_limit(0.5).unwrap();
            m.set_speed_limit_term(planner_status::TERM_YIELD).unwrap();
            m.set_time_to_collision(1.25).unwrap();
            m.set_last_change_stamp(Time::new(3, 4)).unwrap();
            m.set_suggested_goal(Point {
                x: 7.0,
                y: -8.0,
                z: 0.5,
            })
            .unwrap();
            let v = PlannerStatus::from_cdr(m.to_cdr()).unwrap();
            assert_eq!(v.stamp(), Time::new(10, 20));
            assert_eq!(v.frame_id(), "odom");
            assert_eq!(v.reset_stamp(), Time::new(1, 2));
            assert_eq!(v.plans(), 7);
            assert_eq!(v.failed_checks(), 8);
            assert_eq!(v.inputs_skipped(), 9);
            assert_eq!(v.changes(), 10);
            assert_eq!(v.reroutes(), 11);
            assert_eq!(v.holds(), 12);
            assert_eq!(v.state(), planner_status::STATE_GOAL_REFUSED);
            assert_eq!(v.length(), 4.5);
            assert_eq!(v.cost(), 5.5);
            assert_eq!(v.known_free_length(), 2.5);
            assert_eq!(v.speed_limit(), 0.5);
            assert_eq!(v.speed_limit_term(), planner_status::TERM_YIELD);
            assert_eq!(v.time_to_collision(), 1.25);
            assert_reason_is_sample(&v.cause(), label);
            assert_reason_is_sample(&v.last_change(), "x");
            assert_eq!(v.last_change_stamp(), Time::new(3, 4));
            assert_eq!(v.advisories_len(), 2);
            let got = v.advisories();
            assert_reason_is_sample(&got[0], label);
            assert_reason_is_unset(&got[1]);
            assert_target_is_sample(&v.target(), "odom", label);
            assert_eq!(
                v.suggested_goal(),
                Point {
                    x: 7.0,
                    y: -8.0,
                    z: 0.5
                }
            );
        }
    }

    fn sample_twist(base: f64) -> Twist {
        Twist {
            linear: Vector3 {
                x: base,
                y: base + 1.0,
                z: base + 2.0,
            },
            angular: Vector3 {
                x: base + 3.0,
                y: base + 4.0,
                z: base + 5.0,
            },
        }
    }

    fn assert_twist_is_nan(t: Twist) {
        for v in [
            t.linear.x,
            t.linear.y,
            t.linear.z,
            t.angular.x,
            t.angular.y,
            t.angular.z,
        ] {
            assert!(v.is_nan());
        }
    }

    #[test]
    fn controller_status_builder_defaults_unknown_scalars_to_nan() {
        let m = ControllerStatus::builder().build().unwrap();
        assert_eq!(m.stamp(), Time::new(0, 0));
        assert_eq!(m.frame_id(), "");
        assert_eq!(m.reset_stamp(), Time::new(0, 0));
        assert_eq!(m.stops(), 0);
        assert_eq!(m.slowdowns(), 0);
        assert_eq!(m.waits(), 0);
        assert_eq!(m.blocks(), 0);
        assert_eq!(m.mode(), controller_status::MODE_UNKNOWN);
        assert_eq!(m.state(), controller_status::STATE_UNKNOWN);
        assert_eq!(m.owner(), controller_status::OWNER_NONE);
        assert_eq!(m.robot_mode(), controller_status::ROBOT_MODE_UNKNOWN);
        assert_eq!(m.verdict(), controller_status::VERDICT_UNKNOWN);
        assert_eq!(m.speed_cap_term(), controller_status::TERM_NONE);
        assert!(m.speed_cap().is_nan());
        assert!(m.free_distance().is_nan());
        assert!(m.cross_track_error().is_nan());
        assert!(m.goal_distance().is_nan());
        assert!(m.target_bearing().is_nan());
        assert_twist_is_nan(m.requested());
        assert_twist_is_nan(m.sent());
        assert_twist_is_nan(m.measured());
        assert_reason_is_unset(&m.reason());
    }

    #[test]
    fn controller_status_in_place_setters() {
        for frame_id in ["", "a", "base", "base_link"] {
            for label in ["", "a", "ab", "abc", "abcd"] {
                let mut m = ControllerStatus::builder()
                    .frame_id(frame_id)
                    .reason(sample_reason(label))
                    .build()
                    .unwrap();
                m.set_stamp(Time::new(10, 20)).unwrap();
                m.set_reset_stamp(Time::new(1, 2)).unwrap();
                m.set_stops(3).unwrap();
                m.set_slowdowns(4).unwrap();
                m.set_waits(5).unwrap();
                m.set_blocks(6).unwrap();
                m.set_mode(controller_status::MODE_DRIVE).unwrap();
                m.set_state(controller_status::STATE_PAUSED).unwrap();
                m.set_owner(controller_status::OWNER_TELEOP).unwrap();
                m.set_robot_mode(controller_status::ROBOT_MODE_ESTOP)
                    .unwrap();
                m.set_verdict(controller_status::VERDICT_ADMIT).unwrap();
                m.set_speed_cap_term(controller_status::TERM_APPROACH)
                    .unwrap();
                m.set_speed_cap(0.5).unwrap();
                m.set_free_distance(1.5).unwrap();
                m.set_cross_track_error(-0.25).unwrap();
                m.set_goal_distance(7.5).unwrap();
                m.set_target_bearing(-0.5).unwrap();
                m.set_requested(sample_twist(10.0)).unwrap();
                m.set_sent(sample_twist(20.0)).unwrap();
                m.set_measured(sample_twist(30.0)).unwrap();
                let v = ControllerStatus::from_cdr(m.to_cdr()).unwrap();
                assert_eq!(v.stamp(), Time::new(10, 20));
                assert_eq!(v.frame_id(), frame_id);
                assert_eq!(v.reset_stamp(), Time::new(1, 2));
                assert_eq!(v.stops(), 3);
                assert_eq!(v.slowdowns(), 4);
                assert_eq!(v.waits(), 5);
                assert_eq!(v.blocks(), 6);
                assert_eq!(v.mode(), controller_status::MODE_DRIVE);
                assert_eq!(v.state(), controller_status::STATE_PAUSED);
                assert_eq!(v.owner(), controller_status::OWNER_TELEOP);
                assert_eq!(v.robot_mode(), controller_status::ROBOT_MODE_ESTOP);
                assert_eq!(v.verdict(), controller_status::VERDICT_ADMIT);
                assert_eq!(v.speed_cap_term(), controller_status::TERM_APPROACH);
                assert_eq!(v.speed_cap(), 0.5);
                assert_eq!(v.free_distance(), 1.5);
                assert_eq!(v.cross_track_error(), -0.25);
                assert_eq!(v.goal_distance(), 7.5);
                assert_eq!(v.target_bearing(), -0.5);
                assert_eq!(v.requested(), sample_twist(10.0));
                assert_eq!(v.sent(), sample_twist(20.0));
                assert_eq!(v.measured(), sample_twist(30.0));
                assert_reason_is_sample(&v.reason(), label);

                let built = ControllerStatus::builder()
                    .stamp(Time::new(10, 20))
                    .frame_id(frame_id)
                    .reset_stamp(Time::new(1, 2))
                    .stops(3)
                    .slowdowns(4)
                    .waits(5)
                    .blocks(6)
                    .mode(controller_status::MODE_DRIVE)
                    .state(controller_status::STATE_PAUSED)
                    .owner(controller_status::OWNER_TELEOP)
                    .robot_mode(controller_status::ROBOT_MODE_ESTOP)
                    .verdict(controller_status::VERDICT_ADMIT)
                    .speed_cap_term(controller_status::TERM_APPROACH)
                    .speed_cap(0.5)
                    .free_distance(1.5)
                    .cross_track_error(-0.25)
                    .goal_distance(7.5)
                    .target_bearing(-0.5)
                    .requested(sample_twist(10.0))
                    .sent(sample_twist(20.0))
                    .measured(sample_twist(30.0))
                    .reason(sample_reason(label))
                    .build()
                    .unwrap();
                assert_eq!(built.as_cdr(), m.as_cdr());
            }
        }
    }

    #[test]
    fn controller_status_builder_encodes_into_reused_buffers() {
        let mut b = ControllerStatus::builder();
        b.frame_id("base")
            .stops(3)
            .requested(sample_twist(1.0))
            .reason(sample_reason("abc"));
        let want = b.build().unwrap().into_cdr();
        let mut dirty = [0xAAu8; 512];
        let n = b.encode_into_slice(&mut dirty).unwrap();
        assert_eq!(&dirty[..n], &want[..]);
        let mut vec = vec![0xAAu8; 512];
        b.encode_into_vec(&mut vec).unwrap();
        assert_eq!(vec, want);
        assert!(b.encode_into_slice(&mut [0u8; 8]).is_err());
    }

    #[test]
    fn obstacle_track_in_place_setters() {
        let prediction = [Point {
            x: 9.0,
            y: 8.0,
            z: 0.0,
        }];
        for label in ["", "a", "ab", "abc", "abcd"] {
            let mut m = ObstacleTrack::builder()
                .label(label)
                .prediction(&prediction)
                .prediction_sigma(&[0.5, 0.25])
                .build()
                .unwrap();
            m.set_id(1).unwrap();
            m.set_camera_track_id(2).unwrap();
            m.set_state(obstacle_track::STATE_COASTING).unwrap();
            m.set_sources(obstacle_track::SOURCE_RADAR).unwrap();
            m.set_dynamic(true).unwrap();
            m.set_confidence(0.5).unwrap();
            m.set_position(Point {
                x: 1.0,
                y: 2.0,
                z: 0.0,
            })
            .unwrap();
            m.set_velocity(Vector3 {
                x: 3.0,
                y: 4.0,
                z: 0.0,
            })
            .unwrap();
            m.set_position_covariance([1.0, 2.0, 3.0, 4.0]).unwrap();
            m.set_velocity_covariance([5.0, 6.0, 7.0, 8.0]).unwrap();
            m.set_radius(0.25).unwrap();
            m.set_expected_radius(0.75).unwrap();
            m.set_length(0.375).unwrap();
            m.set_width(0.1875).unwrap();
            m.set_heading(-1.25).unwrap();
            m.set_height(1.5).unwrap();
            m.set_points(40).unwrap();
            m.set_age(2.5).unwrap();
            m.set_unseen(0.125).unwrap();
            m.set_prediction_step(0.5).unwrap();
            let v = ObstacleTrack::from_cdr(m.to_cdr()).unwrap();
            assert_eq!(v.id(), 1);
            assert_eq!(v.camera_track_id(), 2);
            assert_eq!(v.state(), obstacle_track::STATE_COASTING);
            assert_eq!(v.sources(), obstacle_track::SOURCE_RADAR);
            assert!(v.dynamic());
            assert_eq!(v.label(), label);
            assert_eq!(v.confidence(), 0.5);
            assert_eq!(
                v.position(),
                Point {
                    x: 1.0,
                    y: 2.0,
                    z: 0.0
                }
            );
            assert_eq!(
                v.velocity(),
                Vector3 {
                    x: 3.0,
                    y: 4.0,
                    z: 0.0
                }
            );
            assert_eq!(v.position_covariance(), [1.0, 2.0, 3.0, 4.0]);
            assert_eq!(v.velocity_covariance(), [5.0, 6.0, 7.0, 8.0]);
            assert_eq!(v.radius(), 0.25);
            assert_eq!(v.expected_radius(), 0.75);
            assert_eq!(v.length(), 0.375);
            assert_eq!(v.width(), 0.1875);
            assert_eq!(v.heading(), -1.25);
            assert_eq!(v.height(), 1.5);
            assert_eq!(v.points(), 40);
            assert_eq!(v.age(), 2.5);
            assert_eq!(v.unseen(), 0.125);
            assert_eq!(v.prediction_step(), 0.5);
            assert_eq!(v.prediction().to_vec(), prediction);
            assert_eq!(v.prediction_sigma(), [0.5, 0.25]);
        }
    }

    #[test]
    fn passage_in_place_setters() {
        for label in ["", "a", "ab", "abc", "abcd"] {
            let mut m = Passage::builder().label(label).build().unwrap();
            m.set_id(1).unwrap();
            m.set_kind(passage::KIND_SLIDING).unwrap();
            m.set_state(passage::STATE_CLOSING).unwrap();
            m.set_sources(passage::SOURCE_RADIO).unwrap();
            m.set_opens(passage::OPENS_ON_REQUEST).unwrap();
            m.set_confidence(0.5).unwrap();
            m.set_start(Point {
                x: 1.0,
                y: 2.0,
                z: 0.25,
            })
            .unwrap();
            m.set_end(Point {
                x: 3.0,
                y: 4.0,
                z: 0.5,
            })
            .unwrap();
            m.set_clear_width(0.75).unwrap();
            m.set_swing(-1.5).unwrap();
            m.set_angle(-0.125).unwrap();
            m.set_unseen(2.5).unwrap();
            m.set_since_change(40.0).unwrap();
            let v = Passage::from_cdr(m.to_cdr()).unwrap();
            assert_eq!(v.id(), 1);
            assert_eq!(v.kind(), passage::KIND_SLIDING);
            assert_eq!(v.state(), passage::STATE_CLOSING);
            assert_eq!(v.sources(), passage::SOURCE_RADIO);
            assert_eq!(v.opens(), passage::OPENS_ON_REQUEST);
            assert_eq!(v.label(), label);
            assert_eq!(v.confidence(), 0.5);
            assert_eq!(
                v.start(),
                Point {
                    x: 1.0,
                    y: 2.0,
                    z: 0.25
                }
            );
            assert_eq!(
                v.end(),
                Point {
                    x: 3.0,
                    y: 4.0,
                    z: 0.5
                }
            );
            assert_eq!(v.clear_width(), 0.75);
            assert_eq!(v.swing(), -1.5);
            assert_eq!(v.angle(), -0.125);
            assert_eq!(v.unseen(), 2.5);
            assert_eq!(v.since_change(), 40.0);

            let built = Passage::builder()
                .id(1)
                .kind(passage::KIND_SLIDING)
                .state(passage::STATE_CLOSING)
                .sources(passage::SOURCE_RADIO)
                .opens(passage::OPENS_ON_REQUEST)
                .label(label)
                .confidence(0.5)
                .start(v.start())
                .end(v.end())
                .clear_width(0.75)
                .swing(-1.5)
                .angle(-0.125)
                .unseen(2.5)
                .since_change(40.0)
                .build()
                .unwrap();
            assert_eq!(built.as_cdr(), m.as_cdr());
        }
    }

    #[test]
    fn passage_nested_bytes_match_the_standalone_message() {
        for label in ["", "a", "ab", "abc", "abcd", "abcde"] {
            let mut b = Passage::builder();
            b.id(7)
                .kind(passage::KIND_DOUBLE_SWING)
                .label(label)
                .clear_width(1.5);
            let alone = b.build().unwrap().into_cdr();
            let view = b.as_view();
            let array = PassageArray::builder()
                .source("abcd")
                .passages(std::slice::from_ref(&view))
                .build()
                .unwrap();
            let first = array.offsets[1] + 4;
            assert_eq!((first - CDR_HEADER_SIZE) % 8, 0);
            let nested = &array.as_cdr()[first..];
            assert_eq!(nested, &alone[CDR_HEADER_SIZE..], "label {label:?}");
            assert!(nested.len() >= PASSAGE_MIN_LEN, "label {label:?}");
        }
    }

    #[test]
    fn passage_min_len_is_the_shortest_element() {
        let empty = [PassageView::default()];
        let shortest = (0..8_usize)
            .map(|n| {
                let source = "s".repeat(n);
                let array = PassageArray::builder()
                    .source(source)
                    .passages(&empty)
                    .build()
                    .unwrap();
                array.as_cdr().len() - (array.offsets[1] + 4)
            })
            .min()
            .unwrap();
        assert_eq!(shortest, PASSAGE_MIN_LEN);
    }

    #[test]
    fn obstacle_track_min_len_is_the_shortest_element() {
        let empty = [ObstacleTrackView::default()];
        let shortest = (0..8_usize)
            .map(|n| {
                let frame_id = "f".repeat(n);
                let array = ObstacleTrackArray::builder()
                    .frame_id(frame_id)
                    .tracks(&empty)
                    .build()
                    .unwrap();
                array.as_cdr().len() - (array.offsets[0] + 4)
            })
            .min()
            .unwrap();
        assert_eq!(shortest, OBSTACLE_TRACK_MIN_LEN);
    }

    #[test]
    fn obstacle_track_rejects_a_dynamic_byte_that_is_not_a_bool() {
        let mut bytes = ObstacleTrack::builder().build().unwrap().into_cdr();
        bytes[CDR_HEADER_SIZE + 10] = 2;
        assert!(matches!(
            ObstacleTrack::from_cdr(&bytes[..]),
            Err(CdrError::InvalidBool(2))
        ));
    }

    #[test]
    fn lidar_info_in_place_setters() {
        for text in ["", "a", "ab", "abc", "abcd"] {
            let mut m = LidarInfo::builder()
                .frame_id("lidar")
                .family(text)
                .firmware(text)
                .parameter_names(&["mode"])
                .parameter_values(&[text])
                .elevation_low(&[-0.5, -0.25])
                .elevation_high(&[0.5, 0.25])
                .build()
                .unwrap();
            m.set_stamp(Time::new(10, 20)).unwrap();
            m.set_time_sync(lidar_info::TIME_SYNC_PTP).unwrap();
            m.set_scan_rate(10.0).unwrap();
            m.set_scan_duration(0.125).unwrap();
            m.set_points(1000).unwrap();
            m.set_columns(100).unwrap();
            m.set_rows(10).unwrap();
            m.set_returns(2).unwrap();
            m.set_range_min(0.5).unwrap();
            m.set_range_max(50.0).unwrap();
            m.set_azimuth_min(-1.5).unwrap();
            m.set_azimuth_max(1.5).unwrap();
            m.set_elevation_min(-0.5).unwrap();
            m.set_elevation_max(0.5).unwrap();
            m.set_azimuth_step(3.0).unwrap();
            let v = LidarInfo::from_cdr(m.to_cdr()).unwrap();
            assert_eq!(v.stamp(), Time::new(10, 20));
            assert_eq!(v.frame_id(), "lidar");
            assert_eq!(v.family(), text);
            assert_eq!(v.model(), "");
            assert_eq!(v.serial(), "");
            assert_eq!(v.firmware(), text);
            assert_eq!(v.parameter_names(), ["mode"]);
            assert_eq!(v.parameter_values(), [text]);
            assert_eq!(v.time_sync(), lidar_info::TIME_SYNC_PTP);
            assert_eq!(v.scan_rate(), 10.0);
            assert_eq!(v.scan_duration(), 0.125);
            assert_eq!(v.points(), 1000);
            assert_eq!(v.columns(), 100);
            assert_eq!(v.rows(), 10);
            assert_eq!(v.returns(), 2);
            assert_eq!(v.range_min(), 0.5);
            assert_eq!(v.range_max(), 50.0);
            assert_eq!(v.azimuth_min(), -1.5);
            assert_eq!(v.azimuth_max(), 1.5);
            assert_eq!(v.elevation_min(), -0.5);
            assert_eq!(v.elevation_max(), 0.5);
            assert_eq!(v.azimuth_step(), 3.0);
            assert_eq!(v.elevation_low(), [-0.5, -0.25]);
            assert_eq!(v.elevation_high(), [0.5, 0.25]);
        }
    }

    #[test]
    fn sequence_messages_set_stamp_in_place() {
        let mut tracks = ObstacleTrackArray::builder()
            .frame_id("odom")
            .tracks(&[ObstacleTrackView::default()])
            .build()
            .unwrap();
        tracks.set_stamp(Time::new(10, 20)).unwrap();
        let v = ObstacleTrackArray::from_cdr(tracks.to_cdr()).unwrap();
        assert_eq!(v.stamp(), Time::new(10, 20));
        assert_eq!(v.frame_id(), "odom");
        assert_eq!(v.tracks_len(), 1);

        let mut passages = PassageArray::builder()
            .frame_id("odom")
            .source("costmap")
            .passages(&[PassageView::default()])
            .build()
            .unwrap();
        passages.set_stamp(Time::new(50, 60)).unwrap();
        let v = PassageArray::from_cdr(passages.to_cdr()).unwrap();
        assert_eq!(v.stamp(), Time::new(50, 60));
        assert_eq!(v.frame_id(), "odom");
        assert_eq!(v.source(), "costmap");
        assert_eq!(v.passages_len(), 1);

        let mut grid = SurfaceGrid::builder()
            .frame_id("odom")
            .labels(&["floor"])
            .cost(&[surface_grid::COST_FREE])
            .data(&[0, surface_grid::CLASS_UNKNOWN])
            .build()
            .unwrap();
        grid.set_stamp(Time::new(30, 40)).unwrap();
        let v = SurfaceGrid::from_cdr(grid.to_cdr()).unwrap();
        assert_eq!(v.stamp(), Time::new(30, 40));
        assert_eq!(v.labels(), ["floor"]);
        assert_eq!(v.cost(), [surface_grid::COST_FREE]);
        assert_eq!(v.data(), [0, surface_grid::CLASS_UNKNOWN]);
    }

    #[test]
    fn sequence_counts_beyond_the_buffer_are_rejected() {
        let mut planner = PlannerStatus::builder().build().unwrap().into_cdr();
        let v = PlannerStatus::from_cdr(&planner[..]).unwrap();
        let count_at = v.offsets[2] + 8;
        planner[count_at..count_at + 4].copy_from_slice(&u32::MAX.to_le_bytes());
        assert!(PlannerStatus::from_cdr(&planner[..]).is_err());

        let mut tracks = ObstacleTrackArray::builder().build().unwrap().into_cdr();
        let v = ObstacleTrackArray::from_cdr(&tracks[..]).unwrap();
        let count_at = v.offsets[0];
        tracks[count_at..count_at + 4].copy_from_slice(&u32::MAX.to_le_bytes());
        assert!(ObstacleTrackArray::from_cdr(&tracks[..]).is_err());

        let mut passages = PassageArray::builder().build().unwrap().into_cdr();
        let v = PassageArray::from_cdr(&passages[..]).unwrap();
        let count_at = v.offsets[1];
        passages[count_at..count_at + 4].copy_from_slice(&u32::MAX.to_le_bytes());
        assert!(PassageArray::from_cdr(&passages[..]).is_err());

        let mut track = ObstacleTrack::builder().build().unwrap().into_cdr();
        let v = ObstacleTrack::from_cdr(&track[..]).unwrap();
        let count_at = v.offsets[1] + OBSTACLE_TRACK_FIXED_LEN;
        track[count_at..count_at + 4].copy_from_slice(&u32::MAX.to_le_bytes());
        assert!(ObstacleTrack::from_cdr(&track[..]).is_err());
        assert!(ObstacleTrack::from_cdr_as_view(&track[..]).is_err());

        let mut info = LidarInfo::builder().build().unwrap().into_cdr();
        let v = LidarInfo::from_cdr(&info[..]).unwrap();
        let count_at = v.offsets[8];
        info[count_at..count_at + 4].copy_from_slice(&u32::MAX.to_le_bytes());
        assert!(LidarInfo::from_cdr(&info[..]).is_err());

        let mut grid = SurfaceGrid::builder().build().unwrap().into_cdr();
        let v = SurfaceGrid::from_cdr(&grid[..]).unwrap();
        let count_at = v.offsets[1];
        grid[count_at..count_at + 4].copy_from_slice(&u32::MAX.to_le_bytes());
        assert!(SurfaceGrid::from_cdr(&grid[..]).is_err());
    }

    #[test]
    fn sequences_longer_than_the_schema_limits_round_trip() {
        let advisories = [sample_reason("x"); 9];
        let m = PlannerStatus::builder()
            .advisories(&advisories)
            .build()
            .unwrap();
        assert_eq!(m.advisories_len(), 9);
        assert_reason_is_sample(&m.advisories()[8], "x");

        let tracks = [ObstacleTrackView::default(); 65];
        let m = ObstacleTrackArray::builder()
            .tracks(&tracks)
            .build()
            .unwrap();
        assert_eq!(m.tracks_len(), 65);
        assert_eq!(m.tracks().len(), 65);

        let passages = [PassageView::default(); 257];
        let m = PassageArray::builder().passages(&passages).build().unwrap();
        assert_eq!(m.passages_len(), 257);
        assert_eq!(m.passages().len(), 257);

        let prediction = [NAN_POINT; 17];
        let m = ObstacleTrack::builder()
            .prediction(&prediction)
            .build()
            .unwrap();
        assert_eq!(m.prediction_len(), 17);

        let elevation = [0.0_f32; 361];
        let m = LidarInfo::builder()
            .elevation_low(&elevation)
            .elevation_high(&elevation)
            .build()
            .unwrap();
        assert_eq!(m.elevation_low().len(), 361);
        assert_eq!(m.elevation_high().len(), 361);
    }

    #[test]
    fn navigation_types_are_registered() {
        for name in [
            "ControllerStatus",
            "CostmapStatus",
            "LidarInfo",
            "ObstacleTrack",
            "ObstacleTrackArray",
            "Passage",
            "PassageArray",
            "PlannerStatus",
            "Reason",
            "SurfaceGrid",
            "Target",
        ] {
            assert!(is_type_supported(name), "{name}");
            let schema = format!("edgefirst_msgs/msg/{name}");
            assert!(list_types().contains(&schema.as_str()), "{schema}");
            assert!(crate::schema_registry::is_supported(&schema), "{schema}");
        }
        assert_eq!(
            ControllerStatus::<Vec<u8>>::SCHEMA_NAME,
            "edgefirst_msgs/msg/ControllerStatus"
        );
        assert_eq!(
            CostmapStatus::<Vec<u8>>::SCHEMA_NAME,
            "edgefirst_msgs/msg/CostmapStatus"
        );
        assert_eq!(
            LidarInfo::<Vec<u8>>::SCHEMA_NAME,
            "edgefirst_msgs/msg/LidarInfo"
        );
        assert_eq!(
            ObstacleTrack::<Vec<u8>>::SCHEMA_NAME,
            "edgefirst_msgs/msg/ObstacleTrack"
        );
        assert_eq!(
            ObstacleTrackArray::<Vec<u8>>::SCHEMA_NAME,
            "edgefirst_msgs/msg/ObstacleTrackArray"
        );
        assert_eq!(
            Passage::<Vec<u8>>::SCHEMA_NAME,
            "edgefirst_msgs/msg/Passage"
        );
        assert_eq!(
            PassageArray::<Vec<u8>>::SCHEMA_NAME,
            "edgefirst_msgs/msg/PassageArray"
        );
        assert_eq!(
            PlannerStatus::<Vec<u8>>::SCHEMA_NAME,
            "edgefirst_msgs/msg/PlannerStatus"
        );
        assert_eq!(Reason::<Vec<u8>>::SCHEMA_NAME, "edgefirst_msgs/msg/Reason");
        assert_eq!(Target::<Vec<u8>>::SCHEMA_NAME, "edgefirst_msgs/msg/Target");
        assert_eq!(
            SurfaceGrid::<Vec<u8>>::SCHEMA_NAME,
            "edgefirst_msgs/msg/SurfaceGrid"
        );
    }

    #[test]
    fn status_builders_encode_into_reused_buffers() {
        let mut buf = Vec::new();
        CostmapStatus::builder()
            .scans_processed(3)
            .encode_into_vec(&mut buf)
            .unwrap();
        assert_eq!(
            CostmapStatus::from_cdr(&buf[..]).unwrap().scans_processed(),
            3
        );
        PlannerStatus::builder()
            .plans(4)
            .encode_into_vec(&mut buf)
            .unwrap();
        assert_eq!(PlannerStatus::from_cdr(&buf[..]).unwrap().plans(), 4);

        let mut small = [0u8; 8];
        assert!(PlannerStatus::builder()
            .encode_into_slice(&mut small)
            .is_err());
        let mut big = [0xAAu8; 256];
        let n = CostmapStatus::builder()
            .encode_into_slice(&mut big)
            .unwrap();
        assert_eq!(
            &big[..n],
            CostmapStatus::builder().build().unwrap().as_cdr()
        );
    }

    #[test]
    fn navigation_builders_encode_into_reused_buffers() {
        let tracks = [ObstacleTrackView {
            label: "person",
            prediction_sigma: &[0.5],
            ..Default::default()
        }];
        let mut dirty = [0xAAu8; 512];
        let mut vec = vec![0xAAu8; 512];

        let b = Reason::builder();
        let want = b.build().unwrap().into_cdr();
        let n = b.encode_into_slice(&mut dirty).unwrap();
        assert_eq!(&dirty[..n], &want[..]);
        b.encode_into_vec(&mut vec).unwrap();
        assert_eq!(vec, want);
        assert!(b.encode_into_slice(&mut [0u8; 8]).is_err());

        let b = ObstacleTrack::builder();
        let want = b.build().unwrap().into_cdr();
        dirty.fill(0xAA);
        let n = b.encode_into_slice(&mut dirty).unwrap();
        assert_eq!(&dirty[..n], &want[..]);
        b.encode_into_vec(&mut vec).unwrap();
        assert_eq!(vec, want);
        assert!(b.encode_into_slice(&mut [0u8; 8]).is_err());

        let mut b = ObstacleTrackArray::builder();
        b.frame_id("a").tracks(&tracks);
        let want = b.build().unwrap().into_cdr();
        dirty.fill(0xAA);
        let n = b.encode_into_slice(&mut dirty).unwrap();
        assert_eq!(&dirty[..n], &want[..]);
        b.encode_into_vec(&mut vec).unwrap();
        assert_eq!(vec, want);
        assert!(b.encode_into_slice(&mut [0u8; 8]).is_err());

        let passages = [PassageView {
            label: "door",
            ..Default::default()
        }];
        let mut b = Passage::builder();
        b.label("gate");
        let want = b.build().unwrap().into_cdr();
        dirty.fill(0xAA);
        let n = b.encode_into_slice(&mut dirty).unwrap();
        assert_eq!(&dirty[..n], &want[..]);
        b.encode_into_vec(&mut vec).unwrap();
        assert_eq!(vec, want);
        assert!(b.encode_into_slice(&mut [0u8; 8]).is_err());

        let mut b = PassageArray::builder();
        b.frame_id("a").source("s").passages(&passages);
        let want = b.build().unwrap().into_cdr();
        dirty.fill(0xAA);
        let n = b.encode_into_slice(&mut dirty).unwrap();
        assert_eq!(&dirty[..n], &want[..]);
        b.encode_into_vec(&mut vec).unwrap();
        assert_eq!(vec, want);
        assert!(b.encode_into_slice(&mut [0u8; 8]).is_err());

        let mut b = SurfaceGrid::builder();
        b.frame_id("a").labels(&["x"]).cost(&[1]).data(&[0, 0, 0]);
        let want = b.build().unwrap().into_cdr();
        dirty.fill(0xAA);
        let n = b.encode_into_slice(&mut dirty).unwrap();
        assert_eq!(&dirty[..n], &want[..]);
        b.encode_into_vec(&mut vec).unwrap();
        assert_eq!(vec, want);
        assert!(b.encode_into_slice(&mut [0u8; 8]).is_err());

        let mut b = LidarInfo::builder();
        b.frame_id("a")
            .family("f")
            .parameter_names(&["n"])
            .parameter_values(&["v"])
            .elevation_low(&[0.5]);
        let want = b.build().unwrap().into_cdr();
        dirty.fill(0xAA);
        let n = b.encode_into_slice(&mut dirty).unwrap();
        assert_eq!(&dirty[..n], &want[..]);
        b.encode_into_vec(&mut vec).unwrap();
        assert_eq!(vec, want);
        assert!(b.encode_into_slice(&mut [0u8; 8]).is_err());

        let advisories = [sample_reason("abc")];
        let mut b = PlannerStatus::builder();
        b.frame_id("a")
            .cause(sample_reason("ab"))
            .advisories(&advisories);
        let want = b.build().unwrap().into_cdr();
        dirty.fill(0xAA);
        let n = b.encode_into_slice(&mut dirty).unwrap();
        assert_eq!(&dirty[..n], &want[..]);
        b.encode_into_vec(&mut vec).unwrap();
        assert_eq!(vec, want);
    }
}
