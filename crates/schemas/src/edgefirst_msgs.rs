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
//! `CostmapStatus`, `PlannerStatus`

use crate::builtin_interfaces::{Duration, Time};
use crate::cdr::*;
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

// ── CostmapStatus<B> — edgefirst_msgs/msg/CostmapStatus ─────────────
//
// CDR layout: Header → pad to 4 → offsets[0]. Every later field is 4-byte
// aligned or a trailing u8, so each sits at a constant delta from
// offsets[0]:
//
//   reset_stamp      +0   (Time, 8 B)
//   scans_processed  +8   (u32)
//   scans_skipped    +12  (u32)
//   scans_dropped    +16  (u32)
//   class_misses     +20  (u32)
//   conflicts        +24  (u32)
//   flags            +28  (u32)
//   trusted_range    +32  (f32)
//   pose_source      +36  (u8)
//   source_mode      +37  (u8)
//   lidar_health     +38  (u8)
//   camera_health    +39  (u8)
//   imu_health       +40  (u8)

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
/// `reset_stamp()`. Unknown scalars are NaN; unknown enums are 0.
pub struct CostmapStatus<B> {
    buf: B,
    offsets: [usize; 1],
}

const COSTMAP_STATUS_FIXED_LEN: usize = 41;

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
        Ok(CostmapStatus { offsets: [o0], buf })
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
    pub fn as_cdr(&self) -> &[u8] {
        self.buf.as_ref()
    }
    pub fn to_cdr(&self) -> Vec<u8> {
        self.buf.as_ref().to_vec()
    }
}

impl CostmapStatus<Vec<u8>> {
    pub fn into_cdr(self) -> Vec<u8> {
        self.buf
    }

    /// Start a new [`CostmapStatusBuilder`]. Counters, flags and enums
    /// default to zero; `trusted_range` defaults to NaN.
    pub fn builder<'a>() -> CostmapStatusBuilder<'a> {
        CostmapStatusBuilder::new()
    }
}

// ── CostmapStatusBuilder<'a> ────────────────────────────────────────

/// Builder for `CostmapStatus<Vec<u8>>` with buffer-reuse finalizers.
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
}

impl<'a> Default for CostmapStatusBuilder<'a> {
    fn default() -> Self {
        Self {
            stamp: Time { sec: 0, nanosec: 0 },
            frame_id: std::borrow::Cow::Borrowed(""),
            reset_stamp: Time { sec: 0, nanosec: 0 },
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

    fn size(&self) -> usize {
        let mut s = CdrSizer::new();
        Time::size_cdr(&mut s);
        s.size_string(&self.frame_id);
        s.align(4);
        s.size_raw(COSTMAP_STATUS_FIXED_LEN);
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
        let b = self.buf.as_mut();
        wr_i32(b, CDR_HEADER_SIZE, t.sec)?;
        wr_u32(b, CDR_HEADER_SIZE + 4, t.nanosec)
    }
    pub fn set_reset_stamp(&mut self, t: Time) -> Result<(), CdrError> {
        let b = self.buf.as_mut();
        wr_i32(b, self.offsets[0], t.sec)?;
        wr_u32(b, self.offsets[0] + 4, t.nanosec)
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
}

// ── PlannerStatus<B> — edgefirst_msgs/msg/PlannerStatus ─────────────
//
// CDR layout: Header → pad to 4 → offsets[0], then at constant deltas:
//
//   reset_stamp        +0   (Time, 8 B)
//   plans              +8   (u32)
//   failed_checks      +12  (u32)
//   inputs_skipped     +16  (u32)
//   known_free_length  +20  (f32)
//   speed_limit        +24  (f32)
//   time_to_collision  +28  (f32)
//   state              +32  (u8)
//   speed_limit_term   +33  (u8)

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
    /// The goal cell is occupied or hidden.
    pub const STATE_GOAL_BLOCKED: u8 = 6;

    pub const TERM_NONE: u8 = 0;
    pub const TERM_STOPPING_DISTANCE: u8 = 1;
    pub const TERM_TIME_TO_COLLISION: u8 = 2;
    pub const TERM_CLEARANCE: u8 = 3;
    pub const TERM_CURVATURE: u8 = 4;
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
/// NaN; unknown enums are 0.
pub struct PlannerStatus<B> {
    buf: B,
    offsets: [usize; 1],
}

const PLANNER_STATUS_FIXED_LEN: usize = 34;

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
        Ok(PlannerStatus { offsets: [o0], buf })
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
    /// Known-free length of the plan in metres; NaN when unknown.
    pub fn known_free_length(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[0] + 20)
    }
    /// Advisory speed limit in m/s; NaN when none was computed.
    pub fn speed_limit(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[0] + 24)
    }
    /// Time to collision in seconds; NaN when none was computed.
    pub fn time_to_collision(&self) -> f32 {
        rd_f32(self.buf.as_ref(), self.offsets[0] + 28)
    }
    /// One of the [`planner_status`] `STATE_*` values.
    pub fn state(&self) -> u8 {
        rd_u8(self.buf.as_ref(), self.offsets[0] + 32)
    }
    /// One of the [`planner_status`] `TERM_*` values.
    pub fn speed_limit_term(&self) -> u8 {
        rd_u8(self.buf.as_ref(), self.offsets[0] + 33)
    }
    pub fn as_cdr(&self) -> &[u8] {
        self.buf.as_ref()
    }
    pub fn to_cdr(&self) -> Vec<u8> {
        self.buf.as_ref().to_vec()
    }
}

impl PlannerStatus<Vec<u8>> {
    pub fn into_cdr(self) -> Vec<u8> {
        self.buf
    }

    /// Start a new [`PlannerStatusBuilder`]. Counters and enums default to
    /// zero; lengths, limits and times default to NaN.
    pub fn builder<'a>() -> PlannerStatusBuilder<'a> {
        PlannerStatusBuilder::new()
    }
}

// ── PlannerStatusBuilder<'a> ────────────────────────────────────────

/// Builder for `PlannerStatus<Vec<u8>>` with buffer-reuse finalizers.
pub struct PlannerStatusBuilder<'a> {
    stamp: Time,
    frame_id: std::borrow::Cow<'a, str>,
    reset_stamp: Time,
    plans: u32,
    failed_checks: u32,
    inputs_skipped: u32,
    known_free_length: f32,
    speed_limit: f32,
    time_to_collision: f32,
    state: u8,
    speed_limit_term: u8,
}

impl<'a> Default for PlannerStatusBuilder<'a> {
    fn default() -> Self {
        Self {
            stamp: Time { sec: 0, nanosec: 0 },
            frame_id: std::borrow::Cow::Borrowed(""),
            reset_stamp: Time { sec: 0, nanosec: 0 },
            plans: 0,
            failed_checks: 0,
            inputs_skipped: 0,
            known_free_length: f32::NAN,
            speed_limit: f32::NAN,
            time_to_collision: f32::NAN,
            state: 0,
            speed_limit_term: 0,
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
    pub fn known_free_length(&mut self, v: f32) -> &mut Self {
        self.known_free_length = v;
        self
    }
    pub fn speed_limit(&mut self, v: f32) -> &mut Self {
        self.speed_limit = v;
        self
    }
    pub fn time_to_collision(&mut self, v: f32) -> &mut Self {
        self.time_to_collision = v;
        self
    }
    pub fn state(&mut self, v: u8) -> &mut Self {
        self.state = v;
        self
    }
    pub fn speed_limit_term(&mut self, v: u8) -> &mut Self {
        self.speed_limit_term = v;
        self
    }

    fn size(&self) -> usize {
        let mut s = CdrSizer::new();
        Time::size_cdr(&mut s);
        s.size_string(&self.frame_id);
        s.align(4);
        s.size_raw(PLANNER_STATUS_FIXED_LEN);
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
        w.write_f32(self.known_free_length);
        w.write_f32(self.speed_limit);
        w.write_f32(self.time_to_collision);
        w.write_u8(self.state);
        w.write_u8(self.speed_limit_term);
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
        let b = self.buf.as_mut();
        wr_i32(b, CDR_HEADER_SIZE, t.sec)?;
        wr_u32(b, CDR_HEADER_SIZE + 4, t.nanosec)
    }
    pub fn set_reset_stamp(&mut self, t: Time) -> Result<(), CdrError> {
        let b = self.buf.as_mut();
        wr_i32(b, self.offsets[0], t.sec)?;
        wr_u32(b, self.offsets[0] + 4, t.nanosec)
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
    pub fn set_known_free_length(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[0] + 20, v)
    }
    pub fn set_speed_limit(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[0] + 24, v)
    }
    pub fn set_time_to_collision(&mut self, v: f32) -> Result<(), CdrError> {
        wr_f32(self.buf.as_mut(), self.offsets[0] + 28, v)
    }
    pub fn set_state(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), self.offsets[0] + 32, v)
    }
    pub fn set_speed_limit_term(&mut self, v: u8) -> Result<(), CdrError> {
        wr_u8(self.buf.as_mut(), self.offsets[0] + 33, v)
    }
}

// ── Registry ────────────────────────────────────────────────────────

/// Check if a type name is supported by this module.
pub fn is_type_supported(type_name: &str) -> bool {
    matches!(
        type_name,
        "Box"
            | "CameraFrame"
            | "CostmapStatus"
            | "Date"
            | "Detect"
            | "LocalTime"
            | "Mask"
            | "Model"
            | "ModelInfo"
            | "PlannerStatus"
            | "RadarCube"
            | "RadarInfo"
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
        "edgefirst_msgs/msg/CostmapStatus",
        "edgefirst_msgs/msg/Date",
        "edgefirst_msgs/msg/Detect",
        "edgefirst_msgs/msg/LocalTime",
        "edgefirst_msgs/msg/Mask",
        "edgefirst_msgs/msg/Model",
        "edgefirst_msgs/msg/ModelInfo",
        "edgefirst_msgs/msg/PlannerStatus",
        "edgefirst_msgs/msg/RadarCube",
        "edgefirst_msgs/msg/RadarInfo",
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

    #[test]
    fn costmap_status_builder_defaults_unknown_scalars_to_nan() {
        let m = CostmapStatus::builder().build().unwrap();
        assert!(m.trusted_range().is_nan());
        assert_eq!(m.flags(), 0);
        assert_eq!(m.pose_source(), costmap_status::POSE_SOURCE_UNKNOWN);
        assert_eq!(m.lidar_health(), costmap_status::HEALTH_UNKNOWN);
    }

    #[test]
    fn costmap_status_in_place_setters() {
        let mut m = CostmapStatus::builder()
            .frame_id("base_footprint")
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
    }

    #[test]
    fn planner_status_builder_defaults_unknown_scalars_to_nan() {
        let m = PlannerStatus::builder().build().unwrap();
        assert!(m.known_free_length().is_nan());
        assert!(m.speed_limit().is_nan());
        assert!(m.time_to_collision().is_nan());
        assert_eq!(m.state(), planner_status::STATE_UNKNOWN);
        assert_eq!(m.speed_limit_term(), planner_status::TERM_NONE);
    }

    #[test]
    fn planner_status_in_place_setters() {
        let mut m = PlannerStatus::builder().frame_id("odom").build().unwrap();
        m.set_stamp(Time::new(10, 20)).unwrap();
        m.set_reset_stamp(Time::new(1, 2)).unwrap();
        m.set_plans(7).unwrap();
        m.set_failed_checks(8).unwrap();
        m.set_inputs_skipped(9).unwrap();
        m.set_known_free_length(2.5).unwrap();
        m.set_speed_limit(0.5).unwrap();
        m.set_time_to_collision(1.25).unwrap();
        m.set_state(planner_status::STATE_GOAL_BLOCKED).unwrap();
        m.set_speed_limit_term(planner_status::TERM_CLEARANCE)
            .unwrap();
        let v = PlannerStatus::from_cdr(m.to_cdr()).unwrap();
        assert_eq!(v.stamp(), Time::new(10, 20));
        assert_eq!(v.frame_id(), "odom");
        assert_eq!(v.reset_stamp(), Time::new(1, 2));
        assert_eq!(v.plans(), 7);
        assert_eq!(v.failed_checks(), 8);
        assert_eq!(v.inputs_skipped(), 9);
        assert_eq!(v.known_free_length(), 2.5);
        assert_eq!(v.speed_limit(), 0.5);
        assert_eq!(v.time_to_collision(), 1.25);
        assert_eq!(v.state(), planner_status::STATE_GOAL_BLOCKED);
        assert_eq!(v.speed_limit_term(), planner_status::TERM_CLEARANCE);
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
        let mut big = [0u8; 128];
        let n = CostmapStatus::builder()
            .encode_into_slice(&mut big)
            .unwrap();
        assert!(CostmapStatus::from_cdr(&big[..n]).is_ok());
    }
}
