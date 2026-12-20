// SPDX-License-Identifier: Apache-2.0
// Copyright © 2025 Au-Zone Technologies. All Rights Reserved.

//! ROS 2 `std_msgs` message types.
//!
//! - `Bool` — CdrFixed, 1 byte
//! - `ColorRGBA` — CdrFixed, 16 bytes (4 × f32)
//! - `UInt8` — CdrFixed, 1 byte
//! - `Header` — buffer-backed, contains stamp + frame_id

use crate::builtin_interfaces::Time;
use crate::cdr::*;

// ── CdrFixed types ──────────────────────────────────────────────────

#[derive(PartialEq, Clone, Copy, Debug)]
pub struct ColorRGBA {
    pub r: f32,
    pub g: f32,
    pub b: f32,
    pub a: f32,
}

impl CdrFixed for ColorRGBA {
    const CDR_SIZE: usize = 16; // 4 x f32
    fn read_cdr(cursor: &mut CdrCursor<'_>) -> Result<Self, CdrError> {
        Ok(ColorRGBA {
            r: cursor.read_f32()?,
            g: cursor.read_f32()?,
            b: cursor.read_f32()?,
            a: cursor.read_f32()?,
        })
    }
    fn write_cdr(&self, writer: &mut CdrWriter<'_>) {
        writer.write_f32(self.r);
        writer.write_f32(self.g);
        writer.write_f32(self.b);
        writer.write_f32(self.a);
    }
    fn size_cdr(sizer: &mut CdrSizer) {
        sizer.size_f32();
        sizer.size_f32();
        sizer.size_f32();
        sizer.size_f32();
    }
}

/// `std_msgs/msg/Bool`. A byte other than 0 or 1 is rejected on decode
/// with [`CdrError::InvalidBool`].
#[derive(PartialEq, Clone, Copy, Debug)]
pub struct Bool {
    pub data: bool,
}

impl CdrFixed for Bool {
    const CDR_SIZE: usize = 1;
    fn read_cdr(cursor: &mut CdrCursor<'_>) -> Result<Self, CdrError> {
        Ok(Bool {
            data: cursor.read_bool()?,
        })
    }
    fn write_cdr(&self, writer: &mut CdrWriter<'_>) {
        writer.write_bool(self.data);
    }
    fn size_cdr(sizer: &mut CdrSizer) {
        sizer.size_bool();
    }
}

/// `std_msgs/msg/UInt8`.
#[derive(PartialEq, Clone, Copy, Debug)]
pub struct UInt8 {
    pub data: u8,
}

impl CdrFixed for UInt8 {
    const CDR_SIZE: usize = 1;
    fn read_cdr(cursor: &mut CdrCursor<'_>) -> Result<Self, CdrError> {
        Ok(UInt8 {
            data: cursor.read_u8()?,
        })
    }
    fn write_cdr(&self, writer: &mut CdrWriter<'_>) {
        writer.write_u8(self.data);
    }
    fn size_cdr(sizer: &mut CdrSizer) {
        sizer.size_u8();
    }
}

// ── Buffer-backed types ─────────────────────────────────────────────

// CDR layout (after 4-byte CDR LE header):
//   4: i32 stamp.sec
//   8: u32 stamp.nanosec
//  12: u32 frame_id_len (incl NUL)
//  16: [u8] frame_id bytes + NUL
//  offsets[0] = end of frame_id

pub struct Header<B> {
    buf: B,
    offsets: [usize; 1],
}

impl<B> Header<B> {
    /// Convert the buffer type without re-parsing the offset table.
    #[inline]
    pub fn map_buffer<C>(self, f: impl FnOnce(B) -> C) -> Header<C> {
        Header {
            buf: f(self.buf),
            offsets: self.offsets,
        }
    }
}

impl<B: AsRef<[u8]>> Header<B> {
    pub fn from_cdr(buf: B) -> Result<Self, CdrError> {
        let mut c = CdrCursor::new(buf.as_ref())?;
        // skip stamp (8 bytes)
        c.skip(8)?;
        let _ = c.read_string()?;
        Ok(Header {
            offsets: [c.offset()],
            buf,
        })
    }

    pub fn stamp(&self) -> Time {
        rd_time(self.buf.as_ref(), CDR_HEADER_SIZE)
    }

    pub fn frame_id(&self) -> &str {
        rd_string(self.buf.as_ref(), CDR_HEADER_SIZE + 8).0
    }

    /// Byte position after the last field (useful for composite types).
    pub fn end_offset(&self) -> usize {
        self.offsets[0]
    }

    pub fn as_cdr(&self) -> &[u8] {
        self.buf.as_ref()
    }

    pub fn cdr_size(&self) -> usize {
        self.buf.as_ref().len()
    }

    pub fn to_cdr(&self) -> Vec<u8> {
        self.buf.as_ref().to_vec()
    }
}

impl Header<Vec<u8>> {
    pub fn into_cdr(self) -> Vec<u8> {
        self.buf
    }

    /// Start a new `HeaderBuilder` with zero-valued defaults.
    ///
    /// Returned with a generic lifetime parameter `'a` so the compiler
    /// infers it from subsequent setter calls — `.frame_id(&local_str)`
    /// binds `'a` to the caller's scope without forcing `'static`.
    pub fn builder<'a>() -> HeaderBuilder<'a> {
        HeaderBuilder::new()
    }
}

// ── HeaderBuilder<'a> ───────────────────────────────────────────────

/// Builder for `Header<Vec<u8>>` with buffer-reuse finalizers.
///
/// `frame_id` uses `Cow<'a, str>` so that `frame_id("lit")` borrows a
/// `&'static str` and `frame_id(owned)` takes ownership. The borrow must
/// remain valid until `build()`, `encode_into_vec()`, or
/// `encode_into_slice()` is called.
pub struct HeaderBuilder<'a> {
    stamp: Time,
    frame_id: std::borrow::Cow<'a, str>,
}

impl<'a> Default for HeaderBuilder<'a> {
    fn default() -> Self {
        Self {
            stamp: Time { sec: 0, nanosec: 0 },
            frame_id: std::borrow::Cow::Borrowed(""),
        }
    }
}

impl<'a> HeaderBuilder<'a> {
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

    fn size(&self) -> usize {
        let mut s = CdrSizer::new();
        Time::size_cdr(&mut s);
        s.size_string(&self.frame_id);
        s.size()
    }

    fn write_into(&self, buf: &mut [u8]) -> Result<(), CdrError> {
        let mut w = CdrWriter::new(buf)?;
        self.stamp.write_cdr(&mut w);
        w.write_string(&self.frame_id);
        w.finish()
    }

    /// Allocate a fresh `Vec<u8>` and return a fully-parsed `Header<Vec<u8>>`.
    pub fn build(&self) -> Result<Header<Vec<u8>>, CdrError> {
        let mut buf = vec![0u8; self.size()];
        self.write_into(&mut buf)?;
        Header::from_cdr(buf)
    }

    /// Serialize into the caller's `Vec<u8>`, resizing to exactly the encoded
    /// size. After return, `buf.len()` is the CDR size and `&buf[..]` is a
    /// complete CDR message. Reuses existing allocation when capacity suffices.
    pub fn encode_into_vec(&self, buf: &mut Vec<u8>) -> Result<(), CdrError> {
        buf.resize(self.size(), 0);
        self.write_into(buf)
    }

    /// Serialize into `buf` and return bytes written. Errors with
    /// `BufferTooShort` when `buf` is smaller than the required size; nothing
    /// is mutated in that case.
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

impl<B: AsRef<[u8]> + AsMut<[u8]>> Header<B> {
    pub fn set_stamp(&mut self, t: Time) -> Result<(), CdrError> {
        let b = self.buf.as_mut();
        wr_i32(b, CDR_HEADER_SIZE, t.sec)?;
        wr_u32(b, CDR_HEADER_SIZE + 4, t.nanosec)
    }
}

// ── Registry ────────────────────────────────────────────────────────

/// Check if a type name is supported by this module.
pub fn is_type_supported(type_name: &str) -> bool {
    matches!(type_name, "Header" | "ColorRGBA" | "Bool" | "UInt8")
}

/// List all type schema names in this module.
pub fn list_types() -> &'static [&'static str] {
    &[
        "std_msgs/msg/Header",
        "std_msgs/msg/ColorRGBA",
        "std_msgs/msg/Bool",
        "std_msgs/msg/UInt8",
    ]
}

// SchemaType implementations
use crate::schema_registry::SchemaType;

impl SchemaType for ColorRGBA {
    const SCHEMA_NAME: &'static str = "std_msgs/msg/ColorRGBA";
}

impl SchemaType for Bool {
    const SCHEMA_NAME: &str = "std_msgs/msg/Bool";
}

impl SchemaType for UInt8 {
    const SCHEMA_NAME: &str = "std_msgs/msg/UInt8";
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::builtin_interfaces::Time;

    #[test]
    fn header_roundtrip() {
        let cases = [
            (0, 0, "", "empty"),
            (100, 500_000_000, "camera", "typical"),
            (42, 0, "a]long_frame_id", "with special chars"),
            (1, 0, "camera/optical_frame", "path separator"),
            (i32::MAX, 999_999_999, "max_frame", "max time"),
        ];
        for (sec, nanosec, frame_id, name) in cases {
            let header = Header::builder()
                .stamp(Time::new(sec, nanosec))
                .frame_id(frame_id)
                .build()
                .unwrap();
            assert_eq!(
                header.stamp(),
                Time::new(sec, nanosec),
                "stamp failed: {}",
                name
            );
            assert_eq!(header.frame_id(), frame_id, "frame_id failed: {}", name);

            // Round-trip through CDR bytes
            let bytes = header.to_cdr();
            let decoded = Header::from_cdr(bytes).unwrap();
            assert_eq!(
                decoded.stamp(),
                Time::new(sec, nanosec),
                "rt stamp failed: {}",
                name
            );
            assert_eq!(decoded.frame_id(), frame_id, "rt frame_id failed: {}", name);
        }
    }

    #[test]
    fn header_set_stamp() {
        let mut header = Header::builder()
            .stamp(Time::new(0, 0))
            .frame_id("test")
            .build()
            .unwrap();
        header.set_stamp(Time::new(42, 123)).unwrap();
        assert_eq!(header.stamp(), Time::new(42, 123));
    }

    #[test]
    fn color_rgba_roundtrip() {
        use crate::cdr::{decode_fixed, encode_fixed};

        let cases = [
            (0.0, 0.0, 0.0, 0.0, "zero/transparent"),
            (1.0, 0.0, 0.0, 1.0, "red"),
            (0.0, 1.0, 0.0, 1.0, "green"),
            (0.0, 0.0, 1.0, 1.0, "blue"),
            (1.0, 1.0, 1.0, 1.0, "white"),
            (0.5, 0.5, 0.5, 0.5, "gray semi-transparent"),
        ];
        for (r, g, b, a, name) in cases {
            let color = ColorRGBA { r, g, b, a };
            let bytes = encode_fixed(&color).unwrap();
            let decoded: ColorRGBA = decode_fixed(&bytes).unwrap();
            assert_eq!(color, decoded, "failed for case: {}", name);
        }
    }

    #[test]
    fn bool_roundtrip() {
        for data in [false, true] {
            let bytes = encode_fixed(&Bool { data }).unwrap();
            assert_eq!(bytes.len(), CDR_HEADER_SIZE + Bool::CDR_SIZE);
            assert_eq!(bytes[CDR_HEADER_SIZE], u8::from(data));
            assert_eq!(decode_fixed::<Bool>(&bytes).unwrap(), Bool { data });
        }
    }

    #[test]
    fn bool_rejects_a_byte_that_is_not_a_bool() {
        let mut bytes = encode_fixed(&Bool { data: true }).unwrap();
        for byte in 2..=u8::MAX {
            bytes[CDR_HEADER_SIZE] = byte;
            assert!(matches!(
                decode_fixed::<Bool>(&bytes),
                Err(CdrError::InvalidBool(v)) if v == byte
            ));
        }
    }

    #[test]
    fn uint8_roundtrip() {
        for data in [0, 1, 127, 128, u8::MAX] {
            let bytes = encode_fixed(&UInt8 { data }).unwrap();
            assert_eq!(bytes.len(), CDR_HEADER_SIZE + UInt8::CDR_SIZE);
            assert_eq!(bytes[CDR_HEADER_SIZE], data);
            assert_eq!(decode_fixed::<UInt8>(&bytes).unwrap(), UInt8 { data });
        }
    }

    #[test]
    fn fixed_types_reject_a_buffer_without_data() {
        let header = &encode_fixed(&UInt8 { data: 1 }).unwrap()[..CDR_HEADER_SIZE];
        assert!(decode_fixed::<Bool>(header).is_err());
        assert!(decode_fixed::<UInt8>(header).is_err());
    }

    #[test]
    fn fixed_types_are_registered() {
        for name in ["Bool", "ColorRGBA", "Header", "UInt8"] {
            assert!(is_type_supported(name), "{name}");
            let schema = format!("std_msgs/msg/{name}");
            assert!(list_types().contains(&schema.as_str()), "{schema}");
            assert!(crate::schema_registry::is_supported(&schema), "{schema}");
        }
        assert_eq!(Bool::SCHEMA_NAME, "std_msgs/msg/Bool");
        assert_eq!(UInt8::SCHEMA_NAME, "std_msgs/msg/UInt8");
    }
}
