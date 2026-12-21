# SPDX-License-Identifier: Apache-2.0
# Copyright © 2026 Au-Zone Technologies. All Rights Reserved.

"""Tests for `edgefirst.schemas.std_msgs`.

`Header` is buffer-backed (owned `Vec<u8>` plus offset table). `ColorRGBA`
is CdrFixed (16 bytes payload); `Bool` and `UInt8` are CdrFixed (1 byte
payload). The pyo3 wrappers expose the same surface the Rust crate
documents: read-only properties + `to_bytes()` / `from_cdr()`.
"""

from pathlib import Path

import pytest

from edgefirst.schemas.builtin_interfaces import Time
from edgefirst.schemas.std_msgs import Bool, ColorRGBA, Header, UInt8


class TestHeader:
    def test_defaults(self):
        h = Header()
        assert h.stamp == Time(0, 0)
        assert h.frame_id == ""

    def test_explicit_values(self, sample_header):
        assert sample_header.stamp.sec == 1234567890
        assert sample_header.stamp.nanosec == 123456789
        assert sample_header.frame_id == "sensor_frame"

    def test_round_trip(self, sample_header):
        restored = Header.from_cdr(sample_header.to_bytes())
        assert restored.stamp == sample_header.stamp
        assert restored.frame_id == sample_header.frame_id

    @pytest.mark.parametrize(
        "frame_id",
        [
            "",
            "camera",
            "camera/optical_frame",
            "/odom",
            # Frame IDs commonly include numbers and underscores.
            "imu_link_2",
            # UTF-8 codepoints round-trip through CDR strings.
            "caméra",
        ],
    )
    def test_frame_id_round_trip(self, frame_id):
        h = Header(stamp=Time(1, 0), frame_id=frame_id)
        restored = Header.from_cdr(h.to_bytes())
        assert restored.frame_id == frame_id

    def test_cdr_size_reports_buffer_length(self, sample_header):
        # `cdr_size` is the underlying buffer's byte length, must match
        # the bytes returned by `to_bytes()` since they're the same buffer.
        assert sample_header.cdr_size == len(sample_header.to_bytes())


class TestColorRGBA:
    def test_defaults(self):
        c = ColorRGBA()
        assert c.r == 0.0 and c.g == 0.0 and c.b == 0.0 and c.a == 0.0

    def test_explicit_values(self, sample_color):
        assert sample_color.r == 1.0
        assert sample_color.g == 0.5
        assert sample_color.b == 0.25
        assert sample_color.a == 1.0

    def test_round_trip(self, sample_color):
        data = sample_color.to_bytes()
        # CDR header (4) + 4 × f32 (16) = 20 bytes.
        assert len(data) == 20
        restored = ColorRGBA.from_cdr(data)
        # f32 values exact-equal because we picked dyadic fractions.
        assert restored.r == sample_color.r
        assert restored.g == sample_color.g
        assert restored.b == sample_color.b
        assert restored.a == sample_color.a

    @pytest.mark.parametrize(
        "rgba",
        [
            (0.0, 0.0, 0.0, 0.0),
            (1.0, 1.0, 1.0, 1.0),
            (0.5, 0.25, 0.125, 0.0625),
        ],
    )
    def test_round_trip_values(self, rgba):
        c = ColorRGBA(*rgba)
        restored = ColorRGBA.from_cdr(c.to_bytes())
        assert (restored.r, restored.g, restored.b, restored.a) == rgba


def _read_golden(name):
    root = Path(__file__).resolve().parents[2] / "testdata" / "cdr" / "std_msgs"
    return (root / f"{name}.cdr").read_bytes()


class TestBool:
    def test_defaults(self):
        assert Bool().data is False

    def test_from_golden(self):
        assert Bool.from_cdr(_read_golden("Bool")).data is True

    def test_build_matches_golden(self):
        golden = _read_golden("Bool")
        assert len(golden) == 5
        assert Bool(data=True).to_bytes() == golden
        assert Bool.from_cdr(golden).to_bytes() == golden

    @pytest.mark.parametrize("value", [False, True])
    def test_round_trip(self, value):
        assert Bool.from_cdr(Bool(value).to_bytes()).data is value

    @pytest.mark.parametrize("byte", [2, 127, 255])
    def test_byte_other_than_bool_rejected(self, byte):
        encoded = bytearray(_read_golden("Bool"))
        encoded[-1] = byte
        invalid = bytes(encoded)
        with pytest.raises(ValueError):
            Bool.from_cdr(invalid)

    def test_truncated_buffer_rejected(self):
        truncated = _read_golden("Bool")[:-1]
        with pytest.raises(ValueError):
            Bool.from_cdr(truncated)

    @pytest.mark.parametrize("value,text", [(False, "Bool(data=False)"), (True, "Bool(data=True)")])
    def test_repr(self, value, text):
        assert repr(Bool(value)) == text


class TestUInt8:
    def test_defaults(self):
        assert UInt8().data == 0

    def test_from_golden(self):
        assert UInt8.from_cdr(_read_golden("UInt8")).data == 200

    def test_build_matches_golden(self):
        golden = _read_golden("UInt8")
        assert len(golden) == 5
        assert UInt8(data=200).to_bytes() == golden
        assert UInt8.from_cdr(golden).to_bytes() == golden

    @pytest.mark.parametrize("value", [0, 1, 127, 128, 255])
    def test_round_trip(self, value):
        assert UInt8.from_cdr(UInt8(value).to_bytes()).data == value

    @pytest.mark.parametrize("value", [-1, 256])
    def test_out_of_range_rejected(self, value):
        with pytest.raises(OverflowError):
            UInt8(value)

    def test_truncated_buffer_rejected(self):
        truncated = _read_golden("UInt8")[:-1]
        with pytest.raises(ValueError):
            UInt8.from_cdr(truncated)

    def test_repr(self):
        assert repr(UInt8(200)) == "UInt8(data=200)"
