# SPDX-License-Identifier: Apache-2.0
# Copyright © 2026 Au-Zone Technologies. All Rights Reserved.

"""Tests for `edgefirst.schemas.edgefirst_msgs`.

Covers every type the PyO3 bindings wrap — both the CdrFixed value types
(fixed payload, no backing buffer) and the buffer-backed types carrying bulk
typed-array payloads, such as ``Mask`` (bytes) and ``RadarCube`` (layout u8,
shape u16, scales f32, cube i16).

One test class per wrapped type. Add a class when adding a type rather than
extending a roster here, so this docstring cannot go stale.

The Tensor family (``Tensor``, ``TensorPlane``, ``TensorStamped``,
``CameraFrame``) has its own suite in ``test_tensor.py``, because what
matters there is the composition contract rather than per-field coverage.
"""

from pathlib import Path

import numpy as np
import pytest

from edgefirst.schemas.builtin_interfaces import Time
from edgefirst.schemas.edgefirst_msgs import Date, LocalTime, Mask, RadarCube, Track
from edgefirst.schemas.std_msgs import Header


# ── Date ───────────────────────────────────────────────────────────


class TestDate:
    def test_defaults(self):
        d = Date()
        assert (d.year, d.month, d.day) == (1970, 1, 1)

    @pytest.mark.parametrize(
        "year,month,day",
        [
            (2026, 4, 27),
            (1970, 1, 1),
            (2099, 12, 31),
            (2000, 2, 29),  # leap day
        ],
    )
    def test_round_trip(self, year, month, day):
        d = Date(year=year, month=month, day=day)
        restored = Date.from_cdr(d.to_bytes())
        assert (restored.year, restored.month, restored.day) == (year, month, day)


# ── Mask ───────────────────────────────────────────────────────────


class TestMask:
    @pytest.mark.parametrize(
        "h,w,channels",
        [
            (320, 320, 1),    # ModelPack semantic HD
            (480, 480, 1),    # ModelPack semantic FHD
            (640, 640, 1),    # YOLO instance mask
            (1280, 720, 1),   # retina-scaled HD
        ],
    )
    def test_uncompressed_round_trip(self, h, w, channels):
        # encoding="" is the raw uint8 path.
        rng = np.random.default_rng(seed=h * w + channels)
        payload = rng.integers(0, 256, size=h * w * channels, dtype=np.uint8)
        m = Mask(
            height=h, width=w, length=channels,
            encoding="", mask=payload, boxed=False,
        )
        restored = Mask.from_cdr(m.to_bytes())
        assert restored.height == h
        assert restored.width == w
        assert restored.length == channels
        assert restored.encoding == ""
        assert restored.boxed is False
        # Bulk payload — verify byte-for-byte preservation.
        assert restored.mask.tobytes() == bytes(payload)

    def test_zstd_encoding_marker(self):
        # `encoding` is just a string — payload bytes are opaque to the
        # codec, so we don't actually compress here, just check the
        # marker round-trips.
        m = Mask(
            height=1, width=1, length=1,
            encoding="zstd", mask=b"\x01\x02\x03",
            boxed=True,
        )
        restored = Mask.from_cdr(m.to_bytes())
        assert restored.encoding == "zstd"
        assert restored.boxed is True
        assert restored.mask.tobytes() == b"\x01\x02\x03"


# ── RadarCube ──────────────────────────────────────────────────────


class TestRadarCube:
    def test_round_trip_typed_arrays(self, sample_header):
        # DRVEGRD-169 short-range shape: (chirps, ranges, rx, doppler×2).
        shape = np.array([2, 128, 12, 128], dtype=np.uint16)
        scales = np.array([1.0, 0.117, 1.0, 0.156], dtype=np.float32)
        layout = np.array([6, 1, 5, 2], dtype=np.uint8)
        cube_len = int(np.prod(shape))
        rng = np.random.default_rng(seed=42)
        cube = rng.integers(-32768, 32767, size=cube_len, dtype=np.int16)

        # `.tobytes()` is the portable input form — abi3-py38 wheels
        # don't expose Py_buffer in the limited API, so typed numpy
        # arrays go through bytes. On Py 3.11+ / non-abi3 builds the
        # typed arrays themselves work directly.
        rc = RadarCube(
            header=sample_header,
            timestamp=1234567890123456,
            layout=layout.tobytes(),
            shape=shape.tobytes(),
            scales=scales.tobytes(),
            cube=cube.tobytes(),
            is_complex=True,
        )

        restored = RadarCube.from_cdr(rc.to_bytes())
        assert restored.timestamp == 1234567890123456
        assert restored.is_complex is True

        # Each typed array reinterprets through the documented dtype.
        layout_back = np.frombuffer(restored.layout.view(), dtype=np.uint8)
        shape_back = np.frombuffer(restored.shape.view(), dtype=np.uint16)
        scales_back = np.frombuffer(restored.scales.view(), dtype=np.float32)
        cube_back = np.frombuffer(restored.cube.view(), dtype=np.int16)

        assert np.array_equal(layout_back, layout)
        assert np.array_equal(shape_back, shape)
        assert np.allclose(scales_back, scales)
        assert np.array_equal(cube_back, cube)

    def test_accepts_bytes_for_layout(self, sample_header):
        # `layout` is a uint8 sequence — bytes objects work as input
        # without needing `.tobytes()` because they're already byte-typed.
        rc = RadarCube(
            header=sample_header,
            timestamp=0,
            layout=b"\x06\x01\x05\x02",
            shape=np.array([1, 1, 1, 1], dtype=np.uint16).tobytes(),
            scales=np.array([1.0, 1.0, 1.0, 1.0], dtype=np.float32).tobytes(),
            cube=np.array([0], dtype=np.int16).tobytes(),
            is_complex=False,
        )
        assert rc.layout.tobytes() == b"\x06\x01\x05\x02"

    def test_invalid_shape_byte_count_raises(self, sample_header):
        # shape is uint16 — the buffer length must be a multiple of 2.
        with pytest.raises(ValueError, match="shape"):
            RadarCube(
                header=sample_header,
                timestamp=0,
                layout=b"",
                shape=b"\x01\x02\x03",  # 3 bytes — invalid
                scales=b"",
                cube=b"",
                is_complex=False,
            )

    def test_invalid_scales_byte_count_raises(self, sample_header):
        # scales is f32 — buffer must be a multiple of 4.
        with pytest.raises(ValueError, match="scales"):
            RadarCube(
                header=sample_header,
                timestamp=0,
                layout=b"",
                shape=b"",
                scales=b"\x01\x02\x03",  # 3 bytes — invalid
                cube=b"",
                is_complex=False,
            )


# ── LocalTime ──────────────────────────────────────────────────────


class TestLocalTime:
    def test_round_trip(self, sample_header):
        lt = LocalTime(
            header=sample_header,
            date=Date(year=2026, month=4, day=27),
            time=Time(sec=3600, nanosec=500_000_000),  # 01:00:00.5
            timezone=-300,  # UTC-5 in minutes
        )
        restored = LocalTime.from_cdr(lt.to_bytes())
        assert restored.frame_id == sample_header.frame_id
        assert restored.date.year == 2026
        assert restored.date.month == 4
        assert restored.date.day == 27
        assert restored.time.sec == 3600
        assert restored.time.nanosec == 500_000_000
        assert restored.timezone == -300

    @pytest.mark.parametrize(
        "tz",
        [-720, -300, 0, 60, 330, 720],  # UTC-12, UTC-5, UTC, UTC+1, UTC+5:30, UTC+12
    )
    def test_timezone_range(self, sample_header, tz):
        # Timezones span ±12 hours in minutes; +05:30 (India) is the
        # canonical 30-minute offset case.
        lt = LocalTime(header=sample_header, timezone=tz)
        assert LocalTime.from_cdr(lt.to_bytes()).timezone == tz


# ── Track ──────────────────────────────────────────────────────────


class TestTrack:
    def test_round_trip(self):
        # Track has no Header — it's a standalone tracking record.
        t = Track(id="object-42", lifetime=120, created=Time(sec=1234567890, nanosec=0))
        restored = Track.from_cdr(t.to_bytes())
        assert restored.id == "object-42"
        assert restored.lifetime == 120
        assert restored.created.sec == 1234567890

    def test_empty_id_means_untracked(self):
        # The id is empty when the object isn't being tracked.
        t = Track(id="", lifetime=0, created=Time(0, 0))
        assert Track.from_cdr(t.to_bytes()).id == ""


# ── DetectBox / Detect ─────────────────────────────────────────────

from edgefirst.schemas.edgefirst_msgs import Detect, DetectBox


class TestDetect:
    def test_round_trip_with_boxes(self, sample_header):
        box1 = DetectBox(label="cat", score=0.95, center_x=0.5, center_y=0.5, width=0.2, height=0.3)
        box2 = DetectBox(label="dog", score=0.80, center_x=0.1, center_y=0.9, width=0.15, height=0.25)
        det = Detect(header=sample_header, input_timestamp=Time(0, 1000), boxes=[box1, box2])
        restored = Detect.from_cdr(det.to_bytes())
        assert len(restored.boxes) == 2
        assert restored.boxes[0].label == "cat"
        assert abs(restored.boxes[0].score - 0.95) < 0.001
        assert restored.boxes[1].label == "dog"
        assert restored.input_timestamp.nanosec == 1000

    def test_empty_boxes(self, sample_header):
        det = Detect(header=sample_header)
        restored = Detect.from_cdr(det.to_bytes())
        assert len(restored.boxes) == 0


# ── Model / MaskBox ───────────────────────────────────────────────

from edgefirst.schemas.edgefirst_msgs import Model, MaskBox


class TestModel:
    def test_round_trip_with_boxes(self, sample_header):
        from edgefirst.schemas.builtin_interfaces import Duration
        box = DetectBox(label="person", score=0.92, center_x=0.5, center_y=0.5, width=0.3, height=0.6)
        m = Model(header=sample_header, model_time=Duration(0, 500), boxes=[box])
        restored = Model.from_cdr(m.to_bytes())
        assert len(restored.boxes) == 1
        assert restored.boxes[0].label == "person"
        assert restored.model_time.nanosec == 500

    def test_empty_model(self, sample_header):
        m = Model(header=sample_header)
        restored = Model.from_cdr(m.to_bytes())
        assert len(restored.boxes) == 0
        assert len(restored.masks) == 0

    def test_round_trip_with_masks(self, sample_header):
        mask_data = bytes(range(24))  # 2x3x4 mask
        mask = MaskBox(height=2, width=3, length=4, encoding="", mask=mask_data)
        m = Model(header=sample_header, masks=[mask])
        restored = Model.from_cdr(m.to_bytes())
        assert len(restored.masks) == 1
        assert restored.masks[0].height == 2
        assert restored.masks[0].width == 3
        assert restored.masks[0].length == 4
        assert restored.masks[0].mask == mask_data


class TestMaskBox:
    def test_defaults(self):
        mb = MaskBox()
        assert mb.height == 0
        assert mb.width == 0
        assert mb.length == 0
        assert mb.encoding == ""
        assert mb.mask == b""
        assert mb.boxed is False

    def test_explicit_values(self):
        data = bytes([1, 2, 3, 4])
        mb = MaskBox(height=10, width=20, length=1, encoding="zstd", mask=data, boxed=True)
        assert mb.height == 10
        assert mb.width == 20
        assert mb.length == 1
        assert mb.encoding == "zstd"
        assert mb.mask == data
        assert mb.boxed is True


# ── ModelInfo ─────────────────────────────────────────────────────

from edgefirst.schemas.edgefirst_msgs import ModelInfo


def _read_golden(name):
    root = Path(__file__).resolve().parents[2] / "testdata" / "cdr" / "edgefirst_msgs"
    return (root / f"{name}.cdr").read_bytes()


class TestModelInfo:
    def test_round_trip(self, sample_header):
        mi = ModelInfo(
            header=sample_header,
            model_name="yolov8n",
            model_type="detection",
            model_format="tflite",
            input_shape=[1, 320, 320, 3],
            labels=["cat", "dog", "person"],
        )
        restored = ModelInfo.from_cdr(mi.to_bytes())
        assert restored.model_name == "yolov8n"
        assert restored.model_type == "detection"
        assert restored.model_format == "tflite"
        assert restored.input_shape == [1, 320, 320, 3]
        assert restored.labels == ["cat", "dog", "person"]
        assert restored.has_dtype_fields is True
        assert restored.input_dtype == ModelInfo.DTYPE_UNKNOWN
        assert restored.output_dtype == ModelInfo.DTYPE_UNKNOWN

    def test_dtype_round_trip(self, sample_header):
        mi = ModelInfo(
            header=sample_header,
            input_dtype=ModelInfo.DTYPE_U8,
            output_dtype=ModelInfo.DTYPE_F32,
        )
        restored = ModelInfo.from_cdr(mi.to_bytes())
        assert restored.has_dtype_fields is True
        assert restored.input_dtype == ModelInfo.DTYPE_U8
        assert restored.output_dtype == ModelInfo.DTYPE_F32

    def test_dtype_constants_are_distinct(self):
        names = ["U8", "I8", "U16", "I16", "U32", "I32", "U64", "I64",
                 "F16", "F32", "F64", "UNKNOWN"]
        values = [getattr(ModelInfo, f"DTYPE_{n}") for n in names]
        assert len(set(values)) == len(names)

    def test_dtype_golden(self):
        mi = ModelInfo.from_cdr(_read_golden("ModelInfo_labels"))
        assert mi.has_dtype_fields is True
        assert mi.input_dtype == ModelInfo.DTYPE_U8
        assert mi.output_dtype == ModelInfo.DTYPE_F16

    def test_legacy_golden_translates_to_dtype(self):
        mi = ModelInfo.from_cdr(_read_golden("ModelInfo_legacy"))
        assert mi.has_dtype_fields is False
        assert mi.input_dtype == ModelInfo.DTYPE_U8
        assert mi.output_dtype == ModelInfo.DTYPE_F32
        assert mi.model_name == "yolov8n"

    def test_layout_by_length_after_model_name(self):
        legacy = _read_golden("ModelInfo_legacy")
        with pytest.raises(ValueError, match="too short"):
            ModelInfo.from_cdr(legacy + bytes([ModelInfo.DTYPE_I8]))
        for tail in (b"", b"\xee"):
            mi = ModelInfo.from_cdr(
                legacy + bytes([ModelInfo.DTYPE_I8, ModelInfo.DTYPE_F16]) + tail
            )
            assert mi.has_dtype_fields is True
            assert mi.input_dtype == ModelInfo.DTYPE_I8
            assert mi.output_dtype == ModelInfo.DTYPE_F16


# ── RadarInfo ─────────────────────────────────────────────────────

from edgefirst.schemas.edgefirst_msgs import RadarInfo


class TestRadarInfo:
    def test_round_trip(self, sample_header):
        ri = RadarInfo(
            header=sample_header,
            center_frequency="79GHz",
            frequency_sweep="1GHz",
            cube=True,
        )
        restored = RadarInfo.from_cdr(ri.to_bytes())
        assert restored.center_frequency == "79GHz"
        assert restored.frequency_sweep == "1GHz"
        assert restored.cube is True

    def test_defaults(self, sample_header):
        ri = RadarInfo(header=sample_header)
        assert ri.center_frequency == ""
        assert ri.cube is False


# ── Vibration ─────────────────────────────────────────────────────

from edgefirst.schemas.edgefirst_msgs import Vibration
from edgefirst.schemas.geometry_msgs import Vector3


class TestVibration:
    def test_round_trip(self, sample_header):
        v = Vibration(
            header=sample_header,
            vibration=Vector3(0.1, 0.2, 0.3),
            band_lower_hz=10.0,
            band_upper_hz=1000.0,
        )
        restored = Vibration.from_cdr(v.to_bytes())
        assert abs(restored.vibration.x - 0.1) < 1e-9
        assert abs(restored.band_lower_hz - 10.0) < 1e-9
        assert abs(restored.band_upper_hz - 1000.0) < 1e-9


# ── Navigation types ──────────────────────────────────────────────

import math
import re

from edgefirst.schemas.edgefirst_msgs import (
    ControllerStatus,
    CostmapStatus,
    LidarInfo,
    ObstacleTrack,
    ObstacleTrackArray,
    Passage,
    PassageArray,
    PlannerStatus,
    Reason,
    SurfaceGrid,
    Target,
)
from edgefirst.schemas.geometry_msgs import Point, Pose, Quaternion, Twist
from edgefirst.schemas.nav_msgs import MapMetaData

_MSG_DIR = Path(__file__).resolve().parents[2] / "edgefirst_msgs" / "msg"
_MSG_CONSTANT = re.compile(r"^u?int(?:8|16|32)\s+([A-Z][A-Z0-9_]*)\s*=\s*(\d+)", re.MULTILINE)

_NAN = float("nan")
_NAN_XYZ = (_NAN, _NAN, _NAN)

_GOLDEN_HEADER = dict(sec=1234567890, nanosec=123456789, frame_id="test_frame")
_GOLDEN_RESET = (1234567000, 500)
_GOLDEN_CHANGE = (1234567800, 250)
_GOLDEN_MAP = (1234567100, 750)


def _msg_constants(name):
    text = (_MSG_DIR / f"{name}.msg").read_text()
    return {m.group(1): int(m.group(2)) for m in _MSG_CONSTANT.finditer(text)}


def _class_constants(cls):
    return {name: value for name, value in vars(cls).items() if name.isupper()}


def _equal(actual, expected):
    """Equality in which NaN equals NaN, applied through sequences."""
    if isinstance(expected, (list, tuple)):
        return len(actual) == len(expected) and all(
            _equal(a, e) for a, e in zip(actual, expected)
        )
    if isinstance(expected, float) and math.isnan(expected):
        return math.isnan(actual)
    return actual == expected


def _xyz(v):
    return (v.x, v.y, v.z)


def _stamp(t):
    return (t.sec, t.nanosec)


def _golden_header():
    return Header(
        stamp=Time(sec=_GOLDEN_HEADER["sec"], nanosec=_GOLDEN_HEADER["nanosec"]),
        frame_id=_GOLDEN_HEADER["frame_id"],
    )


def _assert_golden_header(msg):
    assert _stamp(msg.stamp) == (_GOLDEN_HEADER["sec"], _GOLDEN_HEADER["nanosec"])
    assert msg.frame_id == _GOLDEN_HEADER["frame_id"]


def _assert_empty_header(msg):
    assert _stamp(msg.stamp) == (0, 0)
    assert msg.frame_id == ""


@pytest.mark.parametrize(
    "cls,count",
    [
        (Reason, 85),
        (Target, 10),
        (CostmapStatus, 18),
        (PlannerStatus, 18),
        (ControllerStatus, 37),
        (ObstacleTrack, 7),
        (Passage, 28),
        (SurfaceGrid, 3),
        (LidarInfo, 4),
    ],
)
def test_class_constants_match_msg_file(cls, count):
    expected = _msg_constants(cls.__name__)
    assert len(expected) == count
    assert _class_constants(cls) == expected


def test_obstacle_track_array_has_no_constants():
    assert _msg_constants("ObstacleTrackArray") == {}
    assert _class_constants(ObstacleTrackArray) == {}


def test_passage_array_has_no_constants():
    assert _msg_constants("PassageArray") == {}
    assert _class_constants(PassageArray) == {}


# ── Reason ────────────────────────────────────────────────────────

_REASON_UNSET = dict(
    code=0,
    subject=0,
    motion=0,
    side=0,
    label="",
    subject_id=0,
    position=_NAN_XYZ,
    distance=_NAN,
    along=_NAN,
    time_in=_NAN,
    time_out=_NAN,
    eta=_NAN,
    value=_NAN,
    limit=_NAN,
)

_REASON_BLOCKED = dict(
    code=20,
    subject=1,
    motion=4,
    side=1,
    label="person",
    subject_id=17,
    position=(1.25, -0.5, 0.0),
    distance=2.5,
    along=1.75,
    time_in=0.5,
    time_out=3.25,
    eta=2.0,
    value=0.125,
    limit=0.375,
)


def _make_reason(**fields):
    kwargs = dict(fields)
    if "position" in kwargs:
        kwargs["position"] = Point(*kwargs["position"])
    return Reason(**kwargs)


def _assert_reason(reason, **fields):
    """Check every field of `reason`; fields not named are expected unset."""
    for name, expected in {**_REASON_UNSET, **fields}.items():
        actual = getattr(reason, name)
        if name == "position":
            actual = _xyz(actual)
        assert _equal(actual, expected), name


class TestReason:
    def test_from_golden(self):
        _assert_reason(Reason.from_cdr(_read_golden("Reason")), **_REASON_BLOCKED)

    def test_build_matches_golden(self):
        golden = _read_golden("Reason")
        reason = _make_reason(**_REASON_BLOCKED)
        assert reason.to_bytes() == golden
        assert reason.cdr_size == len(golden)

    def test_from_empty_golden(self):
        _assert_reason(Reason.from_cdr(_read_golden("Reason_empty")))

    def test_defaults_match_empty_golden(self):
        reason = Reason()
        _assert_reason(reason)
        assert reason.to_bytes() == _read_golden("Reason_empty")

    @pytest.mark.parametrize("length", range(9))
    def test_round_trip_label_lengths(self, length):
        fields = dict(_REASON_BLOCKED, label="abcdefgh"[:length])
        restored = Reason.from_cdr(_make_reason(**fields).to_bytes())
        _assert_reason(restored, **fields)

    @pytest.mark.parametrize("wrap", [bytes, bytearray, memoryview])
    def test_from_cdr_buffer_types(self, wrap):
        _assert_reason(Reason.from_cdr(wrap(_read_golden("Reason"))), **_REASON_BLOCKED)

    def test_golden_re_encodes_unchanged(self):
        golden = _read_golden("Reason")
        assert Reason.from_cdr(golden).to_bytes() == golden

    def test_truncated_buffer_rejected(self):
        truncated = _read_golden("Reason")[:-1]
        with pytest.raises(ValueError):
            Reason.from_cdr(truncated)

    def test_constants(self):
        assert Reason.CODE_NONE == 0
        assert Reason.CODE_GOAL_BLOCKED == 4
        assert Reason.CODE_AT_STANDOFF == 7
        assert Reason.CODE_PATH_BLOCKED == 20
        assert Reason.CODE_PASSAGE_CLOSED == 28
        assert Reason.CODE_REROUTED == 41
        assert Reason.CODE_TARGET_SET == 49
        assert Reason.CODE_TARGET_MOVED == 50
        assert Reason.CODE_PASSAGE_OPENED == 51
        assert Reason.CODE_YIELD == 65
        assert Reason.CODE_TARGET_HIDDEN == 66
        assert Reason.CODE_TARGET_LOST == 67
        assert Reason.CODE_TARGET_SILENT == 68
        assert Reason.CODE_UNSEEN_AHEAD == 69
        assert Reason.CODE_KEEPING_VIEW == 70
        assert Reason.CODE_PASSAGE_AHEAD == 71
        assert Reason.CODE_YIELDING == 93
        assert Reason.CODE_TURN_LIMITED == 94
        assert Reason.CODE_HOLDING == 95
        assert Reason.CODE_AT_PASSAGE == 96
        assert Reason.CODE_MANUAL_OVERRIDE == 97
        assert Reason.CODE_PREVIEW == 98
        assert Reason.CODE_POSES_RESTARTED == 103
        assert Reason.SUBJECT_NONE == 0
        assert Reason.SUBJECT_SENSOR == 7
        assert Reason.SUBJECT_TARGET == 8
        assert Reason.SUBJECT_PASSAGE == 9
        assert Reason.MOTION_UNKNOWN == 0
        assert Reason.MOTION_AGAINST == 6
        assert Reason.SIDE_UNKNOWN == 0
        assert Reason.SIDE_AHEAD == 3

    def test_experimental_doc(self):
        assert "Experimental" in Reason.__doc__


# ── Target ────────────────────────────────────────────────────────

_TARGET_UNSET = dict(
    stamp=(0, 0),
    frame_id="",
    id=0,
    state=0,
    sources=0,
    label="",
    confidence=_NAN,
    track_id=0,
    position=_NAN_XYZ,
    velocity=_NAN_XYZ,
    position_covariance=[_NAN] * 4,
    radius=_NAN,
    standoff=_NAN,
    unseen=_NAN,
)

_TARGET_FOLLOWED = dict(
    stamp=(1234567880, 500000000),
    frame_id="test_frame",
    id=7,
    state=2,
    sources=10,
    label="person",
    confidence=0.875,
    track_id=17,
    position=(3.5, -0.75, 0.0),
    velocity=(0.5, 0.125, 0.0),
    position_covariance=[0.25, 0.0625, -0.0625, 0.5],
    radius=0.375,
    standoff=1.5,
    unseen=0.75,
)


def _make_target(**fields):
    kwargs = dict(fields)
    stamp = kwargs.pop("stamp", (0, 0))
    frame_id = kwargs.pop("frame_id", "")
    if "position" in kwargs:
        kwargs["position"] = Point(*kwargs["position"])
    if "velocity" in kwargs:
        kwargs["velocity"] = Vector3(*kwargs["velocity"])
    return Target(header=Header(stamp=Time(*stamp), frame_id=frame_id), **kwargs)


def _assert_target(target, **fields):
    """Check every field of `target`; fields not named are expected unset."""
    for name, expected in {**_TARGET_UNSET, **fields}.items():
        actual = getattr(target, name)
        if name == "stamp":
            actual = _stamp(actual)
        elif name in ("position", "velocity"):
            actual = _xyz(actual)
        assert _equal(actual, expected), name


class TestTarget:
    def test_from_golden(self):
        _assert_target(Target.from_cdr(_read_golden("Target")), **_TARGET_FOLLOWED)

    def test_build_matches_golden(self):
        golden = _read_golden("Target")
        target = _make_target(**_TARGET_FOLLOWED)
        assert target.to_bytes() == golden
        assert target.cdr_size == len(golden)

    def test_from_empty_golden(self):
        _assert_target(Target.from_cdr(_read_golden("Target_empty")))

    def test_defaults_match_empty_golden(self):
        target = Target(header=Header())
        _assert_target(target)
        assert target.to_bytes() == _read_golden("Target_empty")

    @pytest.mark.parametrize("frame_length", range(9))
    @pytest.mark.parametrize("label_length", range(9))
    def test_round_trip_string_lengths(self, frame_length, label_length):
        fields = dict(
            _TARGET_FOLLOWED,
            frame_id="abcdefgh"[:frame_length],
            label="ijklmnop"[:label_length],
        )
        restored = Target.from_cdr(_make_target(**fields).to_bytes())
        _assert_target(restored, **fields)

    @pytest.mark.parametrize("wrap", [bytes, bytearray, memoryview])
    def test_from_cdr_buffer_types(self, wrap):
        _assert_target(Target.from_cdr(wrap(_read_golden("Target"))), **_TARGET_FOLLOWED)

    def test_golden_re_encodes_unchanged(self):
        golden = _read_golden("Target")
        assert Target.from_cdr(golden).to_bytes() == golden

    @pytest.mark.parametrize("length", [0, 3, 5])
    def test_covariance_length_checked(self, length):
        header = Header()
        covariance = [0.0] * length
        with pytest.raises(ValueError, match="position_covariance"):
            Target(header=header, position_covariance=covariance)

    def test_truncated_buffer_rejected(self):
        truncated = _read_golden("Target")[:-1]
        with pytest.raises(ValueError):
            Target.from_cdr(truncated)

    def test_truncated_empty_buffer_rejected(self):
        truncated = _read_golden("Target_empty")[:-1]
        with pytest.raises(ValueError):
            Target.from_cdr(truncated)

    def test_constants(self):
        assert Target.STATE_NONE == 0
        assert Target.STATE_OBSERVED == 1
        assert Target.STATE_PREDICTED == 2
        assert Target.STATE_LOST == 3
        assert Target.SOURCE_LIDAR == 1
        assert Target.SOURCE_CAMERA == 2
        assert Target.SOURCE_RADAR == 4
        assert Target.SOURCE_MARKER == 8
        assert Target.SOURCE_RADIO == 16
        assert Target.SOURCE_OPERATOR == 32

    def test_golden_sources_are_camera_and_marker(self):
        target = Target.from_cdr(_read_golden("Target"))
        assert target.sources == Target.SOURCE_CAMERA | Target.SOURCE_MARKER
        assert target.state == Target.STATE_PREDICTED

    def test_experimental_doc(self):
        assert "Experimental" in Target.__doc__


# ── CostmapStatus ─────────────────────────────────────────────────

_COSTMAP_GOLDEN_FIELDS = dict(
    scans_processed=1200,
    scans_skipped=7,
    scans_dropped=3,
    class_misses=11,
    conflicts=42,
    flags=5,
    trusted_range=5.5,
    pose_source=3,
    source_mode=1,
    lidar_health=1,
    camera_health=2,
    imu_health=3,
    blind_range=0.875,
    tracks=5,
)

_COSTMAP_UNSET_FIELDS = dict(
    scans_processed=0,
    scans_skipped=0,
    scans_dropped=0,
    class_misses=0,
    conflicts=0,
    flags=0,
    trusted_range=_NAN,
    pose_source=0,
    source_mode=0,
    lidar_health=0,
    camera_health=0,
    imu_health=0,
    blind_range=_NAN,
    tracks=0,
)

_COSTMAP_LAST_CHANGE = dict(code=102, subject=7, label="odometry", value=1.5, limit=1.0)


def _costmap_golden(header):
    return CostmapStatus(
        header=header,
        reset_stamp=Time(*_GOLDEN_RESET),
        map_stamp=Time(*_GOLDEN_MAP),
        last_change=_make_reason(**_COSTMAP_LAST_CHANGE),
        last_change_stamp=Time(*_GOLDEN_CHANGE),
        **_COSTMAP_GOLDEN_FIELDS,
    )


def _assert_costmap_golden_body(msg):
    assert _stamp(msg.reset_stamp) == _GOLDEN_RESET
    assert _stamp(msg.map_stamp) == _GOLDEN_MAP
    assert _stamp(msg.last_change_stamp) == _GOLDEN_CHANGE
    _assert_reason(msg.last_change, **_COSTMAP_LAST_CHANGE)
    for name, value in _COSTMAP_GOLDEN_FIELDS.items():
        assert getattr(msg, name) == value, name


def _assert_costmap_unset_body(msg):
    assert _stamp(msg.reset_stamp) == (0, 0)
    assert _stamp(msg.map_stamp) == (0, 0)
    assert _stamp(msg.last_change_stamp) == (0, 0)
    _assert_reason(msg.last_change)
    for name, value in _COSTMAP_UNSET_FIELDS.items():
        assert _equal(getattr(msg, name), value), name


class TestCostmapStatus:
    def test_from_golden(self):
        msg = CostmapStatus.from_cdr(_read_golden("CostmapStatus"))
        _assert_golden_header(msg)
        _assert_costmap_golden_body(msg)

    def test_build_matches_golden(self):
        golden = _read_golden("CostmapStatus")
        msg = _costmap_golden(_golden_header())
        assert msg.to_bytes() == golden
        assert msg.cdr_size == len(golden)

    def test_from_empty_golden(self):
        msg = CostmapStatus.from_cdr(_read_golden("CostmapStatus_empty"))
        _assert_empty_header(msg)
        _assert_costmap_unset_body(msg)

    def test_defaults_match_empty_golden(self):
        msg = CostmapStatus(header=Header())
        _assert_costmap_unset_body(msg)
        assert msg.to_bytes() == _read_golden("CostmapStatus_empty")

    def test_defaults(self, sample_header):
        msg = CostmapStatus(header=sample_header)
        _assert_costmap_unset_body(msg)
        _assert_costmap_unset_body(CostmapStatus.from_cdr(msg.to_bytes()))

    @pytest.mark.parametrize("length", range(17))
    def test_round_trip_frame_id_lengths(self, length):
        frame_id = "abcdefghijklmnopq"[:length]
        header = Header(stamp=Time(sec=7, nanosec=9), frame_id=frame_id)
        restored = CostmapStatus.from_cdr(_costmap_golden(header).to_bytes())
        assert restored.frame_id == frame_id
        assert _stamp(restored.stamp) == (7, 9)
        _assert_costmap_golden_body(restored)

    def test_truncated_buffer_rejected(self):
        truncated = _read_golden("CostmapStatus")[:-1]
        with pytest.raises(ValueError):
            CostmapStatus.from_cdr(truncated)

    def test_constants(self):
        assert CostmapStatus.FLAG_POSE_EXTRAPOLATED == 1
        assert CostmapStatus.FLAG_SINGLE_SCAN == 2
        assert CostmapStatus.FLAG_CLASS_MISS == 4
        assert CostmapStatus.FLAG_OBSTRUCTED == 8
        assert CostmapStatus.POSE_SOURCE_UNKNOWN == 0
        assert CostmapStatus.POSE_SOURCE_ODOMETRY == 1
        assert CostmapStatus.POSE_SOURCE_EXTERNAL == 2
        assert CostmapStatus.POSE_SOURCE_STATIC == 3
        assert CostmapStatus.POSE_SOURCE_NONE == 4
        assert CostmapStatus.SOURCE_UNKNOWN == 0
        assert CostmapStatus.SOURCE_LIDAR_CAMERA == 1
        assert CostmapStatus.SOURCE_LIDAR == 2
        assert CostmapStatus.SOURCE_CAMERA == 3
        assert CostmapStatus.SOURCE_NONE == 4
        assert CostmapStatus.HEALTH_UNKNOWN == 0
        assert CostmapStatus.HEALTH_OK == 1
        assert CostmapStatus.HEALTH_STALE == 2
        assert CostmapStatus.HEALTH_MISSING == 3

    def test_experimental_doc(self):
        assert "Experimental" in CostmapStatus.__doc__


# ── PlannerStatus ─────────────────────────────────────────────────

_PLANNER_GOLDEN_FIELDS = dict(
    plans=345,
    failed_checks=12,
    inputs_skipped=4,
    changes=9,
    reroutes=3,
    holds=6,
    state=4,
    length=7.5,
    cost=9.25,
    known_free_length=3.25,
    speed_limit=0.75,
    speed_limit_term=2,
    time_to_collision=2.5,
)

_PLANNER_UNSET_FIELDS = dict(
    plans=0,
    failed_checks=0,
    inputs_skipped=0,
    changes=0,
    reroutes=0,
    holds=0,
    state=0,
    length=_NAN,
    cost=_NAN,
    known_free_length=_NAN,
    speed_limit=_NAN,
    speed_limit_term=0,
    time_to_collision=_NAN,
)

_PLANNER_LAST_CHANGE = dict(
    code=41,
    subject=1,
    motion=1,
    side=2,
    label="car",
    position=(3.0, 1.5, 0.0),
    distance=3.5,
    along=3.0,
    value=0.625,
)

_PLANNER_ADVISORIES = [
    dict(
        code=60,
        subject=1,
        motion=2,
        side=2,
        label="forklift",
        subject_id=23,
        position=(5.5, -2.0, 0.0),
        distance=5.75,
        along=5.0,
        time_in=4.5,
        time_out=7.0,
        eta=6.25,
    ),
    dict(code=63, value=2.5, limit=10.0),
    dict(code=64, subject=2, side=3, label="grass", along=6.5, value=40.0, limit=1.0),
]

_PLANNER_SUGGESTED_GOAL = (4.5, -2.25, 0.0)


def _planner_golden(header):
    return PlannerStatus(
        header=header,
        reset_stamp=Time(*_GOLDEN_RESET),
        cause=_make_reason(**_REASON_BLOCKED),
        last_change=_make_reason(**_PLANNER_LAST_CHANGE),
        last_change_stamp=Time(*_GOLDEN_CHANGE),
        advisories=[_make_reason(**a) for a in _PLANNER_ADVISORIES],
        suggested_goal=Point(*_PLANNER_SUGGESTED_GOAL),
        target=_make_target(**_TARGET_FOLLOWED),
        **_PLANNER_GOLDEN_FIELDS,
    )


def _assert_planner_golden_body(msg):
    assert _stamp(msg.reset_stamp) == _GOLDEN_RESET
    assert _stamp(msg.last_change_stamp) == _GOLDEN_CHANGE
    _assert_reason(msg.cause, **_REASON_BLOCKED)
    _assert_reason(msg.last_change, **_PLANNER_LAST_CHANGE)
    advisories = msg.advisories
    assert len(advisories) == len(_PLANNER_ADVISORIES)
    for advisory, expected in zip(advisories, _PLANNER_ADVISORIES):
        _assert_reason(advisory, **expected)
    assert _xyz(msg.suggested_goal) == _PLANNER_SUGGESTED_GOAL
    _assert_target(msg.target, **_TARGET_FOLLOWED)
    for name, value in _PLANNER_GOLDEN_FIELDS.items():
        assert getattr(msg, name) == value, name


def _assert_planner_unset_body(msg):
    assert _stamp(msg.reset_stamp) == (0, 0)
    assert _stamp(msg.last_change_stamp) == (0, 0)
    _assert_reason(msg.cause)
    _assert_reason(msg.last_change)
    assert msg.advisories == []
    assert _equal(_xyz(msg.suggested_goal), _NAN_XYZ)
    _assert_target(msg.target)
    for name, value in _PLANNER_UNSET_FIELDS.items():
        assert _equal(getattr(msg, name), value), name


class TestPlannerStatus:
    def test_from_golden(self):
        msg = PlannerStatus.from_cdr(_read_golden("PlannerStatus"))
        _assert_golden_header(msg)
        _assert_planner_golden_body(msg)

    def test_build_matches_golden(self):
        golden = _read_golden("PlannerStatus")
        msg = _planner_golden(_golden_header())
        assert msg.to_bytes() == golden
        assert msg.cdr_size == len(golden)

    def test_from_empty_golden(self):
        msg = PlannerStatus.from_cdr(_read_golden("PlannerStatus_empty"))
        _assert_empty_header(msg)
        _assert_planner_unset_body(msg)

    def test_defaults_match_empty_golden(self):
        msg = PlannerStatus(header=Header())
        _assert_planner_unset_body(msg)
        assert msg.to_bytes() == _read_golden("PlannerStatus_empty")

    def test_defaults(self, sample_header):
        msg = PlannerStatus(header=sample_header)
        _assert_planner_unset_body(msg)
        _assert_planner_unset_body(PlannerStatus.from_cdr(msg.to_bytes()))

    @pytest.mark.parametrize("length", range(17))
    def test_round_trip_frame_id_lengths(self, length):
        frame_id = "abcdefghijklmnopq"[:length]
        header = Header(stamp=Time(sec=7, nanosec=9), frame_id=frame_id)
        restored = PlannerStatus.from_cdr(_planner_golden(header).to_bytes())
        assert restored.frame_id == frame_id
        assert _stamp(restored.stamp) == (7, 9)
        _assert_planner_golden_body(restored)

    def test_decoded_members_build_the_same_message(self):
        golden = _read_golden("PlannerStatus")
        decoded = PlannerStatus.from_cdr(golden)
        rebuilt = PlannerStatus(
            header=_golden_header(),
            reset_stamp=decoded.reset_stamp,
            cause=decoded.cause,
            last_change=decoded.last_change,
            last_change_stamp=decoded.last_change_stamp,
            advisories=decoded.advisories,
            suggested_goal=decoded.suggested_goal,
            target=decoded.target,
            **_PLANNER_GOLDEN_FIELDS,
        )
        assert rebuilt.to_bytes() == golden

    def test_target_matches_standalone_golden(self):
        msg = PlannerStatus.from_cdr(_read_golden("PlannerStatus"))
        assert msg.target.to_bytes() == _read_golden("Target")

    @pytest.mark.parametrize("frame_length", range(9))
    @pytest.mark.parametrize("label_length", range(9))
    def test_round_trip_target_string_lengths(self, frame_length, label_length):
        fields = dict(
            _TARGET_FOLLOWED,
            frame_id="abcdefgh"[:frame_length],
            label="ijklmnop"[:label_length],
        )
        msg = PlannerStatus(header=_golden_header(), target=_make_target(**fields))
        _assert_target(PlannerStatus.from_cdr(msg.to_bytes()).target, **fields)

    def test_truncated_buffer_rejected(self):
        truncated = _read_golden("PlannerStatus")[:-1]
        with pytest.raises(ValueError):
            PlannerStatus.from_cdr(truncated)

    def test_truncated_empty_buffer_rejected(self):
        truncated = _read_golden("PlannerStatus_empty")[:-1]
        with pytest.raises(ValueError):
            PlannerStatus.from_cdr(truncated)

    def test_constants(self):
        assert PlannerStatus.STATE_UNKNOWN == 0
        assert PlannerStatus.STATE_NO_GOAL == 1
        assert PlannerStatus.STATE_PLANNING == 2
        assert PlannerStatus.STATE_FOLLOWING == 3
        assert PlannerStatus.STATE_REPLANNING == 4
        assert PlannerStatus.STATE_NO_PATH == 5
        assert PlannerStatus.STATE_GOAL_BLOCKED == 6
        assert PlannerStatus.STATE_GOAL_REFUSED == 7
        assert PlannerStatus.STATE_AT_TARGET == 8
        assert PlannerStatus.TERM_NONE == 0
        assert PlannerStatus.TERM_STOPPING_DISTANCE == 1
        assert PlannerStatus.TERM_TIME_TO_COLLISION == 2
        assert PlannerStatus.TERM_CLEARANCE == 3
        assert PlannerStatus.TERM_CURVATURE == 4
        assert PlannerStatus.TERM_YIELD == 5
        assert PlannerStatus.TERM_SEEN_FLOOR == 6
        assert PlannerStatus.TERM_TARGET == 7
        assert PlannerStatus.TERM_PASSAGE == 8

    def test_experimental_doc(self):
        assert "Experimental" in PlannerStatus.__doc__


# ── ControllerStatus ──────────────────────────────────────────────

_CONTROLLER_GOLDEN_FIELDS = dict(
    stops=14,
    slowdowns=27,
    waits=5,
    blocks=2,
    mode=2,
    state=5,
    owner=1,
    robot_mode=4,
    verdict=3,
    speed_cap_term=6,
    speed_cap=0.375,
    free_distance=1.25,
    cross_track_error=-0.0625,
    goal_distance=8.5,
    target_bearing=-0.25,
)

_CONTROLLER_UNSET_FIELDS = dict(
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
    speed_cap=_NAN,
    free_distance=_NAN,
    cross_track_error=_NAN,
    goal_distance=_NAN,
    target_bearing=_NAN,
)

_CONTROLLER_GOLDEN_TWISTS = dict(
    requested=((0.75, 0.125, 0.0), (0.0, 0.0, 0.25)),
    sent=((0.375, 0.0625, 0.0), (0.0, 0.0, 0.125)),
    measured=((0.5, -0.03125, 0.015625), (-0.25, 0.5, 0.1875)),
)

_CONTROLLER_REASON = dict(
    code=80,
    subject=1,
    motion=2,
    side=3,
    label="person",
    subject_id=17,
    position=(1.5, 0.25, 0.0),
    distance=1.75,
    along=1.5,
    time_in=1.25,
    time_out=3.5,
    eta=2.25,
    value=0.875,
    limit=0.625,
)


def _twist_values(twist):
    return (_xyz(twist.linear), _xyz(twist.angular))


def _controller_golden(header):
    return ControllerStatus(
        header=header,
        reset_stamp=Time(*_GOLDEN_RESET),
        reason=_make_reason(**_CONTROLLER_REASON),
        **{
            name: Twist(linear=Vector3(*linear), angular=Vector3(*angular))
            for name, (linear, angular) in _CONTROLLER_GOLDEN_TWISTS.items()
        },
        **_CONTROLLER_GOLDEN_FIELDS,
    )


def _assert_controller_golden_body(msg):
    assert _stamp(msg.reset_stamp) == _GOLDEN_RESET
    for name, value in _CONTROLLER_GOLDEN_FIELDS.items():
        assert getattr(msg, name) == value, name
    for name, value in _CONTROLLER_GOLDEN_TWISTS.items():
        assert _twist_values(getattr(msg, name)) == value, name
    _assert_reason(msg.reason, **_CONTROLLER_REASON)


def _assert_controller_unset_body(msg):
    assert _stamp(msg.reset_stamp) == (0, 0)
    for name, value in _CONTROLLER_UNSET_FIELDS.items():
        assert _equal(getattr(msg, name), value), name
    for name in _CONTROLLER_GOLDEN_TWISTS:
        assert _equal(_twist_values(getattr(msg, name)), (_NAN_XYZ, _NAN_XYZ)), name
    _assert_reason(msg.reason)


class TestControllerStatus:
    def test_from_golden(self):
        msg = ControllerStatus.from_cdr(_read_golden("ControllerStatus"))
        assert _stamp(msg.stamp) == (_GOLDEN_HEADER["sec"], _GOLDEN_HEADER["nanosec"])
        assert msg.frame_id == "base"
        _assert_controller_golden_body(msg)

    def test_build_matches_golden(self):
        golden = _read_golden("ControllerStatus")
        header = Header(
            stamp=Time(sec=_GOLDEN_HEADER["sec"], nanosec=_GOLDEN_HEADER["nanosec"]),
            frame_id="base",
        )
        msg = _controller_golden(header)
        assert msg.to_bytes() == golden
        assert msg.cdr_size == len(golden)

    def test_from_empty_golden(self):
        msg = ControllerStatus.from_cdr(_read_golden("ControllerStatus_empty"))
        _assert_empty_header(msg)
        _assert_controller_unset_body(msg)

    def test_defaults_match_empty_golden(self):
        msg = ControllerStatus(header=Header())
        _assert_controller_unset_body(msg)
        assert msg.to_bytes() == _read_golden("ControllerStatus_empty")

    def test_defaults(self, sample_header):
        msg = ControllerStatus(header=sample_header)
        _assert_controller_unset_body(msg)
        _assert_controller_unset_body(ControllerStatus.from_cdr(msg.to_bytes()))

    @pytest.mark.parametrize("length", range(17))
    def test_round_trip_frame_id_lengths(self, length):
        frame_id = "abcdefghijklmnopq"[:length]
        header = Header(stamp=Time(sec=7, nanosec=9), frame_id=frame_id)
        restored = ControllerStatus.from_cdr(_controller_golden(header).to_bytes())
        assert restored.frame_id == frame_id
        assert _stamp(restored.stamp) == (7, 9)
        _assert_controller_golden_body(restored)

    @pytest.mark.parametrize("length", range(9))
    def test_round_trip_reason_label_lengths(self, length):
        reason = dict(_CONTROLLER_REASON, label="abcdefgh"[:length])
        msg = ControllerStatus(header=_golden_header(), reason=_make_reason(**reason))
        _assert_reason(ControllerStatus.from_cdr(msg.to_bytes()).reason, **reason)

    def test_decoded_members_build_the_same_message(self):
        golden = _read_golden("ControllerStatus")
        decoded = ControllerStatus.from_cdr(golden)
        rebuilt = ControllerStatus(
            header=Header(stamp=decoded.stamp, frame_id=decoded.frame_id),
            reset_stamp=decoded.reset_stamp,
            requested=decoded.requested,
            sent=decoded.sent,
            measured=decoded.measured,
            reason=decoded.reason,
            **_CONTROLLER_GOLDEN_FIELDS,
        )
        assert rebuilt.to_bytes() == golden

    def test_truncated_buffer_rejected(self):
        truncated = _read_golden("ControllerStatus")[:-1]
        with pytest.raises(ValueError):
            ControllerStatus.from_cdr(truncated)

    def test_truncated_empty_buffer_rejected(self):
        truncated = _read_golden("ControllerStatus_empty")[:-1]
        with pytest.raises(ValueError):
            ControllerStatus.from_cdr(truncated)

    def test_constants(self):
        assert ControllerStatus.MODE_UNKNOWN == 0
        assert ControllerStatus.MODE_WATCH == 1
        assert ControllerStatus.MODE_DRIVE == 2
        assert ControllerStatus.MODE_PREVIEW == 3
        assert ControllerStatus.STATE_UNKNOWN == 0
        assert ControllerStatus.STATE_IDLE == 1
        assert ControllerStatus.STATE_FOLLOWING == 2
        assert ControllerStatus.STATE_YIELDING == 3
        assert ControllerStatus.STATE_BLOCKED == 4
        assert ControllerStatus.STATE_ARRIVED == 5
        assert ControllerStatus.STATE_PAUSED == 6
        assert ControllerStatus.STATE_HOLDING == 7
        assert ControllerStatus.STATE_AT_PASSAGE == 8
        assert ControllerStatus.OWNER_NONE == 0
        assert ControllerStatus.OWNER_NAVIGATION == 1
        assert ControllerStatus.OWNER_FOLLOW == 2
        assert ControllerStatus.OWNER_TELEOP == 3
        assert ControllerStatus.OWNER_OPERATOR_STOP == 4
        assert ControllerStatus.ROBOT_MODE_UNKNOWN == 0
        assert ControllerStatus.ROBOT_MODE_MANUAL == 1
        assert ControllerStatus.ROBOT_MODE_AUTO == 2
        assert ControllerStatus.ROBOT_MODE_HOLD == 3
        assert ControllerStatus.ROBOT_MODE_ESTOP == 4
        assert ControllerStatus.VERDICT_UNKNOWN == 0
        assert ControllerStatus.VERDICT_ADMIT == 1
        assert ControllerStatus.VERDICT_SLOWED == 2
        assert ControllerStatus.VERDICT_STOPPED == 3
        assert ControllerStatus.TERM_NONE == 0
        assert ControllerStatus.TERM_ROBOT_LIMIT == 1
        assert ControllerStatus.TERM_PLANNER == 2
        assert ControllerStatus.TERM_CURVATURE == 3
        assert ControllerStatus.TERM_CLEARANCE == 4
        assert ControllerStatus.TERM_APPROACH == 5
        assert ControllerStatus.TERM_GUARD == 6
        assert ControllerStatus.TERM_TARGET == 7
        assert ControllerStatus.TERM_SEEN_FLOOR == 8
        assert ControllerStatus.TERM_PASSAGE == 9

    def test_experimental_doc(self):
        assert "Experimental" in ControllerStatus.__doc__


# ── ObstacleTrack / ObstacleTrackArray ────────────────────────────

_TRACK_UNSET = dict(
    id=0,
    camera_track_id=0,
    state=0,
    sources=0,
    dynamic=False,
    label="",
    confidence=_NAN,
    position=_NAN_XYZ,
    velocity=_NAN_XYZ,
    position_covariance=[_NAN] * 4,
    velocity_covariance=[_NAN] * 4,
    radius=_NAN,
    expected_radius=_NAN,
    length=_NAN,
    width=_NAN,
    heading=_NAN,
    height=_NAN,
    points=0,
    age=_NAN,
    unseen=_NAN,
    prediction_step=0.0,
    prediction=[],
    prediction_sigma=[],
)

_TRACK_PERSON = dict(
    id=17,
    camera_track_id=42,
    state=2,
    sources=3,
    dynamic=True,
    label="person",
    confidence=0.875,
    position=(2.5, -1.25, 0.0),
    velocity=(0.5, 0.25, 0.0),
    position_covariance=[0.5, 0.125, 0.125, 0.25],
    velocity_covariance=[1.0, -0.0625, -0.0625, 2.0],
    radius=0.375,
    expected_radius=0.25,
    length=0.625,
    width=0.3125,
    heading=-2.5,
    height=1.75,
    points=57,
    age=12.5,
    unseen=0.0,
    prediction_step=0.5,
    prediction=[(2.75, -1.125, 0.0), (3.0, -1.0, 0.0), (3.25, -0.875, 0.0)],
    prediction_sigma=[0.125, 0.25, 0.5],
)

_TRACK_FORKLIFT = dict(
    id=23,
    camera_track_id=0,
    state=3,
    sources=1,
    dynamic=True,
    label="forklift",
    confidence=0.5,
    position=(5.5, -2.0, 0.0),
    velocity=(-1.5, 0.0, 0.0),
    position_covariance=[0.25, 0.0, 0.0, 0.25],
    velocity_covariance=[0.5, 0.0, 0.0, 0.5],
    radius=1.25,
    expected_radius=1.5,
    length=2.0,
    width=1.125,
    heading=3.0,
    height=2.25,
    points=0,
    age=3.5,
    unseen=0.75,
    prediction_step=1.0,
    prediction=[(4.0, -2.0, 0.0)],
    prediction_sigma=[0.75],
)

_TRACK_UNLABELLED = dict(
    id=24,
    state=1,
    sources=4,
    position=(-1.0, 0.5, 0.0),
    radius=0.125,
    points=3,
    age=0.25,
    unseen=0.0,
)

_GOLDEN_TRACKS = [_TRACK_PERSON, _TRACK_FORKLIFT, _TRACK_UNLABELLED]

# Offset of `dynamic` in an encoded ObstacleTrack: the 4-byte CDR header,
# two uint32 and two uint8.
_TRACK_DYNAMIC_OFFSET = 14


def _make_track(**fields):
    kwargs = dict(fields)
    if "position" in kwargs:
        kwargs["position"] = Point(*kwargs["position"])
    if "velocity" in kwargs:
        kwargs["velocity"] = Vector3(*kwargs["velocity"])
    if "prediction" in kwargs:
        kwargs["prediction"] = [Point(*p) for p in kwargs["prediction"]]
    return ObstacleTrack(**kwargs)


def _assert_track(track, **fields):
    """Check every field of `track`; fields not named are expected unset."""
    for name, expected in {**_TRACK_UNSET, **fields}.items():
        actual = getattr(track, name)
        if name in ("position", "velocity"):
            actual = _xyz(actual)
        elif name == "prediction":
            actual = [_xyz(p) for p in actual]
        assert _equal(actual, expected), name


class TestObstacleTrack:
    def test_from_golden(self):
        track = ObstacleTrack.from_cdr(_read_golden("ObstacleTrack"))
        _assert_track(track, **_TRACK_PERSON)
        assert track.dynamic is True

    def test_build_matches_golden(self):
        golden = _read_golden("ObstacleTrack")
        track = _make_track(**_TRACK_PERSON)
        assert track.to_bytes() == golden
        assert track.cdr_size == len(golden)

    def test_from_empty_golden(self):
        _assert_track(ObstacleTrack.from_cdr(_read_golden("ObstacleTrack_empty")))

    def test_defaults_match_empty_golden(self):
        track = ObstacleTrack()
        _assert_track(track)
        assert track.to_bytes() == _read_golden("ObstacleTrack_empty")

    @pytest.mark.parametrize("fields", _GOLDEN_TRACKS, ids=lambda f: f["id"])
    def test_round_trip(self, fields):
        restored = ObstacleTrack.from_cdr(_make_track(**fields).to_bytes())
        _assert_track(restored, **fields)

    @pytest.mark.parametrize("length", range(9))
    def test_round_trip_label_lengths(self, length):
        fields = dict(_TRACK_PERSON, label="abcdefgh"[:length])
        restored = ObstacleTrack.from_cdr(_make_track(**fields).to_bytes())
        _assert_track(restored, **fields)

    @pytest.mark.parametrize("wrap", [bytes, bytearray, memoryview])
    def test_from_cdr_buffer_types(self, wrap):
        track = ObstacleTrack.from_cdr(wrap(_read_golden("ObstacleTrack")))
        _assert_track(track, **_TRACK_PERSON)

    def test_golden_re_encodes_unchanged(self):
        golden = _read_golden("ObstacleTrack")
        assert ObstacleTrack.from_cdr(golden).to_bytes() == golden

    @pytest.mark.parametrize("name", ["position_covariance", "velocity_covariance"])
    @pytest.mark.parametrize("length", [0, 3, 5])
    def test_covariance_length_checked(self, name, length):
        kwargs = {name: [0.0] * length}
        with pytest.raises(ValueError, match=name):
            ObstacleTrack(**kwargs)

    def test_dynamic_other_than_bool_rejected(self):
        golden = bytearray(_read_golden("ObstacleTrack"))
        assert golden[_TRACK_DYNAMIC_OFFSET] == 1
        golden[_TRACK_DYNAMIC_OFFSET] = 2
        invalid = bytes(golden)
        with pytest.raises(ValueError):
            ObstacleTrack.from_cdr(invalid)

    def test_truncated_buffer_rejected(self):
        truncated = _read_golden("ObstacleTrack")[:-1]
        with pytest.raises(ValueError):
            ObstacleTrack.from_cdr(truncated)

    def test_constants(self):
        assert ObstacleTrack.STATE_UNKNOWN == 0
        assert ObstacleTrack.STATE_TENTATIVE == 1
        assert ObstacleTrack.STATE_CONFIRMED == 2
        assert ObstacleTrack.STATE_COASTING == 3
        assert ObstacleTrack.SOURCE_LIDAR == 1
        assert ObstacleTrack.SOURCE_CAMERA == 2
        assert ObstacleTrack.SOURCE_RADAR == 4

    def test_experimental_doc(self):
        assert "Experimental" in ObstacleTrack.__doc__


class TestObstacleTrackArray:
    def test_from_golden(self):
        msg = ObstacleTrackArray.from_cdr(_read_golden("ObstacleTrackArray"))
        _assert_golden_header(msg)
        tracks = msg.tracks
        assert len(tracks) == len(_GOLDEN_TRACKS)
        for track, expected in zip(tracks, _GOLDEN_TRACKS):
            _assert_track(track, **expected)

    def test_build_matches_golden(self):
        golden = _read_golden("ObstacleTrackArray")
        msg = ObstacleTrackArray(
            header=_golden_header(),
            tracks=[_make_track(**t) for t in _GOLDEN_TRACKS],
        )
        assert msg.to_bytes() == golden
        assert msg.cdr_size == len(golden)

    def test_from_empty_golden(self):
        msg = ObstacleTrackArray.from_cdr(_read_golden("ObstacleTrackArray_empty"))
        _assert_empty_header(msg)
        assert msg.tracks == []

    def test_defaults_match_empty_golden(self):
        msg = ObstacleTrackArray(header=Header())
        assert msg.tracks == []
        assert msg.to_bytes() == _read_golden("ObstacleTrackArray_empty")

    @pytest.mark.parametrize("length", range(17))
    def test_round_trip_frame_id_lengths(self, length):
        frame_id = "abcdefghijklmnopq"[:length]
        header = Header(stamp=Time(sec=7, nanosec=9), frame_id=frame_id)
        msg = ObstacleTrackArray(header=header, tracks=[_make_track(**t) for t in _GOLDEN_TRACKS])
        restored = ObstacleTrackArray.from_cdr(msg.to_bytes())
        assert restored.frame_id == frame_id
        assert _stamp(restored.stamp) == (7, 9)
        tracks = restored.tracks
        assert len(tracks) == len(_GOLDEN_TRACKS)
        for track, expected in zip(tracks, _GOLDEN_TRACKS):
            _assert_track(track, **expected)

    def test_decoded_tracks_build_the_same_message(self):
        golden = _read_golden("ObstacleTrackArray")
        decoded = ObstacleTrackArray.from_cdr(golden)
        rebuilt = ObstacleTrackArray(header=_golden_header(), tracks=decoded.tracks)
        assert rebuilt.to_bytes() == golden

    def test_element_matches_standalone_golden(self):
        msg = ObstacleTrackArray.from_cdr(_read_golden("ObstacleTrackArray"))
        assert msg.tracks[0].to_bytes() == _read_golden("ObstacleTrack")

    def test_truncated_buffer_rejected(self):
        truncated = _read_golden("ObstacleTrackArray")[:-1]
        with pytest.raises(ValueError):
            ObstacleTrackArray.from_cdr(truncated)

    def test_experimental_doc(self):
        assert "Experimental" in ObstacleTrackArray.__doc__


# ── Passage / PassageArray ────────────────────────────────────────

_PASSAGE_UNSET = dict(
    id=0,
    kind=0,
    state=0,
    sources=0,
    opens=0,
    label="",
    confidence=_NAN,
    start=_NAN_XYZ,
    end=_NAN_XYZ,
    clear_width=_NAN,
    swing=_NAN,
    angle=_NAN,
    unseen=_NAN,
    since_change=_NAN,
)

_PASSAGE_DOOR = dict(
    id=3,
    kind=2,
    state=5,
    sources=67,
    opens=4,
    label="door",
    confidence=0.875,
    start=(4.0, 1.5, 0.0),
    end=(4.0, 2.375, 0.0),
    clear_width=0.375,
    swing=1.5,
    angle=0.5,
    unseen=0.25,
    since_change=12.5,
)

_PASSAGE_BARRIER = dict(
    id=4,
    kind=6,
    state=2,
    sources=136,
    opens=1,
    label="barrier",
    confidence=1.0,
    start=(-2.0, 6.0, 0.125),
    end=(1.0, 6.5, 0.25),
    clear_width=1.25,
    swing=0.0,
    angle=-0.75,
    unseen=0.0625,
    since_change=1.75,
)

_PASSAGE_BARE = dict(id=5)

_GOLDEN_PASSAGES = [_PASSAGE_DOOR, _PASSAGE_BARRIER, _PASSAGE_BARE]
_GOLDEN_PASSAGE_SOURCE = "costmap"


def _make_passage(**fields):
    kwargs = dict(fields)
    for name in ("start", "end"):
        if name in kwargs:
            kwargs[name] = Point(*kwargs[name])
    return Passage(**kwargs)


def _assert_passage(passage, **fields):
    """Check every field of `passage`; fields not named are expected unset."""
    for name, expected in {**_PASSAGE_UNSET, **fields}.items():
        actual = getattr(passage, name)
        if name in ("start", "end"):
            actual = _xyz(actual)
        assert _equal(actual, expected), name


def _assert_golden_passages(passages):
    assert len(passages) == len(_GOLDEN_PASSAGES)
    for passage, expected in zip(passages, _GOLDEN_PASSAGES):
        _assert_passage(passage, **expected)


class TestPassage:
    def test_from_golden(self):
        _assert_passage(Passage.from_cdr(_read_golden("Passage")), **_PASSAGE_DOOR)

    def test_build_matches_golden(self):
        golden = _read_golden("Passage")
        passage = _make_passage(**_PASSAGE_DOOR)
        assert passage.to_bytes() == golden
        assert passage.cdr_size == len(golden)

    def test_from_empty_golden(self):
        _assert_passage(Passage.from_cdr(_read_golden("Passage_empty")))

    def test_defaults_match_empty_golden(self):
        passage = Passage()
        _assert_passage(passage)
        assert passage.to_bytes() == _read_golden("Passage_empty")

    @pytest.mark.parametrize("fields", _GOLDEN_PASSAGES, ids=lambda f: f["id"])
    def test_round_trip(self, fields):
        restored = Passage.from_cdr(_make_passage(**fields).to_bytes())
        _assert_passage(restored, **fields)

    @pytest.mark.parametrize("length", range(9))
    def test_round_trip_label_lengths(self, length):
        fields = dict(_PASSAGE_DOOR, label="abcdefgh"[:length])
        restored = Passage.from_cdr(_make_passage(**fields).to_bytes())
        _assert_passage(restored, **fields)

    @pytest.mark.parametrize("wrap", [bytes, bytearray, memoryview])
    def test_from_cdr_buffer_types(self, wrap):
        _assert_passage(Passage.from_cdr(wrap(_read_golden("Passage"))), **_PASSAGE_DOOR)

    def test_golden_re_encodes_unchanged(self):
        golden = _read_golden("Passage")
        assert Passage.from_cdr(golden).to_bytes() == golden

    def test_truncated_buffer_rejected(self):
        truncated = _read_golden("Passage")[:-1]
        with pytest.raises(ValueError):
            Passage.from_cdr(truncated)

    def test_truncated_empty_buffer_rejected(self):
        truncated = _read_golden("Passage_empty")[:-1]
        with pytest.raises(ValueError):
            Passage.from_cdr(truncated)

    def test_constants(self):
        assert Passage.KIND_UNKNOWN == 0
        assert Passage.KIND_OPENING == 1
        assert Passage.KIND_SWING == 2
        assert Passage.KIND_DOUBLE_SWING == 3
        assert Passage.KIND_SLIDING == 4
        assert Passage.KIND_DOUBLE_SLIDING == 5
        assert Passage.KIND_RISING == 6
        assert Passage.KIND_REVOLVING == 7
        assert Passage.STATE_UNKNOWN == 0
        assert Passage.STATE_CLOSED == 1
        assert Passage.STATE_OPENING == 2
        assert Passage.STATE_OPEN == 3
        assert Passage.STATE_CLOSING == 4
        assert Passage.STATE_PARTLY_OPEN == 5
        assert Passage.SOURCE_LIDAR == 1
        assert Passage.SOURCE_CAMERA == 2
        assert Passage.SOURCE_RADAR == 4
        assert Passage.SOURCE_MARKER == 8
        assert Passage.SOURCE_RADIO == 16
        assert Passage.SOURCE_OPERATOR == 32
        assert Passage.SOURCE_MAP == 64
        assert Passage.SOURCE_CONTROLLER == 128
        assert Passage.OPENS_UNKNOWN == 0
        assert Passage.OPENS_ON_APPROACH == 1
        assert Passage.OPENS_ON_REQUEST == 2
        assert Passage.OPENS_BY_PUSH == 3
        assert Passage.OPENS_BY_PERSON == 4
        assert Passage.OPENS_NEVER == 5

    def test_golden_enums_match_constants(self):
        passage = Passage.from_cdr(_read_golden("Passage"))
        assert passage.kind == Passage.KIND_SWING
        assert passage.state == Passage.STATE_PARTLY_OPEN
        assert passage.sources == (
            Passage.SOURCE_LIDAR | Passage.SOURCE_CAMERA | Passage.SOURCE_MAP
        )
        assert passage.opens == Passage.OPENS_BY_PERSON

    def test_experimental_doc(self):
        assert "Experimental" in Passage.__doc__


class TestPassageArray:
    def test_from_golden(self):
        msg = PassageArray.from_cdr(_read_golden("PassageArray"))
        _assert_golden_header(msg)
        assert msg.source == _GOLDEN_PASSAGE_SOURCE
        _assert_golden_passages(msg.passages)

    def test_build_matches_golden(self):
        golden = _read_golden("PassageArray")
        msg = PassageArray(
            header=_golden_header(),
            source=_GOLDEN_PASSAGE_SOURCE,
            passages=[_make_passage(**p) for p in _GOLDEN_PASSAGES],
        )
        assert msg.to_bytes() == golden
        assert msg.cdr_size == len(golden)

    def test_from_empty_golden(self):
        msg = PassageArray.from_cdr(_read_golden("PassageArray_empty"))
        _assert_empty_header(msg)
        assert msg.source == ""
        assert msg.passages == []

    def test_defaults_match_empty_golden(self):
        msg = PassageArray(header=Header())
        assert msg.source == ""
        assert msg.passages == []
        assert msg.to_bytes() == _read_golden("PassageArray_empty")

    @pytest.mark.parametrize("frame_length", range(9))
    @pytest.mark.parametrize("source_length", range(9))
    def test_round_trip_string_lengths(self, frame_length, source_length):
        frame_id = "abcdefgh"[:frame_length]
        source = "ijklmnop"[:source_length]
        header = Header(stamp=Time(sec=7, nanosec=9), frame_id=frame_id)
        msg = PassageArray(
            header=header,
            source=source,
            passages=[_make_passage(**p) for p in _GOLDEN_PASSAGES],
        )
        restored = PassageArray.from_cdr(msg.to_bytes())
        assert restored.frame_id == frame_id
        assert _stamp(restored.stamp) == (7, 9)
        assert restored.source == source
        _assert_golden_passages(restored.passages)

    @pytest.mark.parametrize("wrap", [bytes, bytearray, memoryview])
    def test_from_cdr_buffer_types(self, wrap):
        msg = PassageArray.from_cdr(wrap(_read_golden("PassageArray")))
        assert msg.source == _GOLDEN_PASSAGE_SOURCE
        _assert_golden_passages(msg.passages)

    def test_decoded_passages_build_the_same_message(self):
        golden = _read_golden("PassageArray")
        decoded = PassageArray.from_cdr(golden)
        rebuilt = PassageArray(
            header=_golden_header(), source=decoded.source, passages=decoded.passages
        )
        assert rebuilt.to_bytes() == golden

    def test_element_matches_standalone_golden(self):
        msg = PassageArray.from_cdr(_read_golden("PassageArray"))
        assert msg.passages[0].to_bytes() == _read_golden("Passage")

    def test_bare_element_differs_from_empty_golden_only_in_id(self):
        msg = PassageArray.from_cdr(_read_golden("PassageArray"))
        bare = msg.passages[2].to_bytes()
        empty = _read_golden("Passage_empty")
        assert bare[:4] == empty[:4]
        assert bare[8:] == empty[8:]

    def test_truncated_buffer_rejected(self):
        truncated = _read_golden("PassageArray")[:-1]
        with pytest.raises(ValueError):
            PassageArray.from_cdr(truncated)

    def test_truncated_empty_buffer_rejected(self):
        truncated = _read_golden("PassageArray_empty")[:-1]
        with pytest.raises(ValueError):
            PassageArray.from_cdr(truncated)

    def test_experimental_doc(self):
        assert "Experimental" in PassageArray.__doc__


# ── SurfaceGrid ───────────────────────────────────────────────────

_SURFACE_LABELS = ["floor", "carpet", "grass", "a"]
_SURFACE_COST = [0, 10, 100, 55]
_SURFACE_DATA = bytes([0, 0, 1, 1, 0, 2, 2, 255, 3, 0, 255, 255])


def _surface_info():
    return MapMetaData(
        map_load_time=Time(*_GOLDEN_RESET),
        resolution=0.25,
        width=4,
        height=3,
        origin=Pose(
            position=Point(-0.5, -0.375, 0.0),
            orientation=Quaternion(0.0, 0.0, 0.0, 1.0),
        ),
    )


def _surface_golden(header, data=_SURFACE_DATA):
    return SurfaceGrid(
        header=header,
        info=_surface_info(),
        labels=_SURFACE_LABELS,
        cost=_SURFACE_COST,
        data=data,
    )


def _assert_surface_golden_body(msg):
    info = msg.info
    assert _stamp(info.map_load_time) == _GOLDEN_RESET
    assert info.resolution == 0.25
    assert (info.width, info.height) == (4, 3)
    assert _xyz(info.origin.position) == (-0.5, -0.375, 0.0)
    orientation = info.origin.orientation
    assert (orientation.x, orientation.y, orientation.z, orientation.w) == (0.0, 0.0, 0.0, 1.0)
    assert msg.labels == _SURFACE_LABELS
    assert msg.cost == _SURFACE_COST
    assert msg.data.tobytes() == _SURFACE_DATA


def _assert_surface_unset_body(msg):
    info = msg.info
    assert _stamp(info.map_load_time) == (0, 0)
    assert info.resolution == 0.0
    assert (info.width, info.height) == (0, 0)
    assert _xyz(info.origin.position) == (0.0, 0.0, 0.0)
    orientation = info.origin.orientation
    assert (orientation.x, orientation.y, orientation.z, orientation.w) == (0.0, 0.0, 0.0, 0.0)
    assert msg.labels == []
    assert msg.cost == []
    assert msg.data.tobytes() == b""


class TestSurfaceGrid:
    def test_from_golden(self):
        msg = SurfaceGrid.from_cdr(_read_golden("SurfaceGrid"))
        _assert_golden_header(msg)
        _assert_surface_golden_body(msg)

    def test_build_matches_golden(self):
        golden = _read_golden("SurfaceGrid")
        msg = _surface_golden(_golden_header())
        assert msg.to_bytes() == golden
        assert msg.cdr_size == len(golden)

    def test_from_short_frame_id_golden(self):
        msg = SurfaceGrid.from_cdr(_read_golden("SurfaceGrid_short_frame_id"))
        assert _stamp(msg.stamp) == (_GOLDEN_HEADER["sec"], _GOLDEN_HEADER["nanosec"])
        assert msg.frame_id == "odom"
        _assert_surface_golden_body(msg)

    def test_build_matches_short_frame_id_golden(self):
        header = Header(
            stamp=Time(sec=_GOLDEN_HEADER["sec"], nanosec=_GOLDEN_HEADER["nanosec"]),
            frame_id="odom",
        )
        assert _surface_golden(header).to_bytes() == _read_golden("SurfaceGrid_short_frame_id")

    def test_from_empty_golden(self):
        msg = SurfaceGrid.from_cdr(_read_golden("SurfaceGrid_empty"))
        _assert_empty_header(msg)
        _assert_surface_unset_body(msg)

    def test_defaults_match_empty_golden(self):
        msg = SurfaceGrid(header=Header())
        _assert_surface_unset_body(msg)
        assert msg.to_bytes() == _read_golden("SurfaceGrid_empty")

    @pytest.mark.parametrize("length", range(17))
    def test_round_trip_frame_id_lengths(self, length):
        frame_id = "abcdefghijklmnopq"[:length]
        header = Header(stamp=Time(sec=7, nanosec=9), frame_id=frame_id)
        restored = SurfaceGrid.from_cdr(_surface_golden(header).to_bytes())
        assert restored.frame_id == frame_id
        assert _stamp(restored.stamp) == (7, 9)
        _assert_surface_golden_body(restored)

    @pytest.mark.parametrize(
        "wrap",
        [bytes, bytearray, lambda d: np.frombuffer(d, dtype=np.uint8)],
        ids=["bytes", "bytearray", "ndarray"],
    )
    def test_data_buffer_types(self, wrap):
        msg = _surface_golden(_golden_header(), data=wrap(_SURFACE_DATA))
        assert msg.to_bytes() == _read_golden("SurfaceGrid")

    def test_cost_accepts_bytes(self):
        msg = SurfaceGrid(header=Header(), cost=bytes(_SURFACE_COST))
        assert msg.cost == _SURFACE_COST

    def test_cost_is_a_list_of_int(self):
        cost = SurfaceGrid.from_cdr(_read_golden("SurfaceGrid")).cost
        assert type(cost) is list
        assert all(type(c) is int for c in cost)

    def test_data_reshapes_to_the_grid(self):
        msg = SurfaceGrid.from_cdr(_read_golden("SurfaceGrid"))
        cells = np.frombuffer(msg.data.view(), dtype=np.uint8).reshape(
            msg.info.height, msg.info.width
        )
        assert cells.tolist() == [[0, 0, 1, 1], [0, 2, 2, 255], [3, 0, 255, 255]]
        assert cells[1, 3] == SurfaceGrid.CLASS_UNKNOWN

    def test_data_points_into_input(self):
        cdr = _read_golden("SurfaceGrid")
        msg = SurfaceGrid.from_cdr(cdr)
        try:
            view = memoryview(msg.data)
        except TypeError:
            pytest.skip("buffer protocol unavailable (abi3-py38 build)")
        base = np.frombuffer(cdr, dtype=np.uint8).__array_interface__["data"][0]
        start = np.frombuffer(view, dtype=np.uint8).__array_interface__["data"][0]
        assert base <= start
        assert start + len(view) <= base + len(cdr)

    def test_data_outlives_the_message(self):
        data = SurfaceGrid.from_cdr(_read_golden("SurfaceGrid")).data
        assert len(data) == len(_SURFACE_DATA)
        assert data.tobytes() == _SURFACE_DATA

    def test_truncated_buffer_rejected(self):
        truncated = _read_golden("SurfaceGrid")[:-1]
        with pytest.raises(ValueError):
            SurfaceGrid.from_cdr(truncated)

    def test_constants(self):
        assert SurfaceGrid.COST_FREE == 0
        assert SurfaceGrid.COST_IMPASSABLE == 100
        assert SurfaceGrid.CLASS_UNKNOWN == 255

    def test_experimental_doc(self):
        assert "Experimental" in SurfaceGrid.__doc__


# ── LidarInfo ─────────────────────────────────────────────────────

_LIDAR_GOLDEN_FIELDS = dict(
    family="robosense",
    model="E1R",
    serial="1A2B3C4D5E",
    firmware="1.2.3",
    parameter_names=["return_mode", "fps", "sync"],
    parameter_values=["dual", "10", "gptp"],
    time_sync=3,
    scan_rate=10.0,
    scan_duration=0.09375,
    points=26000,
    columns=0,
    rows=0,
    returns=2,
    range_min=0.25,
    range_max=30.0,
    azimuth_min=-1.0,
    azimuth_max=1.0,
    elevation_min=-0.75,
    elevation_max=0.75,
    azimuth_step=0.5,
    elevation_low=[-0.5, -0.625, -0.75, -0.625, -0.5],
    elevation_high=[0.5, 0.625, 0.75, 0.625, 0.5],
)

_LIDAR_UNSET_FIELDS = dict(
    family="",
    model="",
    serial="",
    firmware="",
    parameter_names=[],
    parameter_values=[],
    time_sync=0,
    scan_rate=_NAN,
    scan_duration=_NAN,
    points=0,
    columns=0,
    rows=0,
    returns=0,
    range_min=_NAN,
    range_max=_NAN,
    azimuth_min=_NAN,
    azimuth_max=_NAN,
    elevation_min=_NAN,
    elevation_max=_NAN,
    azimuth_step=_NAN,
    elevation_low=[],
    elevation_high=[],
)


def _assert_lidar_fields(msg, expected):
    for name, value in expected.items():
        assert _equal(getattr(msg, name), value), name


class TestLidarInfo:
    def test_from_golden(self):
        msg = LidarInfo.from_cdr(_read_golden("LidarInfo"))
        _assert_golden_header(msg)
        _assert_lidar_fields(msg, _LIDAR_GOLDEN_FIELDS)

    def test_build_matches_golden(self):
        golden = _read_golden("LidarInfo")
        msg = LidarInfo(header=_golden_header(), **_LIDAR_GOLDEN_FIELDS)
        assert msg.to_bytes() == golden
        assert msg.cdr_size == len(golden)

    def test_from_empty_golden(self):
        msg = LidarInfo.from_cdr(_read_golden("LidarInfo_empty"))
        _assert_empty_header(msg)
        _assert_lidar_fields(msg, _LIDAR_UNSET_FIELDS)

    def test_defaults_match_empty_golden(self):
        msg = LidarInfo(header=Header())
        _assert_lidar_fields(msg, _LIDAR_UNSET_FIELDS)
        assert msg.to_bytes() == _read_golden("LidarInfo_empty")

    @pytest.mark.parametrize("length", range(17))
    def test_round_trip_frame_id_lengths(self, length):
        frame_id = "abcdefghijklmnopq"[:length]
        header = Header(stamp=Time(sec=7, nanosec=9), frame_id=frame_id)
        msg = LidarInfo(header=header, **_LIDAR_GOLDEN_FIELDS)
        restored = LidarInfo.from_cdr(msg.to_bytes())
        assert restored.frame_id == frame_id
        assert _stamp(restored.stamp) == (7, 9)
        _assert_lidar_fields(restored, _LIDAR_GOLDEN_FIELDS)

    def test_truncated_buffer_rejected(self):
        truncated = _read_golden("LidarInfo")[:-1]
        with pytest.raises(ValueError):
            LidarInfo.from_cdr(truncated)

    def test_constants(self):
        assert LidarInfo.TIME_SYNC_UNKNOWN == 0
        assert LidarInfo.TIME_SYNC_NONE == 1
        assert LidarInfo.TIME_SYNC_PTP == 2
        assert LidarInfo.TIME_SYNC_GPTP == 3

    def test_experimental_doc(self):
        assert "Experimental" in LidarInfo.__doc__
