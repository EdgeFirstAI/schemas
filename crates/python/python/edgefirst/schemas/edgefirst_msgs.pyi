# SPDX-License-Identifier: Apache-2.0
# Copyright © 2026 Au-Zone Technologies. All Rights Reserved.

"""Type stubs for ``edgefirst.schemas.edgefirst_msgs``."""

from __future__ import annotations

from typing import ClassVar, List, Optional, Sequence

from . import BorrowedBuf, BufferLike
from .builtin_interfaces import Duration, Time
from .std_msgs import Header
from .geometry_msgs import Point, Twist, Vector3
from .nav_msgs import MapMetaData

__all__ = [
    "Box",
    "CameraFrame",
    "ControllerStatus",
    "CostmapStatus",
    "Date",
    "Detect",
    "DetectBox",
    "LidarInfo",
    "LocalTime",
    "Mask",
    "MaskBox",
    "Model",
    "ModelInfo",
    "ObstacleTrack",
    "ObstacleTrackArray",
    "Passage",
    "PassageArray",
    "PlannerStatus",
    "RadarCube",
    "RadarInfo",
    "Reason",
    "SurfaceGrid",
    "Target",
    "Tensor",
    "TensorPlane",
    "TensorStamped",
    "Track",
    "Vibration",
]


class Date:
    """``edgefirst_msgs.Date`` — calendar date (year/month/day) used by
    ``LocalTime``. CdrFixed (4-byte payload).
    """

    def __init__(self, year: int = 1970, month: int = 1, day: int = 1) -> None: ...

    @property
    def year(self) -> int: ...
    @property
    def month(self) -> int: ...
    @property
    def day(self) -> int: ...

    def to_bytes(self) -> bytes: ...
    @classmethod
    def from_cdr(cls, buf: BufferLike) -> Date: ...
    def __repr__(self) -> str: ...


class Mask:
    """``edgefirst_msgs.Mask`` — segmentation mask (H × W × L bytes).

    ``encoding`` is ``""`` for raw uint8 or ``"zstd"`` for zstd-compressed
    payloads. ``mask`` exposes the bytes via :class:`BorrowedBuf` for
    zero-copy numpy access::

        arr = np.frombuffer(mask.mask, dtype=np.uint8).reshape(L, H, W)

    On ``abi3-py38`` use ``mask.mask.view()`` instead of ``np.frombuffer``.
    """

    def __init__(
        self,
        height: int,
        width: int,
        length: int,
        encoding: str,
        mask: BufferLike,
        boxed: bool = False,
    ) -> None: ...

    @property
    def height(self) -> int: ...
    @property
    def width(self) -> int: ...
    @property
    def length(self) -> int:
        """Number of channels (depth dimension of the mask tensor)."""

    @property
    def encoding(self) -> str: ...
    @property
    def boxed(self) -> bool: ...
    @property
    def cdr_size(self) -> int: ...

    @property
    def mask(self) -> BorrowedBuf:
        """Zero-copy view of the mask bytes (H × W × L uint8)."""

    def to_bytes(self) -> bytes: ...
    @classmethod
    def from_cdr(cls, buf: BufferLike) -> Mask: ...
    def __repr__(self) -> str: ...


class RadarCube:
    """``edgefirst_msgs.RadarCube`` — radar tensor with typed metadata
    arrays and an int16 cube payload.

    Bulk-array accessors return :class:`BorrowedBuf`; reinterpret with
    the documented dtype:

    - ``layout``  → bytes               (1 byte per axis index)
    - ``shape``   → ``np.uint16``        (number of bins per axis)
    - ``scales``  → ``np.float32``       (real-world scale per axis)
    - ``cube``    → ``np.int16``         (interleaved I/Q samples)

    Example
    -------
    ::

        cube = RadarCube(
            header=Header(stamp=Time(1, 0), frame_id="radar"),
            timestamp=1234567890123456,
            layout=np.array([6, 1, 5, 2], dtype=np.uint8),
            shape=np.array([2, 128, 12, 128], dtype=np.uint16),
            scales=np.array([1.0, 0.117, 1.0, 0.156], dtype=np.float32),
            cube=np.zeros(2 * 128 * 12 * 128, dtype=np.int16),
            is_complex=True,
        )

        cube_view = np.frombuffer(cube.cube, dtype=np.int16)
        shape    = np.frombuffer(cube.shape, dtype=np.uint16)
        cube_arr = cube_view.reshape(*shape)
    """

    def __init__(
        self,
        header: Header,
        timestamp: int,
        layout: BufferLike,
        shape: BufferLike,
        scales: BufferLike,
        cube: BufferLike,
        is_complex: bool = False,
    ) -> None: ...

    @property
    def stamp(self) -> Time: ...
    @property
    def frame_id(self) -> str: ...
    @property
    def timestamp(self) -> int:
        """Sensor-supplied microsecond timestamp (radar ASIC clock)."""

    @property
    def is_complex(self) -> bool: ...
    @property
    def cdr_size(self) -> int: ...

    @property
    def layout(self) -> BorrowedBuf:
        """Layout codes — uint8 sequence; one entry per axis identifying
        SEQUENCE / RANGE / RX_CHANNEL / DOPPLER (see radarpub docs).
        """

    @property
    def shape(self) -> BorrowedBuf:
        """Shape vector — `np.frombuffer(..., dtype=np.uint16)`."""

    @property
    def scales(self) -> BorrowedBuf:
        """Per-axis scales — `np.frombuffer(..., dtype=np.float32)`."""

    @property
    def cube(self) -> BorrowedBuf:
        """Cube data — `np.frombuffer(..., dtype=np.int16)`."""

    def to_bytes(self) -> bytes: ...
    @classmethod
    def from_cdr(cls, buf: BufferLike) -> RadarCube: ...
    def __repr__(self) -> str: ...


class LocalTime:
    """``edgefirst_msgs.LocalTime`` — calendar time anchor used by the
    EdgeFirst Publisher to align multiple MCAP recordings.

    `time` is the offset from `date` (typically wall-clock time of day).
    `timezone` is the offset from UTC in minutes (e.g. -300 for UTC-5,
    +330 for India Standard Time).
    """

    def __init__(
        self,
        header: Header,
        date: Optional["Date"] = None,
        time: Optional[Time] = None,
        timezone: int = 0,
    ) -> None: ...

    @property
    def stamp(self) -> Time: ...
    @property
    def frame_id(self) -> str: ...
    @property
    def date(self) -> "Date": ...
    @property
    def time(self) -> Time: ...
    @property
    def timezone(self) -> int: ...
    @property
    def cdr_size(self) -> int: ...

    def to_bytes(self) -> bytes: ...
    @classmethod
    def from_cdr(cls, buf: BufferLike) -> LocalTime: ...


class Track:
    """``edgefirst_msgs.Track`` — object-tracking record (no header).

    `id` is empty when the object isn't being tracked. `lifetime` counts
    consecutive frames the track has been seen. `created` is the
    timestamp of the first sighting.
    """

    def __init__(
        self,
        id: str = "",
        lifetime: int = 0,
        created: Optional[Time] = None,
    ) -> None: ...

    @property
    def id(self) -> str: ...
    @property
    def lifetime(self) -> int: ...
    @property
    def created(self) -> Time: ...
    @property
    def cdr_size(self) -> int: ...

    def to_bytes(self) -> bytes: ...
    @classmethod
    def from_cdr(cls, buf: BufferLike) -> Track: ...


class DetectBox:
    """``edgefirst_msgs.DetectBox`` — single bounding box within a
    :class:`Detect` message. Not CDR-serializable on its own.
    """

    def __init__(
        self,
        center_x: float = 0.0,
        center_y: float = 0.0,
        width: float = 0.0,
        height: float = 0.0,
        label: str = "",
        score: float = 0.0,
        distance: float = 0.0,
        speed: float = 0.0,
        track_id: str = "",
        track_lifetime: int = 0,
        track_created: Optional[Time] = None,
    ) -> None: ...

    @property
    def label(self) -> str: ...
    @property
    def score(self) -> float: ...
    @property
    def center_x(self) -> float: ...
    @property
    def center_y(self) -> float: ...
    @property
    def width(self) -> float: ...
    @property
    def height(self) -> float: ...
    @property
    def distance(self) -> float: ...
    @property
    def speed(self) -> float: ...
    @property
    def track_id(self) -> str: ...
    @property
    def track_lifetime(self) -> int: ...
    @property
    def track_created(self) -> Time: ...


# Backwards-compatibility alias for the pre-3.2.0 name. `Box` was renamed
# `DetectBox` when the module became a pyo3 binding (avoids shadowing Rust's
# `std::boxed::Box`); the old name remains a resolvable alias of the same class.
Box = DetectBox


class Detect:
    """``edgefirst_msgs.Detect`` — detection result with header + boxes.

    Carries a sequence of :class:`DetectBox` results plus timing metadata.
    """

    def __init__(
        self,
        header: Header,
        input_timestamp: Optional[Time] = None,
        model_time: Optional[Time] = None,
        output_time: Optional[Time] = None,
        boxes: Optional[Sequence[DetectBox]] = None,
    ) -> None: ...

    @property
    def stamp(self) -> Time: ...
    @property
    def frame_id(self) -> str: ...
    @property
    def input_timestamp(self) -> Time: ...
    @property
    def model_time(self) -> Time: ...
    @property
    def output_time(self) -> Time: ...
    @property
    def boxes(self) -> List[DetectBox]: ...
    @property
    def cdr_size(self) -> int: ...

    def to_bytes(self) -> bytes: ...
    @classmethod
    def from_cdr(cls, buf: BufferLike) -> Detect: ...


class MaskBox:
    """``edgefirst_msgs.MaskBox`` — single segmentation mask entry within
    a :class:`Model` message.
    """

    def __init__(
        self,
        height: int = 0,
        width: int = 0,
        length: int = 0,
        encoding: str = "",
        mask: Optional[bytes] = None,
        boxed: bool = False,
    ) -> None: ...

    @property
    def height(self) -> int: ...
    @property
    def width(self) -> int: ...
    @property
    def length(self) -> int: ...
    @property
    def encoding(self) -> str: ...
    @property
    def mask(self) -> bytes: ...
    @property
    def boxed(self) -> bool: ...


class Model:
    """``edgefirst_msgs.Model`` — full model inference result with boxes
    and segmentation masks.
    """

    def __init__(
        self,
        header: Header,
        input_time: Optional[Duration] = None,
        model_time: Optional[Duration] = None,
        output_time: Optional[Duration] = None,
        decode_time: Optional[Duration] = None,
        boxes: Optional[Sequence[DetectBox]] = None,
        masks: Optional[Sequence[MaskBox]] = None,
    ) -> None: ...

    @property
    def stamp(self) -> Time: ...
    @property
    def frame_id(self) -> str: ...
    @property
    def input_time(self) -> Duration: ...
    @property
    def model_time(self) -> Duration: ...
    @property
    def output_time(self) -> Duration: ...
    @property
    def decode_time(self) -> Duration: ...
    @property
    def boxes(self) -> List[DetectBox]: ...
    @property
    def masks(self) -> List[MaskBox]: ...
    @property
    def cdr_size(self) -> int: ...

    def to_bytes(self) -> bytes: ...
    @classmethod
    def from_cdr(cls, buf: BufferLike) -> Model: ...


class ModelInfo:
    """``edgefirst_msgs.ModelInfo`` — model metadata (name, type, format,
    shape, labels).

    ``input_dtype`` / ``output_dtype`` are EdgeFirst HAL tensor dtype codes,
    named by the ``DTYPE_*`` class attributes (the same names as HAL's
    ``EfDtype`` / ``EF_DTYPE_*``). ``DTYPE_UNKNOWN`` means no HAL dtype
    applies. Pass these constants rather than numbers.

    ``input_type`` / ``output_type`` are deprecated: they carry the older
    ModelInfo-private numbering (RAW=0 ... STRING=12) and are written only
    for older readers. A dtype argument takes precedence over the matching
    type argument; a type argument alone is translated to its dtype.
    Messages recorded before the dtype fields existed decode with
    ``has_dtype_fields == False`` and dtypes translated from the legacy
    fields.

    Example
    -------
    ::

        mi = ModelInfo(
            header=hdr,
            input_dtype=ModelInfo.DTYPE_U8,
            output_dtype=ModelInfo.DTYPE_F32,
        )
    """

    DTYPE_U8: ClassVar[int]
    DTYPE_I8: ClassVar[int]
    DTYPE_U16: ClassVar[int]
    DTYPE_I16: ClassVar[int]
    DTYPE_U32: ClassVar[int]
    DTYPE_I32: ClassVar[int]
    DTYPE_U64: ClassVar[int]
    DTYPE_I64: ClassVar[int]
    DTYPE_F16: ClassVar[int]
    DTYPE_F32: ClassVar[int]
    DTYPE_F64: ClassVar[int]
    DTYPE_UNKNOWN: ClassVar[int]

    def __init__(
        self,
        header: Header,
        input_shape: Optional[Sequence[int]] = None,
        input_type: Optional[int] = None,
        output_shape: Optional[Sequence[int]] = None,
        output_type: Optional[int] = None,
        labels: Optional[Sequence[str]] = None,
        model_type: str = "",
        model_format: str = "",
        model_name: str = "",
        input_dtype: Optional[int] = None,
        output_dtype: Optional[int] = None,
    ) -> None: ...

    @property
    def stamp(self) -> Time: ...
    @property
    def frame_id(self) -> str: ...
    @property
    def input_shape(self) -> List[int]: ...
    @property
    def input_type(self) -> int:
        """Deprecated legacy input element type; use ``input_dtype``."""
        ...
    @property
    def input_dtype(self) -> int:
        """Input HAL dtype code (``ModelInfo.DTYPE_*``)."""
        ...
    @property
    def output_shape(self) -> List[int]: ...
    @property
    def output_type(self) -> int:
        """Deprecated legacy output element type; use ``output_dtype``."""
        ...
    @property
    def output_dtype(self) -> int:
        """Output HAL dtype code (``ModelInfo.DTYPE_*``)."""
        ...
    @property
    def has_dtype_fields(self) -> bool:
        """``False`` for messages encoded before the dtype fields existed."""
        ...
    @property
    def labels(self) -> List[str]: ...
    @property
    def model_type(self) -> str: ...
    @property
    def model_format(self) -> str: ...
    @property
    def model_name(self) -> str: ...
    @property
    def cdr_size(self) -> int: ...

    def to_bytes(self) -> bytes: ...
    @classmethod
    def from_cdr(cls, buf: BufferLike) -> ModelInfo: ...


class RadarInfo:
    """``edgefirst_msgs.RadarInfo`` — radar configuration parameters."""

    def __init__(
        self,
        header: Header,
        center_frequency: str = "",
        frequency_sweep: str = "",
        range_toggle: str = "",
        detection_sensitivity: str = "",
        cube: bool = False,
    ) -> None: ...

    @property
    def stamp(self) -> Time: ...
    @property
    def frame_id(self) -> str: ...
    @property
    def center_frequency(self) -> str: ...
    @property
    def frequency_sweep(self) -> str: ...
    @property
    def range_toggle(self) -> str: ...
    @property
    def detection_sensitivity(self) -> str: ...
    @property
    def cube(self) -> bool: ...
    @property
    def cdr_size(self) -> int: ...

    def to_bytes(self) -> bytes: ...
    @classmethod
    def from_cdr(cls, buf: BufferLike) -> RadarInfo: ...


class Vibration:
    """``edgefirst_msgs.Vibration`` — vibration measurement with frequency band."""

    def __init__(
        self,
        header: Header,
        vibration: Optional[Vector3] = None,
        band_lower_hz: float = 0.0,
        band_upper_hz: float = 0.0,
        measurement_type: int = 0,
        unit: int = 0,
        clipping: Optional[Sequence[int]] = None,
    ) -> None: ...

    @property
    def stamp(self) -> Time: ...
    @property
    def frame_id(self) -> str: ...
    @property
    def vibration(self) -> Vector3: ...
    @property
    def band_lower_hz(self) -> float: ...
    @property
    def band_upper_hz(self) -> float: ...
    @property
    def measurement_type(self) -> int: ...
    @property
    def unit(self) -> int: ...
    @property
    def clipping(self) -> List[int]: ...
    @property
    def cdr_size(self) -> int: ...

    def to_bytes(self) -> bytes: ...
    @classmethod
    def from_cdr(cls, buf: BufferLike) -> Vibration: ...


class Reason:
    """``edgefirst_msgs.Reason`` — why a navigation service is in a state or
    changed its output: a code and the facts that describe it.

    **Experimental:** draft schema for testing the navigation prototype;
    fields, constants and the CDR layout are likely to change, including
    breaking changes, until the schema is finalized.

    Carried inside :class:`CostmapStatus`, :class:`PlannerStatus` and
    :class:`ControllerStatus`, and encodable on its own. ``code`` takes the
    ``CODE_*`` class attributes; ``CODE_NONE`` is no reason and every other
    field is then unset.
    ``subject``, ``motion`` and ``side`` take the ``SUBJECT_*``, ``MOTION_*``
    and ``SIDE_*`` class attributes. Unset text is empty, unset scalars and
    ``position`` are NaN, unset enums and ``subject_id`` are 0.

    ``subject_id`` is the ``id`` of the subject: of an
    :class:`ObstacleTrack` for ``SUBJECT_OBSTACLE``, of a :class:`Target`
    for ``SUBJECT_TARGET`` and of a :class:`Passage` among the costmap's
    passages for ``SUBJECT_PASSAGE``. ``position`` is in the frame of the
    message that carries the reason.
    ``distance`` and ``along`` are in metres; ``time_in``, ``time_out`` and
    ``eta`` are in seconds; ``value`` and ``limit`` are in the unit the code
    names.
    """

    CODE_NONE: ClassVar[int]
    CODE_GOAL_NOT_FINITE: ClassVar[int]
    CODE_GOAL_OUTSIDE_GRID: ClassVar[int]
    CODE_GOAL_OUTSIDE_VIEW: ClassVar[int]
    CODE_GOAL_BLOCKED: ClassVar[int]
    CODE_GOAL_FRAME_UNKNOWN: ClassVar[int]
    CODE_GOAL_BEYOND_GRID: ClassVar[int]
    CODE_AT_STANDOFF: ClassVar[int]
    CODE_PATH_BLOCKED: ClassVar[int]
    CODE_NO_OPENING: ClassVar[int]
    CODE_START_BLOCKED: ClassVar[int]
    CODE_VIEW_OBSTRUCTED: ClassVar[int]
    CODE_UNSEEN_FLOOR: ClassVar[int]
    CODE_NO_GRID: ClassVar[int]
    CODE_GRID_REFUSED: ClassVar[int]
    CODE_COLLISION_PREDICTED: ClassVar[int]
    CODE_PASSAGE_CLOSED: ClassVar[int]
    CODE_NEW_GOAL: ClassVar[int]
    CODE_REROUTED: ClassVar[int]
    CODE_SHORTER_FOUND: ClassVar[int]
    CODE_OPENED: ClassVar[int]
    CODE_CUT_BACK: ClassVar[int]
    CODE_GOAL_CLEARED: ClassVar[int]
    CODE_FRAME_CHANGED: ClassVar[int]
    CODE_OFF_PATH: ClassVar[int]
    CODE_EXTENDED: ClassVar[int]
    CODE_TARGET_SET: ClassVar[int]
    CODE_TARGET_MOVED: ClassVar[int]
    CODE_PASSAGE_OPENED: ClassVar[int]
    CODE_WILL_ENTER: ClassVar[int]
    CODE_IN_CORRIDOR: ClassVar[int]
    CODE_WILL_CLEAR: ClassVar[int]
    CODE_HELD: ClassVar[int]
    CODE_SURFACE_COST: ClassVar[int]
    CODE_YIELD: ClassVar[int]
    CODE_TARGET_HIDDEN: ClassVar[int]
    CODE_TARGET_LOST: ClassVar[int]
    CODE_TARGET_SILENT: ClassVar[int]
    CODE_UNSEEN_AHEAD: ClassVar[int]
    CODE_KEEPING_VIEW: ClassVar[int]
    CODE_PASSAGE_AHEAD: ClassVar[int]
    CODE_OBSTACLE_AHEAD: ClassVar[int]
    CODE_TURN_BLOCKED: ClassVar[int]
    CODE_DYNAMIC_MARGIN: ClassVar[int]
    CODE_UNSEEN_DIRECTION: ClassVar[int]
    CODE_DATA_STALE: ClassVar[int]
    CODE_NO_POSE: ClassVar[int]
    CODE_BAD_COMMAND: ClassVar[int]
    CODE_OPERATOR_STOP: ClassVar[int]
    CODE_WAITING: ClassVar[int]
    CODE_NO_PROGRESS: ClassVar[int]
    CODE_ARRIVED: ClassVar[int]
    CODE_NOT_IN_AUTO: ClassVar[int]
    CODE_SPEED_CAPPED: ClassVar[int]
    CODE_YIELDING: ClassVar[int]
    CODE_TURN_LIMITED: ClassVar[int]
    CODE_HOLDING: ClassVar[int]
    CODE_AT_PASSAGE: ClassVar[int]
    CODE_MANUAL_OVERRIDE: ClassVar[int]
    CODE_PREVIEW: ClassVar[int]
    CODE_MAP_STARTED: ClassVar[int]
    CODE_POSES_STARTED: ClassVar[int]
    CODE_POSES_LOST: ClassVar[int]
    CODE_POSES_RESTARTED: ClassVar[int]
    SUBJECT_NONE: ClassVar[int]
    SUBJECT_OBSTACLE: ClassVar[int]
    SUBJECT_SURFACE: ClassVar[int]
    SUBJECT_VOID: ClassVar[int]
    SUBJECT_UNSEEN: ClassVar[int]
    SUBJECT_HIDDEN: ClassVar[int]
    SUBJECT_GRID_EDGE: ClassVar[int]
    SUBJECT_SENSOR: ClassVar[int]
    SUBJECT_TARGET: ClassVar[int]
    SUBJECT_PASSAGE: ClassVar[int]
    MOTION_UNKNOWN: ClassVar[int]
    MOTION_STATIONARY: ClassVar[int]
    MOTION_TOWARDS: ClassVar[int]
    MOTION_AWAY: ClassVar[int]
    MOTION_CROSSING: ClassVar[int]
    MOTION_ALONG: ClassVar[int]
    MOTION_AGAINST: ClassVar[int]
    SIDE_UNKNOWN: ClassVar[int]
    SIDE_LEFT: ClassVar[int]
    SIDE_RIGHT: ClassVar[int]
    SIDE_AHEAD: ClassVar[int]

    def __init__(
        self,
        code: int = 0,
        subject: int = 0,
        motion: int = 0,
        side: int = 0,
        label: str = "",
        subject_id: int = 0,
        position: Optional[Point] = None,
        distance: float = ...,
        along: float = ...,
        time_in: float = ...,
        time_out: float = ...,
        eta: float = ...,
        value: float = ...,
        limit: float = ...,
    ) -> None:
        """``position`` defaults to a point of NaN; ``distance``, ``along``,
        ``time_in``, ``time_out``, ``eta``, ``value`` and ``limit`` default
        to NaN.
        """

    @property
    def code(self) -> int: ...
    @property
    def subject(self) -> int: ...
    @property
    def motion(self) -> int: ...
    @property
    def side(self) -> int: ...
    @property
    def label(self) -> str: ...
    @property
    def subject_id(self) -> int: ...
    @property
    def position(self) -> Point: ...
    @property
    def distance(self) -> float: ...
    @property
    def along(self) -> float: ...
    @property
    def time_in(self) -> float: ...
    @property
    def time_out(self) -> float: ...
    @property
    def eta(self) -> float: ...
    @property
    def value(self) -> float: ...
    @property
    def limit(self) -> float: ...
    @property
    def cdr_size(self) -> int: ...

    def to_bytes(self) -> bytes: ...
    @classmethod
    def from_cdr(cls, buf: BufferLike) -> Reason: ...


class Target:
    """``edgefirst_msgs.Target`` — something for the robot to go to and stay
    near, at a position a service estimates.

    **Experimental:** draft schema for testing the navigation prototype;
    fields, constants and the CDR layout are likely to change, including
    breaking changes, until the schema is finalized.

    Published on its own and carried inside :class:`PlannerStatus`.
    ``stamp`` is the time the position is for and ``frame_id`` the frame of
    ``position`` and ``velocity``, which are on the floor. ``state`` takes
    the ``STATE_*`` class attributes; ``STATE_NONE`` is no target.
    ``sources`` is a bitmask of the ``SOURCE_*`` class attributes. Unknown
    scalars, positions, velocities and covariances are NaN; an unknown label
    is empty; an unknown ``track_id`` is 0.

    ``velocity`` is in m/s. ``position_covariance`` holds the 2 by 2
    covariance of the position in x and y, row-major, in m². ``radius`` and
    ``standoff`` are in metres; a ``standoff`` of 0 means go to the
    position and NaN leaves the distance to the receiver. ``unseen`` is the
    seconds since the target was last observed. ``track_id`` is the
    ``ObstacleTrack.id`` of the target.
    """

    STATE_NONE: ClassVar[int]
    STATE_OBSERVED: ClassVar[int]
    STATE_PREDICTED: ClassVar[int]
    STATE_LOST: ClassVar[int]
    SOURCE_LIDAR: ClassVar[int]
    SOURCE_CAMERA: ClassVar[int]
    SOURCE_RADAR: ClassVar[int]
    SOURCE_MARKER: ClassVar[int]
    SOURCE_RADIO: ClassVar[int]
    SOURCE_OPERATOR: ClassVar[int]

    def __init__(
        self,
        header: Header,
        id: int = 0,
        state: int = 0,
        sources: int = 0,
        label: str = "",
        confidence: float = ...,
        track_id: int = 0,
        position: Optional[Point] = None,
        velocity: Optional[Vector3] = None,
        position_covariance: Optional[Sequence[float]] = None,
        radius: float = ...,
        standoff: float = ...,
        unseen: float = ...,
    ) -> None:
        """``confidence``, ``radius``, ``standoff`` and ``unseen`` default to
        NaN; ``position`` and ``velocity`` default to NaN in every
        component; ``position_covariance`` defaults to four NaN.

        Raises ``ValueError`` when ``position_covariance`` does not have 4
        elements.
        """

    @property
    def stamp(self) -> Time: ...
    @property
    def frame_id(self) -> str: ...
    @property
    def id(self) -> int: ...
    @property
    def state(self) -> int: ...
    @property
    def sources(self) -> int: ...
    @property
    def label(self) -> str: ...
    @property
    def confidence(self) -> float: ...
    @property
    def track_id(self) -> int: ...
    @property
    def position(self) -> Point: ...
    @property
    def velocity(self) -> Vector3: ...
    @property
    def position_covariance(self) -> List[float]: ...
    @property
    def radius(self) -> float: ...
    @property
    def standoff(self) -> float: ...
    @property
    def unseen(self) -> float: ...
    @property
    def cdr_size(self) -> int: ...

    def to_bytes(self) -> bytes: ...
    @classmethod
    def from_cdr(cls, buf: BufferLike) -> Target: ...


class CostmapStatus:
    """``edgefirst_msgs.CostmapStatus`` — counters and state published by the
    costmap service with each grid.

    **Experimental:** draft schema for testing the navigation prototype;
    fields, constants and the CDR layout are likely to change, including
    breaking changes, until the schema is finalized.

    ``stamp`` is the stamp of the source scan. Counters count from
    ``reset_stamp``. Unknown scalars are NaN; unknown enums are 0.
    ``flags`` is a bitmask of the ``FLAG_*`` class attributes;
    ``pose_source``, ``source_mode`` and the ``*_health`` fields take the
    ``POSE_SOURCE_*``, ``SOURCE_*`` and ``HEALTH_*`` class attributes.
    ``trusted_range`` and ``blind_range`` are in metres. A ``last_change``
    with code ``Reason.CODE_NONE`` is no reason.
    """

    FLAG_POSE_EXTRAPOLATED: ClassVar[int]
    FLAG_SINGLE_SCAN: ClassVar[int]
    FLAG_CLASS_MISS: ClassVar[int]
    FLAG_OBSTRUCTED: ClassVar[int]
    POSE_SOURCE_UNKNOWN: ClassVar[int]
    POSE_SOURCE_ODOMETRY: ClassVar[int]
    POSE_SOURCE_EXTERNAL: ClassVar[int]
    POSE_SOURCE_STATIC: ClassVar[int]
    POSE_SOURCE_NONE: ClassVar[int]
    SOURCE_UNKNOWN: ClassVar[int]
    SOURCE_LIDAR_CAMERA: ClassVar[int]
    SOURCE_LIDAR: ClassVar[int]
    SOURCE_CAMERA: ClassVar[int]
    SOURCE_NONE: ClassVar[int]
    HEALTH_UNKNOWN: ClassVar[int]
    HEALTH_OK: ClassVar[int]
    HEALTH_STALE: ClassVar[int]
    HEALTH_MISSING: ClassVar[int]

    def __init__(
        self,
        header: Header,
        reset_stamp: Optional[Time] = None,
        scans_processed: int = 0,
        scans_skipped: int = 0,
        scans_dropped: int = 0,
        class_misses: int = 0,
        conflicts: int = 0,
        flags: int = 0,
        trusted_range: float = ...,
        pose_source: int = 0,
        source_mode: int = 0,
        lidar_health: int = 0,
        camera_health: int = 0,
        imu_health: int = 0,
        map_stamp: Optional[Time] = None,
        last_change: Optional[Reason] = None,
        last_change_stamp: Optional[Time] = None,
        blind_range: float = ...,
        tracks: int = 0,
    ) -> None:
        """``reset_stamp``, ``map_stamp`` and ``last_change_stamp`` default
        to ``Time(0, 0)``; ``trusted_range`` and ``blind_range`` default to
        NaN; ``last_change`` defaults to ``Reason()``.
        """

    @property
    def stamp(self) -> Time: ...
    @property
    def frame_id(self) -> str: ...
    @property
    def reset_stamp(self) -> Time: ...
    @property
    def scans_processed(self) -> int: ...
    @property
    def scans_skipped(self) -> int: ...
    @property
    def scans_dropped(self) -> int: ...
    @property
    def class_misses(self) -> int: ...
    @property
    def conflicts(self) -> int: ...
    @property
    def flags(self) -> int: ...
    @property
    def trusted_range(self) -> float: ...
    @property
    def pose_source(self) -> int: ...
    @property
    def source_mode(self) -> int: ...
    @property
    def lidar_health(self) -> int: ...
    @property
    def camera_health(self) -> int: ...
    @property
    def imu_health(self) -> int: ...
    @property
    def map_stamp(self) -> Time: ...
    @property
    def last_change(self) -> Reason: ...
    @property
    def last_change_stamp(self) -> Time: ...
    @property
    def blind_range(self) -> float: ...
    @property
    def tracks(self) -> int: ...
    @property
    def cdr_size(self) -> int: ...

    def to_bytes(self) -> bytes: ...
    @classmethod
    def from_cdr(cls, buf: BufferLike) -> CostmapStatus: ...


class PlannerStatus:
    """``edgefirst_msgs.PlannerStatus`` — counters and state published by the
    planner service each planning cycle.

    **Experimental:** draft schema for testing the navigation prototype;
    fields, constants and the CDR layout are likely to change, including
    breaking changes, until the schema is finalized.

    ``stamp`` is the stamp of the scan behind the grid the plan was last
    checked against. Counters count from ``reset_stamp``. Unknown scalars
    are NaN; unknown enums are 0. ``state`` takes the ``STATE_*`` class
    attributes and ``speed_limit_term`` the ``TERM_*`` class attributes.
    ``length`` and ``known_free_length`` are in metres, ``cost`` in metres
    of free floor, ``speed_limit`` in m/s and ``time_to_collision`` in
    seconds. A reason with code ``Reason.CODE_NONE`` is no reason and a
    ``target`` with state ``Target.STATE_NONE`` is no target.
    ``suggested_goal``, the positions of the reasons and the position and
    velocity of ``target`` are in ``frame_id``.
    """

    STATE_UNKNOWN: ClassVar[int]
    STATE_NO_GOAL: ClassVar[int]
    STATE_PLANNING: ClassVar[int]
    STATE_FOLLOWING: ClassVar[int]
    STATE_REPLANNING: ClassVar[int]
    STATE_NO_PATH: ClassVar[int]
    STATE_GOAL_BLOCKED: ClassVar[int]
    STATE_GOAL_REFUSED: ClassVar[int]
    STATE_AT_TARGET: ClassVar[int]
    TERM_NONE: ClassVar[int]
    TERM_STOPPING_DISTANCE: ClassVar[int]
    TERM_TIME_TO_COLLISION: ClassVar[int]
    TERM_CLEARANCE: ClassVar[int]
    TERM_CURVATURE: ClassVar[int]
    TERM_YIELD: ClassVar[int]
    TERM_SEEN_FLOOR: ClassVar[int]
    TERM_TARGET: ClassVar[int]
    TERM_PASSAGE: ClassVar[int]

    def __init__(
        self,
        header: Header,
        reset_stamp: Optional[Time] = None,
        plans: int = 0,
        failed_checks: int = 0,
        inputs_skipped: int = 0,
        known_free_length: float = ...,
        speed_limit: float = ...,
        time_to_collision: float = ...,
        state: int = 0,
        speed_limit_term: int = 0,
        changes: int = 0,
        reroutes: int = 0,
        holds: int = 0,
        length: float = ...,
        cost: float = ...,
        cause: Optional[Reason] = None,
        last_change: Optional[Reason] = None,
        last_change_stamp: Optional[Time] = None,
        advisories: Optional[Sequence[Reason]] = None,
        suggested_goal: Optional[Point] = None,
        target: Optional[Target] = None,
    ) -> None:
        """``reset_stamp`` and ``last_change_stamp`` default to
        ``Time(0, 0)``; ``length``, ``cost``, ``known_free_length``,
        ``speed_limit`` and ``time_to_collision`` default to NaN; ``cause``
        and ``last_change`` default to ``Reason()``; ``advisories`` defaults
        to empty; ``suggested_goal`` defaults to a point of NaN; ``target``
        defaults to ``Target(Header())``.
        """

    @property
    def stamp(self) -> Time: ...
    @property
    def frame_id(self) -> str: ...
    @property
    def reset_stamp(self) -> Time: ...
    @property
    def plans(self) -> int: ...
    @property
    def failed_checks(self) -> int: ...
    @property
    def inputs_skipped(self) -> int: ...
    @property
    def known_free_length(self) -> float: ...
    @property
    def speed_limit(self) -> float: ...
    @property
    def time_to_collision(self) -> float: ...
    @property
    def state(self) -> int: ...
    @property
    def speed_limit_term(self) -> int: ...
    @property
    def changes(self) -> int: ...
    @property
    def reroutes(self) -> int: ...
    @property
    def holds(self) -> int: ...
    @property
    def length(self) -> float: ...
    @property
    def cost(self) -> float: ...
    @property
    def cause(self) -> Reason: ...
    @property
    def last_change(self) -> Reason: ...
    @property
    def last_change_stamp(self) -> Time: ...
    @property
    def advisories(self) -> List[Reason]: ...
    @property
    def suggested_goal(self) -> Point: ...
    @property
    def target(self) -> Target: ...
    @property
    def cdr_size(self) -> int: ...

    def to_bytes(self) -> bytes: ...
    @classmethod
    def from_cdr(cls, buf: BufferLike) -> PlannerStatus: ...


class ControllerStatus:
    """``edgefirst_msgs.ControllerStatus`` — counters and state published by
    the controller service each control cycle.

    **Experimental:** draft schema for testing the navigation prototype;
    fields, constants and the CDR layout are likely to change, including
    breaking changes, until the schema is finalized.

    ``stamp`` is the time of the control cycle and ``frame_id`` the frame of
    the robot's base, in which ``requested``, ``sent`` and ``measured`` are
    expressed. Counters count from ``reset_stamp``. Unknown scalars and
    twists are NaN; unknown enums are 0. ``mode``, ``state``, ``owner``,
    ``robot_mode``, ``verdict`` and ``speed_cap_term`` take the ``MODE_*``,
    ``STATE_*``, ``OWNER_*``, ``ROBOT_MODE_*``, ``VERDICT_*`` and ``TERM_*``
    class attributes. ``speed_cap`` is in m/s; ``free_distance``,
    ``cross_track_error`` and ``goal_distance`` are in metres.
    ``target_bearing`` is the bearing in radians of the target's position
    from the way the base faces, positive to the left. A ``reason`` with
    code ``Reason.CODE_NONE`` is no reason.
    """

    MODE_UNKNOWN: ClassVar[int]
    MODE_WATCH: ClassVar[int]
    MODE_DRIVE: ClassVar[int]
    MODE_PREVIEW: ClassVar[int]
    STATE_UNKNOWN: ClassVar[int]
    STATE_IDLE: ClassVar[int]
    STATE_FOLLOWING: ClassVar[int]
    STATE_YIELDING: ClassVar[int]
    STATE_BLOCKED: ClassVar[int]
    STATE_ARRIVED: ClassVar[int]
    STATE_PAUSED: ClassVar[int]
    STATE_HOLDING: ClassVar[int]
    STATE_AT_PASSAGE: ClassVar[int]
    OWNER_NONE: ClassVar[int]
    OWNER_NAVIGATION: ClassVar[int]
    OWNER_FOLLOW: ClassVar[int]
    OWNER_TELEOP: ClassVar[int]
    OWNER_OPERATOR_STOP: ClassVar[int]
    ROBOT_MODE_UNKNOWN: ClassVar[int]
    ROBOT_MODE_MANUAL: ClassVar[int]
    ROBOT_MODE_AUTO: ClassVar[int]
    ROBOT_MODE_HOLD: ClassVar[int]
    ROBOT_MODE_ESTOP: ClassVar[int]
    VERDICT_UNKNOWN: ClassVar[int]
    VERDICT_ADMIT: ClassVar[int]
    VERDICT_SLOWED: ClassVar[int]
    VERDICT_STOPPED: ClassVar[int]
    TERM_NONE: ClassVar[int]
    TERM_ROBOT_LIMIT: ClassVar[int]
    TERM_PLANNER: ClassVar[int]
    TERM_CURVATURE: ClassVar[int]
    TERM_CLEARANCE: ClassVar[int]
    TERM_APPROACH: ClassVar[int]
    TERM_GUARD: ClassVar[int]
    TERM_TARGET: ClassVar[int]
    TERM_SEEN_FLOOR: ClassVar[int]
    TERM_PASSAGE: ClassVar[int]

    def __init__(
        self,
        header: Header,
        reset_stamp: Optional[Time] = None,
        stops: int = 0,
        slowdowns: int = 0,
        waits: int = 0,
        blocks: int = 0,
        mode: int = 0,
        state: int = 0,
        owner: int = 0,
        robot_mode: int = 0,
        verdict: int = 0,
        speed_cap_term: int = 0,
        speed_cap: float = ...,
        free_distance: float = ...,
        cross_track_error: float = ...,
        goal_distance: float = ...,
        target_bearing: float = ...,
        requested: Optional[Twist] = None,
        sent: Optional[Twist] = None,
        measured: Optional[Twist] = None,
        reason: Optional[Reason] = None,
    ) -> None:
        """``reset_stamp`` defaults to ``Time(0, 0)``; ``speed_cap``,
        ``free_distance``, ``cross_track_error``, ``goal_distance`` and
        ``target_bearing`` default to NaN; ``requested``, ``sent`` and ``measured`` default to
        NaN in every component; ``reason`` defaults to ``Reason()``.
        """

    @property
    def stamp(self) -> Time: ...
    @property
    def frame_id(self) -> str: ...
    @property
    def reset_stamp(self) -> Time: ...
    @property
    def stops(self) -> int: ...
    @property
    def slowdowns(self) -> int: ...
    @property
    def waits(self) -> int: ...
    @property
    def blocks(self) -> int: ...
    @property
    def mode(self) -> int: ...
    @property
    def state(self) -> int: ...
    @property
    def owner(self) -> int: ...
    @property
    def robot_mode(self) -> int: ...
    @property
    def verdict(self) -> int: ...
    @property
    def speed_cap_term(self) -> int: ...
    @property
    def speed_cap(self) -> float: ...
    @property
    def free_distance(self) -> float: ...
    @property
    def cross_track_error(self) -> float: ...
    @property
    def goal_distance(self) -> float: ...
    @property
    def target_bearing(self) -> float: ...
    @property
    def requested(self) -> Twist: ...
    @property
    def sent(self) -> Twist: ...
    @property
    def measured(self) -> Twist: ...
    @property
    def reason(self) -> Reason: ...
    @property
    def cdr_size(self) -> int: ...

    def to_bytes(self) -> bytes: ...
    @classmethod
    def from_cdr(cls, buf: BufferLike) -> ControllerStatus: ...


class ObstacleTrack:
    """``edgefirst_msgs.ObstacleTrack`` — one object on the floor followed
    from scan to scan.

    **Experimental:** draft schema for testing the navigation prototype;
    fields, constants and the CDR layout are likely to change, including
    breaking changes, until the schema is finalized.

    Carried inside :class:`ObstacleTrackArray`, and encodable on its own.
    ``state`` takes the ``STATE_*`` class attributes and ``sources`` is a
    bitmask of the ``SOURCE_*`` class attributes. Unknown scalars, positions,
    velocities and covariances are NaN; unknown enums are 0; an unknown
    label is empty.

    ``position``, ``velocity`` and ``prediction`` are on the floor in the
    frame of the array that carries the track. ``velocity`` is in m/s.
    ``position_covariance`` and ``velocity_covariance`` hold the 2 by 2
    covariance in x and y, row-major, in m² and (m/s)². ``radius``,
    ``expected_radius``, ``length``, ``width`` and ``height`` are in metres.
    ``length`` and ``width`` are the box on the floor that holds the object,
    centred on ``position`` and within the circle of ``radius``: ``length``
    along ``heading`` and ``width`` across it. ``heading`` is in radians
    about z from the frame's x axis towards its y axis. ``age``, ``unseen``
    and ``prediction_step`` are in seconds. ``prediction`` holds the
    positions after 1, 2, 3 … steps of ``prediction_step`` and
    ``prediction_sigma`` the standard deviation in metres of each.
    """

    STATE_UNKNOWN: ClassVar[int]
    STATE_TENTATIVE: ClassVar[int]
    STATE_CONFIRMED: ClassVar[int]
    STATE_COASTING: ClassVar[int]
    SOURCE_LIDAR: ClassVar[int]
    SOURCE_CAMERA: ClassVar[int]
    SOURCE_RADAR: ClassVar[int]

    def __init__(
        self,
        id: int = 0,
        camera_track_id: int = 0,
        state: int = 0,
        sources: int = 0,
        dynamic: bool = False,
        label: str = "",
        confidence: float = ...,
        position: Optional[Point] = None,
        velocity: Optional[Vector3] = None,
        position_covariance: Optional[Sequence[float]] = None,
        velocity_covariance: Optional[Sequence[float]] = None,
        radius: float = ...,
        expected_radius: float = ...,
        length: float = ...,
        width: float = ...,
        heading: float = ...,
        height: float = ...,
        points: int = 0,
        age: float = ...,
        unseen: float = ...,
        prediction_step: float = 0.0,
        prediction: Optional[Sequence[Point]] = None,
        prediction_sigma: Optional[Sequence[float]] = None,
    ) -> None:
        """``confidence``, ``radius``, ``expected_radius``, ``length``,
        ``width``, ``heading``, ``height``, ``age`` and ``unseen`` default
        to NaN; ``position`` and ``velocity`` default to NaN in every
        component; the covariances default to four NaN; ``prediction`` and
        ``prediction_sigma`` default to empty.

        Raises ``ValueError`` when a covariance does not have 4 elements.
        """

    @property
    def id(self) -> int: ...
    @property
    def camera_track_id(self) -> int: ...
    @property
    def state(self) -> int: ...
    @property
    def sources(self) -> int: ...
    @property
    def dynamic(self) -> bool: ...
    @property
    def label(self) -> str: ...
    @property
    def confidence(self) -> float: ...
    @property
    def position(self) -> Point: ...
    @property
    def velocity(self) -> Vector3: ...
    @property
    def position_covariance(self) -> List[float]: ...
    @property
    def velocity_covariance(self) -> List[float]: ...
    @property
    def radius(self) -> float: ...
    @property
    def expected_radius(self) -> float: ...
    @property
    def length(self) -> float: ...
    @property
    def width(self) -> float: ...
    @property
    def heading(self) -> float: ...
    @property
    def height(self) -> float: ...
    @property
    def points(self) -> int: ...
    @property
    def age(self) -> float: ...
    @property
    def unseen(self) -> float: ...
    @property
    def prediction_step(self) -> float: ...
    @property
    def prediction(self) -> List[Point]: ...
    @property
    def prediction_sigma(self) -> List[float]: ...
    @property
    def cdr_size(self) -> int: ...

    def to_bytes(self) -> bytes: ...
    @classmethod
    def from_cdr(cls, buf: BufferLike) -> ObstacleTrack: ...


class ObstacleTrackArray:
    """``edgefirst_msgs.ObstacleTrackArray`` — the tracks of one scan,
    published by the costmap service before the grid of that scan.

    **Experimental:** draft schema for testing the navigation prototype;
    fields, constants and the CDR layout are likely to change, including
    breaking changes, until the schema is finalized.

    ``stamp`` is the stamp of the source scan and ``frame_id`` the frame the
    tracks are expressed in.
    """

    def __init__(
        self,
        header: Header,
        tracks: Optional[Sequence[ObstacleTrack]] = None,
    ) -> None: ...

    @property
    def stamp(self) -> Time: ...
    @property
    def frame_id(self) -> str: ...
    @property
    def tracks(self) -> List[ObstacleTrack]: ...
    @property
    def cdr_size(self) -> int: ...

    def to_bytes(self) -> bytes: ...
    @classmethod
    def from_cdr(cls, buf: BufferLike) -> ObstacleTrackArray: ...


class Passage:
    """``edgefirst_msgs.Passage`` — a way through that can be open or
    closed: a door, a gate, a lift door or a barrier.

    **Experimental:** draft schema for testing the navigation prototype;
    fields, constants and the CDR layout are likely to change, including
    breaking changes, until the schema is finalized.

    Carried inside :class:`PassageArray`, and encodable on its own.
    ``kind``, ``state`` and ``opens`` take the ``KIND_*``, ``STATE_*`` and
    ``OPENS_*`` class attributes and ``sources`` is a bitmask of the
    ``SOURCE_*`` class attributes. Unknown scalars and positions are NaN;
    unknown enums are 0; an unknown label is empty.

    ``start`` and ``end`` are the ends of the opening on the floor, in the
    frame of the array that carries the passage. ``clear_width`` is the
    width in metres open now. ``swing`` is the angle in radians a leaf turns
    about its hinge from closed to fully open, positive when the leaf at
    ``start`` opens to the left of the line from ``start`` to ``end``, and 0
    when no leaf swings; ``angle`` is the angle a leaf is turned from closed
    now, signed as ``swing``. ``unseen`` is the seconds since the passage
    was last observed and ``since_change`` the seconds since ``state`` last
    changed.
    """

    KIND_UNKNOWN: ClassVar[int]
    KIND_OPENING: ClassVar[int]
    KIND_SWING: ClassVar[int]
    KIND_DOUBLE_SWING: ClassVar[int]
    KIND_SLIDING: ClassVar[int]
    KIND_DOUBLE_SLIDING: ClassVar[int]
    KIND_RISING: ClassVar[int]
    KIND_REVOLVING: ClassVar[int]
    STATE_UNKNOWN: ClassVar[int]
    STATE_CLOSED: ClassVar[int]
    STATE_OPENING: ClassVar[int]
    STATE_OPEN: ClassVar[int]
    STATE_CLOSING: ClassVar[int]
    STATE_PARTLY_OPEN: ClassVar[int]
    SOURCE_LIDAR: ClassVar[int]
    SOURCE_CAMERA: ClassVar[int]
    SOURCE_RADAR: ClassVar[int]
    SOURCE_MARKER: ClassVar[int]
    SOURCE_RADIO: ClassVar[int]
    SOURCE_OPERATOR: ClassVar[int]
    SOURCE_MAP: ClassVar[int]
    SOURCE_CONTROLLER: ClassVar[int]
    OPENS_UNKNOWN: ClassVar[int]
    OPENS_ON_APPROACH: ClassVar[int]
    OPENS_ON_REQUEST: ClassVar[int]
    OPENS_BY_PUSH: ClassVar[int]
    OPENS_BY_PERSON: ClassVar[int]
    OPENS_NEVER: ClassVar[int]

    def __init__(
        self,
        id: int = 0,
        kind: int = 0,
        state: int = 0,
        sources: int = 0,
        opens: int = 0,
        label: str = "",
        confidence: float = ...,
        start: Optional[Point] = None,
        end: Optional[Point] = None,
        clear_width: float = ...,
        swing: float = ...,
        angle: float = ...,
        unseen: float = ...,
        since_change: float = ...,
    ) -> None:
        """``confidence``, ``clear_width``, ``swing``, ``angle``, ``unseen``
        and ``since_change`` default to NaN; ``start`` and ``end`` default
        to NaN in every component.
        """

    @property
    def id(self) -> int: ...
    @property
    def kind(self) -> int: ...
    @property
    def state(self) -> int: ...
    @property
    def sources(self) -> int: ...
    @property
    def opens(self) -> int: ...
    @property
    def label(self) -> str: ...
    @property
    def confidence(self) -> float: ...
    @property
    def start(self) -> Point: ...
    @property
    def end(self) -> Point: ...
    @property
    def clear_width(self) -> float: ...
    @property
    def swing(self) -> float: ...
    @property
    def angle(self) -> float: ...
    @property
    def unseen(self) -> float: ...
    @property
    def since_change(self) -> float: ...
    @property
    def cdr_size(self) -> int: ...

    def to_bytes(self) -> bytes: ...
    @classmethod
    def from_cdr(cls, buf: BufferLike) -> Passage: ...


class PassageArray:
    """``edgefirst_msgs.PassageArray`` — every passage one source knows.

    **Experimental:** draft schema for testing the navigation prototype;
    fields, constants and the CDR layout are likely to change, including
    breaking changes, until the schema is finalized.

    ``stamp`` is the time the states are for and ``frame_id`` the frame the
    passages are expressed in. ``source`` is the name of the publisher; the
    ``id`` of a passage is unique within it. A passage absent from a later
    array of the same source is no longer known to it.
    """

    def __init__(
        self,
        header: Header,
        source: str = "",
        passages: Optional[Sequence[Passage]] = None,
    ) -> None: ...

    @property
    def stamp(self) -> Time: ...
    @property
    def frame_id(self) -> str: ...
    @property
    def source(self) -> str: ...
    @property
    def passages(self) -> List[Passage]: ...
    @property
    def cdr_size(self) -> int: ...

    def to_bytes(self) -> bytes: ...
    @classmethod
    def from_cdr(cls, buf: BufferLike) -> PassageArray: ...


class SurfaceGrid:
    """``edgefirst_msgs.SurfaceGrid`` — the class of floor surface in each
    cell of a costmap grid.

    **Experimental:** draft schema for testing the navigation prototype;
    fields, constants and the CDR layout are likely to change, including
    breaking changes, until the schema is finalized.

    ``stamp`` is the stamp of the source scan and ``frame_id`` the frame the
    grid is expressed in. ``info`` describes the cells. ``labels`` and
    ``cost`` have the same length: ``cost[i]`` is the cost of crossing the
    class ``labels[i]``, from ``COST_FREE`` to ``COST_IMPASSABLE``. ``data``
    holds one index into ``labels`` per cell, row-major from the grid's
    origin, with ``CLASS_UNKNOWN`` for a cell of no class.

    Example
    -------
    ::

        cells = np.frombuffer(grid.data.view(), dtype=np.uint8).reshape(
            grid.info.height, grid.info.width
        )
    """

    COST_FREE: ClassVar[int]
    COST_IMPASSABLE: ClassVar[int]
    CLASS_UNKNOWN: ClassVar[int]

    def __init__(
        self,
        header: Header,
        info: Optional[MapMetaData] = None,
        labels: Optional[Sequence[str]] = None,
        cost: Optional[Sequence[int]] = None,
        data: Optional[BufferLike] = None,
    ) -> None:
        """``info`` defaults to a ``MapMetaData`` of zeros; ``labels``,
        ``cost`` and ``data`` default to empty. ``data`` is a buffer of
        ``uint8``.
        """

    @property
    def stamp(self) -> Time: ...
    @property
    def frame_id(self) -> str: ...
    @property
    def info(self) -> MapMetaData: ...
    @property
    def labels(self) -> List[str]: ...
    @property
    def cost(self) -> List[int]: ...
    @property
    def data(self) -> BorrowedBuf:
        """Zero-copy view of the cell data (one ``uint8`` per cell)."""
        ...
    @property
    def cdr_size(self) -> int: ...

    def to_bytes(self) -> bytes: ...
    @classmethod
    def from_cdr(cls, buf: BufferLike) -> SurfaceGrid: ...


class LidarInfo:
    """``edgefirst_msgs.LidarInfo`` — what a LiDAR is, how it is configured
    and what it is known to do.

    **Experimental:** draft schema for testing the navigation prototype;
    fields, constants and the CDR layout are likely to change, including
    breaking changes, until the schema is finalized.

    ``frame_id`` is the frame of the sensor's points. Angles are in radians
    in that frame: azimuth about z from x towards y, elevation up from the
    x-y plane. Unknown text is empty, unknown scalars are NaN, unknown
    counts and enums are 0.

    ``parameter_names`` and ``parameter_values`` have the same length and
    order. ``time_sync`` takes the ``TIME_SYNC_*`` class attributes.
    ``scan_rate`` is in scans per second, ``scan_duration`` in seconds,
    ``range_min`` and ``range_max`` in metres. ``columns`` and ``rows`` are
    0 when the scan is not organized. ``elevation_low`` and
    ``elevation_high`` hold the lowest and highest ray at ``azimuth_min``,
    ``azimuth_min + azimuth_step`` and so on; both are empty and
    ``azimuth_step`` is 0 when the field of view is a rectangle.
    """

    TIME_SYNC_UNKNOWN: ClassVar[int]
    TIME_SYNC_NONE: ClassVar[int]
    TIME_SYNC_PTP: ClassVar[int]
    TIME_SYNC_GPTP: ClassVar[int]

    def __init__(
        self,
        header: Header,
        family: str = "",
        model: str = "",
        serial: str = "",
        firmware: str = "",
        parameter_names: Optional[Sequence[str]] = None,
        parameter_values: Optional[Sequence[str]] = None,
        time_sync: int = 0,
        scan_rate: float = ...,
        scan_duration: float = ...,
        points: int = 0,
        columns: int = 0,
        rows: int = 0,
        returns: int = 0,
        range_min: float = ...,
        range_max: float = ...,
        azimuth_min: float = ...,
        azimuth_max: float = ...,
        elevation_min: float = ...,
        elevation_max: float = ...,
        azimuth_step: float = ...,
        elevation_low: Optional[Sequence[float]] = None,
        elevation_high: Optional[Sequence[float]] = None,
    ) -> None:
        """``scan_rate``, ``scan_duration``, the range, azimuth and
        elevation limits and ``azimuth_step`` default to NaN; the sequences
        default to empty.
        """

    @property
    def stamp(self) -> Time: ...
    @property
    def frame_id(self) -> str: ...
    @property
    def family(self) -> str: ...
    @property
    def model(self) -> str: ...
    @property
    def serial(self) -> str: ...
    @property
    def firmware(self) -> str: ...
    @property
    def parameter_names(self) -> List[str]: ...
    @property
    def parameter_values(self) -> List[str]: ...
    @property
    def time_sync(self) -> int: ...
    @property
    def scan_rate(self) -> float: ...
    @property
    def scan_duration(self) -> float: ...
    @property
    def points(self) -> int: ...
    @property
    def columns(self) -> int: ...
    @property
    def rows(self) -> int: ...
    @property
    def returns(self) -> int: ...
    @property
    def range_min(self) -> float: ...
    @property
    def range_max(self) -> float: ...
    @property
    def azimuth_min(self) -> float: ...
    @property
    def azimuth_max(self) -> float: ...
    @property
    def elevation_min(self) -> float: ...
    @property
    def elevation_max(self) -> float: ...
    @property
    def azimuth_step(self) -> float: ...
    @property
    def elevation_low(self) -> List[float]: ...
    @property
    def elevation_high(self) -> List[float]: ...
    @property
    def cdr_size(self) -> int: ...

    def to_bytes(self) -> bytes: ...
    @classmethod
    def from_cdr(cls, buf: BufferLike) -> LidarInfo: ...


class TensorPlane:
    """``edgefirst_msgs.TensorPlane`` — one plane of a :class:`Tensor`.

    Two mutually exclusive transport modes:

    - ``handle >= 0`` — the bytes live behind the platform handle and
      ``data`` is empty. This is the dma-buf / shared-memory path.
    - ``handle == -1`` — the bytes are inline in ``data``; ``is_inline`` is
      True, ``size == len(data)``, ``modifier == 0`` and ``handle_bytes`` is
      empty.

    A frame must not mix modes: all planes inline, or none. The tensor
    carries a single ``storage_kind``, ``pid`` and ``fence_fd`` covering
    every plane, so a mixed set has no coherent meaning and is rejected.

    Read back from a :class:`Tensor` this is a value copy, ``data``
    included. For a large inline payload prefer :meth:`Tensor.plane_data`,
    which returns a zero-copy view.
    """

    def __init__(
        self,
        handle: int = -1,
        offset: int = 0,
        stride: int = 0,
        size: int = 0,
        used: int = 0,
        modifier: int = 0,
        handle_bytes: Optional[bytes] = None,
        data: Optional[bytes] = None,
    ) -> None: ...

    @property
    def handle(self) -> int: ...
    @property
    def offset(self) -> int: ...
    @property
    def stride(self) -> int:
        """Row stride in BYTES."""
        ...
    @property
    def size(self) -> int:
        """Allocated size of the plane, in bytes."""
        ...
    @property
    def used(self) -> int:
        """Bytes actually populated; always ``<= size``."""
        ...
    @property
    def modifier(self) -> int:
        """Format modifier (tiling / compression); 0 for linear."""
        ...
    @property
    def handle_bytes(self) -> bytes: ...
    @property
    def data(self) -> bytes: ...
    @property
    def is_inline(self) -> bool: ...

    def __repr__(self) -> str: ...


class Tensor:
    """``edgefirst_msgs.Tensor`` — the unstamped tensor payload.

    Carries the element type, the addressing grid, optional quantization
    parameters, optional colorimetry, and one or more planes.

    ``shape`` is the addressing grid, NOT the byte layout: an NV12 frame
    carries ``shape == [h, w]`` with a U8 ``dtype`` against an ``h*w*3/2``
    allocation. It is deliberately never validated against any buffer size.
    ``strides`` is in BYTES, and is either empty or exactly as long as
    ``shape``.

    ``quant_axis`` selects which shape the quantization parameters take,
    and the encoder enforces the match:

    - ``-2`` unquantized — ``quant_scales`` must be empty
    - ``-1`` per-tensor — exactly one scale
    - ``>= 0`` per-axis — exactly ``shape[quant_axis]`` scales

    ``quant_zero_points`` is either empty or the same length as
    ``quant_scales``. Colorimetry may only be set when ``format`` is.

    Note that ``fence_fd`` and ``quant_axis`` default to ``-1`` and ``-2``
    respectively — the schema's "absent" values, not zero.

    Example
    -------
    ::

        t = Tensor(
            storage_kind=2,  # EF_STORAGE_KIND_DMA_BUF (HAL tensor ABI)
            pid=os.getpid(),
            dtype=0,  # EF_DTYPE_U8 (HAL tensor ABI)
            shape=[480, 640],
            strides=[640, 1],
            format="NV12",
            color_space="bt709",
            color_range="limited",
            planes=[
                TensorPlane(handle=fd, offset=0, stride=640,
                            size=640 * 480, used=640 * 480),
                TensorPlane(handle=fd, offset=640 * 480, stride=640,
                            size=640 * 480 // 2, used=640 * 480 // 2),
            ],
        )
    """

    def __init__(
        self,
        storage_kind: int = 0,
        pid: int = 0,
        fence_fd: int = -1,
        dtype: int = 0,
        quant_axis: int = -2,
        shape: Optional[Sequence[int]] = None,
        strides: Optional[Sequence[int]] = None,
        quant_scales: Optional[Sequence[float]] = None,
        quant_zero_points: Optional[Sequence[int]] = None,
        format: str = "",
        color_space: str = "",
        color_transfer: str = "",
        color_encoding: str = "",
        color_range: str = "",
        planes: Optional[Sequence[TensorPlane]] = None,
    ) -> None: ...

    @property
    def storage_kind(self) -> int:
        """Storage class shared by every plane (HAL ``storage_kind`` codes)."""
        ...
    @property
    def pid(self) -> int:
        """Producer PID, for handle resolution; 0 when not applicable."""
        ...
    @property
    def fence_fd(self) -> int:
        """ACQUIRE fence fd; ``-1`` when there is no fence."""
        ...
    @property
    def dtype(self) -> int:
        """Element type (HAL ``dtype`` codes)."""
        ...
    @property
    def quant_axis(self) -> int: ...
    @property
    def shape(self) -> List[int]: ...
    @property
    def strides(self) -> List[int]: ...
    @property
    def quant_scales(self) -> List[float]: ...
    @property
    def quant_zero_points(self) -> List[int]: ...
    @property
    def format(self) -> str: ...
    @property
    def color_space(self) -> str: ...
    @property
    def color_transfer(self) -> str: ...
    @property
    def color_encoding(self) -> str: ...
    @property
    def color_range(self) -> str: ...
    @property
    def num_planes(self) -> int: ...
    @property
    def planes(self) -> List[TensorPlane]: ...
    @property
    def cdr_size(self) -> int: ...

    def plane_data(self, index: int) -> BorrowedBuf:
        """Zero-copy view of one plane's inline bytes.

        :attr:`planes` copies each plane's ``data``; this does not::

            arr = np.frombuffer(t.plane_data(0), dtype=np.uint8)

        Returns an empty view for a plane whose bytes travel behind a
        handle. Raises :class:`ValueError` if ``index`` is out of range.
        """
        ...

    def to_standalone_cdr(self) -> bytes:
        """Re-head this tensor as a standalone ``Tensor`` CDR message.

        The republish path — forwarding a camera frame's tensor onto a
        tensor topic. Copies metadata only; plane payloads stay behind
        their handles. Because the layout is position-independent the
        result is byte-identical to encoding the same tensor standalone
        from scratch.
        """
        ...

    def to_bytes(self) -> bytes: ...
    @classmethod
    def from_cdr(cls, buf: BufferLike) -> Tensor: ...
    def __repr__(self) -> str: ...


class TensorStamped:
    """``edgefirst_msgs.TensorStamped`` — a timestamped tensor, for model input and output topics.

    A header (``stamp``, ``frame_id``), a ``seq``, and an embedded
    :class:`Tensor` reached through :attr:`tensor`.

    ``seq`` is more than drop detection: it is a uint64, so it forces the
    embedded tensor to an 8-aligned offset regardless of ``frame_id``
    length. That is what makes the nested tensor byte-identical in every
    wrapper — and what lets :meth:`Tensor.to_standalone_cdr` re-head an
    embedded tensor without re-encoding it.
    """

    def __init__(
        self,
        stamp: Optional[Time] = None,
        frame_id: str = "",
        seq: int = 0,
        tensor: Optional[Tensor] = None,
    ) -> None: ...

    @property
    def stamp(self) -> Time: ...
    @property
    def frame_id(self) -> str: ...
    @property
    def seq(self) -> int: ...
    @property
    def tensor(self) -> Tensor:
        """The embedded tensor, sharing this message's buffer.

        For a message decoded from ``bytes`` this shares the underlying
        object outright — no copy. For one just constructed in-process the
        metadata is duplicated; plane payloads travel behind handles either
        way, so nothing frame-sized is copied.
        """
        ...
    @property
    def cdr_size(self) -> int: ...

    def to_bytes(self) -> bytes: ...
    @classmethod
    def from_cdr(cls, buf: BufferLike) -> TensorStamped: ...
    def __repr__(self) -> str: ...


class CameraFrame:
    """``edgefirst_msgs.CameraFrame`` — a timestamped camera frame, carried as a tensor.

    A header (``stamp``, ``frame_id``), a ``seq``, and an embedded
    :class:`Tensor` reached through :attr:`tensor`.

    ``seq`` is more than drop detection: it is a uint64, so it forces the
    embedded tensor to an 8-aligned offset regardless of ``frame_id``
    length. That is what makes the nested tensor byte-identical in every
    wrapper — and what lets :meth:`Tensor.to_standalone_cdr` re-head an
    embedded tensor without re-encoding it.
    """

    def __init__(
        self,
        stamp: Optional[Time] = None,
        frame_id: str = "",
        seq: int = 0,
        tensor: Optional[Tensor] = None,
    ) -> None: ...

    @property
    def stamp(self) -> Time: ...
    @property
    def frame_id(self) -> str: ...
    @property
    def seq(self) -> int: ...
    @property
    def tensor(self) -> Tensor:
        """The embedded tensor, sharing this message's buffer.

        For a message decoded from ``bytes`` this shares the underlying
        object outright — no copy. For one just constructed in-process the
        metadata is duplicated; plane payloads travel behind handles either
        way, so nothing frame-sized is copied.
        """
        ...
    @property
    def cdr_size(self) -> int: ...

    def to_bytes(self) -> bytes: ...
    @classmethod
    def from_cdr(cls, buf: BufferLike) -> CameraFrame: ...
    def __repr__(self) -> str: ...

