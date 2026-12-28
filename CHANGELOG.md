# Changelog

All notable changes to EdgeFirst Perception Schemas will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- `edgefirst_msgs/CostmapStatus` gains the flag `FLAG_OBSTRUCTED` (8): something near the sensor hides much of its view. It is declared in `CostmapStatus.msg`, in Rust as `costmap_status::FLAG_OBSTRUCTED`, in C as `EDGEFIRST_MSGS_COSTMAP_STATUS_FLAG_OBSTRUCTED`, in C++ as `CostmapStatusView::FLAG_OBSTRUCTED` and in Python as `CostmapStatus.FLAG_OBSTRUCTED`.
- Experimental `edgefirst_msgs/Reason` message in Rust, C, C++ and Python: a code and the facts that describe why a navigation service is in a state or changed its output (`subject`, `motion`, `side`, `label`, `subject_id`, `position`, `distance`, `along`, `time_in`, `time_out`, `eta`, `value` and `limit`). Code 0 is no reason. The `CODE_*`, `SUBJECT_*`, `MOTION_*` and `SIDE_*` constants are declared in `Reason.msg`, in Rust as `edgefirst_msgs::reason::*` and in Python as `Reason.*`. A `Reason` is carried inside `CostmapStatus`, `PlannerStatus` and `ControllerStatus` and also encodes on its own.
- Experimental `edgefirst_msgs/Target` message in Rust, C, C++ and Python: something for the robot to go to and stay near, at a position a service estimates. It carries the time the position is for and its frame in the header, the `id` of the target, its `state`, the `sources` of the estimate, a class `label`, the `confidence`, the `track_id` of the target among the obstacle tracks, `position`, `velocity`, `position_covariance`, `radius`, the `standoff` to keep and the seconds `unseen`. State 0 is no target. The `STATE_*` and `SOURCE_*` constants are declared in `Target.msg`, in Rust as `edgefirst_msgs::target::*` and in Python as `Target.*`. A `Target` is published on its own and carried inside `PlannerStatus`.
- Experimental `edgefirst_msgs/ControllerStatus` message in Rust, C, C++ and Python, published by the navigation controller service each control cycle. It carries the time of the control cycle in the header, the time of the service's last reset (`reset_stamp`), the counters `stops`, `slowdowns`, `waits` and `blocks`, the `mode` of the service, the supervisor `state`, the `owner` of the command, the `robot_mode`, the guard's `verdict`, the `speed_cap` and the term that set it, `free_distance`, `cross_track_error`, `goal_distance`, the `target_bearing`, the `requested`, `sent` and `measured` twists, and a `reason`. The `MODE_*`, `STATE_*`, `OWNER_*`, `ROBOT_MODE_*`, `VERDICT_*` and `TERM_*` constants are declared in `ControllerStatus.msg`, in Rust as `edgefirst_msgs::controller_status::*` and in Python as `ControllerStatus.*`.
- Experimental `edgefirst_msgs/ObstacleTrack` and `edgefirst_msgs/ObstacleTrackArray` messages in Rust, C, C++ and Python: the objects on the floor followed from scan to scan, each with its identity, state, sources, class label, position, velocity, covariances, radius, the `length`, `width` and `heading` of its box on the floor, height, age and predicted positions. The `STATE_*` and `SOURCE_*` constants are declared in `ObstacleTrack.msg`, in Rust as `edgefirst_msgs::obstacle_track::*` and in Python as `ObstacleTrack.*`.
- Experimental `edgefirst_msgs/Passage` and `edgefirst_msgs/PassageArray` messages in Rust, C, C++ and Python: the ways through that can be open or closed, such as doors, gates, lift doors and barriers. A `Passage` carries its `id`, `kind`, `state`, the `sources` it is known from, what `opens` it, a class `label`, the `confidence`, the `start` and `end` of the opening, the `clear_width` open now, the `swing` and `angle` of a leaf, and the seconds `unseen` and `since_change`. A `PassageArray` carries the time the states are for and their frame in the header, the name of its `source` and every passage that source knows. The `KIND_*`, `STATE_*`, `SOURCE_*` and `OPENS_*` constants are declared in `Passage.msg`, in Rust as `edgefirst_msgs::passage::*` and in Python as `Passage.*`.
- Experimental `edgefirst_msgs/SurfaceGrid` message in Rust, C, C++ and Python: the class of floor surface in each cell of a costmap grid, with the label of each class and the cost of crossing it. The constants `COST_FREE`, `COST_IMPASSABLE` and `CLASS_UNKNOWN` are declared in `SurfaceGrid.msg`, in Rust as `edgefirst_msgs::surface_grid::*` and in Python as `SurfaceGrid.*`.
- Experimental `edgefirst_msgs/LidarInfo` message in Rust, C, C++ and Python: the identity of a LiDAR, its parameters, the source of its scan stamps, its scan rate and size, and its field of view. The `TIME_SYNC_*` constants are declared in `LidarInfo.msg`, in Rust as `edgefirst_msgs::lidar_info::*` and in Python as `LidarInfo.*`.
- `edgefirst_msgs/CostmapStatus` gains `map_stamp`, `last_change` (a `Reason`), `last_change_stamp`, `blind_range` and `tracks`.
- `edgefirst_msgs/PlannerStatus` gains the counters `changes`, `reroutes` and `holds`, the `length` and `cost` of the published path, the reasons `cause` and `last_change`, `last_change_stamp`, the sequence of reasons `advisories`, `suggested_goal`, and the `target` the planner holds (a `Target`).
- `edgefirst_msgs/PlannerStatus` gains the states `STATE_GOAL_REFUSED` (7) and `STATE_AT_TARGET` (8) and the speed limit terms `TERM_YIELD` (5), `TERM_SEEN_FLOOR` (6), `TERM_TARGET` (7) and `TERM_PASSAGE` (8).
- `std_msgs/Bool` and `std_msgs/UInt8` messages in Rust, C, C++ and Python. Decoding a `Bool` whose byte is neither 0 nor 1 is an error.
- Python classes `Reason`, `Target`, `ControllerStatus`, `ObstacleTrack`, `ObstacleTrackArray`, `Passage`, `PassageArray`, `SurfaceGrid` and `LidarInfo` in `edgefirst.schemas.edgefirst_msgs` and `Bool` and `UInt8` in `edgefirst.schemas.std_msgs`, with type stubs. `SurfaceGrid.data` is a zero-copy `BorrowedBuf`.
- Golden CDR fixtures encoded by pycdr2 for the new messages and for the unset form of each navigation message.

### Changed

- The CDR layout of `edgefirst_msgs/PlannerStatus` changed: `changes`, `reroutes` and `holds` follow `inputs_skipped`, `state` follows them, `length` and `cost` precede `known_free_length`, `speed_limit_term` sits between `speed_limit` and `time_to_collision`, and the reasons, `last_change_stamp`, `advisories`, `suggested_goal` and `target` end the message. 4.2.0 cannot read the new layout: it decodes wrong values from it without an error. This release rejects 4.2.0 messages as truncated.
- The CDR layout of `edgefirst_msgs/CostmapStatus` changed: the new fields follow `imu_health`, so the message is longer and of variable size. This release rejects 4.2.0 messages as truncated. 4.2.0 reads the fields it knows from the new layout and none of the new ones.
- The `PlannerStatus.msg` and `CostmapStatus.msg` definitions changed, so recorded MCAP schemas and ROS 2 type hashes for both types differ from 4.2.0. A consumer that bundles copies of the definitions, such as a recorder, has to take both new definitions, with the `Reason.msg` and `Target.msg` they depend on, before it records messages in the new layout.
- The Python constructors of `CostmapStatus` and `PlannerStatus` take the new fields as keyword arguments after the existing ones.
- `PlannerStatus.STATE_GOAL_BLOCKED` now means that the goal cannot be reached now and stays set.

## [4.2.0] - 2026-12-14

### Added

- Experimental `edgefirst_msgs/CostmapStatus` and `edgefirst_msgs/PlannerStatus` messages for the navigation prototype, in Rust, C, C++ and Python, with golden CDR fixtures encoded by pycdr2. Both carry the source scan's stamp in the header, the time of the service's last reset (`reset_stamp`) and counters since that reset. `CostmapStatus` adds flags, the trusted range, the pose source, the source mode and the health of the LiDAR, camera and IMU inputs. `PlannerStatus` adds the planner state (including `STATE_REPLANNING`), the known-free length, the speed limit and the term that set it, and the time to collision. These are draft schemas: their fields, constants and CDR layout are likely to change, including breaking changes, until they are finalized.

### Changed

- Build and test dependencies updated to their latest compatible versions, including `serde_json` 1.0.157 (RUSTSEC-2026-0649, RUSTSEC-2026-0650, RUSTSEC-2026-0659), which reaches the build only through `cbindgen` and `criterion`. The test-only `edgefirst-tensor-abi` moves to 0.42. The published libraries take only patch updates: `errno` 0.3.15 in the C library and `rustc-hash` 2.1.4 in the Python module.

### Fixed

- `make test-c` runs the C `test_tensor` suite again. The C and C++ suites both had a `test_tensor` source, so both built to `build/test_tensor`. With GNU Make 4 the C++ rule took that name, so `make test-c` ran the Catch2 binary with Criterion's `--verbose` flag and failed. With GNU Make 3.81 (macOS) the C rule took it, so `make test-cpp` ran the C suite in place of the C++ one. C++ test binaries now build into `build/cpp/`, and their JUnit results are written as `build/test-results/cpp_<name>.xml` so they no longer overwrite the C results.

## [4.1.0] - 2026-10-23

### Added

- `edgefirst_msgs/ModelInfo` gains `input_dtype` and `output_dtype`, appended after `model_name`, carrying EdgeFirst HAL tensor dtype codes (`edgefirst_tensor_abi::EfDtype`). Their codes are declared under HAL's names as `DTYPE_U8` … `DTYPE_F64` plus `DTYPE_UNKNOWN` (255, no HAL dtype applies) in `ModelInfo.msg`, in Rust as `model_info::DTYPE_*`, in C as `EDGEFIRST_MSGS_MODEL_INFO_DTYPE_*`, and in Python as `ModelInfo.DTYPE_*`. A test checks the Rust constants, the C macros and the `.msg` constants against `EfDtype` by name (EDGEAI-2195).
- `ModelInfo` accessors `input_dtype()`, `output_dtype()` and `has_dtype_fields()`, builder setters `input_dtype()` / `output_dtype()`, and in-place setters `set_input_dtype()` / `set_output_dtype()` in Rust, C (`edgefirst_msgs_model_info_*`), C++ and Python. Messages recorded before the dtype fields existed still decode; their dtypes are translated from the legacy fields. A message with a single byte after `model_name` is rejected as truncated, and bytes after the two dtype fields are ignored (EDGEAI-2195).
- `model_info::dtype_from_legacy()` and `model_info::legacy_from_dtype()` translate between the legacy and HAL codes (EDGEAI-2195).
- PointField datatype codes are exposed to C as `SENSOR_MSGS_POINT_FIELD_INT8` … `SENSOR_MSGS_POINT_FIELD_FLOAT64` and to Python as `PointField.INT8` … `PointField.FLOAT64`. A test checks the C macros against the Rust `sensor_msgs::point_field` constants by name (EDGEAI-2195).

### Changed

- `ModelInfo` messages are two bytes longer and the `ModelInfo.msg` definition changes, so recorded MCAP schemas and ROS 2 type hashes for `edgefirst_msgs/ModelInfo` differ from earlier releases. Readers built from earlier releases ignore the two trailing bytes. The builders always write both the HAL dtype and the matching legacy code (EDGEAI-2195).
- `PointFieldType` takes its discriminants and `from_datatype()` from the `sensor_msgs::point_field` constants instead of repeating the numbers, and is now `#[repr(u8)]` (EDGEAI-2195).
- The `ModelInfo` goldens are now encoded with pycdr2 instead of the PyO3 bindings, carry the dtype fields, and use distinct input and output dtypes; a new `ModelInfo_legacy` golden records the earlier layout (EDGEAI-2195).
- Tensor `dtype` and `storage_kind` codes are no longer written as bare numbers anywhere in the repository. Rust tests use `edgefirst-tensor-abi` (`EfDtype`, `EfStorageKind`, a test-only dependency), the C and C++ tests use `crates/capi/tests/tensor_abi.h` with HAL's `EF_DTYPE_*` / `EF_STORAGE_KIND_*` names, and the fixture generator and Python tests use `tests/python/tensor_abi.py`. A new golden test checks every tensor fixture's codes against the ABI enums by name (EDGEAI-2191).
- The Python package takes its version from the workspace `Cargo.toml` (`dynamic = ["version"]`) instead of a separate `pyproject.toml` entry, and the `edgefirst-schemas-python` crate inherits the workspace version instead of declaring `0.1.0`. Pre-release versions are published under their PEP 440 spelling (`4.1.0-rc.1` → `4.1.0rc1`).

### Deprecated

- `ModelInfo` `input_type` / `output_type` and the `RAW` … `STRING` constants. They number the element types differently from HAL; use `input_dtype` / `output_dtype` and `DTYPE_*`. In Python, `input_type` / `output_type` default to unset rather than `0`, and a dtype argument takes precedence over the matching type argument (EDGEAI-2195).

### Fixed

- The `edgefirst_msgs` tensor golden fixtures carried `dtype = 1` for 8-bit image samples, which is `I8` under the HAL tensor ABI; they now carry `U8` (0). Only the `dtype` field of each fixture changes. The `Tensor` Python example now shows `dtype=0` (U8) as well (EDGEAI-2191).
- `edgefirst.schemas.__version__` is defined again. The 4.0.0 bindings declared it in the type stubs but never set it, so reading it raised `AttributeError`. It is the PEP 440 spelling of the crate version and always equals `importlib.metadata.version("edgefirst-schemas")`.

## [4.0.0] - 2026-08-28

This release replaces the `DmaBuffer` and `CameraFrame`/`CameraPlane` messages
with a composed tensor family, and redefines `CameraFrame` as a thin wrapper
around a shared `Tensor` payload. It is **wire-incompatible**: `CameraFrame`
keeps its schema name but not its layout, and `DmaBuffer`/`CameraPlane` are
gone. See the Migration section below.

### Added

- **`edgefirst_msgs/Tensor`** — the unstamped tensor payload: element dtype,
  addressing grid (`shape`), byte `strides`, optional per-tensor or per-axis
  quantization, optional colorimetry, and one or more `TensorPlane`s. Carries
  `storage_kind`, `pid` and `fence_fd` once for the whole tensor, since a frame
  has a single backing store and a single acquire point.
- **`edgefirst_msgs/TensorPlane`** — one plane, in one of two exclusive
  transport modes: behind a platform handle (`handle >= 0`, with an optional
  opaque `handle_bytes` for backends whose handle is not an fd), or inline
  (`handle == -1`). A frame may not mix modes. `modifier` carries the DRM format
  modifier, so tiled and compressed layouts are describable per plane.
- **`edgefirst_msgs/TensorStamped`** — a timestamped `Tensor`, for model input
  and output topics.
- **Four-language support** for all of the above plus the redefined
  `CameraFrame`: Rust views and builders, 89 C entry points declared in
  `include/edgefirst/schemas.h`, C++ wrappers in `schemas.hpp`, and PyO3
  bindings with `.pyi` stubs.
- **Cross-language golden vectors** (`testdata/cdr/edgefirst_msgs/Tensor*.cdr`,
  `CameraFrame*.cdr`) generated by an independent `pycdr2` implementation of the
  same `.msg` contract, then decoded and re-encoded by all four surfaces.
- **Builders for all nine `mavros_msgs` buffer-backed types** (`Altitude`,
  `VfrHud`, `EstimatorStatus`, `ExtendedState`, `SysStatus`, `State`,
  `StatusText`, `GpsRaw`, `TimesyncStatus`), completing the builder-only
  construction convention across every buffer-backed namespace.
- **C/C++ builders** for the 15 buffer-backed `geometry_msgs` types, `nav_msgs/Odometry`,
  and all nine `mavros_msgs` types (`<package>_*_builder_{new,free,set_*,build,encode_into}`
  and matching C++ `*Builder` classes), so every previously decode-only handle
  can be written with the same RelativeHumidity-style stack.
- **Golden CDR fixtures** for the remaining geometry stamped/sequence types and
  all nine mavros types.
- **macOS CI smoke job** (`make lib && make test-c && make test-cpp` on
  `macos-latest`).
- **Dual abi3 Python wheels** (`cp38-abi3` and `cp311-abi3`) published
  per OS/architecture so `pip install edgefirst-schemas` works on
  Python 3.8–3.10 (embedded Yocto images, older distros) as well as
  3.11+. Pip on 3.11+ prefers `cp311-abi3` and keeps the zero-copy
  `Py_buffer` path. The 3.8 wheel copies on construct and
  `BorrowedBuf.view()` returns `bytes`.

### Changed

- **`edgefirst_msgs/CameraFrame` is redefined**, keeping its schema name — the
  topic contract — but not its layout. It is now `header` + `seq` + an embedded
  `Tensor`, byte-identical to `TensorStamped`. Width, height, format and
  colorimetry now come from the embedded tensor rather than from frame-level
  fields; dimensions read from `tensor.shape`.
- **`seq` is load-bearing for the wire layout**, not only for drop detection. It
  is a `uint64`, so it forces the embedded `Tensor` to an 8-aligned offset
  regardless of `frame_id` length. That is what makes the embedded tensor's
  bytes identical in every wrapper, and re-parseable standalone with no
  re-encoding.
- **PyO3 upgraded 0.26 → 0.29**, closing two advisories: an out-of-bounds read
  in `PyList`/`PyTuple` `nth`/`nth_back` (high) and a missing `Sync` bound on
  `PyCFunction::new_closure` (moderate). `numpy` (rust-numpy) moves in lockstep.
  Install floor is Python 3.8; wheels are published as both `cp38-abi3` and
  `cp311-abi3`.
- **Build layout: split workspace into `crates/{schemas,capi,python}`.** The
  pure-Rust API now lives in `crates/schemas/` (package `edgefirst-schemas`);
  the C/C++ library in `crates/capi/` (package `edgefirst-schemas-capi`); the
  Python wheel stays at `crates/python/`. Public Rust, C, and Python APIs are
  unchanged. The `edgefirst-schemas` crate name on crates.io and the Python
  module name `edgefirst.schemas` on PyPI are preserved. Downstream consumers
  do not need to change any imports or link flags. Cargo writes the shipped
  library name directly on every platform — `libedgefirst_schemas.{a,so}`,
  `libedgefirst_schemas.{a,dylib}`, `edgefirst_schemas.{lib,dll}` — with no
  intermediate basename to rename around.

### Removed

- **`edgefirst_msgs/DmaBuffer`** — deprecated since 3.1.0. Superseded by
  `CameraFrame`, which supports multiple planes.
- **`edgefirst_msgs/CameraPlane`** — superseded by `TensorPlane`.
- The corresponding Rust types, C entry points, C++ wrappers, PyO3 classes,
  golden fixtures and benchmark cases for both.
- **Deprecated Rust `Foo::new()` constructors** on all buffer-backed message
  types (deprecated since 3.2.0). Use `Foo::builder()` instead. Also removed
  on types added after the 3.2.0 sweep (`nav_msgs`, `mavros_msgs`,
  `RelativeHumidity`, `TimeReference`) and on the 15 buffer-backed
  `geometry_msgs` types, for a single construction path in 4.0.
- **Legacy buffer-backed C one-shot encoders** (`ros_header_encode`,
  `ros_image_encode`, `ros_compressed_image_encode`, `ros_compressed_video_encode`,
  `ros_foxglove_compressed_image_encode`, `ros_mask_encode`; deprecated since 3.2.0).
  Use the `<package>_*_builder_*` handle-based API instead. Fixed-size
  `CdrFixed` `<package>_<type>_encode(buf, cap, &written, …)` (e.g.
  `builtin_interfaces_time_encode`, formerly `ros_time_encode`) are unchanged
  apart from the package prefix rename.

### Changed

- **Linux SOVERSION bumps to `.so.4`** when the crate version becomes 4.0.0
  (automatic via `crates/capi/build.rs`). Downstream linkers must rebuild
  against `libedgefirst_schemas.so.4`.
- **C API prefix rename completed.** Every C symbol now uses the ROS package
  name as its prefix (`sensor_msgs_`, `edgefirst_msgs_`, `foxglove_msgs_`,
  `geometry_msgs_`, `std_msgs_`, `nav_msgs_`, `mavros_msgs_`,
  `builtin_interfaces_`). Library helpers use `edgefirst_schemas_*` (e.g.
  `edgefirst_schemas_bytes_free`). There are **no** `ros_*` aliases.
  C++ wrappers move into matching nested namespaces
  (`edgefirst::schemas::sensor_msgs::Image`); Foxglove/Mavros class-name
  collision prefixes are dropped (`FoxgloveCompressedImage` →
  `foxglove_msgs::CompressedImage`). Shared tensor accessor types
  (`BorrowedTensorView`, `BorrowedTensorPlaneView`, `TensorView`) remain at
  `edgefirst::schemas` because they are parent-borrowed helpers reused by
  multiple package wrappers (`CameraFrame`, `TensorStamped`, …).

- **`make lib` and `make install` are platform-aware.** They previously
  hardcoded the GNU/Linux `.so` naming, so both failed outright on macOS even
  though the rest of the Makefile supported it, and Windows was unsupported.
  Each platform now gets its own convention: the `libedgefirst_schemas.so.X.Y.Z`
  SOVERSION chain on Linux, `libedgefirst_schemas.X.Y.Z.dylib` with the version
  ahead of the extension and the install name retargeted on macOS, and
  `edgefirst_schemas.dll` to `bin/` with the import and static libraries to
  `lib/` on Windows. `crates/capi/build.rs` stamps the matching versioned
  identity (`DT_SONAME` on Linux, `LC_ID_DYLIB` on macOS). `make install` now
  also installs the static library, which it previously skipped. As a result
  `make test-c` and `make test-cpp` run natively on macOS.

### Fixed

- **PyO3 wheel SONAME leak.** The `edgefirst/schemas.abi3.so` shipped inside
  the wheel no longer carries `DT_SONAME = libedgefirst_schemas.so.3`. The
  wheel and the standalone C library were both advertising the same SONAME,
  which broke downstream packagers (Yocto's `do_package` reported "Multiple
  shlib providers"). The refactor moves the
  `cargo:rustc-cdylib-link-arg=-Wl,-soname,...` directive into
  `crates/capi/build.rs`, scoped to the C library crate only. The PyO3 wheel
  now ships with no SONAME, matching the convention for Python extension
  modules. Yocto's `meta-edgefirst` recipe can drop its
  `PRIVATE_LIBS:${PN}-python` workaround on the next release bump.

### Migration

`DmaBuffer` and the old `CameraFrame`/`CameraPlane` have no compatibility shim;
the wire format changed and there is no way to read old bytes as new ones.
Producers and consumers must be updated together.

Field mapping from the old `CameraFrame`/`CameraPlane` to the new layout:

| Old | New |
| --- | --- |
| `frame.width` / `frame.height` | `frame.tensor.shape` (`[h, w]`) |
| `frame.format` | `frame.tensor.format` |
| `frame.color_*` | `frame.tensor.color_*` |
| `frame.pid` | `frame.tensor.pid` |
| `frame.fence_fd` | `frame.tensor.fence_fd` |
| `plane.fd` (`int32`) | `plane.handle` (`int64`) |
| `plane.offset` / `stride` / `size` / `used` (`uint32`) | same names, now `uint64` |
| — | `plane.modifier` — DRM format modifier; 0 = linear |
| — | `plane.handle_bytes` — opaque handle for non-fd backends |
| — | `tensor.dtype`, `tensor.strides`, `tensor.quant_*`, `tensor.storage_kind` |

`shape` is the **addressing grid, not the byte layout**: an NV12 frame carries
`shape == [h, w]` with a U8 `dtype` against an `h*w*3/2` allocation. It is
deliberately never validated against any buffer size. `strides` is in **bytes**,
not elements.

The plane scalars widened from `uint32` to `uint64`, and `fd` from `int32` to
`int64`, so a plane costs 48 bytes rather than 20. At 60 fps with two planes
that is roughly 3.3 KB/s of additional metadata; payloads still travel behind
handles, not inline.

To forward a camera frame's tensor onto a tensor topic, re-head it rather than
re-encoding. The layout is position-independent, so the result is byte-identical
to encoding that tensor standalone:

```rust
let standalone: Vec<u8> = frame.tensor().to_standalone_cdr();
```

```python
standalone: bytes = frame.tensor.to_standalone_cdr()
```

```c
uint8_t *bytes = NULL; size_t len = 0;
edgefirst_msgs_tensor_to_standalone_cdr(edgefirst_msgs_camera_frame_get_tensor(f), &bytes, &len);
```

#### Rust API migration

Replace `Foo::new(...)` with `Foo::builder()`:

```rust
let msg = sensor_msgs::Image::builder()
    .stamp(stamp)
    .frame_id("camera")
    .height(h)
    .width(w)
    .encoding("rgb8")
    .step(step)
    .data(&data)
    .build()?;
```

#### C API migration

Buffer-backed one-shot encoders (`ros_header_encode`, `ros_image_encode`, …)
are removed. Use the builder handle API:

```c
sensor_msgs_image_builder_t *b = sensor_msgs_image_builder_new();
sensor_msgs_image_builder_set_stamp(b, sec, nsec);
sensor_msgs_image_builder_set_frame_id(b, "camera");
/* … */
uint8_t *bytes = NULL; size_t len = 0;
sensor_msgs_image_builder_build(b, &bytes, &len);
sensor_msgs_image_builder_free(b);
edgefirst_schemas_bytes_free(bytes, len);
```

Fixed-size `CdrFixed` encoders such as
`builtin_interfaces_time_encode(buf, cap, &written, …)` keep their encode API
under the new package prefix.

#### C++ API migration

Types move into package namespaces; collision prefixes are dropped:

```cpp
namespace ef = edgefirst::schemas;
using ef::sensor_msgs::Image;
using ef::foxglove_msgs::CompressedImage;  // was FoxgloveCompressedImage
using ef::mavros_msgs::AltitudeView;       // was MavrosAltitudeView
```

#### C prefix map

| Package | C prefix | C++ namespace |
|---------|----------|----------------|
| builtin_interfaces | `builtin_interfaces_` | `edgefirst::schemas::builtin_interfaces` |
| std_msgs | `std_msgs_` | `edgefirst::schemas::std_msgs` |
| sensor_msgs | `sensor_msgs_` | `edgefirst::schemas::sensor_msgs` |
| geometry_msgs | `geometry_msgs_` | `edgefirst::schemas::geometry_msgs` |
| nav_msgs | `nav_msgs_` | `edgefirst::schemas::nav_msgs` |
| foxglove_msgs | `foxglove_msgs_` | `edgefirst::schemas::foxglove_msgs` |
| edgefirst_msgs | `edgefirst_msgs_` | `edgefirst::schemas::edgefirst_msgs` |
| mavros_msgs | `mavros_msgs_` | `edgefirst::schemas::mavros_msgs` |
| (library helpers) | `edgefirst_schemas_` | n/a |

Stem cleanup examples: `ros_foxglove_compressed_image_*` →
`foxglove_msgs_compressed_image_*`; `ros_mavros_altitude_*` →
`mavros_msgs_altitude_*`; `ros_bytes_free` → `edgefirst_schemas_bytes_free`.

#### Downstream checklist

- Upgrade producers and consumers of `rt/camera/*` topics together
- Rebuild against `libedgefirst_schemas.so.4` when cutting 4.0
- Migrate Rust code from `Foo::new()` to `Foo::builder()`
- Migrate C code from buffer-backed `ros_*_encode(&bytes, …)` to
  `<package>_*_builder_*`
- Migrate C/C++ call sites from `ros_*` to package-name prefixes / nested
  namespaces (no `ros_*` aliases)

## [3.5.0] - 2026-06-29

### Added

- **DE-2781: Full four-language (Rust, C, C++, Python) support for six new
  `nav_msgs` / `sensor_msgs` types.** `nav_msgs::{MapMetaData, GridCells,
  OccupancyGrid, Path}` and `sensor_msgs::{RelativeHumidity, TimeReference}`,
  each with zero-copy `from_cdr` views, builders, and golden CDR round-trip
  tests across all four language surfaces.
  - C API: `ros_map_meta_data_{encode,decode}` and `ros_grid_cells_*`,
    `ros_occupancy_grid_*`, `ros_path_*`, `ros_relative_humidity_*`,
    `ros_time_reference_*` (declared in `include/edgefirst/schemas.h`).
  - C++ wrappers in `include/edgefirst/schemas.hpp`: a `MapMetaData` CdrFixed
    value class, plus `*View` + `*Builder` for the five buffer-backed types.
  - Python: `PyMapMetaData`/`PyGridCells`/`PyOccupancyGrid`/`PyPath` and
    `PyRelativeHumidity`/`PyTimeReference`, with `.pyi` stubs.
- **Builders for every buffer-backed `nav_msgs` type** (`GridCells`,
  `OccupancyGrid`, `Path`, `Odometry`) and for `sensor_msgs::TimeReference`,
  completing the "builder on every buffer-backed type" convention — in Rust, C,
  and C++ — plus `set_*` in-place scalar mutators.
- **`Path` zero-copy forward iterator** (`Path::iter()`/`PoseStampedIter`,
  `ros_path_iter_*`, a C++ `PathView::iterator`, and Python `__iter__`/
  `__getitem__`) — full traversal is now O(n) instead of O(n²) and borrows each
  `frame_id` with no per-element allocation (measured: iterating a 4096-pose
  path drops from ~127 ms to ~62 µs).
- **Benchmarks** for all six new types (Rust criterion + Python), including a
  `from_cdr_borrow` vs clone split and a `Path` access benchmark that guards the
  O(n) iterator against regressing to O(n²).
- **Zero-copy aliasing proofs** (Python mutate-and-observe + buffer-protocol
  pointer-identity) for the five buffer-backed new types.

### Fixed

- **`sensor_msgs::TimeReference::new()` produced a view whose `time_ref()`
  accessor read wrong bytes** for any `frame_id` whose length is not ≡ 3 (mod 4):
  the field offset was captured before a 4-byte alignment gap. Encoded bytes were
  always correct (round-trips/golden tests passed), so only `time_ref()` read
  directly from a `new()`-built instance was affected.
- **`Path` CDR sequence-count floor** tightened from a loose 13 bytes to the true
  per-element minimum of 68 (`Time` + length prefix + `Pose`), matching the other
  sequence types.
- Restored the golden-fixture drift guard: `scripts/generate_cdr_testdata.py
  --verify` imported a `default_field` symbol removed in the 3.2.0 PyO3 rewrite;
  it now imports from the test `legacy` module and runs as a CI tripwire.

### Changed

- Converged 25 hand-rolled C FFI base functions across the five new buffer-backed
  view types onto the existing `impl_simple_stamped!` macro (~−200 LoC, no ABI
  change — symbols byte-identical).
- Reconciled stale docs (`ARCHITECTURE.md`, `.github/copilot-instructions.md`,
  `README.md`, `CAPI.md`): version, `nav_msgs` inventory, the PyO3 (not pycdr2)
  Python runtime, and the builder-coverage claim. Documented `MapMetaData` as a
  position-dependent-padding `CdrFixed` type alongside `NavSatStatus`.

## [3.4.3] - 2026-06-29

### Added

- **Foxglove annotation backwards-compatibility aliases (DE-2777).** The
  pure-Python module (<= 3.1.0) and Foxglove ROS typenames exposed
  `CircleAnnotation`, `PointsAnnotation`, and `ImageAnnotations`. When the
  package became a pyo3 binding in 3.2.0 these were renamed to
  `CircleAnnotations`, `PointAnnotation`, and `ImageAnnotation` without a
  migration notice, which broke code and `mkdocstrings`-generated documentation
  referencing the legacy names. Each legacy name is now restored as a runtime
  alias of the current class (same class object). New code should prefer the
  current names.

## [3.4.2] - 2026-06-26

### Added

- **`foxglove_msgs.CompressedImage` restored.** The Foxglove `CompressedImage`
  schema (`timestamp`, `frame_id`, `data`, `format`) was present in the
  pure-Python module (<= 3.1.0) but dropped in 3.2.0 when the package became a
  pyo3 binding — the removal was not flagged as a migration item, which broke
  code and `mkdocstrings`-generated documentation referencing
  `edgefirst.schemas.foxglove_msgs.CompressedImage`. It is now reinstated as a
  first-class type with full cross-language support (Rust, C, C++, Python):
  - Rust `FoxgloveCompressedImage` buffer-backed type and builder
  - C API under the `ros_foxglove_compressed_image_` prefix (the short
    `ros_compressed_image_` prefix belongs to `sensor_msgs::CompressedImage`)
  - C++ `FoxgloveCompressedImage` / `FoxgloveCompressedImageView` /
    `FoxgloveCompressedImageBuilder` wrappers
  - Python `foxglove_msgs.CompressedImage` with `.pyi` stub
  - Schema registry support (`foxglove_msgs/msg/CompressedImage`) for MCAP
    topic discovery
- The wire layout is byte-identical to `foxglove_msgs.CompressedVideo`; the
  schemas differ only in their ROS typename and the meaning of `format` (image
  media types such as `jpeg`/`png`/`webp` rather than video codecs).

## [3.4.1] - 2026-06-26

### Added

- **`edgefirst_msgs.Box` backwards-compatibility alias.** The Python class
  exposed as `Box` in the pure-Python module (<= 3.1.0) was renamed `DetectBox`
  in 3.2.0 (when the package became a pyo3 binding) to avoid shadowing Rust's
  `std::boxed::Box`. The rename was not flagged as a migration item, which broke
  code and `mkdocstrings`-generated documentation referencing
  `edgefirst.schemas.edgefirst_msgs.Box`. `Box` is now restored as an alias of
  `DetectBox` (same class object), so both names resolve. New code should prefer
  `DetectBox`.

## [3.4.0] - 2026-04-30

### Added

- **12 new geometry_msgs types** — completes ROS 2 geometry_msgs coverage
  with full cross-language support (Rust, C, C++, Python):
  - `Wrench` — force + torque vector pair (CdrFixed, 48 bytes)
  - `AccelWithCovariance` — acceleration with 6×6 covariance (CdrFixed, 336 bytes)
  - `Vector3Stamped` — timestamped 3D vector
  - `PoseStamped` — timestamped pose (position + orientation)
  - `QuaternionStamped` — timestamped quaternion
  - `WrenchStamped` — timestamped wrench
  - `PoseWithCovarianceStamped` — timestamped pose with covariance
  - `TwistWithCovarianceStamped` — timestamped twist with covariance
  - `AccelWithCovarianceStamped` — timestamped acceleration with covariance
  - `Polygon` — variable-length sequence of Point32 vertices
  - `PolygonStamped` — timestamped polygon
  - `PoseArray` — timestamped array of poses
- Schema registry support for all new geometry_msgs types (MCAP topic discovery)
- Python type stubs for all 12 new types (`geometry_msgs.pyi`)
- Python `__len__` and `__getitem__` support for Polygon, PolygonStamped, and PoseArray

## [3.3.0] - 2026-04-29

### Added

- **mavros_msgs namespace** — 9 MAVLink/MAVROS message types with full
  cross-language support (Rust, C, C++, Python):
  - `Altitude` — barometric/AMSL/terrain altitude measurements
  - `VfrHud` — VFR head-up display telemetry (airspeed, heading, climb)
  - `EstimatorStatus` — EKF estimator health flags (12 boolean indicators)
  - `ExtendedState` — VTOL and landed state with standard constants
  - `SysStatus` — system health, sensor status, and power telemetry
  - `State` — autopilot connection/armed/mode state
  - `StatusText` — severity-tagged status messages
  - `GpsRaw` — raw GPS fix data (position, accuracy, satellite count)
  - `TimesyncStatus` — time synchronization offset and round-trip metrics
- Schema registry support for all mavros_msgs types (MCAP topic discovery)
- Python type stubs (`mavros_msgs.pyi`) for IDE auto-completion
- **Zero-copy `from_cdr` for Python `bytes` inputs (EDGEAI-1291).** When
  `from_cdr()` receives an immutable `bytes` object, the message now borrows
  the buffer directly — eliminating a `memcpy` on the decode hot path. Mutable
  inputs (`bytearray`, writable `memoryview`) continue to copy for safety.
- `map_buffer()` method on all 43 buffer-backed schema types — O(1) buffer
  type conversion without re-parsing offsets

### Fixed

- GIL safety for all Python `from_cdr` and builder bindings — buffer
  extraction now occurs under the GIL before releasing it for Rust parsing
- Unaligned typed buffer reads in `RadarCube` builder

## [3.2.0] - 2026-04-28

### Changed (BREAKING)

- **Python module rewritten as a pyo3 binding (EDGEAI-1295).** The pure-Python
  `pycdr2`-based `edgefirst.schemas` package is replaced by a Rust extension
  module that exposes the same wire shapes through zero-copy CDR encode/decode.
  Wheels ship as `cp311-abi3` (Python 3.11+, single wheel per OS/arch) covering
  Linux x86_64/aarch64, macOS x86_64/aarch64, and Windows x86_64. An
  `abi3-py38` opt-in is available for embedded targets that pin an older
  Python.

  **Migration impact for `edgefirst.schemas` users:**

  - **Frozen pyclasses replace dataclasses.** Field assignment after
    construction (`img.width = 1280`) now raises `AttributeError`. Build a
    new instance instead. Constructor kwargs are unchanged (same field names,
    same order).
  - **`serialize()` → `to_bytes()`, `deserialize(buf)` → `from_cdr(buf)`** on
    every message type.
  - **Bulk byte payloads** (`Image.data`, `Mask.mask`, `RadarCube.cube`, …)
    return a zero-copy `BorrowedBuf` instead of `bytes`. Use
    `np.frombuffer(borrowed_buf, dtype=...)` for a zero-copy ndarray, or
    `borrowed_buf.tobytes()` for an explicit copy.
  - **Schema-registry helpers** (`from_schema`, `is_supported`,
    `list_schemas`, `schema_name`, `decode_pcd`, `colormap`) and the
    primitive `std_msgs` wrappers (`String`, `Int32`, `Float64`, …) are
    removed. The legacy module is preserved at
    [`benches/python/legacy/`](benches/python/legacy/) for benchmark
    comparison only.
  - **`requires-python` floors at 3.11** (default `cp311-abi3` wheel). Older
    Python support requires building with `--no-default-features --features
    abi3-py38`.

  Wire-format compatibility is preserved: bytes encoded by the previous
  pycdr2 module decode through `from_cdr()` and vice-versa. See
  [`crates/python/README.md`](crates/python/README.md) for the full
  migration guide.

### Added

- **Complete cross-language binding coverage.** All 57 Rust message types are
  now exposed to Python, C, and C++. This release adds 19 previously missing
  Python bindings and 4 stamped geometry types to the C/C++ API:
  - **Python**: `TwistStamped`, `AccelStamped`, `InertiaStamped`,
    `PointStamped`, `TransformStamped`, `CameraInfo`, `BatteryState`,
    `Detect`, `DetectBox`, `CameraFrame`, `CameraPlane`, `Model`, `MaskBox`,
    `ModelInfo`, `RadarInfo`, `Vibration`, `CircleAnnotations`,
    `PointAnnotation`, `TextAnnotation`, `ImageAnnotation`.
  - **C/C++**: `TwistStamped`, `AccelStamped`, `PointStamped`,
    `InertiaStamped` (view + `as_cdr` + stamp/frame_id getters).

- **pyo3 bindings for 57 message types** with a comprehensive `.pyi` stub
  package (mypy/pyright-friendly). New types beyond the legacy pycdr2
  surface: `BorrowedBuf` (zero-copy view primitive), full `Imu`/`NavSatFix`/
  `MagneticField`/`FluidPressure`/`Temperature` (with covariance arrays),
  `Odometry`, `LocalTime`, `Track`, `Date`, `Clock`, foxglove `Point2`/`Color`.
- **`BENCHMARKS_PYTHON.md`** — three-way comparison (native pyo3 /
  cyclonedds-python / pycdr2) measured on rpi5-hailo, mirroring the C++-tier
  `BENCHMARKS.md` chart structure. Native pyo3 lands 25–870× faster than the
  Python alternatives across all message types.
- **Multi-platform wheel CI** ([`.github/workflows/wheels.yml`](.github/workflows/wheels.yml))
  building cp311-abi3 wheels for Linux x86_64/aarch64 (zig + manylinux2014),
  macOS x86_64/aarch64, and Windows x86_64 on every push and tag. Release
  workflow downloads pre-built wheels and publishes to PyPI via trusted
  publishing.
- **Coverage via `cargo-llvm-cov`** — Python tests now contribute to Rust
  source coverage by instrumenting the cdylib at build time and accumulating
  profraw across pytest invocations. SonarCloud merges Rust unit + C tests +
  Python-driven LCOV reports. Replaces the obsolete `pytest --cov=edgefirst`
  flow that couldn't see into a binary module.

- **Publisher buffer reuse via Builder pattern (EDGEAI-1289)** — every
  buffer-backed message type now exposes a `Foo::builder()` entry
  point returning a `FooBuilder<'a>` with three finalizers:

  - `build() -> Result<Foo<Vec<u8>>, CdrError>` — allocates a fresh
    buffer (drop-in replacement for the legacy `Foo::new(...)`).
  - `encode_into_vec(&mut Vec<u8>) -> Result<(), CdrError>` — resizes
    the caller's `Vec` to exactly the encoded size and writes. Reuses
    the existing allocation across publishes when capacity suffices.
  - `encode_into_slice(&mut [u8]) -> Result<usize, CdrError>` — writes
    into a fixed-capacity slice, returns bytes written, errors
    `BufferTooShort` without mutating the destination on error.

  Setters are `&mut self -> &mut Self`, supporting both chained
  one-shot and named-reuse idioms. Strings use `Cow<'a, str>`, bulk
  data uses `&'a [u8]`, nested views use `&'a [View<'a>]`. Fixed
  scalars and `CdrFixed` types pass by value.

  27 builders total — every buffer-backed message type in the crate:
  `Header`, `CompressedImage`, `Image`, `Imu`, `NavSatFix`,
  `PointField`, `PointCloud2`, `CameraInfo`, `MagneticField`,
  `FluidPressure`, `Temperature`, `BatteryState`, `Mask`, `LocalTime`,
  `RadarCube`, `RadarInfo`, `Track`, `DetectBox`, `Detect`,
  `CameraFrame`, `Model`, `ModelInfo`, `Vibration`,
  `FoxgloveCompressedVideo`, `FoxgloveTextAnnotation`,
  `FoxglovePointAnnotation`, `FoxgloveImageAnnotation`.

- **In-place scalar setter audit** — every fixed-size field on every
  buffer-backed message now has a `set_*` mutator for publishers that
  update scalars between frames without paying for full
  re-serialisation. `CameraFrame::set_stamp` is ~8 byte writes vs. the
  builder's full re-encode of ~2 MB of pixel data.

- **C FFI builder surface** — every Rust builder has a parallel C
  handle-based API following the `ros_*_builder_t` convention: opaque
  handle, one setter per field (strings copy internally, bulk data
  borrows with a documented lifetime contract), `build()` /
  `encode_into()` finalizers. See `CAPI.md` for the migration pattern.

### Deprecated

- **All legacy `Foo::new(...)` constructors** on buffer-backed message
  types are marked `#[deprecated(since = "3.2.0")]` and will be
  removed in 4.0. Use `Foo::builder()` instead.

- **All legacy `ros_*_encode(...)` C FFI functions** continue to work
  but route through the builder internally. The `ros_*_builder_*` API
  is the recommended replacement.

### Migration

```rust
// Before
let img = Image::new(stamp, "camera", h, w, "rgb8", 0, stride, &pixels)?;

// After (drop-in)
let img = Image::builder()
    .stamp(stamp).frame_id("camera").height(h).width(w)
    .encoding("rgb8").is_bigendian(0).step(stride).data(&pixels)
    .build()?;

// Or, with buffer reuse across publishes
let mut cdr_buf = Vec::new();
let mut b = Image::builder();
b.frame_id("camera").height(h).width(w).encoding("rgb8").step(stride);
loop {
    b.stamp(now()).data(&pixels);
    b.encode_into_vec(&mut cdr_buf)?;
    publish(&cdr_buf);
}
```

## [3.1.0] - 2026-04-22

### Added

- **UAV telemetry schemas (TOP2-770)** — seven ROS 2 common_interfaces
  types plus one new EdgeFirst type, all with full Rust / Python /
  C / C++ surface and golden CDR fixtures:

  - `sensor_msgs/msg/MagneticField` — Header + Vector3 + float64[9].
  - `sensor_msgs/msg/FluidPressure` — Header + float64 + variance.
  - `sensor_msgs/msg/Temperature` — Header + float64 + variance.
  - `sensor_msgs/msg/BatteryState` — Header + 7 f32 + 3 enum u8 + bool
    + 2 f32 sequences + 2 strings. `POWER_SUPPLY_STATUS_*`,
    `POWER_SUPPLY_HEALTH_*`, `POWER_SUPPLY_TECHNOLOGY_*` constants
    exposed in all four languages.
  - `nav_msgs/msg/Odometry` (new module) — Header + child_frame_id +
    `PoseWithCovariance` + `TwistWithCovariance`.
  - `geometry_msgs/msg/PoseWithCovariance` — `CdrFixed` (344 B).
  - `geometry_msgs/msg/TwistWithCovariance` — `CdrFixed` (336 B).
  - `edgefirst_msgs/msg/Vibration` (new schema) — Header + 2 u8 enums
    (`MEASUREMENT_*`, `UNIT_*`) + f32 band + `Vector3 vibration` +
    `uint32[] clipping`. Generalizes MAVLink VIBRATION, ArduPilot
    VIBE, PX4 `vehicle_imu_status`, and ISO 10816/20816 industrial
    broadband vibration sensors. Drives the `adis-uav-mavlink`
    bridge's `flight/vibration` topic (TOP2-766).

  Bindings across all four languages:

  - Rust: `edgefirst_schemas::sensor_msgs::{MagneticField,
    FluidPressure, Temperature, BatteryState}`,
    `edgefirst_schemas::nav_msgs::Odometry`,
    `edgefirst_schemas::edgefirst_msgs::Vibration`,
    `geometry_msgs::{PoseWithCovariance, TwistWithCovariance}`.
  - C: `ros_<type>_t` + `ros_<type>_from_cdr` / `_free` /
    `_get_*` / `_as_cdr` accessors for buffer-backed types; `encode` /
    `decode` pair for CdrFixed types. `ros_*` prefix retained for
    consistency with the rest of the 3.x C API (per-namespace prefix
    normalization deferred to 4.0.0).
  - C++: header-only view classes `MagneticFieldView`,
    `FluidPressureView`, `TemperatureView`, `BatteryStateView`,
    `OdometryView`, `VibrationView` (move-only, non-owning), plus
    value classes `PoseWithCovariance`, `TwistWithCovariance`.
    `BatteryStateView` and `VibrationView` expose their constants as
    `static constexpr` members.
  - Python: dataclasses already present in
    `edgefirst.schemas.{sensor_msgs, nav_msgs, geometry_msgs}`;
    `edgefirst.schemas.edgefirst_msgs.Vibration` added with
    `VibrationMeasurement` and `VibrationUnit` enums.

  All six Header-prefixed buffer-backed types ship with a parametric
  `frame_id`-length sweep test (lengths 0..=16) to lock in freedom
  from the EDGEAI-1243 class of alignment bug.

- **CameraFrame / CameraPlane** — new multi-plane video frame schema
  (`edgefirst_msgs/msg/CameraFrame`, `edgefirst_msgs/msg/CameraPlane`).
  Supports planar formats (NV12, I420, planar RGB HWC/NCHW, signed i8
  model inputs), hardware codec bitstreams (H.264/H.265/MJPEG with
  `used < size`), DMA-fence sync fd, monotonic frame sequence counter,
  four-axis colorimetry (primaries / transfer / encoding matrix / range),
  and an off-device bridge path via per-plane inlined `data[]` when
  `fd == -1`.

  Bindings added in all four languages:

  - Rust: `edgefirst_schemas::edgefirst_msgs::CameraFrame<B>`,
    `CameraPlaneView`, plus `scan_plane_element` / `write_plane_element`
    / `size_plane_element` helpers matching the `Detect` / `DetectBox`
    precedent.
  - C: `ros_camera_frame_t`, `ros_camera_plane_t`, and the
    associated `ros_camera_frame_*` / `ros_camera_plane_*`
    accessors. Parent-borrowed plane pointers protected by an
    `owned=false` flag mirroring `ros_box_free` defense-in-depth.
    (The `ros_` prefix is retained for consistency with the rest of
    the 3.x C API; a full prefix normalization to per-namespace
    prefixes — `edgefirst_*`, `foxglove_*`, `geometry_*`, etc. — is
    planned for 4.0.0.)
  - C++: `edgefirst::schemas::CameraFrameView`,
    `edgefirst::schemas::detail::BorrowedCameraPlaneView`, with
    `planes()` yielding a range over parent-borrowed plane views.
  - Python: `edgefirst.schemas.edgefirst_msgs.CameraFrame`,
    `CameraPlane` dataclasses.

- **Eight golden CDR fixtures** for CameraFrame in
  `testdata/cdr/edgefirst_msgs/`: metadata-only `CameraFrame_empty`,
  single-plane RGB8, NV12 (shared fd), I420 (three planes), planar
  RGB NCHW, split-fd MPLANE (distinct fd per plane) with GPU fence,
  H.264 bitstream oversized buffer, and inlined-data off-device
  bridge. Round-tripped in Rust, Python, C, and C++ tests.

- **Schema registry** registers `edgefirst_msgs/msg/CameraFrame` and
  `edgefirst_msgs/msg/CameraPlane`.

### Fixed

- **`NavSatFix` accessor alignment bug (EDGEAI-1243).** `latitude()`,
  `longitude()`, `altitude()`, `position_covariance()`, and
  `position_covariance_type()` returned wrong values when the
  `frame_id` string length caused `offsets[0]` to land at an absolute
  buffer offset ≡ 1 (mod 8) — e.g. `frame_id = "gps_link"` (8 chars, the
  canonical ROS GPS frame). Root cause: `fixed_base` used
  `cdr_align(offsets[0] + NavSatStatus::CDR_SIZE, 8)` assuming
  `NavSatStatus` is always 4 bytes, but `int8 + uint16` collapses to
  3 bytes at odd CDR-relative start positions. Fixed by capturing the
  true post-`NavSatStatus` position from the cursor during `from_cdr`
  / `new` into `offsets[1]`, mirroring the pattern used elsewhere in
  the crate (`CameraFrame::planes_pos`, `CompressedImage::offsets[1]`).

  The on-wire bytes produced by `NavSatFix::new(...).to_cdr()` were
  always correct — any spec-compliant CDR decoder read them correctly.
  The defect was confined to the in-crate offset-math accessor shortcut.

  Regression test `navsatfix_accessors_robust_across_frame_id_alignments`
  sweeps `frame_id` lengths 0..=16 (every mod-8 residue). Previous
  golden coverage used a single `frame_id = "test_frame"` (10 chars)
  which landed in a non-bug region by coincidence.

- **`CdrFixed` trait docs** now warn that `CDR_SIZE` is only a reliable
  constant for types whose alignment requirements do not increase within
  the type. `NavSatStatus` is the sole counterexample in the crate and
  is marked with an in-source warning flagging the position-dependent
  size.

### Deprecated

- **`edgefirst_msgs/msg/DmaBuffer`** — superseded by `CameraFrame`.
  Removed in 4.0.0. Deprecated APIs (all retained through 3.x):
  - Rust: `DmaBuffer<B>`, `DmaBuffer::new`, `DmaBuffer::from_cdr`, and
    the `pid` / `fd` / `width` / `height` / `stride` / `fourcc` /
    `length` accessors.
  - C: `ros_dmabuffer_t`, `ros_dmabuffer_from_cdr`,
    `ros_dmabuffer_free`, `ros_dmabuffer_encode`, and all
    `ros_dmabuffer_get_*` accessors.
  - C++: `edgefirst::schemas::DmaBufferView`,
    `edgefirst::schemas::DmaBuffer`.
  - Python: `edgefirst.schemas.edgefirst_msgs.DmaBuffer`.

### Notes

- The canonical grammar for the `format` string (e.g. `"NV12"`,
  `"rgb8_planar_nchw"`, `"h264"`, `"nv12:amlogic_fbc"`) is documented
  separately in a follow-up design spec informed by edgefirst-camera,
  HAL, and fusion-trainer consumer input.
- New topics introduced by consumers of this schema should omit the
  `rt/` prefix (e.g. `camera/frame`); the prefix is optional and is
  being phased out project-wide.

## [3.0.0] - 2026-04-10

This release introduces a header-only C++17 wrapper around the C API and
refactors the way embedded child messages (boxes inside Detect/Model, masks
inside Model) are exposed. The refactor is **source- and binary-incompatible**
for C code that called `ros_box_as_cdr` or `ros_mask_as_cdr`, and the shared
library SONAME changes from `libedgefirst_schemas.so.2` to
`libedgefirst_schemas.so.3`. See the Migration section below.

### Added

- **C++ header-only wrapper** — `include/edgefirst/schemas.hpp` provides a
  complete C++17 API over the C library: RAII move-only view types
  (`ImageView`, `HeaderView`, `DetectView`, `ModelView`, …) and owning types
  (`Image`, `Header`, `Mask`, `DmaBuffer`, …), `expected<T, Error>` for all
  fallible operations (no exceptions), and range-based iteration for array
  children (`for (auto box : det.boxes()) { ... }`). Links against the same
  `libedgefirst_schemas.so` as the C API — no separate library to build.
- **Indexed child accessors in the C API** — three new functions return
  parent-borrowed child handles, replacing the previous bulk-array pattern
  and enabling the new C++ iteration API:
  - `ros_detect_get_box(view, i)` — returns a `const ros_box_t*` borrowed
    from the parent Detect.
  - `ros_model_get_box(view, i)` — same, for Model.
  - `ros_model_get_mask(view, i)` — returns a `const ros_mask_t*` borrowed
    from the parent Model.
  Returned pointers are owned by the parent handle; do **not** pass them to
  `ros_box_free()` / `ros_mask_free()`. Lifetime is tied to both the parent
  handle and the parent's CDR buffer. See [CAPI.md § Memory Management,
  Rule 5](CAPI.md#memory-management).
  - **`ros_box_get_track_created_sec(box)` / `ros_box_get_track_created_nanosec(box)`**
    — expose the box's track_created timestamp. Previously populated in the
    view but lacked a C accessor. Also exposed via C++ `BoxView::track_created()`
    and `BorrowedBoxView::track_created()`.
- `examples/cpp/example.cpp` — C++ example mirroring the C example:
  CdrFixed encode/decode, buffer-backed encode/view round-trips, zero-copy
  field access via `std::string_view` / `span<const uint8_t>`.
- `include/edgefirst/stdlib/expected.hpp` — vendored tl::expected (CC0-1.0)
  providing `std::expected`-compatible semantics on C++17 targets. The
  wrapper picks up `std::expected` automatically on C++23+. Namespace unified
  under `edgefirst::stdlib::` (renamed from upstream `tl::`).
- `include/edgefirst/stdlib/span.hpp` — minimal C++17 span shim that
  aliases `std::span` on C++20+ and supplies a two-pointer fallback otherwise.
  Moved from the former `detail/` directory; namespace unified under `edgefirst::stdlib::`.
- Makefile targets: `test-cpp`, `test-cpp-asan`, `test-cpp-xml`,
  `test-cpp-asan-xml` (Catch2-based C++ test suite with JUnit output),
  `example-cpp` (build the C++ example), and `install` (installs headers,
  C++ stdlib headers, and the versioned library symlink chain to `PREFIX`,
  default `/usr/local`).
- **`release()` ownership transfer on owning types** — `Header`, `Image`,
  `CompressedImage`, `CompressedVideo`, `DmaBuffer`, and `Mask` now expose
  `Released release() && noexcept` returning a raw `(data, size)` POD.
  This transfers ownership of the encoded CDR byte buffer out of the
  wrapper so the caller can hand it to a downstream sink (for example
  `zenoh::Bytes` with a custom deleter) without an intermediate copy.
  After `release()` the wrapper is empty and its destructor is a safe
  no-op. See `Released` in `schemas.hpp` and the "publishing" code
  example in the file-level Doxygen block for the zenoh-cpp pattern.

### Changed — BREAKING (for C callers caching child handles)

- `ros_box_t` and `ros_mask_t` are now **view types backed by the parent
  handle's CDR buffer** rather than standalone allocated structs. Child
  handles returned by `ros_detect_get_box`, `ros_model_get_box`, and
  `ros_model_get_mask` are owned by the parent and must not be freed
  independently. Top-level `ros_box_from_cdr` / `ros_mask_from_cdr` (decoding
  a standalone box or mask CDR slice) continue to work and still produce
  caller-owned handles that **must** be freed with `ros_box_free` /
  `ros_mask_free`.

### Removed — BREAKING

- `ros_box_as_cdr` and `ros_mask_as_cdr` are removed. Embedded child boxes
  and masks live inside the parent's CDR buffer and have no independent CDR
  encoding; producing one would require **re-encoding** the child into a
  fresh allocation, which violates the library's zero-copy contract.

  **Migration.** If you previously called `ros_box_as_cdr(box)` or
  `ros_mask_as_cdr(mask)` to forward an embedded child as a standalone
  message, forward the **entire parent** instead and let downstream code
  iterate it:

  ```c
  // Before (2.2.x):
  size_t box_len;
  const uint8_t* box_cdr = ros_box_as_cdr(box, &box_len);
  publish("topic/box", box_cdr, box_len);   // no longer possible

  // After (3.0.0):
  size_t parent_len;
  const uint8_t* parent_cdr = ros_detect_as_cdr(detect, &parent_len);
  publish("topic/detect", parent_cdr, parent_len);
  // Subscribers iterate with ros_detect_get_box(detect, i).
  ```

  Standalone box/mask CDR slices (decoded with `ros_box_from_cdr` /
  `ros_mask_from_cdr`) remain fully supported; only the *embedded-child*
  forwarding path is affected.

  **Trade-offs to note:**
  - **Wire size**: forwarding the full parent CDR carries the header, other
    boxes, and any additional parent-level fields — a multiplier of N× for a
    Detect with N boxes compared to the old single-box path.
  - **Iteration order**: subscribers must now iterate to find the specific
    box they want; if the old pattern relied on "the i-th message is the i-th
    box", consider encoding the box index into a sidecar field or splitting
    topics by box.

### Fixed

- Stale `@param data` doc comments on all `ros_<type>_from_cdr` functions
  (both `src/ffi.rs` and `include/edgefirst/schemas.h`) now correctly read
  "borrowed; must outlive the returned handle" instead of the previous
  misleading "copied internally" wording.
- **Zero-copy blob getters and `as_cdr` functions now initialize `*out_len = 0`
  on the NULL-view path** — previously left uninitialized, which could lead to
  undefined behavior in defensively-written C callers. Affects ~25 functions
  including `ros_image_get_data`, `ros_mask_get_data`, all 15 `ros_*_as_cdr`
  variants, and `ros_radar_cube_get_layout`.
- **Detect/Model decode is now single-pass** — the FFI layer previously walked
  the CDR buffer twice (once during validation in `Detect::from_cdr`, again in
  `inner.boxes()` to materialize child views for the `ros_detect_get_box` /
  `ros_model_get_box` / `ros_model_get_mask` accessors). The FFI now uses new
  crate-private `from_cdr_collect_boxes` / `from_cdr_collect_children` helpers
  that fuse the two passes. Typical speedup proportional to the number of
  boxes/masks per message.
- **Testing and documentation improvements:**
  - Comprehensive Doxygen coverage in `schemas.hpp` (~280 per-symbol briefs).
  - Doxyfile + `make docs` target (new).
  - Runtime `ChildRange` iteration tests replace the previous compile-time stubs.
  - Pointer-identity zero-copy coverage extended to 8 types.
  - Real move-semantics tests for 13 view types (replaced stub tests).
  - CI matrix extended to `[gcc, clang] × [c++17, c++20]`.

### Notes for downstream packagers

This release removes exported symbols (`ros_box_as_cdr`, `ros_mask_as_cdr`).
Per SemVer 2.0.0 this mandates a MAJOR version bump; the library's SONAME is
therefore bumped from `libedgefirst_schemas.so.2` to `libedgefirst_schemas.so.3`.
Distribution packagers maintaining their own SOVERSION mapping should treat
3.0.0 as ABI-incompatible with 2.2.x. The 2.x and 3.x series can coexist on
disk via the distinct SONAMEs.

## [2.2.1] - 2026-04-10

### Fixed

- C library SOVERSION layout now follows the standard GNU/Linux convention.
  The Makefile previously created a single backwards symlink
  (`libedgefirst_schemas.so.MAJOR → libedgefirst_schemas.so`) and never
  produced the intermediate `.so.MAJOR.MINOR` / `.so.MAJOR.MINOR.PATCH`
  names. Both `make lib` and the release workflow now produce the chained
  layout `libedgefirst_schemas.so → .so.MAJOR → .so.MAJOR.MINOR →
  .so.MAJOR.MINOR.PATCH` with the fully-qualified name as the real file.
- `CAPI.md` installation snippet now installs the versioned file and the
  full symlink chain (the previous instructions copied only `.so`, leaving
  the loader unable to resolve the embedded SONAME without a manual
  `ldconfig` fixup).

## [2.2.0] - 2026-03-22

### Added

- Type-coercing field reads via `PointFieldType::read_as_f64` — converts any stored
  numeric type to `f64` without precision loss; used by all coercion methods below
- `FieldDesc::read_as_f64` and `read_as_f32` — per-field coercion from any
  `PointFieldType` to a common float target (`f32` may lose precision for
  `Int32`/`Uint32` >24-bit or `Float64` narrowing)
- Public accessors `DynPoint::cloud()` and `DynPoint::data()` enabling zero-overhead
  hot-loop pattern with pre-resolved field descriptors
- Convenience methods on `DynPoint`: `read_as_f64` and `read_as_f32`
  (name-based coercing reads)
- Bulk coercing methods on `DynPointCloud`: `gather_as_f64` and `gather_as_f32`

## [2.1.0] - 2026-03-20

### Added

- Zero-copy `pointcloud` access layer over PointCloud2 data buffers (`sensor_msgs::pointcloud`)
  - `DynPointCloud`: Runtime field inspection with dynamic typed access to individual point fields
  - `DynPoint`: Zero-copy single-point view with by-name and pre-resolved descriptor access
  - `PointCloud<P>`: Compile-time typed access via the `Point` trait and `define_point!` macro
  - `PointFieldIter`: Non-allocating iterator over PointCloud2 field descriptors
  - `FieldDesc`, `PointFieldType`, and `PointCloudError` public types
- Convenience methods on `PointCloud2`: `as_dyn_cloud()` and `as_typed_cloud::<P>()`
  for direct construction of pointcloud views from a decoded message
- Complete `DynPoint` accessor coverage for all scalar types:
  `read_f32`, `read_f64`, `read_u8`, `read_u16`, `read_u32`,
  `read_i8`, `read_i16`, `read_i32` (plus `_at` variants)
- Bulk `gather_*` methods for all scalar types on `DynPointCloud`
- PointCloud access benchmarks for `DynPointCloud` and typed `PointCloud<P>`

### Changed

- Refactored `sensor_msgs` into a multi-file module (`sensor_msgs/mod.rs` +
  `sensor_msgs/pointcloud.rs`). Existing `use edgefirst_schemas::sensor_msgs::*`
  imports are unaffected.

## [2.0.1] - 2026-03-12

### Added

- C API functions for ModelInfo labels access: `ros_model_info_get_labels_len()`, `ros_model_info_get_label()`
- C API functions for ModelInfo shape access: `ros_model_info_get_input_shape()`, `ros_model_info_get_output_shape()`
- `CdrCursor::check_seq_count()` for sequence count validation against buffer bounds
- Golden CDR test data for multi-box Detect, ModelInfo with labels, and empty ModelInfo
- Comprehensive edge case tests for ModelInfo labels and DetectBox variable-length fields

### Changed

- Reduced ModelInfo offset table from 7 to 6 entries (removed unused slot)
- Reduced FoxgloveImageAnnotation offset table from 3 to 2 entries (removed unused slot)

## [2.0.0] - 2026-03-10

### Changed — BREAKING

**Replaced serde-based CDR with zero-copy CDR infrastructure.**

This release replaces the `serde` + `cdr` crate serialization with a hand-written
zero-copy CDR1-LE implementation. Wire format is unchanged — existing CDR
buffers from ROS 2 DDS remain fully compatible. The Rust and C APIs have changed
substantially.

**Removed:**
- `serde`, `cdr`, and `serde_derive` dependencies
- `src/serde_cdr.rs` module (replaced by `src/cdr.rs`)
- `Serialize` / `Deserialize` derives on all message types
- Owned-field struct constructors (replaced by buffer-backed generics)

**Added:**
- `cdr` module — `CdrCursor`, `CdrWriter`, `CdrSizer`, `CdrFixed` trait,
  `encode_fixed` / `decode_fixed` helpers, zero-copy `rd_*` / `wr_*` primitives
- Buffer-backed generic types `Type<B: AsRef<[u8]>>` for all variable-length
  messages — zero-copy `from_cdr(&[u8])` borrows the buffer with no allocation
- `CdrFixed` implementations for all fixed-size types (Time, Duration, Vector3,
  Quaternion, Pose, ColorRGBA, NavSatStatus, RegionOfInterest, etc.)
- O(1) field accessors via pre-computed offset tables
- Zero-copy typed array views (`&[i16]`, `&[f32]`, `&[f64]`) on LE targets
- IMU FFI accessors: orientation, angular velocity, linear acceleration, and
  all three covariance matrices now accessible from C API
- 46 golden CDR test files generated by Python pycdr2 for cross-language
  validation (3-phase: decode, construct byte-identical, modify roundtrip)
- `CdrError` type with proper `Result`-based error handling throughout:
  `encode_fixed`, buffer-backed constructors, and setter methods all return
  `Result`. Zero panics in production library code — validated-buffer
  accessors use `expect()` with documented invariants.
- [`CAPI.md`](CAPI.md) — comprehensive C API reference with architecture
  overview, memory management rules, error handling, full API signatures
  for all types, and working examples
- Updated `examples/c/example.c` to demonstrate the new zero-copy C API

**Performance** (measured on Cortex-A53 @ 1.8 GHz, see [`BENCHMARKS.md`](BENCHMARKS.md)):
- Zero-copy borrow (`from_cdr`) in 38–166 ns regardless of payload size —
  applies to both Rust and C APIs; the C FFI `ros_*_from_cdr()` borrows the
  caller's buffer directly with no intermediate copy
- Rust encoding 270–530× faster than Python pycdr2 serialization
- Rust decoding effectively unbounded speedup for large payloads — 1.8 billion×
  faster for 1.5 MB radar cubes, growing proportionally with message size

### Migration Guide

**Rust API — CdrFixed types (Time, Vector3, Pose, etc.):**

```rust
// Before (1.x): serde-based
use edgefirst_schemas::serde_cdr;
let bytes = serde_cdr::to_cdr_bytes(&time).unwrap();
let time: Time = serde_cdr::from_cdr_bytes(&bytes).unwrap();

// After (2.0): CdrFixed
use edgefirst_schemas::cdr;
let bytes = cdr::encode_fixed(&time)?;
let time: Time = cdr::decode_fixed(&bytes)?;
```

**Rust API — Buffer-backed types (Image, PointCloud2, etc.):**

```rust
// Before (1.x): Owned structs with serde
let img = sensor_msgs::Image {
    header: Header { stamp, frame_id: "camera".into() },
    height: 480, width: 640, encoding: "rgb8".into(),
    is_bigendian: 0, step: 1920, data: pixel_data,
};
let bytes = serde_cdr::to_cdr_bytes(&img).unwrap();
let decoded: Image = serde_cdr::from_cdr_bytes(&bytes).unwrap();

// After (2.0): Buffer-backed constructors
let img = sensor_msgs::Image::new(
    stamp, "camera", 480, 640, "rgb8", 0, 1920, &pixel_data,
)?;
let bytes = img.to_cdr();                          // Get the CDR buffer
let decoded = sensor_msgs::Image::from_cdr(&bytes).unwrap(); // Zero-copy borrow
let height = decoded.height();                     // O(1) accessor
```

**Rust API — Zero-copy borrow (new capability):**

```rust
// Borrow existing bytes — no allocation, no copy
let view = sensor_msgs::Image::from_cdr(cdr_slice)?;
let pixels: &[u8] = view.data();     // Points into cdr_slice
let frame: &str = view.frame_id();   // Points into cdr_slice
```

**C API — Completely refactored for zero-copy CDR:**

The C API has been redesigned around the same zero-copy CDR patterns as the
Rust API. The old `_new()` + `_set_*()` + `_serialize()` mutable-handle
pattern is replaced by:

- **CdrFixed types** — `ros_<type>_encode(buf, cap, &written, ...fields)` /
  `ros_<type>_decode(data, len, ...out_fields)` directly into caller buffers.
  No opaque handles, no heap allocation.
- **Buffer-backed types** — `ros_<type>_encode(...)` for construction,
  `ros_<type>_from_cdr(data, len)` for decoding into immutable view handles,
  `ros_<type>_get_*()` for O(1) field access.
- **Borrowed pointers** — String and byte-array getters now return `const`
  pointers into the handle's internal buffer. Do **not** `free()` them
  (the old API returned allocated copies that required `free()`).
- **`ros_bytes_free()`** — Encode output must be freed with `ros_bytes_free()`
  instead of `free()`.

See [`CAPI.md`](CAPI.md) for the complete C API reference, memory management
rules, error handling conventions, and working examples.

**Python API — No changes.** Python bindings continue to use pycdr2 for
CDR serialization. No migration required.

## [1.5.5] - 2026-02-17

### Fixed
- Release workflow race condition: build jobs now upload workflow artifacts
  and a final job publishes the release in one shot
- Changelog extraction in release workflow not matching version due to `v` prefix

## [1.5.4] - 2026-02-17

### Added
- pkg-config configuration file (`edgefirst-schemas.pc`) included in C API release packages
- SOVERSION symlinks in C API release packages (GNU/Linux `libedgefirst_schemas.so.1` convention)

### Fixed
- C API test builds failing due to missing SONAME symlink for runtime linker

## [1.5.3] - 2026-02-12

### Fixed
- **C API: Replaced bulk array getters with indexed accessors for opaque types**
  - `ros_point_cloud2_get_fields()` → `ros_point_cloud2_get_num_fields()` + `ros_point_cloud2_get_field_at()`
  - `edgefirst_detect_get_boxes()` → `edgefirst_detect_get_num_boxes()` + `edgefirst_detect_get_box_at()`
  - Returning `Vec::as_ptr()` for opaque Rust-layout structs (containing `String`) was unusable from C
    since forward-declared types have unknown `sizeof`, making `fields[i]` impossible to compile
- C API: Fixed out-of-bounds handling in `edgefirst_detect_get_box_at()` and
  `ros_point_cloud2_get_field_at()` — replaced `assert!` (which panics across FFI, causing UB)
  with safe `match .get(index)` returning `NULL`
- C API: Added 5 missing declarations to `schemas.h`:
  - `foxglove_point_annotations_get_num_outline_colors()`
  - `foxglove_point_annotations_get_outline_color_at()`
  - `foxglove_point_annotations_set_outline_colors()`
  - `foxglove_point_annotations_clear_outline_colors()`
  - `edgefirst_detect_clear_boxes()`
- Fixed `EdgeFirstDmaBuf` → `EdgeFirstDmaBuffer` type name in C example (`examples/c/example.c`)

## [1.5.2] - 2026-01-27

### Fixed
- C API errno handling now uses portable `errno` crate for Windows and macOS support
- Replaced platform-specific set_errno implementations with cross-platform solution

## [1.5.1] - 2026-01-26

### Fixed
- Fixed PyPI trusted publisher configuration for automated releases
- Removed redundant ROS workflow trigger on tag pushes
- Added cross-workflow Debian package publishing to GitHub Releases

## [1.5.0] - 2026-01-26

### Added

**C API Expansion:**
- Comprehensive C FFI bindings for all message types via `libedgefirst_schemas.so`
- New C header `include/edgefirst/schemas.h` with full Doxygen documentation
- Support for 60+ message types across all namespaces:
  - `builtin_interfaces`: Time, Duration
  - `std_msgs`: Header, ColorRGBA
  - `geometry_msgs`: Vector3, Point, Point32, Quaternion, Pose, Pose2D, PoseStamped, Transform, TransformStamped, Twist, TwistStamped, Accel, AccelStamped, Wrench, WrenchStamped, Inertia, InertiaStamped, Polygon, PolygonStamped, PoseArray, PoseWithCovariance, PoseWithCovarianceStamped, TwistWithCovariance, TwistWithCovarianceStamped, AccelWithCovariance, AccelWithCovarianceStamped
  - `sensor_msgs`: Image, PointCloud2, PointField, CompressedImage, CameraInfo, RegionOfInterest, Imu, NavSatFix, NavSatStatus, Range, Temperature, RelativeHumidity, Illuminance, FluidPressure, BatteryState, JointState, Joy, JoyFeedback, JoyFeedbackArray, TimeReference, LaserScan, MultiEchoLaserScan, LaserEcho, MagneticField
  - `nav_msgs`: Odometry, Path, OccupancyGrid, MapMetaData, GridCells
  - `rosgraph_msgs`: Log, Clock
  - `foxglove_msgs`: CompressedVideo
  - `edgefirst_msgs`: DmaBuf, RadarCube, RadarInfo, Mask, Model, ModelInfo, Detect, Box, Track
- Service message types: SetBool, Trigger, Empty
- Complete unit tests for C API using Criterion test framework

**Benchmark Suite:**
- Comprehensive CDR serialization benchmarks for all heavy message types
- On-target benchmark execution on NXP i.MX 8M Plus (Cortex-A53)
- SmartMicro DRVEGRD radar configurations:
  - DRVEGRD-169 (Corner Radar): Ultra-Short, Short, Medium, Long modes
  - DRVEGRD-171 (Front Radar): Short, Medium, Long modes
- Image benchmarks with RGB8, YUYV, NV12 encodings at VGA/HD/FHD
- Mask benchmarks at 320/640/1280 with 8 and 32 classes
- CompressedMask benchmarks with zstd compression
- DmaBuf zero-copy reference benchmarks (nanosecond scale)
- PointCloud2 benchmarks from sparse (1K) to very dense (131K points)

**Schema Registry:**
- Runtime schema name registry (`schema_registry.rs`, `registry.py`) for type lookup by ROS 2 schema name

**MCAP Validation:**
- Rust MCAP integration tests for real-world CDR validation against hardware recordings
- Python MCAP tests (`test_mcap.py`) and schema registry tests (`test_schema_registry.py`)

**Release Packaging:**
- Pre-built C API binary packages for Linux x86_64 and aarch64 attached to GitHub Releases
- Archives include shared library (.so), static library (.a), C header, README, and LICENSE

**CI/CD Improvements:**
- QuickChart integration for grouped bar charts in GitHub Actions Summary
- Criterion JSON parsing for reliable benchmark data extraction
- EnricoMi/publish-unit-test-result-action for C API test reporting
- SonarCloud integration with Rust and C coverage reporting via llvm-cov
- On-target ARM64 benchmark execution via self-hosted runner

### Changed
- Benchmark charts now auto-scale Y-axis to actual data
- DmaBuf benchmarks display in nanoseconds for precision
- All chart values show 2 decimal places for readability
- Updated `sonar-project.properties` to include C API sources and tests

### Fixed
- Criterion `slope: null` handling for benchmarks without linear fit
- UTF-8 encoding issues in Mermaid charts (switched to QuickChart)
- Stale benchmark cache causing legacy names to appear

## [1.4.1] - 2025-11-18

### Changed
- **All packages now licensed under Apache-2.0**: Updated Rust crate, Python package, and ROS2 package metadata to reflect Apache-2.0 license across all distributions
- SBOM generation is now 3x faster (17s → 5-6s), reducing build times for downstream users
- Updated dependency scanning for improved security and compliance

### Fixed
- Improved reliability of license policy enforcement

## [1.4.0] - 2025-11-17

### Added

**Version Management:**
- Implemented cargo-release for automated version management across Rust, Python, and ROS2
- Added `release.toml` with pre-release-replacements for version synchronization
- Created `.github/scripts/check_version_sync.sh` to verify version consistency
- Added dedicated `version-check.yml` GitHub Actions workflow to block PRs with version mismatches

**CI/CD Improvements:**
- Created automated GitHub Release workflow (`release.yml`)
- Fixed GitHub Actions workflow syntax errors (branches array format)
- Removed version manipulation from rust.yml and pypi.yml (now managed by cargo-release)
- Added automated CHANGELOG extraction for GitHub Releases

**Documentation:**
- Updated CONTRIBUTING.md with comprehensive cargo-release workflow documentation
- Added visual workflow diagram showing developer actions vs automated steps
- Clarified that GitHub Release is auto-created by tag push, not manually
- Added troubleshooting section for failed releases

**Package Updates:**
- Updated ROS2 package.xml to use real version instead of 0.0.0 placeholder
- Updated debian/rules to extract version from package.xml instead of git tags

### Changed
- Python version now sourced from `__init__.py` __version__ (industry standard)
- All three version sources (Cargo.toml, __init__.py, package.xml) now synchronized via cargo-release
- Release process now uses standard cargo-release steps: version, replace, commit, tag, push

### Fixed
- Version synchronization issues between Rust, Python, and ROS2 packages
- GitHub Actions workflow schema validation errors

## [1.3.1] - 2025-05-14

### Changed
- Optimized PointCloud2 decode to decode entire point in one call instead of one call per field
- Use named tuple for even faster decode
- Added decoding fields where count > 1

## [1.3.0] - 2025-05-12

### Added
- PointCloud2 parsing utilities moved from samples to schemas for better reuse
- Boxes field to mask in edgefirst_msgs.py

### Changed
- Migrated to pyproject.toml for Python packaging
- Removed Git hash from version for Python
- More explicit version string parsing for Python __init__.py

### Fixed
- Rust formatting fixes
- Python build module installation
- ModelInfo added to Python schemas
- LocalTime import issues
- Import error: cannot import name 'default_field'
- Added missing PCD fields to p.fields dictionary

## [1.2.11] - 2025-05-06

### Fixed
- Explicitly added edgefirst.schemas module to Python package

## [1.2.10] - 2025-05-04

### Changed
- Removed edgefirst/__init__.py to avoid issues with multiple packages using the edgefirst namespace

## [1.2.9] - 2025-05-03

### Fixed
- RadarInfo Duration initialization

## [1.2.8] - 2025-05-03

### Fixed
- RadarInfo and Model messages not using default_field for Header initialization

## [1.2.7] - 2025-04-30

### Added
- Boxed boolean to mask for instanced segmentation

### Fixed
- Comment about unused encoding
- Duration not using ROS Duration type

## [1.2.6] - 2025-03-27

### Changed
- Formatting and documentation updates

## [1.2.5] - 2025-03-27

### Added
- DmaBuffer message schema and Python API
- Python variants of all provided messages
- Float16 datatype support
- Additional datatypes for model_info
- ModelInfo to Rust schemas
- Custom Detect schema for Python
- CompressedImage schema for JPEG handling
- CompressedVideo schema
- CameraInfo and ImageAnnotation schema for Python parser
- Time conversion traits to u64

### Changed
- Renamed DetectBoxes2D to Detect
- Changed label type from String to u32, then back to String
- Moved Box and Track to separate files
- Corrected Detect to be a sequence of boxes
- Updated comments in detect schema
- Removed is_tracked field from Detect
- Re-organized Rust library to bring all name_msgs into base module

### Fixed
- Fixed edgefirst typo
- Moved detect.py to correct directory
- Updated setup.py to include all Python messages
- Python package long description using README.md
- Python build issues with wheel generation
- Removed auxiliary files from ROS2 schemas not required for this project

[Unreleased]: https://github.com/EdgeFirstAI/schemas/compare/v4.2.0...HEAD
[4.2.0]: https://github.com/EdgeFirstAI/schemas/compare/v4.1.0...v4.2.0
[4.1.0]: https://github.com/EdgeFirstAI/schemas/compare/v4.0.0...v4.1.0
[4.0.0]: https://github.com/EdgeFirstAI/schemas/compare/v3.5.0...v4.0.0
[3.5.0]: https://github.com/EdgeFirstAI/schemas/compare/v3.4.3...v3.5.0
[3.4.3]: https://github.com/EdgeFirstAI/schemas/compare/v3.4.2...v3.4.3
[3.4.2]: https://github.com/EdgeFirstAI/schemas/compare/v3.4.1...v3.4.2
[3.4.1]: https://github.com/EdgeFirstAI/schemas/compare/v3.4.0...v3.4.1
[3.4.0]: https://github.com/EdgeFirstAI/schemas/compare/v3.3.0...v3.4.0
[3.3.0]: https://github.com/EdgeFirstAI/schemas/compare/v3.2.0...v3.3.0
[3.2.0]: https://github.com/EdgeFirstAI/schemas/compare/v3.1.0...v3.2.0
[3.1.0]: https://github.com/EdgeFirstAI/schemas/compare/v3.0.0...v3.1.0
[3.0.0]: https://github.com/EdgeFirstAI/schemas/compare/v2.2.1...v3.0.0
[2.2.1]: https://github.com/EdgeFirstAI/schemas/compare/v2.2.0...v2.2.1
[2.2.0]: https://github.com/EdgeFirstAI/schemas/compare/v2.1.0...v2.2.0
[2.1.0]: https://github.com/EdgeFirstAI/schemas/compare/v2.0.1...v2.1.0
[2.0.1]: https://github.com/EdgeFirstAI/schemas/compare/v2.0.0...v2.0.1
[2.0.0]: https://github.com/EdgeFirstAI/schemas/compare/v1.5.5...v2.0.0
[1.5.5]: https://github.com/EdgeFirstAI/schemas/compare/v1.5.4...v1.5.5
[1.5.4]: https://github.com/EdgeFirstAI/schemas/compare/v1.5.3...v1.5.4
[1.5.3]: https://github.com/EdgeFirstAI/schemas/compare/v1.5.2...v1.5.3
[1.5.2]: https://github.com/EdgeFirstAI/schemas/compare/v1.5.1...v1.5.2
[1.5.1]: https://github.com/EdgeFirstAI/schemas/compare/v1.5.0...v1.5.1
[1.5.0]: https://github.com/EdgeFirstAI/schemas/compare/v1.4.1...v1.5.0
[1.4.1]: https://github.com/EdgeFirstAI/schemas/compare/v1.4.0...v1.4.1
[1.4.0]: https://github.com/EdgeFirstAI/schemas/compare/v1.3.1...v1.4.0
[1.3.1]: https://github.com/EdgeFirstAI/schemas/compare/v1.3.0...v1.3.1
[1.3.0]: https://github.com/EdgeFirstAI/schemas/compare/v1.2.11...v1.3.0
[1.2.11]: https://github.com/EdgeFirstAI/schemas/compare/v1.2.10...v1.2.11
[1.2.10]: https://github.com/EdgeFirstAI/schemas/compare/v1.2.9...v1.2.10
[1.2.9]: https://github.com/EdgeFirstAI/schemas/compare/v1.2.8...v1.2.9
[1.2.8]: https://github.com/EdgeFirstAI/schemas/compare/v1.2.7...v1.2.8
[1.2.7]: https://github.com/EdgeFirstAI/schemas/compare/v1.2.6...v1.2.7
[1.2.6]: https://github.com/EdgeFirstAI/schemas/compare/v1.2.5...v1.2.6
[1.2.5]: https://github.com/EdgeFirstAI/schemas/releases/tag/v1.2.5
