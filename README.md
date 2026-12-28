# EdgeFirst Perception Schemas

[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](LICENSE)
[![Rust](https://img.shields.io/badge/rust-1.70%2B-orange.svg)](https://www.rust-lang.org/)
[![Python](https://img.shields.io/badge/python-3.8%2B-blue.svg)](https://www.python.org/)

**Core message schemas and language bindings for the EdgeFirst Perception middleware**

EdgeFirst Perception Schemas provides the foundational message types used throughout the [EdgeFirst Perception](https://doc.edgefirst.ai/latest/perception/) middleware stack. It delivers high-performance Rust and Python bindings for consuming and producing messages in EdgeFirst Perception applications. The library implements [ROS2](https://www.ros.org/) Common Interfaces, [Foxglove](https://foxglove.dev/) schemas, and custom EdgeFirst message types with CDR (Common Data Representation) serialization over [Zenoh](https://zenoh.io/).

**No ROS2 Required:** EdgeFirst Perception applications work directly on Linux, Windows, and macOS without any ROS2 installation. For systems that do use ROS2, EdgeFirst Perception interoperates seamlessly through the [Zenoh ROS2 DDS Bridge](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds).

## Features

- **🔄 ROS2 Common Interfaces** - Full compatibility with standard [ROS2](https://www.ros.org/) message types (`geometry_msgs`, `sensor_msgs`, `std_msgs`, `nav_msgs`)
- **📊 Foxglove Schema Support** - Native visualization with [Foxglove Studio](https://foxglove.dev/)
- **⚡ Custom EdgeFirst Messages** - Specialized types for edge AI (detection, tracking, tensor/camera frames, radar)
- **🦀 High-Performance Rust Bindings** - Zero-copy serialization with CDR encoding, including typed and dynamic point cloud access
- **🐍 Python Bindings** - Efficient point cloud decoding and message handling
- **📡 Zenoh-Based Communication** - Modern pub/sub over [Zenoh](https://zenoh.io/) middleware
- **💻 Cross-Platform** - Linux, Windows, and macOS support
- **🚫 ROS2 Optional** - No ROS2 installation required for EdgeFirst Perception applications

## Quick Start

### Installation

**Rust** (via [crates.io](https://crates.io/)):

```bash
cargo add edgefirst-schemas
```

As a dependency, the `edgefirst-schemas` crate needs Rust 1.70 or later (1.71 on Windows). Building this repository's workspace and running its tests and benchmarks needs a recent stable toolchain; see [CONTRIBUTING.md](CONTRIBUTING.md#prerequisites).

**Python** (via pip, when published):

```bash
pip install edgefirst-schemas
```

Wheels cover Python 3.8+ (`cp38-abi3`) and Python 3.11+ (`cp311-abi3`, zero-copy). Pip on 3.11+ selects the 3.11 wheel automatically.

For detailed installation instructions and troubleshooting, see the [Developer Guide](https://doc.edgefirst.ai/latest/perception/dev/).

### Consuming Messages (Primary Use Case)

Most applications consume messages from EdgeFirst Perception services. Here's how to decode sensor data:

**Python Example - Consuming PointCloud2:**

```python
from edgefirst.schemas.sensor_msgs import PointCloud2

# Receive CDR bytes from EdgeFirst Perception (Zenoh subscriber, etc.)
pcd = PointCloud2.from_cdr(cdr_bytes)
print(pcd.width, pcd.height, pcd.point_step)
# Packed payload is a zero-copy BorrowedBuf (memoryview on Python 3.11+)
payload = pcd.data
```

**Rust Example - Consuming PointCloud2 (Zero-Copy):**

```rust
use edgefirst_schemas::sensor_msgs::PointCloud2;
use edgefirst_schemas::define_point;
use edgefirst_schemas::sensor_msgs::pointcloud::PointCloud;

// Define your point layout at compile time
define_point! {
    pub struct XyzPoint { x: f32 => 0, y: f32 => 4, z: f32 => 8 }
}

fn process_pointcloud(cdr_bytes: &[u8]) {
    let pcd2 = PointCloud2::from_cdr(cdr_bytes).unwrap();
    let cloud = pcd2.as_typed_cloud::<XyzPoint>().unwrap();
    for point in cloud.iter() {
        println!("{}, {}, {}", point.x, point.y, point.z);
    }
}
```

**Rust Example - Consuming Detection Results:**

```rust
use edgefirst_schemas::edgefirst_msgs::Detect;

fn process_detections(cdr_bytes: &[u8]) {
    let detect = Detect::from_cdr(cdr_bytes).unwrap();
    for bbox in detect.boxes() {
        println!("label={} score={:.2}", bbox.label, bbox.score);
    }
}
```

**Complete working examples:** See the [EdgeFirst Samples](https://github.com/EdgeFirstAI/samples) repository for full subscriber implementations, Zenoh configuration, and integration patterns.

### Producing Messages (Secondary Use Case)

Applications can also produce messages for custom perception pipelines:

**Python Example - Creating Custom Messages:**

```python
from edgefirst.schemas.geometry_msgs import Pose, Point, Quaternion
from edgefirst.schemas.std_msgs import Header

# Create a pose message
pose = Pose(
    position=Point(x=1.0, y=2.0, z=0.5),
    orientation=Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
)
```

**Rust Example - Building Detection Messages:**

```rust
use edgefirst_schemas::builtin_interfaces::Time;
use edgefirst_schemas::edgefirst_msgs::{Detect, DetectBoxView};

fn create_detection() -> Detect<Vec<u8>> {
    let boxes = [DetectBoxView {
        center_x: 0.5,
        center_y: 0.5,
        width: 0.1,
        height: 0.2,
        label: "car",
        score: 0.95,
        distance: 10.0,
        speed: 0.0,
        track_id: "",
        track_lifetime: 0,
        track_created: Time::new(0, 0),
    }];
    Detect::builder()
        .stamp(Time::new(1, 0))
        .frame_id("camera")
        .boxes(&boxes)
        .build()
        .unwrap()
}
```

**Learn more:** The [Developer Guide](https://doc.edgefirst.ai/latest/perception/dev/) covers serialization, Zenoh publishing, and message lifecycle management.

**Examples:** See the [`examples/`](examples/) directory for language-specific examples:
- [`examples/rust/`](examples/rust/) - Rust examples demonstrating message creation and CDR serialization

### CDR Serialization

EdgeFirst Schemas uses [CDR (Common Data Representation)](https://www.omg.org/spec/CDR/) for efficient binary serialization, compatible with ROS2 and DDS systems.

**Rust - Serializing and Deserializing Messages:**

```rust
use edgefirst_schemas::builtin_interfaces::Time;
use edgefirst_schemas::std_msgs::Header;

let stamp = Time { sec: 1234567890, nanosec: 123456789 };

// Buffer-backed construction via builder (writes CDR in place)
let header = Header::builder()
    .stamp(stamp)
    .frame_id("camera_frame")
    .build()
    .unwrap();
let bytes = header.to_cdr();

// Deserialize from CDR bytes (zero-copy view)
let decoded = Header::from_cdr(&bytes[..]).unwrap();
assert_eq!(decoded.stamp(), stamp);
assert_eq!(decoded.frame_id(), "camera_frame");
```

### C++ Usage

A header-only C++17 wrapper provides RAII, move-only semantics, and
`expected<T, Error>` for all fallible operations. Zero-copy is fully
preserved — string and blob accessors return `std::string_view` and
`ef::span<const uint8_t>` that borrow directly from the CDR backing buffer.
The wrapper pairs naturally with zenoh-cpp subscribers that expose
incoming payloads as `ef::span<const uint8_t>`.

**Include:**

```cpp
#include <edgefirst/schemas.hpp>
```

**Link** (same library as the C API):

```bash
g++ -std=c++17 -I/path/to/include -o myapp myapp.cpp \
    -L/path/to/lib -ledgefirst_schemas
```

> **Note:** The `<edgefirst/schemas.hpp>` header transitively includes two compatibility shims from `crates/capi/include/edgefirst/stdlib/`: `expected.hpp` (alias for `std::expected` on C++23+, vendored `tl::expected` fallback on older standards) and `span.hpp` (alias for `std::span` on C++20+, hand-written fallback on C++17). If you use `make install`, these are placed automatically under `$(PREFIX)/include/edgefirst/stdlib/`. If you copy headers manually, ensure both files accompany `schemas.hpp`.

**Decode an Image from an incoming Zenoh payload:**

```cpp
namespace ef = edgefirst::schemas;
using ef::sensor_msgs::ImageView;
using ef::builtin_interfaces::Time;

void on_image(ef::span<const uint8_t> payload) {
    // from_cdr returns expected<ImageView, Error> — no exceptions
    auto img = ImageView::from_cdr(payload);
    if (!img) {
        std::cerr << "decode failed: " << img.error().category()
                  << " in " << img.error().where << "\n";
        return;
    }

    // All accessors are zero-copy borrows into payload
    Time stamp        = img->stamp();
    uint32_t width    = img->width();
    uint32_t height   = img->height();
    std::string_view  enc  = img->encoding();   // e.g. "rgb8"
    ef::span<const uint8_t> px = img->data();

    std::cout << width << "x" << height << " " << enc
              << " (" << px.size() << " bytes)\n";
}
```

**Encode a Header and forward the CDR bytes:**

```cpp
using ef::std_msgs::Header;
using ef::builtin_interfaces::Time;

// encode() returns expected<Header, Error>
// Header is an owning type — it holds the allocated CDR buffer.
auto hdr = Header::encode(Time{1234567890, 0}, "camera_frame");
if (!hdr) { /* handle error */ }

// as_cdr() returns ef::span<const uint8_t> — no copy, no re-serialisation
auto bytes = hdr->as_cdr();
z_publisher_put(pub, bytes.data(), bytes.size(), nullptr);
```

**Error handling:**

Every fallible factory (`from_cdr`, `encode`, `decode`) returns
`expected<T, Error>`. On failure:

```cpp
if (!result) {
    auto& err = result.error();
    std::cerr << err.where << ": " << err.category() << "\n";
    // err.code is the raw POSIX errno (EINVAL, ENOBUFS, EBADMSG)
}
```

**Iterating over array children (e.g., detection boxes):**

```cpp
auto det = ef::DetectView::from_cdr(payload);
if (!det) { /* handle error */ }

for (auto box : det->boxes()) {
    std::cout << "class=" << box.label()
              << " score=" << box.score() << "\n";
}
```

Child views returned by `boxes()` and `masks()` are parent-borrowed — they
do not own memory and become invalid when the parent view is destroyed (see
Rule 5 in [CAPI.md](CAPI.md#memory-management)).

A full working example is in [`examples/cpp/example.cpp`](examples/cpp/example.cpp).
The complete C++ API surface is documented in
[`crates/capi/include/edgefirst/schemas.hpp`](crates/capi/include/edgefirst/schemas.hpp).

### Building from Source

**Rust:**

```bash
cargo build --release
cargo test
```

**Run Benchmarks:**

```bash
# Run all benchmarks
cargo bench

# Run specific benchmark group
cargo bench -- "RadarCube"
cargo bench -- "PointCloud2"

# View HTML reports
open target/criterion/report/index.html
```

**Python:**

```bash
python -m pip install -e .
```

**ROS2 Debian Package** (for ROS2 integration only):

```bash
cd edgefirst_msgs
source /opt/ros/humble/setup.bash
fakeroot debian/rules build
dpkg -i ../ros-humble-edgefirst-msgs_*.deb
```

For complete build instructions, see [CONTRIBUTING.md](CONTRIBUTING.md).

## Message Schemas

EdgeFirst Perception Schemas combines three sources of message definitions:

### 1. ROS2 Common Interfaces

Standard [ROS2](https://www.ros.org/) message types for broad interoperability:

- **`std_msgs`** - Basic primitive types (Header, ColorRGBA, Bool, UInt8)
- **`geometry_msgs`** - Spatial messages (Pose, Transform, Twist, etc.)
- **`sensor_msgs`** - Sensor data (Image, CameraInfo, Imu, NavSatFix, PointCloud2 with [zero-copy access layer](https://docs.rs/edgefirst-schemas/latest/edgefirst_schemas/sensor_msgs/pointcloud/), RelativeHumidity, TimeReference, etc.)
- **`nav_msgs`** - Navigation (MapMetaData, GridCells, OccupancyGrid, Odometry, Path)
- **`builtin_interfaces`** - Time and Duration
- **`rosgraph_msgs`** - Clock

Based on [ROS2 Humble Hawksbill](https://docs.ros.org/en/humble/index.html) LTS release.

### 2. Foxglove Schemas

Visualization-focused message types from [Foxglove Schemas](https://github.com/foxglove/schemas):

- Scene graph visualization - 3D rendering primitives
- Annotation types - Bounding boxes, markers, text
- Panel-specific messages - Optimized for [Foxglove Studio](https://foxglove.dev/)

### 3. EdgeFirst Custom Messages

Specialized types for edge AI perception workflows:

- **`Detect`** - Object detection results with bounding boxes and tracks
- **`Box`** - 2D bounding box with confidence and class
- **`Track`** - Object tracking information with unique IDs
- **`Tensor`** - Tensor payload: dtype, shape, strides, quantization, colorimetry, and planes
- **`TensorPlane`** - One plane, carried behind a platform handle (dma-buf, shm) or inline
- **`TensorStamped`** - A timestamped `Tensor`, for model input and output topics
- **`CameraFrame`** - A timestamped camera frame, carried as a `Tensor`
- **`RadarCube`** - Raw radar data cube for processing
- **`RadarInfo`** - Radar sensor calibration and metadata
- **`Model`** - Neural network model metadata
- **`ModelInfo`** - Inference performance instrumentation
- **`CostmapStatus`** *(experimental)* - Counters and state of the navigation costmap service
- **`PlannerStatus`** *(experimental)* - Counters, state and reasons of the navigation planner service
- **`ControllerStatus`** *(experimental)* - Counters, state and commands of the navigation controller service
- **`Reason`** *(experimental)* - Why a navigation service is in a state or changed its output
- **`Target`** *(experimental)* - Something for the robot to go to and stay near, at an estimated position
- **`ObstacleTrack`** *(experimental)* - One object on the floor followed from scan to scan
- **`ObstacleTrackArray`** *(experimental)* - The obstacle tracks of one scan
- **`Passage`** *(experimental)* - A way through that can be open or closed, such as a door, a gate or a barrier
- **`PassageArray`** *(experimental)* - Every passage one source knows
- **`SurfaceGrid`** *(experimental)* - Class of floor surface in each cell of a costmap grid
- **`LidarInfo`** *(experimental)* - LiDAR identity, configuration and field of view

Types marked *experimental* are draft schemas for testing the navigation prototype. Their fields, constants and CDR layout are likely to change, including breaking changes, until they are finalized.

Full message definitions and field descriptions are in the [API Reference](https://docs.rs/edgefirst-schemas/).

## Platform Support

EdgeFirst Perception Schemas works on:

- **Linux** - Primary development and deployment platform
- **Windows** - Full support for development and integration
- **macOS** - Development and testing support

**No ROS2 Required:** Applications can consume and produce EdgeFirst Perception messages on any supported platform without installing ROS2. ROS2 is only needed if you want to bridge EdgeFirst Perception data into an existing ROS2 ecosystem.

See the [EdgeFirst Samples](https://github.com/EdgeFirstAI/samples) repository for platform-specific examples and setup guides.

## Hardware Platforms

EdgeFirst Perception is optimized for Au-Zone edge AI platforms:

- **[Au-Zone Maivin](https://www.edgefirst.ai/edgefirstmodules)** - Edge AI development platform
- **[Au-Zone Raivin](https://www.edgefirst.ai/edgefirstmodules)** - Rugged edge AI computer for industrial deployment

These platforms provide hardware-accelerated inference and sensor integration. For custom hardware projects, contact Au-Zone for engineering services.

## Use Cases

EdgeFirst Perception Schemas enables:

- **Consuming Sensor Data** - Subscribe to camera, radar, lidar, IMU, GPS topics
- **Processing Detections** - Receive object detection and tracking results
- **Custom Perception Services** - Build new perception algorithms that integrate with EdgeFirst
- **Recording & Playback** - Use with MCAP for data recording and analysis
- **Visualization** - Connect [Foxglove Studio](https://foxglove.dev/) for real-time monitoring
- **ROS2 Integration** - Bridge to ROS2 systems when needed

**Example applications:** Explore the [EdgeFirst Samples](https://github.com/EdgeFirstAI/samples) for complete implementations including camera subscribers, detection visualizers, sensor fusion examples, and custom service templates.

## Documentation

- **[CHANGELOG [Unreleased] Migration](CHANGELOG.md#migration)** — 4.0 breaking changes, wire format, and API migration summary
- **[EdgeFirst Perception Documentation](https://doc.edgefirst.ai/latest/perception/)** - Main documentation hub
- **[Developer Guide](https://doc.edgefirst.ai/latest/perception/dev/)** - In-depth development guide
- **[EdgeFirst Samples](https://github.com/EdgeFirstAI/samples)** - Working code examples
- **[API Reference](https://docs.rs/edgefirst-schemas/)** - Rust API documentation
- **[ROS2 Message Reference](https://docs.ros.org/en/humble/p/common_interfaces/)** - ROS2 Common Interfaces
- **[Foxglove Schemas](https://github.com/foxglove/schemas)** - Foxglove message definitions

## Support

### Community Resources

- **[GitHub Discussions](https://github.com/EdgeFirstAI/schemas/discussions)** - Ask questions and share ideas
- **[Issue Tracker](https://github.com/EdgeFirstAI/schemas/issues)** - Report bugs and request features
- **[EdgeFirst Documentation](https://doc.edgefirst.ai/latest/perception/)** - Comprehensive guides and tutorials
- **[Sample Code](https://github.com/EdgeFirstAI/samples)** - Example applications and integrations

### EdgeFirst Ecosystem

**[EdgeFirst Studio](https://studio.edgefirst.ai)** - Complete MLOps platform for edge AI:
- Deploy models to devices running EdgeFirst Perception
- Monitor inference performance in real-time
- Manage fleets of edge devices
- Record and replay sensor data with MCAP
- Visualize messages with integrated Foxglove
- Free tier available for development

**EdgeFirst Hardware Platforms**:
- [Maivin and Raivin](https://www.edgefirst.ai/edgefirstmodules) edge AI computers
- Custom carrier board design services
- Rugged industrial enclosures for harsh environments

### Professional Services

Au-Zone Technologies offers commercial support for production deployments:

- **Training & Workshops** - Accelerate your team's development with EdgeFirst Perception
- **Custom Development** - Tailored perception solutions and algorithm integration
- **Integration Services** - Connect EdgeFirst Perception to your existing systems
- **Production Support** - SLA-backed support for mission-critical applications

**Contact:** support@au-zone.com | **Learn more:** [au-zone.com](https://au-zone.com)

## Architecture

For detailed information about message serialization, CDR encoding, Zenoh communication patterns, and system architecture, see the [ARCHITECTURE.md](ARCHITECTURE.md) document.

Quick overview:
- Messages are serialized using CDR (Common Data Representation)
- Communication happens over [Zenoh](https://zenoh.io/) pub/sub middleware
- ROS2 interoperability via [Zenoh ROS2 DDS Bridge](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds) when needed
- Zero-copy optimizations for embedded platforms using DMA buffers

## Contributing

We welcome contributions! Please see our [Contributing Guidelines](CONTRIBUTING.md) for details on:

- Development setup and build process
- Code style and testing requirements
- Pull request process
- Issue reporting guidelines

All contributors must follow our [Code of Conduct](CODE_OF_CONDUCT.md).

## Security

For reporting security vulnerabilities, please see our [Security Policy](SECURITY.md). Do not report security issues through public GitHub issues.

## License

Licensed under the Apache License, Version 2.0. See [LICENSE](LICENSE) for details.

```
Copyright © 2025 Au-Zone Technologies. All Rights Reserved.
```

### Third-Party Acknowledgments

This project incorporates schemas and code from:

- **[ROS2 Common Interfaces](https://github.com/ros2/common_interfaces)** - Apache-2.0 License
- **[Foxglove Schemas](https://github.com/foxglove/schemas)** - MIT License
- **[zenoh-ros-type](https://github.com/evshary/zenoh-ros-type)** - Apache-2.0 License (original Rust implementation basis)

See [NOTICE](NOTICE) file for complete third-party license information.

## Related Projects

- **[Zenoh](https://zenoh.io/)** - High-performance pub/sub middleware
- **[ROS2](https://www.ros.org/)** - Robot Operating System
- **[Foxglove Studio](https://foxglove.dev/)** - Robotics visualization and debugging
- **[EdgeFirst Samples](https://github.com/EdgeFirstAI/samples)** - Example applications

---

**EdgeFirst Perception** is a trademark of Au-Zone Technologies Inc.

<img referrerpolicy="no-referrer" src="https://px.edgefirst.ai/a.png?x-pxid=6b7d1551-16c8-4cd5-a983-f642b5af1b2b" alt="" width="1" height="1" style="position:absolute; width:1px; height:1px; opacity:0; pointer-events:none;" />
