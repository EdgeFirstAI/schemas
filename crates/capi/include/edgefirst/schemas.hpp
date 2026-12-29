/**
 * @file schemas.hpp
 * @brief EdgeFirst Schemas — modern C++17 header-only wrapper.
 *
 * SPDX-License-Identifier: Apache-2.0
 * Copyright (c) 2025 Au-Zone Technologies. All Rights Reserved.
 *
 * Header-only C++ wrapper around `<edgefirst/schemas.h>`, providing RAII
 * lifecycle management, move-only semantics, `expected<T, Error>` error
 * handling, zero-copy field access, and range-based iteration for array
 * children — all with zero runtime overhead versus the underlying C API.
 *
 * The wrapper links against the same `libedgefirst_schemas` shared library
 * as the C API; no additional build targets are required.
 *
 * @section ownership Ownership model
 *
 * The wrapper exposes three type categories per buffer-backed message:
 *
 * - **View types** (`HeaderView`, `ImageView`, `DetectView`, …) — non-owning,
 *   move-only references into a CDR byte buffer supplied by the caller. They
 *   are constructed via static `from_cdr(span<const std::uint8_t>)` factories
 *   returning `expected<ViewT, Error>`. The caller's backing buffer must
 *   outlive the view and every `std::string_view` / `span<const std::uint8_t>`
 *   accessor return value.
 *
 * - **Owning types** (`Header`, `Image`, `Mask`, `CompressedImage`,
 *   `CompressedVideo`) — move-only handles that encode a fresh
 *   CDR buffer at construction time via a static `encode(...)` factory.
 *   They own both the encoded bytes and a view handle over them; their
 *   accessors are safe to use as long as the owning instance is alive.
 *
 * - **Builder types** (`HeaderBuilder`, `ImuBuilder`, `DetectBuilder`, …) —
 *   move-only RAII wrappers around the C builder API. Created via a static
 *   `create()` factory returning `expected<Builder, Error>`. Fluent
 *   setter methods allow field-by-field message construction; `build()`
 *   allocates and encodes a CDR buffer (returned as `Released`), while
 *   `encode_into(span<uint8_t>)` writes into a caller-provided buffer
 *   for zero-allocation publishing. Builders are available for all message
 *   types that have a C builder API (60 types).
 *
 * A few types have only a view and no owning `encode()` factory. These
 * can still be constructed via their corresponding builder. Buffer-backed geometry, Odometry, and mavros types are constructed via their builders.
 *
 * @section errors Error handling
 *
 * All fallible operations return `expected<T, Error>`. On C++23+ this is an
 * alias for `std::expected`; on older standards it aliases to the vendored
 * `edgefirst::stdlib::expected` backport (a renamed copy of `tl::expected`).
 * The Error struct carries the POSIX errno code and a static
 * `std::string_view` naming the underlying C function that failed.
 * Exceptions are never thrown by the wrapper; the C library's errno/NULL
 * conventions are mapped uniformly to `expected`.
 *
 * @section zerocopy Zero-copy guarantees
 *
 * Field accessors returning `std::string_view` or `span<const std::uint8_t>`
 * borrow directly into the backing CDR buffer. No bytes are copied. The
 * lifetime of these borrowed references is tied to the view or owning
 * instance, which is in turn tied to the backing buffer. Violating this
 * chain (e.g., destroying the buffer while a view still holds a
 * `std::string_view` from it) is undefined behavior.
 *
 * Array-valued children of parent messages (`DetectView::boxes()`,
 * `ModelView::boxes()`, `ModelView::masks()`) are exposed via a range
 * adaptor that yields lightweight borrowed handles. Each yielded handle is
 * valid only while the parent view is alive.
 *
 * @section threading Thread safety
 *
 * Distinct wrapper instances are safe to use concurrently. A single instance
 * should not be accessed from multiple threads without external
 * synchronization. `errno` is thread-local, so error reporting is
 * thread-safe under the usual POSIX conventions.
 *
 * @section allocation Allocation characteristics
 *
 * View types (`from_cdr`) are allocation-free aside from a single small
 * heap box for the opaque C handle — field accessors cost zero additional
 * allocations.
 *
 * Owning types allocate exactly **one** fresh CDR byte buffer per
 * `encode(...)` call, sized to the serialised message. The buffer is
 * owned by the wrapper and freed by its destructor via `edgefirst_schemas_bytes_free`.
 * At high publish rates (for example a 30 Hz compressed-image stream),
 * this produces allocator churn proportional to `rate × message_size`.
 * Applications on allocator-sensitive paths should be aware of this and
 * either reuse encoded instances when possible or transfer ownership out
 * of the wrapper with `release()` to hand the buffer to a downstream
 * sink without an intermediate copy (see the publishing example below).
 *
 * Builder types offer an `encode_into(span<uint8_t>)` method that encodes
 * directly into a caller-provided buffer, eliminating per-message
 * allocation entirely. This is the recommended path for latency-sensitive
 * or allocation-sensitive code.
 *
 * @section interop Interop with zenoh-cpp and raw buffers
 *
 * `ViewT::from_cdr(span<const std::uint8_t>)` accepts any
 * `edgefirst::schemas::span` (aliased to `std::span` on C++20+). Zenoh-cpp
 * payloads can be passed directly:
 *
 * @code{.cpp}
 * void on_image(std::span<const std::uint8_t> payload) {  // from zenoh
 *     namespace ef = edgefirst::schemas;
 *     auto img = sensor_msgs::ImageView::from_cdr({payload.data(), payload.size()});
 *     if (!img) return;
 *     std::string_view enc = img->encoding();  // borrows zenoh buffer
 *     // ... process ...
 * }
 * @endcode
 *
 * For **publishing** a freshly-encoded message, use `release()` on the
 * owning wrapper to transfer the encoded buffer into a `zenoh::Bytes`
 * (or any sink that takes a `(ptr, size, deleter)` tuple). This avoids
 * copying the encoded bytes and lets zenoh's own reference count drive
 * the buffer lifetime:
 *
 * @code{.cpp}
 * namespace ef = edgefirst::schemas;
 * auto img = sensor_msgs::CompressedImage::encode(stamp, "cam", "jpeg", jpeg_bytes);
 * if (!img) return;
 * auto owned = std::move(*img).release();   // transfer (ptr, size) out
 * zenoh::Bytes payload{
 *     owned.data, owned.size,
 *     [size = owned.size](std::uint8_t* p) { edgefirst_schemas_bytes_free(p, size); }
 * };
 * publisher.put(std::move(payload));
 * @endcode
 *
 * **Builder-based publishing** (zero allocation with `encode_into`):
 *
 * @code{.cpp}
 * namespace ef = edgefirst::schemas;
 * auto b = sensor_msgs::ImuBuilder::create();
 * if (!b) return;
 * b->stamp({now_s, now_ns}).orientation({qx, qy, qz, qw})
 *   .angular_velocity({gx, gy, gz}).linear_acceleration({ax, ay, az});
 * b->frame_id("imu_link");
 *
 * std::array<std::uint8_t, 512> buf;
 * auto len = b->encode_into({buf.data(), buf.size()});
 * if (!len) return;
 * publisher.put({buf.data(), *len});
 * @endcode
 */

#ifndef EDGEFIRST_SCHEMAS_HPP
#define EDGEFIRST_SCHEMAS_HPP

#include <array>
#include <cstdint>
#include <cstddef>
#include <cerrno>
#include <iterator>
#include <string_view>
#include <vector>   // TensorAccessors::shape()/strides() materialize

#include <edgefirst/schemas.h>
#include <edgefirst/stdlib/expected.hpp>
#include <edgefirst/stdlib/span.hpp>

namespace edgefirst::schemas {

// Public message types live in nested package namespaces (builtin_interfaces, std_msgs, …).
// Shared utilities (Error, Released, detail::) remain in edgefirst::schemas.


// Re-export the stdlib polyfills as first-class edgefirst::schemas types.
// On C++23+ these alias to std::expected / std::span from the standard
// library; on older standards they alias to the vendored implementations
// in include/edgefirst/stdlib/. See include/edgefirst/stdlib/expected.hpp
// and include/edgefirst/stdlib/span.hpp for the conditional selection logic.

/// @brief `std::expected`-like sum type used for all fallible wrapper
///        operations.
///
/// Aliased to `std::expected<T, E>` on C++23+ or to the vendored
/// `edgefirst::stdlib::expected<T, E>` (a renamed `tl::expected`) on
/// earlier standards. Wrapper APIs never throw: errors are surfaced as
/// `unexpected<Error>` values.
template <class T, class E>
using expected = ::edgefirst::stdlib::expected<T, E>;

/// @brief Error wrapper returned by fallible wrapper operations on
///        failure.
///
/// Aliased to `std::unexpected` on C++23+ or to the vendored
/// `edgefirst::stdlib::unexpected` fallback on earlier standards.
template <class E>
using unexpected = ::edgefirst::stdlib::unexpected<E>;

/// @brief Non-owning view over a contiguous sequence of `T`.
///
/// Aliased to `std::span<T>` on C++20+ or to the vendored
/// `edgefirst::stdlib::span<T>` fallback on C++17. Used throughout the
/// wrapper for byte-buffer inputs and blob/array accessors.
template <class T>
using span = ::edgefirst::stdlib::span<T>;

/**
 * @brief Error information returned by fallible wrapper operations.
 *
 * Matches the POSIX errno conventions of the underlying C API. The
 * `where` field is a static `std::string_view` naming the C function
 * that failed, suitable for logging without allocation.
 */
struct Error {
    /// POSIX errno code — typically EINVAL, ENOBUFS, or EBADMSG.
    int code;
    /// Static string naming the C function that reported the error
    /// (e.g., "sensor_msgs_image_from_cdr"). Always has static storage duration.
    std::string_view where;

    /// @brief Human-readable category label for `code`.
    /// @return A static string like "invalid argument", "buffer too
    ///         small", "bad message", or "unknown error".
    [[nodiscard]] std::string_view category() const noexcept {
        switch (code) {
        case EINVAL:  return "invalid argument";
        case ENOBUFS: return "buffer too small";
        case EBADMSG: return "bad message";
        default:      return "unknown error";
        }
    }

    /// @brief Construct an Error from the thread-local `errno` captured
    ///        immediately after a failed C call.
    /// @param w Static string literal naming the C function that failed.
    /// @return `Error{errno, w}`.
    static Error from_errno(std::string_view w) noexcept {
        return {errno, w};
    }
};

/**
 * @brief Raw ownership of an encoded CDR byte buffer transferred out of
 *        an owning wrapper via `release()`.
 *
 * The buffer was originally allocated by the C library's encode path
 * (`<package>_<type>_encode`) and MUST be freed via `edgefirst_schemas_bytes_free(data, size)`
 * OR handed to a sink that takes ownership (for example
 * `zenoh::Bytes` with a deleter lambda). Dropping a `Released` without
 * freeing `data` leaks the buffer — this is a POD by design so that
 * ownership transfer to C-style APIs is a trivial value copy.
 *
 * Typical use:
 * @code{.cpp}
 * auto img = sensor_msgs::CompressedImage::encode(stamp, "cam", "jpeg", jpeg_span);
 * if (!img) return;
 * auto owned = std::move(*img).release();   // transfer ownership out
 * zenoh::Bytes payload{
 *     owned.data, owned.size,
 *     [size = owned.size](std::uint8_t* p) { edgefirst_schemas_bytes_free(p, size); }
 * };
 * publisher.put(std::move(payload));
 * @endcode
 *
 * After `release()` the source owning wrapper is empty; its destructor
 * is a safe no-op and further accessor calls are undefined behavior
 * (it is moved-from).
 */
struct Released {
    /// Raw pointer to the encoded CDR bytes. `nullptr` when the source
    /// wrapper was moved-from or already released.
    std::uint8_t* data{nullptr};
    /// Size of the buffer in bytes.
    std::size_t   size{0};
};


namespace builtin_interfaces {
/**
 * @brief ROS 2 `builtin_interfaces::Time` — trivially-copyable value type.
 *
 * A CDR1-little-endian fixed-size message representing a moment in time as
 * seconds since the Unix epoch plus a nanosecond component. This class is a
 * plain value type: copy-constructible, assignable, and `constexpr`-capable.
 *
 * @code{.cpp}
 * namespace ef = edgefirst::schemas;
 * builtin_interfaces::Time t{1234567890, 500000};  // sec, nanosec
 * std::uint8_t buf[16];
 * auto written = t.encode({buf, sizeof(buf)});
 * if (written) std::cout << "wrote " << *written << " bytes\n";
 * @endcode
 */
class Time {
public:
    /// Seconds since the Unix epoch (signed; allows dates before 1970).
    std::int32_t sec{0};
    /// Nanosecond component within the current second, in [0, 1e9).
    std::uint32_t nanosec{0};

    /// @brief Default-construct a zero Time (sec == 0, nanosec == 0).
    constexpr Time() noexcept = default;
    /// @brief Construct a Time from explicit seconds and nanoseconds.
    /// @param s Seconds component.
    /// @param n Nanosecond component within the second.
    constexpr Time(std::int32_t s, std::uint32_t n) noexcept : sec(s), nanosec(n) {}

    /// @brief Decode a CDR-encoded Time from a byte buffer.
    /// @param data CDR1-LE bytes; at least 12 bytes required.
    /// @return The decoded Time on success, or an Error with
    ///         `code == EBADMSG` if the buffer is too short or malformed.
    [[nodiscard]] static expected<Time, Error>
    decode(span<const std::uint8_t> data) noexcept {
        Time t;
        if (builtin_interfaces_time_decode(data.data(), data.size(), &t.sec, &t.nanosec) != 0)
            return unexpected<Error>(Error::from_errno("builtin_interfaces_time_decode"));
        return t;
    }

    /// @brief Encode this Time to CDR into the caller's buffer.
    /// @param out Destination buffer; must have capacity ≥ encoded_size().
    /// @return Number of bytes written on success, or an Error with
    ///         `code == ENOBUFS` if the buffer is too small.
    [[nodiscard]] expected<std::size_t, Error>
    encode(span<std::uint8_t> out) const noexcept {
        std::size_t written = 0;
        if (builtin_interfaces_time_encode(out.data(), out.size(), &written, sec, nanosec) != 0)
            return unexpected<Error>(Error::from_errno("builtin_interfaces_time_encode"));
        return written;
    }

    /// @brief Query the number of bytes required to encode this Time.
    /// @return The encoded CDR size (constant for fixed-size messages).
    /// @note Implemented by calling the underlying C encoder with
    ///       `nullptr` and reading back the size-query result.
    [[nodiscard]] expected<std::size_t, Error>
    encoded_size() const noexcept {
        std::size_t written = 0;
        if (builtin_interfaces_time_encode(nullptr, 0, &written, sec, nanosec) != 0)
            return unexpected<Error>(Error::from_errno("builtin_interfaces_time_encode"));
        return written;
    }
};
} // namespace builtin_interfaces

/// @brief ROS 2 `builtin_interfaces::Duration` — signed seconds plus
///        nanoseconds offset, representing a span of time.

namespace builtin_interfaces {
class Duration {
public:
    /// Signed seconds component of the duration.
    std::int32_t sec{0};
    /// Nanosecond component within the second, in [0, 1e9).
    std::uint32_t nanosec{0};

    /// @brief Default-construct a zero Duration.
    constexpr Duration() noexcept = default;
    /// @brief Construct a Duration from explicit seconds and nanoseconds.
    /// @param s Seconds component (may be negative).
    /// @param n Nanosecond component within the second.
    constexpr Duration(std::int32_t s, std::uint32_t n) noexcept : sec(s), nanosec(n) {}

    /// @brief Decode a CDR-encoded Duration from a byte buffer.
    /// @param data CDR1-LE bytes; at least 12 bytes required.
    /// @return The decoded Duration on success, or an Error on failure.
    [[nodiscard]] static expected<Duration, Error>
    decode(span<const std::uint8_t> data) noexcept {
        Duration t;
        if (builtin_interfaces_duration_decode(data.data(), data.size(), &t.sec, &t.nanosec) != 0)
            return unexpected<Error>(Error::from_errno("builtin_interfaces_duration_decode"));
        return t;
    }

    /// @brief Encode this Duration to CDR into the caller's buffer.
    /// @param out Destination buffer; must have capacity ≥ encoded_size().
    /// @return Number of bytes written on success, or an Error.
    [[nodiscard]] expected<std::size_t, Error>
    encode(span<std::uint8_t> out) const noexcept {
        std::size_t written = 0;
        if (builtin_interfaces_duration_encode(out.data(), out.size(), &written, sec, nanosec) != 0)
            return unexpected<Error>(Error::from_errno("builtin_interfaces_duration_encode"));
        return written;
    }

    /// @brief Query the number of bytes required to encode this Duration.
    /// @return The encoded CDR size on success, or an Error.
    [[nodiscard]] expected<std::size_t, Error>
    encoded_size() const noexcept {
        std::size_t written = 0;
        if (builtin_interfaces_duration_encode(nullptr, 0, &written, sec, nanosec) != 0)
            return unexpected<Error>(Error::from_errno("builtin_interfaces_duration_encode"));
        return written;
    }
};
} // namespace builtin_interfaces

namespace std_msgs {
/// @brief ROS 2 `std_msgs::Bool` — a single boolean value. Decoding rejects a
///        data byte other than 0 or 1.
class Bool {
public:
    /// Value of the message.
    bool data{false};

    /// @brief Default-construct a Bool holding `false`.
    constexpr Bool() noexcept = default;
    /// @brief Construct a Bool from a value.
    /// @param v Value of the message.
    constexpr explicit Bool(bool v) noexcept : data(v) {}

    /// @brief Decode a CDR-encoded Bool from a byte buffer.
    /// @param bytes CDR1-LE bytes; at least 5 bytes required.
    /// @return The decoded Bool on success, or an Error with
    ///         `code == EBADMSG` if the buffer is too short or malformed.
    [[nodiscard]] static expected<Bool, Error>
    decode(span<const std::uint8_t> bytes) noexcept {
        Bool v;
        if (std_msgs_bool_decode(bytes.data(), bytes.size(), &v.data) != 0)
            return unexpected<Error>(Error::from_errno("std_msgs_bool_decode"));
        return v;
    }

    /// @brief Encode this Bool to CDR into the caller's buffer.
    /// @param out Destination buffer; must have capacity ≥ encoded_size().
    /// @return Number of bytes written on success, or an Error with
    ///         `code == ENOBUFS` if the buffer is too small.
    [[nodiscard]] expected<std::size_t, Error>
    encode(span<std::uint8_t> out) const noexcept {
        std::size_t written = 0;
        if (std_msgs_bool_encode(out.data(), out.size(), &written, data) != 0)
            return unexpected<Error>(Error::from_errno("std_msgs_bool_encode"));
        return written;
    }

    /// @brief Query the number of bytes required to encode this Bool.
    /// @return The encoded CDR size on success, or an Error.
    [[nodiscard]] expected<std::size_t, Error>
    encoded_size() const noexcept {
        std::size_t written = 0;
        if (std_msgs_bool_encode(nullptr, 0, &written, data) != 0)
            return unexpected<Error>(Error::from_errno("std_msgs_bool_encode"));
        return written;
    }
};

/// @brief ROS 2 `std_msgs::UInt8` — a single unsigned 8-bit value.
class UInt8 {
public:
    /// Value of the message.
    std::uint8_t data{0};

    /// @brief Default-construct a UInt8 holding `0`.
    constexpr UInt8() noexcept = default;
    /// @brief Construct a UInt8 from a value.
    /// @param v Value of the message.
    constexpr explicit UInt8(std::uint8_t v) noexcept : data(v) {}

    /// @brief Decode a CDR-encoded UInt8 from a byte buffer.
    /// @param bytes CDR1-LE bytes; at least 5 bytes required.
    /// @return The decoded UInt8 on success, or an Error with
    ///         `code == EBADMSG` if the buffer is too short or malformed.
    [[nodiscard]] static expected<UInt8, Error>
    decode(span<const std::uint8_t> bytes) noexcept {
        UInt8 v;
        if (std_msgs_uint8_decode(bytes.data(), bytes.size(), &v.data) != 0)
            return unexpected<Error>(Error::from_errno("std_msgs_uint8_decode"));
        return v;
    }

    /// @brief Encode this UInt8 to CDR into the caller's buffer.
    /// @param out Destination buffer; must have capacity ≥ encoded_size().
    /// @return Number of bytes written on success, or an Error with
    ///         `code == ENOBUFS` if the buffer is too small.
    [[nodiscard]] expected<std::size_t, Error>
    encode(span<std::uint8_t> out) const noexcept {
        std::size_t written = 0;
        if (std_msgs_uint8_encode(out.data(), out.size(), &written, data) != 0)
            return unexpected<Error>(Error::from_errno("std_msgs_uint8_encode"));
        return written;
    }

    /// @brief Query the number of bytes required to encode this UInt8.
    /// @return The encoded CDR size on success, or an Error.
    [[nodiscard]] expected<std::size_t, Error>
    encoded_size() const noexcept {
        std::size_t written = 0;
        if (std_msgs_uint8_encode(nullptr, 0, &written, data) != 0)
            return unexpected<Error>(Error::from_errno("std_msgs_uint8_encode"));
        return written;
    }
};
} // namespace std_msgs

/// @brief ROS 2 `geometry_msgs::Vector3` — three double-precision components
///        representing a direction/velocity vector (no positional semantics).

namespace geometry_msgs {
using ::edgefirst::schemas::builtin_interfaces::Time;
using ::edgefirst::schemas::builtin_interfaces::Duration;
using ::edgefirst::schemas::Error;
using ::edgefirst::schemas::span;
using ::edgefirst::schemas::expected;
using ::edgefirst::schemas::unexpected;

class Vector3 {
public:
    /// X component (meters or m/s depending on usage context).
    double x{0};
    /// Y component.
    double y{0};
    /// Z component.
    double z{0};

    /// @brief Default-construct a zero Vector3.
    constexpr Vector3() noexcept = default;
    /// @brief Construct a Vector3 from explicit components.
    /// @param x_ X component.
    /// @param y_ Y component.
    /// @param z_ Z component.
    constexpr Vector3(double x_, double y_, double z_) noexcept : x(x_), y(y_), z(z_) {}

    /// @brief Decode a CDR-encoded Vector3 from a byte buffer.
    /// @param data CDR1-LE bytes; at least 24 bytes required.
    /// @return The decoded Vector3 on success, or an Error on failure.
    [[nodiscard]] static expected<Vector3, Error>
    decode(span<const std::uint8_t> data) noexcept {
        Vector3 t;
        if (geometry_msgs_vector3_decode(data.data(), data.size(), &t.x, &t.y, &t.z) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_vector3_decode"));
        return t;
    }

    /// @brief Encode this Vector3 to CDR into the caller's buffer.
    /// @param out Destination buffer; must have capacity ≥ encoded_size().
    /// @return Number of bytes written on success, or an Error.
    [[nodiscard]] expected<std::size_t, Error>
    encode(span<std::uint8_t> out) const noexcept {
        std::size_t written = 0;
        if (geometry_msgs_vector3_encode(out.data(), out.size(), &written, x, y, z) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_vector3_encode"));
        return written;
    }

    /// @brief Query the number of bytes required to encode this Vector3.
    /// @return The encoded CDR size on success, or an Error.
    [[nodiscard]] expected<std::size_t, Error>
    encoded_size() const noexcept {
        std::size_t written = 0;
        if (geometry_msgs_vector3_encode(nullptr, 0, &written, x, y, z) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_vector3_encode"));
        return written;
    }
};
} // namespace geometry_msgs

/// @brief ROS 2 `geometry_msgs::Point` — three double-precision position
///        coordinates in meters, referenced to a parent frame.

namespace geometry_msgs {
class Point {
public:
    /// X coordinate in meters.
    double x{0};
    /// Y coordinate in meters.
    double y{0};
    /// Z coordinate in meters.
    double z{0};

    /// @brief Default-construct a zero Point (origin).
    constexpr Point() noexcept = default;
    /// @brief Construct a Point from explicit coordinates.
    /// @param x_ X coordinate in meters.
    /// @param y_ Y coordinate in meters.
    /// @param z_ Z coordinate in meters.
    constexpr Point(double x_, double y_, double z_) noexcept : x(x_), y(y_), z(z_) {}

    /// @brief Decode a CDR-encoded Point from a byte buffer.
    /// @param data CDR1-LE bytes; at least 24 bytes required.
    /// @return The decoded Point on success, or an Error on failure.
    [[nodiscard]] static expected<Point, Error>
    decode(span<const std::uint8_t> data) noexcept {
        Point t;
        if (geometry_msgs_point_decode(data.data(), data.size(), &t.x, &t.y, &t.z) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_point_decode"));
        return t;
    }

    /// @brief Encode this Point to CDR into the caller's buffer.
    /// @param out Destination buffer; must have capacity ≥ encoded_size().
    /// @return Number of bytes written on success, or an Error.
    [[nodiscard]] expected<std::size_t, Error>
    encode(span<std::uint8_t> out) const noexcept {
        std::size_t written = 0;
        if (geometry_msgs_point_encode(out.data(), out.size(), &written, x, y, z) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_point_encode"));
        return written;
    }

    /// @brief Query the number of bytes required to encode this Point.
    /// @return The encoded CDR size on success, or an Error.
    [[nodiscard]] expected<std::size_t, Error>
    encoded_size() const noexcept {
        std::size_t written = 0;
        if (geometry_msgs_point_encode(nullptr, 0, &written, x, y, z) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_point_encode"));
        return written;
    }
};
} // namespace geometry_msgs

/// @brief ROS 2 `geometry_msgs::Point32` — single-precision 3D point used by
///        `Polygon` messages.

namespace geometry_msgs {
struct Point32 {
    float x{0};
    float y{0};
    float z{0};
    constexpr Point32() noexcept = default;
    constexpr Point32(float x_, float y_, float z_) noexcept : x(x_), y(y_), z(z_) {}
};
} // namespace geometry_msgs

/// @brief ROS 2 `geometry_msgs::Quaternion` — unit quaternion representing
///        a 3D rotation in `(x, y, z, w)` order.

namespace geometry_msgs {
class Quaternion {
public:
    /// Imaginary i component.
    double x{0};
    /// Imaginary j component.
    double y{0};
    /// Imaginary k component.
    double z{0};
    /// Scalar (real) component.
    double w{0};

    /// @brief Default-construct a zero Quaternion (invalid identity; set
    ///        `w = 1` for the identity rotation).
    constexpr Quaternion() noexcept = default;
    /// @brief Construct a Quaternion from explicit components.
    /// @param x_ Imaginary i component.
    /// @param y_ Imaginary j component.
    /// @param z_ Imaginary k component.
    /// @param w_ Scalar (real) component.
    constexpr Quaternion(double x_, double y_, double z_, double w_) noexcept
        : x(x_), y(y_), z(z_), w(w_) {}

    /// @brief Decode a CDR-encoded Quaternion from a byte buffer.
    /// @param data CDR1-LE bytes; at least 32 bytes required.
    /// @return The decoded Quaternion on success, or an Error on failure.
    [[nodiscard]] static expected<Quaternion, Error>
    decode(span<const std::uint8_t> data) noexcept {
        Quaternion t;
        if (geometry_msgs_quaternion_decode(data.data(), data.size(), &t.x, &t.y, &t.z, &t.w) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_quaternion_decode"));
        return t;
    }

    /// @brief Encode this Quaternion to CDR into the caller's buffer.
    /// @param out Destination buffer; must have capacity ≥ encoded_size().
    /// @return Number of bytes written on success, or an Error.
    [[nodiscard]] expected<std::size_t, Error>
    encode(span<std::uint8_t> out) const noexcept {
        std::size_t written = 0;
        if (geometry_msgs_quaternion_encode(out.data(), out.size(), &written, x, y, z, w) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_quaternion_encode"));
        return written;
    }

    /// @brief Query the number of bytes required to encode this
    ///        Quaternion.
    /// @return The encoded CDR size on success, or an Error.
    [[nodiscard]] expected<std::size_t, Error>
    encoded_size() const noexcept {
        std::size_t written = 0;
        if (geometry_msgs_quaternion_encode(nullptr, 0, &written, x, y, z, w) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_quaternion_encode"));
        return written;
    }
};
} // namespace geometry_msgs

/// @brief ROS 2 `geometry_msgs::Pose` — position + orientation in a single
///        flattened 7-double value type.

namespace geometry_msgs {
class Pose {
public:
    /// Position X coordinate in meters.
    double px{0};
    /// Position Y coordinate in meters.
    double py{0};
    /// Position Z coordinate in meters.
    double pz{0};
    /// Orientation quaternion imaginary i component.
    double ox{0};
    /// Orientation quaternion imaginary j component.
    double oy{0};
    /// Orientation quaternion imaginary k component.
    double oz{0};
    /// Orientation quaternion real component.
    double ow{0};

    /// @brief Default-construct a zero Pose.
    constexpr Pose() noexcept = default;
    /// @brief Construct a Pose from explicit position and orientation.
    /// @param px_ Position X coordinate in meters.
    /// @param py_ Position Y coordinate in meters.
    /// @param pz_ Position Z coordinate in meters.
    /// @param ox_ Orientation quaternion i component.
    /// @param oy_ Orientation quaternion j component.
    /// @param oz_ Orientation quaternion k component.
    /// @param ow_ Orientation quaternion real component.
    constexpr Pose(double px_, double py_, double pz_,
                   double ox_, double oy_, double oz_, double ow_) noexcept
        : px(px_), py(py_), pz(pz_), ox(ox_), oy(oy_), oz(oz_), ow(ow_) {}

    /// @brief Decode a CDR-encoded Pose from a byte buffer.
    /// @param data CDR1-LE bytes; at least 56 bytes required.
    /// @return The decoded Pose on success, or an Error on failure.
    [[nodiscard]] static expected<Pose, Error>
    decode(span<const std::uint8_t> data) noexcept {
        Pose t;
        if (geometry_msgs_pose_decode(data.data(), data.size(),
                            &t.px, &t.py, &t.pz,
                            &t.ox, &t.oy, &t.oz, &t.ow) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_pose_decode"));
        return t;
    }

    /// @brief Encode this Pose to CDR into the caller's buffer.
    /// @param out Destination buffer; must have capacity ≥ encoded_size().
    /// @return Number of bytes written on success, or an Error.
    [[nodiscard]] expected<std::size_t, Error>
    encode(span<std::uint8_t> out) const noexcept {
        std::size_t written = 0;
        if (geometry_msgs_pose_encode(out.data(), out.size(), &written,
                            px, py, pz, ox, oy, oz, ow) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_pose_encode"));
        return written;
    }

    /// @brief Query the number of bytes required to encode this Pose.
    /// @return The encoded CDR size on success, or an Error.
    [[nodiscard]] expected<std::size_t, Error>
    encoded_size() const noexcept {
        std::size_t written = 0;
        if (geometry_msgs_pose_encode(nullptr, 0, &written, px, py, pz, ox, oy, oz, ow) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_pose_encode"));
        return written;
    }
};
} // namespace geometry_msgs

/// @brief ROS 2 `geometry_msgs::Transform` — translation plus rotation
///        quaternion, identical in layout to Pose but semantically a
///        rigid-body transform between two coordinate frames.

namespace geometry_msgs {
class Transform {
public:
    /// Translation X in meters.
    double tx{0};
    /// Translation Y in meters.
    double ty{0};
    /// Translation Z in meters.
    double tz{0};
    /// Rotation quaternion imaginary i component.
    double rx{0};
    /// Rotation quaternion imaginary j component.
    double ry{0};
    /// Rotation quaternion imaginary k component.
    double rz{0};
    /// Rotation quaternion real component.
    double rw{0};

    /// @brief Default-construct a zero Transform.
    constexpr Transform() noexcept = default;
    /// @brief Construct a Transform from explicit translation and rotation.
    /// @param tx_ Translation X in meters.
    /// @param ty_ Translation Y in meters.
    /// @param tz_ Translation Z in meters.
    /// @param rx_ Rotation quaternion i component.
    /// @param ry_ Rotation quaternion j component.
    /// @param rz_ Rotation quaternion k component.
    /// @param rw_ Rotation quaternion real component.
    constexpr Transform(double tx_, double ty_, double tz_,
                        double rx_, double ry_, double rz_, double rw_) noexcept
        : tx(tx_), ty(ty_), tz(tz_), rx(rx_), ry(ry_), rz(rz_), rw(rw_) {}

    /// @brief Decode a CDR-encoded Transform from a byte buffer.
    /// @param data CDR1-LE bytes; at least 56 bytes required.
    /// @return The decoded Transform on success, or an Error on failure.
    [[nodiscard]] static expected<Transform, Error>
    decode(span<const std::uint8_t> data) noexcept {
        Transform t;
        if (geometry_msgs_transform_decode(data.data(), data.size(),
                                 &t.tx, &t.ty, &t.tz,
                                 &t.rx, &t.ry, &t.rz, &t.rw) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_transform_decode"));
        return t;
    }

    /// @brief Encode this Transform to CDR into the caller's buffer.
    /// @param out Destination buffer; must have capacity ≥ encoded_size().
    /// @return Number of bytes written on success, or an Error.
    [[nodiscard]] expected<std::size_t, Error>
    encode(span<std::uint8_t> out) const noexcept {
        std::size_t written = 0;
        if (geometry_msgs_transform_encode(out.data(), out.size(), &written,
                                 tx, ty, tz, rx, ry, rz, rw) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_transform_encode"));
        return written;
    }

    /// @brief Query the number of bytes required to encode this Transform.
    /// @return The encoded CDR size on success, or an Error.
    [[nodiscard]] expected<std::size_t, Error>
    encoded_size() const noexcept {
        std::size_t written = 0;
        if (geometry_msgs_transform_encode(nullptr, 0, &written, tx, ty, tz, rx, ry, rz, rw) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_transform_encode"));
        return written;
    }
};
} // namespace geometry_msgs

/// @brief ROS 2 `geometry_msgs::Twist` — linear and angular velocity of a
///        rigid body in free space (m/s and rad/s).

namespace geometry_msgs {
class Twist {
public:
    /// Linear velocity X component in m/s.
    double lx{0};
    /// Linear velocity Y component in m/s.
    double ly{0};
    /// Linear velocity Z component in m/s.
    double lz{0};
    /// Angular velocity X component in rad/s.
    double ax{0};
    /// Angular velocity Y component in rad/s.
    double ay{0};
    /// Angular velocity Z component in rad/s.
    double az{0};

    /// @brief Default-construct a zero Twist.
    constexpr Twist() noexcept = default;
    /// @brief Construct a Twist from explicit linear and angular
    ///        velocities.
    /// @param lx_ Linear X velocity in m/s.
    /// @param ly_ Linear Y velocity in m/s.
    /// @param lz_ Linear Z velocity in m/s.
    /// @param ax_ Angular X velocity in rad/s.
    /// @param ay_ Angular Y velocity in rad/s.
    /// @param az_ Angular Z velocity in rad/s.
    constexpr Twist(double lx_, double ly_, double lz_,
                    double ax_, double ay_, double az_) noexcept
        : lx(lx_), ly(ly_), lz(lz_), ax(ax_), ay(ay_), az(az_) {}

    /// @brief Decode a CDR-encoded Twist from a byte buffer.
    /// @param data CDR1-LE bytes; at least 48 bytes required.
    /// @return The decoded Twist on success, or an Error on failure.
    [[nodiscard]] static expected<Twist, Error>
    decode(span<const std::uint8_t> data) noexcept {
        Twist t;
        if (geometry_msgs_twist_decode(data.data(), data.size(),
                             &t.lx, &t.ly, &t.lz,
                             &t.ax, &t.ay, &t.az) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_twist_decode"));
        return t;
    }

    /// @brief Encode this Twist to CDR into the caller's buffer.
    /// @param out Destination buffer; must have capacity ≥ encoded_size().
    /// @return Number of bytes written on success, or an Error.
    [[nodiscard]] expected<std::size_t, Error>
    encode(span<std::uint8_t> out) const noexcept {
        std::size_t written = 0;
        if (geometry_msgs_twist_encode(out.data(), out.size(), &written,
                             lx, ly, lz, ax, ay, az) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_twist_encode"));
        return written;
    }

    /// @brief Query the number of bytes required to encode this Twist.
    /// @return The encoded CDR size on success, or an Error.
    [[nodiscard]] expected<std::size_t, Error>
    encoded_size() const noexcept {
        std::size_t written = 0;
        if (geometry_msgs_twist_encode(nullptr, 0, &written, lx, ly, lz, ax, ay, az) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_twist_encode"));
        return written;
    }
};
} // namespace geometry_msgs

/// @brief ROS 2 `geometry_msgs::PoseWithCovariance` — Pose plus a 6×6
///        row-major covariance matrix over (x, y, z, rotX, rotY, rotZ).

namespace geometry_msgs {
class PoseWithCovariance {
public:
    Pose pose{};
    std::array<double, 36> covariance{};

    constexpr PoseWithCovariance() noexcept = default;
    PoseWithCovariance(Pose p, std::array<double, 36> cov) noexcept
        : pose(p), covariance(cov) {}

    [[nodiscard]] static expected<PoseWithCovariance, Error>
    decode(span<const std::uint8_t> data) noexcept {
        PoseWithCovariance t;
        if (geometry_msgs_pose_with_covariance_decode(data.data(), data.size(),
                                            &t.pose.px, &t.pose.py, &t.pose.pz,
                                            &t.pose.ox, &t.pose.oy, &t.pose.oz, &t.pose.ow,
                                            t.covariance.data()) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_pose_with_covariance_decode"));
        return t;
    }

    [[nodiscard]] expected<std::size_t, Error>
    encode(span<std::uint8_t> out) const noexcept {
        std::size_t written = 0;
        if (geometry_msgs_pose_with_covariance_encode(out.data(), out.size(), &written,
                                            pose.px, pose.py, pose.pz,
                                            pose.ox, pose.oy, pose.oz, pose.ow,
                                            covariance.data()) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_pose_with_covariance_encode"));
        return written;
    }

    [[nodiscard]] expected<std::size_t, Error>
    encoded_size() const noexcept {
        std::size_t written = 0;
        if (geometry_msgs_pose_with_covariance_encode(nullptr, 0, &written,
                                            pose.px, pose.py, pose.pz,
                                            pose.ox, pose.oy, pose.oz, pose.ow,
                                            covariance.data()) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_pose_with_covariance_encode"));
        return written;
    }
};
} // namespace geometry_msgs

/// @brief ROS 2 `geometry_msgs::TwistWithCovariance` — Twist plus a 6×6
///        row-major covariance matrix over (x, y, z, rotX, rotY, rotZ).

namespace geometry_msgs {
class TwistWithCovariance {
public:
    Twist twist{};
    std::array<double, 36> covariance{};

    constexpr TwistWithCovariance() noexcept = default;
    TwistWithCovariance(Twist t, std::array<double, 36> cov) noexcept
        : twist(t), covariance(cov) {}

    [[nodiscard]] static expected<TwistWithCovariance, Error>
    decode(span<const std::uint8_t> data) noexcept {
        TwistWithCovariance t;
        if (geometry_msgs_twist_with_covariance_decode(data.data(), data.size(),
                                             &t.twist.lx, &t.twist.ly, &t.twist.lz,
                                             &t.twist.ax, &t.twist.ay, &t.twist.az,
                                             t.covariance.data()) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_twist_with_covariance_decode"));
        return t;
    }

    [[nodiscard]] expected<std::size_t, Error>
    encode(span<std::uint8_t> out) const noexcept {
        std::size_t written = 0;
        if (geometry_msgs_twist_with_covariance_encode(out.data(), out.size(), &written,
                                             twist.lx, twist.ly, twist.lz,
                                             twist.ax, twist.ay, twist.az,
                                             covariance.data()) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_twist_with_covariance_encode"));
        return written;
    }

    [[nodiscard]] expected<std::size_t, Error>
    encoded_size() const noexcept {
        std::size_t written = 0;
        if (geometry_msgs_twist_with_covariance_encode(nullptr, 0, &written,
                                             twist.lx, twist.ly, twist.lz,
                                             twist.ax, twist.ay, twist.az,
                                             covariance.data()) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_twist_with_covariance_encode"));
        return written;
    }
};
} // namespace geometry_msgs

/// @brief ROS 2 `geometry_msgs::Accel` — linear and angular acceleration of
///        a rigid body in free space (m/s² and rad/s²).

namespace geometry_msgs {
class Accel {
public:
    /// Linear acceleration X component in m/s².
    double lx{0};
    /// Linear acceleration Y component in m/s².
    double ly{0};
    /// Linear acceleration Z component in m/s².
    double lz{0};
    /// Angular acceleration X component in rad/s².
    double ax{0};
    /// Angular acceleration Y component in rad/s².
    double ay{0};
    /// Angular acceleration Z component in rad/s².
    double az{0};

    /// @brief Default-construct a zero Accel.
    constexpr Accel() noexcept = default;
    /// @brief Construct an Accel from explicit linear and angular
    ///        accelerations.
    /// @param lx_ Linear X acceleration in m/s².
    /// @param ly_ Linear Y acceleration in m/s².
    /// @param lz_ Linear Z acceleration in m/s².
    /// @param ax_ Angular X acceleration in rad/s².
    /// @param ay_ Angular Y acceleration in rad/s².
    /// @param az_ Angular Z acceleration in rad/s².
    constexpr Accel(double lx_, double ly_, double lz_,
                    double ax_, double ay_, double az_) noexcept
        : lx(lx_), ly(ly_), lz(lz_), ax(ax_), ay(ay_), az(az_) {}

    /// @brief Decode a CDR-encoded Accel from a byte buffer.
    /// @param data CDR1-LE bytes; at least 48 bytes required.
    /// @return The decoded Accel on success, or an Error on failure.
    [[nodiscard]] static expected<Accel, Error>
    decode(span<const std::uint8_t> data) noexcept {
        Accel t;
        if (geometry_msgs_accel_decode(data.data(), data.size(),
                             &t.lx, &t.ly, &t.lz,
                             &t.ax, &t.ay, &t.az) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_accel_decode"));
        return t;
    }

    /// @brief Encode this Accel to CDR into the caller's buffer.
    /// @param out Destination buffer; must have capacity ≥ encoded_size().
    /// @return Number of bytes written on success, or an Error.
    [[nodiscard]] expected<std::size_t, Error>
    encode(span<std::uint8_t> out) const noexcept {
        std::size_t written = 0;
        if (geometry_msgs_accel_encode(out.data(), out.size(), &written,
                             lx, ly, lz, ax, ay, az) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_accel_encode"));
        return written;
    }

    /// @brief Query the number of bytes required to encode this Accel.
    /// @return The encoded CDR size on success, or an Error.
    [[nodiscard]] expected<std::size_t, Error>
    encoded_size() const noexcept {
        std::size_t written = 0;
        if (geometry_msgs_accel_encode(nullptr, 0, &written, lx, ly, lz, ax, ay, az) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_accel_encode"));
        return written;
    }
};
} // namespace geometry_msgs

/// @brief ROS 2 `geometry_msgs::Wrench` — force and torque vectors applied
///        to a rigid body, each as a 3D vector (N and N·m).

namespace geometry_msgs {
class Wrench {
public:
    /// Force X component in Newtons.
    double fx{0};
    /// Force Y component in Newtons.
    double fy{0};
    /// Force Z component in Newtons.
    double fz{0};
    /// Torque X component in N·m.
    double tx{0};
    /// Torque Y component in N·m.
    double ty{0};
    /// Torque Z component in N·m.
    double tz{0};

    /// @brief Default-construct a zero Wrench.
    constexpr Wrench() noexcept = default;
    /// @brief Construct a Wrench from explicit force and torque components.
    constexpr Wrench(double fx_, double fy_, double fz_,
                     double tx_, double ty_, double tz_) noexcept
        : fx(fx_), fy(fy_), fz(fz_), tx(tx_), ty(ty_), tz(tz_) {}

    /// @brief Decode a CDR-encoded Wrench from a byte buffer.
    /// @param data CDR1-LE bytes; at least 48 bytes required.
    /// @return The decoded Wrench on success, or an Error on failure.
    [[nodiscard]] static expected<Wrench, Error>
    decode(span<const std::uint8_t> data) noexcept {
        Wrench w;
        if (geometry_msgs_wrench_decode(data.data(), data.size(),
                              &w.fx, &w.fy, &w.fz,
                              &w.tx, &w.ty, &w.tz) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_wrench_decode"));
        return w;
    }

    /// @brief Encode this Wrench to CDR into the caller's buffer.
    /// @param out Destination buffer; must have capacity ≥ encoded_size().
    /// @return Number of bytes written on success, or an Error.
    [[nodiscard]] expected<std::size_t, Error>
    encode(span<std::uint8_t> out) const noexcept {
        std::size_t written = 0;
        if (geometry_msgs_wrench_encode(out.data(), out.size(), &written,
                              fx, fy, fz, tx, ty, tz) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_wrench_encode"));
        return written;
    }

    /// @brief Query the number of bytes required to encode this Wrench.
    /// @return The encoded CDR size on success, or an Error.
    [[nodiscard]] expected<std::size_t, Error>
    encoded_size() const noexcept {
        std::size_t written = 0;
        if (geometry_msgs_wrench_encode(nullptr, 0, &written, fx, fy, fz, tx, ty, tz) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_wrench_encode"));
        return written;
    }
};
} // namespace geometry_msgs

/// @brief ROS 2 `geometry_msgs::AccelWithCovariance` — acceleration with a
///        6×6 row-major covariance matrix (linear + angular).

namespace geometry_msgs {
class AccelWithCovariance {
public:
    Accel accel{};
    std::array<double, 36> covariance{};

    constexpr AccelWithCovariance() noexcept = default;
    AccelWithCovariance(Accel a, std::array<double, 36> cov) noexcept
        : accel(a), covariance(cov) {}

    [[nodiscard]] static expected<AccelWithCovariance, Error>
    decode(span<const std::uint8_t> data) noexcept {
        AccelWithCovariance a;
        if (geometry_msgs_accel_with_covariance_decode(data.data(), data.size(),
                                             &a.accel.lx, &a.accel.ly, &a.accel.lz,
                                             &a.accel.ax, &a.accel.ay, &a.accel.az,
                                             a.covariance.data()) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_accel_with_covariance_decode"));
        return a;
    }

    [[nodiscard]] expected<std::size_t, Error>
    encode(span<std::uint8_t> out) const noexcept {
        std::size_t written = 0;
        if (geometry_msgs_accel_with_covariance_encode(out.data(), out.size(), &written,
                                             accel.lx, accel.ly, accel.lz,
                                             accel.ax, accel.ay, accel.az,
                                             covariance.data()) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_accel_with_covariance_encode"));
        return written;
    }

    [[nodiscard]] expected<std::size_t, Error>
    encoded_size() const noexcept {
        std::size_t written = 0;
        if (geometry_msgs_accel_with_covariance_encode(nullptr, 0, &written,
                                             accel.lx, accel.ly, accel.lz,
                                             accel.ax, accel.ay, accel.az,
                                             covariance.data()) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_accel_with_covariance_encode"));
        return written;
    }
};
} // namespace geometry_msgs

/// @brief ROS 2 `sensor_msgs::NavSatStatus` — GNSS fix status and service
///        bitmask as defined by `sensor_msgs/NavSatStatus.msg`.

namespace sensor_msgs {
using ::edgefirst::schemas::builtin_interfaces::Time;
using ::edgefirst::schemas::geometry_msgs::Vector3;
using ::edgefirst::schemas::geometry_msgs::Quaternion;
using ::edgefirst::schemas::Error;
using ::edgefirst::schemas::Released;
using ::edgefirst::schemas::span;
using ::edgefirst::schemas::expected;
using ::edgefirst::schemas::unexpected;

class NavSatStatus {
public:
    /// Fix status (e.g. STATUS_NO_FIX, STATUS_FIX, STATUS_SBAS_FIX,
    /// STATUS_GBAS_FIX). See the ROS message definition for the full set.
    std::int8_t status{0};
    /// Bitmask of constellations used for the fix (GPS, GLONASS,
    /// COMPASS, GALILEO).
    std::uint16_t service{0};

    /// @brief Default-construct a NavSatStatus (no fix, no service).
    constexpr NavSatStatus() noexcept = default;
    /// @brief Construct a NavSatStatus from explicit fields.
    /// @param s Fix status code.
    /// @param svc Service constellation bitmask.
    constexpr NavSatStatus(std::int8_t s, std::uint16_t svc) noexcept
        : status(s), service(svc) {}

    /// @brief Decode a CDR-encoded NavSatStatus from a byte buffer.
    /// @param data CDR1-LE bytes.
    /// @return The decoded NavSatStatus on success, or an Error.
    [[nodiscard]] static expected<NavSatStatus, Error>
    decode(span<const std::uint8_t> data) noexcept {
        NavSatStatus t;
        if (sensor_msgs_nav_sat_status_decode(data.data(), data.size(), &t.status, &t.service) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_nav_sat_status_decode"));
        return t;
    }

    /// @brief Encode this NavSatStatus to CDR into the caller's buffer.
    /// @param out Destination buffer; must have capacity ≥ encoded_size().
    /// @return Number of bytes written on success, or an Error.
    [[nodiscard]] expected<std::size_t, Error>
    encode(span<std::uint8_t> out) const noexcept {
        std::size_t written = 0;
        if (sensor_msgs_nav_sat_status_encode(out.data(), out.size(), &written, status, service) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_nav_sat_status_encode"));
        return written;
    }

    /// @brief Query the number of bytes required to encode this
    ///        NavSatStatus.
    /// @return The encoded CDR size on success, or an Error.
    [[nodiscard]] expected<std::size_t, Error>
    encoded_size() const noexcept {
        std::size_t written = 0;
        if (sensor_msgs_nav_sat_status_encode(nullptr, 0, &written, status, service) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_nav_sat_status_encode"));
        return written;
    }
};
} // namespace sensor_msgs

/// @brief ROS 2 `nav_msgs::MapMetaData` — fixed-size map metadata: load
///        time, cell resolution, grid dimensions, and the origin pose.
///
/// Encoded as a `CdrFixed` value type (no variable-length fields), so it
/// follows the same `decode` / `encode` / `encoded_size` shape as `Pose`
/// and `Transform`. It is also embedded as the `info` block of an
/// `OccupancyGrid`; see `OccupancyGridView::info()` and
/// `OccupancyGridBuilder::info()`.

namespace nav_msgs {
using ::edgefirst::schemas::builtin_interfaces::Time;
using ::edgefirst::schemas::geometry_msgs::Point;
using ::edgefirst::schemas::geometry_msgs::Pose;
using ::edgefirst::schemas::geometry_msgs::Twist;
using ::edgefirst::schemas::geometry_msgs::PoseWithCovariance;
using ::edgefirst::schemas::geometry_msgs::TwistWithCovariance;
using ::edgefirst::schemas::Error;
using ::edgefirst::schemas::Released;
using ::edgefirst::schemas::span;
using ::edgefirst::schemas::expected;
using ::edgefirst::schemas::unexpected;

class MapMetaData {
public:
    /// Time at which the map was loaded.
    Time map_load_time{};
    /// Map resolution in metres per cell.
    float resolution{0};
    /// Map width in cells.
    std::uint32_t width{0};
    /// Map height in cells.
    std::uint32_t height{0};
    /// Origin of the map: the real-world pose of cell (0, 0).
    Pose origin{};

    /// @brief Default-construct a zero MapMetaData.
    constexpr MapMetaData() noexcept = default;
    /// @brief Construct a MapMetaData from explicit fields.
    /// @param load_time Time the map was loaded.
    /// @param res Resolution in metres per cell.
    /// @param w Map width in cells.
    /// @param h Map height in cells.
    /// @param o Origin pose of cell (0, 0).
    constexpr MapMetaData(Time load_time, float res,
                          std::uint32_t w, std::uint32_t h, Pose o) noexcept
        : map_load_time(load_time), resolution(res), width(w), height(h), origin(o) {}

    /// @brief Decode a CDR-encoded MapMetaData from a byte buffer.
    /// @param data CDR1-LE bytes.
    /// @return The decoded MapMetaData on success, or an Error on failure.
    [[nodiscard]] static expected<MapMetaData, Error>
    decode(span<const std::uint8_t> data) noexcept {
        MapMetaData m;
        if (nav_msgs_map_meta_data_decode(
                data.data(), data.size(),
                &m.map_load_time.sec, &m.map_load_time.nanosec,
                &m.resolution, &m.width, &m.height,
                &m.origin.px, &m.origin.py, &m.origin.pz,
                &m.origin.ox, &m.origin.oy, &m.origin.oz, &m.origin.ow) != 0)
            return unexpected<Error>(Error::from_errno("nav_msgs_map_meta_data_decode"));
        return m;
    }

    /// @brief Encode this MapMetaData to CDR into the caller's buffer.
    /// @param out Destination buffer; must have capacity ≥ encoded_size().
    /// @return Number of bytes written on success, or an Error.
    [[nodiscard]] expected<std::size_t, Error>
    encode(span<std::uint8_t> out) const noexcept {
        std::size_t written = 0;
        if (nav_msgs_map_meta_data_encode(
                out.data(), out.size(), &written,
                map_load_time.sec, map_load_time.nanosec,
                resolution, width, height,
                origin.px, origin.py, origin.pz,
                origin.ox, origin.oy, origin.oz, origin.ow) != 0)
            return unexpected<Error>(Error::from_errno("nav_msgs_map_meta_data_encode"));
        return written;
    }

    /// @brief Query the number of bytes required to encode this MapMetaData.
    /// @return The encoded CDR size on success, or an Error.
    [[nodiscard]] expected<std::size_t, Error>
    encoded_size() const noexcept {
        std::size_t written = 0;
        if (nav_msgs_map_meta_data_encode(
                nullptr, 0, &written,
                map_load_time.sec, map_load_time.nanosec,
                resolution, width, height,
                origin.px, origin.py, origin.pz,
                origin.ox, origin.oy, origin.oz, origin.ow) != 0)
            return unexpected<Error>(Error::from_errno("nav_msgs_map_meta_data_encode"));
        return written;
    }
};
} // namespace nav_msgs

// ============================================================================
// Buffer-backed types — template base classes (no macros)
// ============================================================================

namespace detail {
using ::edgefirst::schemas::builtin_interfaces::Time;
using ::edgefirst::schemas::geometry_msgs::Point;
using ::edgefirst::schemas::geometry_msgs::Vector3;
using ::edgefirst::schemas::Error;
using ::edgefirst::schemas::span;
using ::edgefirst::schemas::expected;
using ::edgefirst::schemas::unexpected;


/**
 * @internal
 * @brief CRTP base for non-owning, move-only handle wrappers.
 *
 * Implementation helper shared by every `*View` class in the public API.
 * Holds a single opaque C handle pointer and releases it in the destructor
 * via the traits-provided `free` function. Derived classes expose
 * field accessors that read through `handle()`.
 *
 * The Traits struct must provide:
 *   - `using handle_type = <opaque C type>;`
 *   - `static constexpr auto from_cdr = <fn ptr>;`
 *   - `static constexpr auto free     = <fn ptr>;`
 *   - `static constexpr auto as_cdr   = <fn ptr>;`
 *   - `static constexpr std::string_view name = "...";`
 *
 * For types that lack `as_cdr` in the C API, omit the `as_cdr` field in
 * the traits and use ViewBaseNoCdr instead.
 */
template <typename Derived, typename Traits>
class ViewBase {
public:
    using handle_type = typename Traits::handle_type;

    ViewBase(const ViewBase&)            = delete;
    ViewBase& operator=(const ViewBase&) = delete;

    ViewBase(ViewBase&& o) noexcept : handle_(o.handle_) { o.handle_ = nullptr; }
    ViewBase& operator=(ViewBase&& o) noexcept {
        if (this != &o) { reset(); handle_ = o.handle_; o.handle_ = nullptr; }
        return *this;
    }
    ~ViewBase() { reset(); }

    [[nodiscard]] static expected<Derived, Error>
    from_cdr(span<const std::uint8_t> data) noexcept {
        auto* h = Traits::from_cdr(data.data(), data.size());
        if (!h) return unexpected<Error>(Error::from_errno(Traits::name));
        return Derived{h};
    }

    [[nodiscard]] span<const std::uint8_t> as_cdr() const noexcept {
        std::size_t n = 0;
        auto* p = Traits::as_cdr(handle_, &n);
        return {p, n};
    }

protected:
    explicit ViewBase(handle_type* h) noexcept : handle_(h) {}
    [[nodiscard]] const handle_type* handle() const noexcept { return handle_; }

private:
    void reset() noexcept {
        if (handle_) { Traits::free(handle_); handle_ = nullptr; }
    }
    handle_type* handle_{nullptr};
};

/**
 * @internal
 * @brief CRTP base for non-owning view wrappers that lack an `as_cdr`
 *        accessor in the underlying C API.
 *
 * Same shape as ViewBase but omits the `as_cdr()` member. Used for
 * `MaskView` and `BoxView`, whose C handles do not expose
 * `<package>_<type>_as_cdr` after the Task 4 refactor.
 */
template <typename Derived, typename Traits>
class ViewBaseNoCdr {
public:
    using handle_type = typename Traits::handle_type;

    ViewBaseNoCdr(const ViewBaseNoCdr&)            = delete;
    ViewBaseNoCdr& operator=(const ViewBaseNoCdr&) = delete;

    ViewBaseNoCdr(ViewBaseNoCdr&& o) noexcept : handle_(o.handle_) { o.handle_ = nullptr; }
    ViewBaseNoCdr& operator=(ViewBaseNoCdr&& o) noexcept {
        if (this != &o) { reset(); handle_ = o.handle_; o.handle_ = nullptr; }
        return *this;
    }
    ~ViewBaseNoCdr() { reset(); }

    [[nodiscard]] static expected<Derived, Error>
    from_cdr(span<const std::uint8_t> data) noexcept {
        auto* h = Traits::from_cdr(data.data(), data.size());
        if (!h) return unexpected<Error>(Error::from_errno(Traits::name));
        return Derived{h};
    }

protected:
    explicit ViewBaseNoCdr(handle_type* h) noexcept : handle_(h) {}
    [[nodiscard]] const handle_type* handle() const noexcept { return handle_; }

private:
    void reset() noexcept {
        if (handle_) { Traits::free(handle_); handle_ = nullptr; }
    }
    handle_type* handle_{nullptr};
};

/**
 * @internal
 * @brief CRTP base for move-only owning wrappers.
 *
 * Holds both the encoded CDR bytes (allocated by
 * `<package>_<type>_encode`) and the opaque view handle over them. The
 * destructor frees the handle via the traits and then releases the
 * encoded bytes via `edgefirst_schemas_bytes_free()`. `as_cdr()` delegates to
 * `Traits::as_cdr` on the handle. The Traits struct has the same
 * shape as for ViewBase.
 */
template <typename Derived, typename Traits>
class OwnedBase {
public:
    using handle_type = typename Traits::handle_type;

    OwnedBase(const OwnedBase&)            = delete;
    OwnedBase& operator=(const OwnedBase&) = delete;

    OwnedBase(OwnedBase&& o) noexcept
        : bytes_(o.bytes_), bytes_len_(o.bytes_len_), handle_(o.handle_) {
        o.bytes_ = nullptr; o.bytes_len_ = 0; o.handle_ = nullptr;
    }
    OwnedBase& operator=(OwnedBase&& o) noexcept {
        if (this != &o) {
            reset();
            bytes_ = o.bytes_; bytes_len_ = o.bytes_len_; handle_ = o.handle_;
            o.bytes_ = nullptr; o.bytes_len_ = 0; o.handle_ = nullptr;
        }
        return *this;
    }
    ~OwnedBase() { reset(); }

    [[nodiscard]] span<const std::uint8_t> as_cdr() const noexcept {
        std::size_t n = 0;
        auto* p = Traits::as_cdr(handle_, &n);
        return {p, n};
    }

    /// @brief Transfer ownership of the encoded CDR byte buffer out of
    ///        this wrapper and return it as a raw `(data, size)` pair.
    ///
    /// After this call the wrapper is empty: its internal C handle has
    /// been freed, its byte pointer has been nulled, and the destructor
    /// becomes a safe no-op. The caller is responsible for freeing the
    /// returned buffer via `edgefirst_schemas_bytes_free(r.data, r.size)` or handing
    /// ownership to a sink that frees it (for example a
    /// `zenoh::Bytes` constructed with a matching deleter lambda).
    ///
    /// Rvalue-qualified to make the ownership-transfer intent explicit
    /// at the call site; call as `std::move(owner).release()`.
    ///
    /// @return A `Released` POD with the transferred buffer pointer and
    ///         size. Returns `{nullptr, 0}` if the wrapper was already
    ///         empty (moved-from or previously released).
    [[nodiscard]] Released release() && noexcept {
        if (handle_) { Traits::free(handle_); handle_ = nullptr; }
        Released r{bytes_, bytes_len_};
        bytes_ = nullptr;
        bytes_len_ = 0;
        return r;
    }

protected:
    OwnedBase() noexcept = default;
    [[nodiscard]] const handle_type* handle() const noexcept { return handle_; }

    void take_ownership(std::uint8_t* bytes, std::size_t len,
                        handle_type* h) noexcept {
        bytes_ = bytes; bytes_len_ = len; handle_ = h;
    }

    // Convenience factory: parse freshly-encoded bytes into handle, take ownership.
    [[nodiscard]] static expected<Derived, Error>
    make_(std::uint8_t* out, std::size_t len) noexcept {
        auto* h = Traits::from_cdr(out, len);
        if (!h) {
            auto err = Error::from_errno(Traits::name);
            edgefirst_schemas_bytes_free(out, len);
            return unexpected<Error>(err);
        }
        Derived result;
        result.take_ownership(out, len, h);
        return result;
    }

private:
    void reset() noexcept {
        if (handle_) { Traits::free(handle_); handle_ = nullptr; }
        if (bytes_)  { edgefirst_schemas_bytes_free(bytes_, bytes_len_);
                       bytes_ = nullptr; bytes_len_ = 0; }
    }
    std::uint8_t* bytes_{nullptr};
    std::size_t   bytes_len_{0};
    handle_type*  handle_{nullptr};
};

/**
 * @internal
 * @brief CRTP base for move-only owning wrappers whose C handle lacks an
 *        `as_cdr` accessor.
 *
 * Same as OwnedBase except `as_cdr()` returns the stored encoded bytes
 * directly rather than calling `Traits::as_cdr`. Used by the owning
 * `Mask` class, since `edgefirst_msgs_mask_as_cdr` does not exist in the C API.
 */
template <typename Derived, typename Traits>
class OwnedBaseNoCdr {
public:
    using handle_type = typename Traits::handle_type;

    OwnedBaseNoCdr(const OwnedBaseNoCdr&)            = delete;
    OwnedBaseNoCdr& operator=(const OwnedBaseNoCdr&) = delete;

    OwnedBaseNoCdr(OwnedBaseNoCdr&& o) noexcept
        : bytes_(o.bytes_), bytes_len_(o.bytes_len_), handle_(o.handle_) {
        o.bytes_ = nullptr; o.bytes_len_ = 0; o.handle_ = nullptr;
    }
    OwnedBaseNoCdr& operator=(OwnedBaseNoCdr&& o) noexcept {
        if (this != &o) {
            reset();
            bytes_ = o.bytes_; bytes_len_ = o.bytes_len_; handle_ = o.handle_;
            o.bytes_ = nullptr; o.bytes_len_ = 0; o.handle_ = nullptr;
        }
        return *this;
    }
    ~OwnedBaseNoCdr() { reset(); }

    [[nodiscard]] span<const std::uint8_t> as_cdr() const noexcept {
        return {bytes_, bytes_len_};
    }

    /// @brief Transfer ownership of the encoded CDR byte buffer out of
    ///        this wrapper and return it as a raw `(data, size)` pair.
    ///
    /// See `OwnedBase::release()` for the full contract. Applies to
    /// owning types whose C handle lacks an `as_cdr` accessor (today,
    /// just `Mask`).
    [[nodiscard]] Released release() && noexcept {
        if (handle_) { Traits::free(handle_); handle_ = nullptr; }
        Released r{bytes_, bytes_len_};
        bytes_ = nullptr;
        bytes_len_ = 0;
        return r;
    }

protected:
    OwnedBaseNoCdr() noexcept = default;
    [[nodiscard]] const handle_type* handle() const noexcept { return handle_; }

    void take_ownership(std::uint8_t* bytes, std::size_t len,
                        handle_type* h) noexcept {
        bytes_ = bytes; bytes_len_ = len; handle_ = h;
    }

    [[nodiscard]] static expected<Derived, Error>
    make_(std::uint8_t* out, std::size_t len) noexcept {
        auto* h = Traits::from_cdr(out, len);
        if (!h) {
            auto err = Error::from_errno(Traits::name);
            edgefirst_schemas_bytes_free(out, len);
            return unexpected<Error>(err);
        }
        Derived result;
        result.take_ownership(out, len, h);
        return result;
    }

private:
    void reset() noexcept {
        if (handle_) { Traits::free(handle_); handle_ = nullptr; }
        if (bytes_)  { edgefirst_schemas_bytes_free(bytes_, bytes_len_);
                       bytes_ = nullptr; bytes_len_ = 0; }
    }
    std::uint8_t* bytes_{nullptr};
    std::size_t   bytes_len_{0};
    handle_type*  handle_{nullptr};
};

/**
 * @internal
 * @brief CRTP base for move-only builder wrappers.
 *
 * Wraps the lifecycle of an opaque C builder handle (`*_builder_new`,
 * `*_builder_free`) and the two build paths: allocating (`build()` →
 * `Released`) and caller-buffer (`encode_into()` → size).
 *
 * Derived builder classes inherit this and add per-message fluent setters.
 * `BuilderTraits` must provide:
 *   - `using builder_type = <opaque C builder type>;`
 *   - `static constexpr auto new_fn  = <fn ptr>;`  // () → builder*
 *   - `static constexpr auto free_fn = <fn ptr>;`  // (builder*) → void
 *   - `static constexpr auto build_fn = <fn ptr>;`  // (builder*, uint8_t**, size_t*) → int
 *   - `static constexpr auto encode_into_fn = <fn ptr>;`  // (builder*, uint8_t*, size_t, size_t*) → int
 *   - `static constexpr std::string_view name = "...";`
 *   - `static constexpr std::string_view build_name = "...";`
 *   - `static constexpr std::string_view encode_into_name = "...";`
 *
 * The `name` field identifies the builder constructor for errors during
 * wrapper creation. `build_name` and `encode_into_name` identify the
 * underlying C entry points used by `build()` and `encode_into()`,
 * respectively, so error reports name the failing operation precisely.
 */
template <typename Derived, typename BuilderTraits>
class BuilderBase {
public:
    using builder_type = typename BuilderTraits::builder_type;

    BuilderBase(const BuilderBase&)            = delete;
    BuilderBase& operator=(const BuilderBase&) = delete;

    BuilderBase(BuilderBase&& o) noexcept
        : b_(o.b_) { o.b_ = nullptr; }
    BuilderBase& operator=(BuilderBase&& o) noexcept {
        if (this != &o) {
            if (b_) BuilderTraits::free_fn(b_);
            b_ = o.b_;
            o.b_ = nullptr;
        }
        return *this;
    }
    ~BuilderBase() { if (b_) BuilderTraits::free_fn(b_); }

    /// @brief Create a new builder instance.
    /// @return The builder on success, or an Error if allocation fails.
    [[nodiscard]] static expected<Derived, Error> create() noexcept {
        auto* raw = BuilderTraits::new_fn();
        if (!raw)
            return unexpected<Error>(Error::from_errno(BuilderTraits::name));
        Derived d{raw};
        return d;
    }

    /// @brief Allocate a fresh CDR buffer and encode the message.
    /// @return A `Released` POD on success (caller frees via
    ///         `edgefirst_schemas_bytes_free`), or an Error.
    [[nodiscard]] expected<Released, Error> build() noexcept {
        std::uint8_t* out = nullptr;
        std::size_t len = 0;
        if (BuilderTraits::build_fn(b_, &out, &len) != 0)
            return unexpected<Error>(Error::from_errno(BuilderTraits::build_name));
        return Released{out, len};
    }

    /// @brief Encode the message into a caller-provided buffer.
    /// @param buf Destination buffer.
    /// @return Number of bytes written on success, or an Error (ENOBUFS
    ///         if buffer too small).
    [[nodiscard]] expected<std::size_t, Error>
    encode_into(span<std::uint8_t> buf) noexcept {
        std::size_t len = 0;
        if (BuilderTraits::encode_into_fn(b_, buf.data(), buf.size(), &len) != 0)
            return unexpected<Error>(Error::from_errno(BuilderTraits::encode_into_name));
        return len;
    }

protected:
    explicit BuilderBase(builder_type* raw) noexcept : b_(raw) {}
    [[nodiscard]] builder_type* ptr() const noexcept { return b_; }

private:
    builder_type* b_{nullptr};
};

// ---------------------------------------------------------------------------
// Traits structs — one per buffer-backed C handle type
// ---------------------------------------------------------------------------

struct HeaderTraits {
    using handle_type = std_msgs_header_t;
    static constexpr auto from_cdr = std_msgs_header_from_cdr;
    static constexpr auto free     = std_msgs_header_free;
    static constexpr auto as_cdr   = std_msgs_header_as_cdr;
    static constexpr std::string_view name = "std_msgs_header";
};

struct CompressedImageTraits {
    using handle_type = sensor_msgs_compressed_image_t;
    static constexpr auto from_cdr = sensor_msgs_compressed_image_from_cdr;
    static constexpr auto free     = sensor_msgs_compressed_image_free;
    static constexpr auto as_cdr   = sensor_msgs_compressed_image_as_cdr;
    static constexpr std::string_view name = "sensor_msgs_compressed_image";
};

struct ImuTraits {
    using handle_type = sensor_msgs_imu_t;
    static constexpr auto from_cdr = sensor_msgs_imu_from_cdr;
    static constexpr auto free     = sensor_msgs_imu_free;
    static constexpr auto as_cdr   = sensor_msgs_imu_as_cdr;
    static constexpr std::string_view name = "sensor_msgs_imu";
};

struct NavSatFixTraits {
    using handle_type = sensor_msgs_nav_sat_fix_t;
    static constexpr auto from_cdr = sensor_msgs_nav_sat_fix_from_cdr;
    static constexpr auto free     = sensor_msgs_nav_sat_fix_free;
    static constexpr auto as_cdr   = sensor_msgs_nav_sat_fix_as_cdr;
    static constexpr std::string_view name = "sensor_msgs_nav_sat_fix";
};

struct CameraInfoTraits {
    using handle_type = sensor_msgs_camera_info_t;
    static constexpr auto from_cdr = sensor_msgs_camera_info_from_cdr;
    static constexpr auto free     = sensor_msgs_camera_info_free;
    static constexpr auto as_cdr   = sensor_msgs_camera_info_as_cdr;
    static constexpr std::string_view name = "sensor_msgs_camera_info";
};

struct TransformStampedTraits {
    using handle_type = geometry_msgs_transform_stamped_t;
    static constexpr auto from_cdr = geometry_msgs_transform_stamped_from_cdr;
    static constexpr auto free     = geometry_msgs_transform_stamped_free;
    static constexpr auto as_cdr   = geometry_msgs_transform_stamped_as_cdr;
    static constexpr std::string_view name = "geometry_msgs_transform_stamped";
};

struct TwistStampedTraits {
    using handle_type = geometry_msgs_twist_stamped_t;
    static constexpr auto from_cdr = geometry_msgs_twist_stamped_from_cdr;
    static constexpr auto free     = geometry_msgs_twist_stamped_free;
    static constexpr auto as_cdr   = geometry_msgs_twist_stamped_as_cdr;
    static constexpr std::string_view name = "geometry_msgs_twist_stamped";
};

struct AccelStampedTraits {
    using handle_type = geometry_msgs_accel_stamped_t;
    static constexpr auto from_cdr = geometry_msgs_accel_stamped_from_cdr;
    static constexpr auto free     = geometry_msgs_accel_stamped_free;
    static constexpr auto as_cdr   = geometry_msgs_accel_stamped_as_cdr;
    static constexpr std::string_view name = "geometry_msgs_accel_stamped";
};

struct PointStampedTraits {
    using handle_type = geometry_msgs_point_stamped_t;
    static constexpr auto from_cdr = geometry_msgs_point_stamped_from_cdr;
    static constexpr auto free     = geometry_msgs_point_stamped_free;
    static constexpr auto as_cdr   = geometry_msgs_point_stamped_as_cdr;
    static constexpr std::string_view name = "geometry_msgs_point_stamped";
};

struct InertiaStampedTraits {
    using handle_type = geometry_msgs_inertia_stamped_t;
    static constexpr auto from_cdr = geometry_msgs_inertia_stamped_from_cdr;
    static constexpr auto free     = geometry_msgs_inertia_stamped_free;
    static constexpr auto as_cdr   = geometry_msgs_inertia_stamped_as_cdr;
    static constexpr std::string_view name = "geometry_msgs_inertia_stamped";
};

struct Vector3StampedTraits {
    using handle_type = geometry_msgs_vector3_stamped_t;
    static constexpr auto from_cdr = geometry_msgs_vector3_stamped_from_cdr;
    static constexpr auto free     = geometry_msgs_vector3_stamped_free;
    static constexpr auto as_cdr   = geometry_msgs_vector3_stamped_as_cdr;
    static constexpr std::string_view name = "geometry_msgs_vector3_stamped";
};

struct PoseStampedTraits {
    using handle_type = geometry_msgs_pose_stamped_t;
    static constexpr auto from_cdr = geometry_msgs_pose_stamped_from_cdr;
    static constexpr auto free     = geometry_msgs_pose_stamped_free;
    static constexpr auto as_cdr   = geometry_msgs_pose_stamped_as_cdr;
    static constexpr std::string_view name = "geometry_msgs_pose_stamped";
};

struct QuaternionStampedTraits {
    using handle_type = geometry_msgs_quaternion_stamped_t;
    static constexpr auto from_cdr = geometry_msgs_quaternion_stamped_from_cdr;
    static constexpr auto free     = geometry_msgs_quaternion_stamped_free;
    static constexpr auto as_cdr   = geometry_msgs_quaternion_stamped_as_cdr;
    static constexpr std::string_view name = "geometry_msgs_quaternion_stamped";
};

struct WrenchStampedTraits {
    using handle_type = geometry_msgs_wrench_stamped_t;
    static constexpr auto from_cdr = geometry_msgs_wrench_stamped_from_cdr;
    static constexpr auto free     = geometry_msgs_wrench_stamped_free;
    static constexpr auto as_cdr   = geometry_msgs_wrench_stamped_as_cdr;
    static constexpr std::string_view name = "geometry_msgs_wrench_stamped";
};

struct PoseWithCovarianceStampedTraits {
    using handle_type = geometry_msgs_pose_with_covariance_stamped_t;
    static constexpr auto from_cdr = geometry_msgs_pose_with_covariance_stamped_from_cdr;
    static constexpr auto free     = geometry_msgs_pose_with_covariance_stamped_free;
    static constexpr auto as_cdr   = geometry_msgs_pose_with_covariance_stamped_as_cdr;
    static constexpr std::string_view name = "geometry_msgs_pose_with_covariance_stamped";
};

struct TwistWithCovarianceStampedTraits {
    using handle_type = geometry_msgs_twist_with_covariance_stamped_t;
    static constexpr auto from_cdr = geometry_msgs_twist_with_covariance_stamped_from_cdr;
    static constexpr auto free     = geometry_msgs_twist_with_covariance_stamped_free;
    static constexpr auto as_cdr   = geometry_msgs_twist_with_covariance_stamped_as_cdr;
    static constexpr std::string_view name = "geometry_msgs_twist_with_covariance_stamped";
};

struct AccelWithCovarianceStampedTraits {
    using handle_type = geometry_msgs_accel_with_covariance_stamped_t;
    static constexpr auto from_cdr = geometry_msgs_accel_with_covariance_stamped_from_cdr;
    static constexpr auto free     = geometry_msgs_accel_with_covariance_stamped_free;
    static constexpr auto as_cdr   = geometry_msgs_accel_with_covariance_stamped_as_cdr;
    static constexpr std::string_view name = "geometry_msgs_accel_with_covariance_stamped";
};

struct PolygonTraits {
    using handle_type = geometry_msgs_polygon_t;
    static constexpr auto from_cdr = geometry_msgs_polygon_from_cdr;
    static constexpr auto free     = geometry_msgs_polygon_free;
    static constexpr auto as_cdr   = geometry_msgs_polygon_as_cdr;
    static constexpr std::string_view name = "geometry_msgs_polygon";
};

struct PolygonStampedTraits {
    using handle_type = geometry_msgs_polygon_stamped_t;
    static constexpr auto from_cdr = geometry_msgs_polygon_stamped_from_cdr;
    static constexpr auto free     = geometry_msgs_polygon_stamped_free;
    static constexpr auto as_cdr   = geometry_msgs_polygon_stamped_as_cdr;
    static constexpr std::string_view name = "geometry_msgs_polygon_stamped";
};

struct PoseArrayTraits {
    using handle_type = geometry_msgs_pose_array_t;
    static constexpr auto from_cdr = geometry_msgs_pose_array_from_cdr;
    static constexpr auto free     = geometry_msgs_pose_array_free;
    static constexpr auto as_cdr   = geometry_msgs_pose_array_as_cdr;
    static constexpr std::string_view name = "geometry_msgs_pose_array";
};

struct CompressedVideoTraits {
    using handle_type = foxglove_msgs_compressed_video_t;
    static constexpr auto from_cdr = foxglove_msgs_compressed_video_from_cdr;
    static constexpr auto free     = foxglove_msgs_compressed_video_free;
    static constexpr auto as_cdr   = foxglove_msgs_compressed_video_as_cdr;
    static constexpr std::string_view name = "foxglove_msgs_compressed_video";
};

struct FoxgloveCompressedImageTraits {
    using handle_type = foxglove_msgs_compressed_image_t;
    static constexpr auto from_cdr = foxglove_msgs_compressed_image_from_cdr;
    static constexpr auto free     = foxglove_msgs_compressed_image_free;
    static constexpr auto as_cdr   = foxglove_msgs_compressed_image_as_cdr;
    static constexpr std::string_view name = "foxglove_msgs_compressed_image";
};

// MaskTraits: edgefirst_msgs_mask_as_cdr does not exist in the C API (removed in the
// Task 4 refactor).  The as_cdr field is intentionally absent; MaskView uses
// ViewBaseNoCdr and Mask uses OwnedBaseNoCdr to avoid calling it.
struct MaskTraits {
    using handle_type = edgefirst_msgs_mask_t;
    static constexpr auto from_cdr = edgefirst_msgs_mask_from_cdr;
    static constexpr auto free     = edgefirst_msgs_mask_free;
    static constexpr std::string_view name = "edgefirst_msgs_mask";
};

struct LocalTimeTraits {
    using handle_type = edgefirst_msgs_local_time_t;
    static constexpr auto from_cdr = edgefirst_msgs_local_time_from_cdr;
    static constexpr auto free     = edgefirst_msgs_local_time_free;
    static constexpr auto as_cdr   = edgefirst_msgs_local_time_as_cdr;
    static constexpr std::string_view name = "edgefirst_msgs_local_time";
};

struct TrackTraits {
    using handle_type = edgefirst_msgs_track_t;
    static constexpr auto from_cdr = edgefirst_msgs_track_from_cdr;
    static constexpr auto free     = edgefirst_msgs_track_free;
    static constexpr auto as_cdr   = edgefirst_msgs_track_as_cdr;
    static constexpr std::string_view name = "edgefirst_msgs_track";
};

struct ImageTraits {
    using handle_type = sensor_msgs_image_t;
    static constexpr auto from_cdr = sensor_msgs_image_from_cdr;
    static constexpr auto free     = sensor_msgs_image_free;
    static constexpr auto as_cdr   = sensor_msgs_image_as_cdr;
    static constexpr std::string_view name = "sensor_msgs_image";
};

struct PointCloud2Traits {
    using handle_type = sensor_msgs_point_cloud2_t;
    static constexpr auto from_cdr = sensor_msgs_point_cloud2_from_cdr;
    static constexpr auto free     = sensor_msgs_point_cloud2_free;
    static constexpr auto as_cdr   = sensor_msgs_point_cloud2_as_cdr;
    static constexpr std::string_view name = "sensor_msgs_point_cloud2";
};

struct RadarCubeTraits {
    using handle_type = edgefirst_msgs_radar_cube_t;
    static constexpr auto from_cdr = edgefirst_msgs_radar_cube_from_cdr;
    static constexpr auto free     = edgefirst_msgs_radar_cube_free;
    static constexpr auto as_cdr   = edgefirst_msgs_radar_cube_as_cdr;
    static constexpr std::string_view name = "edgefirst_msgs_radar_cube";
};

struct RadarInfoTraits {
    using handle_type = edgefirst_msgs_radar_info_t;
    static constexpr auto from_cdr = edgefirst_msgs_radar_info_from_cdr;
    static constexpr auto free     = edgefirst_msgs_radar_info_free;
    static constexpr auto as_cdr   = edgefirst_msgs_radar_info_as_cdr;
    static constexpr std::string_view name = "edgefirst_msgs_radar_info";
};

// BoxTraits: edgefirst_msgs_box_as_cdr was removed in the Task 4 refactor.
// BoxView uses ViewBaseNoCdr; Box (owning) is not provided as there is no
// edgefirst_msgs_box_encode in the C API.
struct BoxTraits {
    using handle_type = edgefirst_msgs_box_t;
    static constexpr auto from_cdr = edgefirst_msgs_box_from_cdr;
    static constexpr auto free     = edgefirst_msgs_box_free;
    static constexpr std::string_view name = "edgefirst_msgs_box";
};

struct DetectTraits {
    using handle_type = edgefirst_msgs_detect_t;
    static constexpr auto from_cdr = edgefirst_msgs_detect_from_cdr;
    static constexpr auto free     = edgefirst_msgs_detect_free;
    static constexpr auto as_cdr   = edgefirst_msgs_detect_as_cdr;
    static constexpr std::string_view name = "edgefirst_msgs_detect";
};

struct ModelTraits {
    using handle_type = edgefirst_msgs_model_t;
    static constexpr auto from_cdr = edgefirst_msgs_model_from_cdr;
    static constexpr auto free     = edgefirst_msgs_model_free;
    static constexpr auto as_cdr   = edgefirst_msgs_model_as_cdr;
    static constexpr std::string_view name = "edgefirst_msgs_model";
};

struct ModelInfoTraits {
    using handle_type = edgefirst_msgs_model_info_t;
    static constexpr auto from_cdr = edgefirst_msgs_model_info_from_cdr;
    static constexpr auto free     = edgefirst_msgs_model_info_free;
    static constexpr auto as_cdr   = edgefirst_msgs_model_info_as_cdr;
    static constexpr std::string_view name = "edgefirst_msgs_model_info";
};

struct MagneticFieldTraits {
    using handle_type = sensor_msgs_magnetic_field_t;
    static constexpr auto from_cdr = sensor_msgs_magnetic_field_from_cdr;
    static constexpr auto free     = sensor_msgs_magnetic_field_free;
    static constexpr auto as_cdr   = sensor_msgs_magnetic_field_as_cdr;
    static constexpr std::string_view name = "sensor_msgs_magnetic_field";
};

struct FluidPressureTraits {
    using handle_type = sensor_msgs_fluid_pressure_t;
    static constexpr auto from_cdr = sensor_msgs_fluid_pressure_from_cdr;
    static constexpr auto free     = sensor_msgs_fluid_pressure_free;
    static constexpr auto as_cdr   = sensor_msgs_fluid_pressure_as_cdr;
    static constexpr std::string_view name = "sensor_msgs_fluid_pressure";
};

struct TemperatureTraits {
    using handle_type = sensor_msgs_temperature_t;
    static constexpr auto from_cdr = sensor_msgs_temperature_from_cdr;
    static constexpr auto free     = sensor_msgs_temperature_free;
    static constexpr auto as_cdr   = sensor_msgs_temperature_as_cdr;
    static constexpr std::string_view name = "sensor_msgs_temperature";
};

struct BatteryStateTraits {
    using handle_type = sensor_msgs_battery_state_t;
    static constexpr auto from_cdr = sensor_msgs_battery_state_from_cdr;
    static constexpr auto free     = sensor_msgs_battery_state_free;
    static constexpr auto as_cdr   = sensor_msgs_battery_state_as_cdr;
    static constexpr std::string_view name = "sensor_msgs_battery_state";
};

struct OdometryTraits {
    using handle_type = nav_msgs_odometry_t;
    static constexpr auto from_cdr = nav_msgs_odometry_from_cdr;
    static constexpr auto free     = nav_msgs_odometry_free;
    static constexpr auto as_cdr   = nav_msgs_odometry_as_cdr;
    static constexpr std::string_view name = "nav_msgs_odometry";
};

struct VibrationTraits {
    using handle_type = edgefirst_msgs_vibration_t;
    static constexpr auto from_cdr = edgefirst_msgs_vibration_from_cdr;
    static constexpr auto free     = edgefirst_msgs_vibration_free;
    static constexpr auto as_cdr   = edgefirst_msgs_vibration_as_cdr;
    static constexpr std::string_view name = "edgefirst_msgs_vibration";
};

struct CostmapStatusTraits {
    using handle_type = edgefirst_msgs_costmap_status_t;
    static constexpr auto from_cdr = edgefirst_msgs_costmap_status_from_cdr;
    static constexpr auto free     = edgefirst_msgs_costmap_status_free;
    static constexpr auto as_cdr   = edgefirst_msgs_costmap_status_as_cdr;
    static constexpr std::string_view name = "edgefirst_msgs_costmap_status";
};

struct PlannerStatusTraits {
    using handle_type = edgefirst_msgs_planner_status_t;
    static constexpr auto from_cdr = edgefirst_msgs_planner_status_from_cdr;
    static constexpr auto free     = edgefirst_msgs_planner_status_free;
    static constexpr auto as_cdr   = edgefirst_msgs_planner_status_as_cdr;
    static constexpr std::string_view name = "edgefirst_msgs_planner_status";
};

struct ReasonTraits {
    using handle_type = edgefirst_msgs_reason_t;
    static constexpr auto from_cdr = edgefirst_msgs_reason_from_cdr;
    static constexpr auto free     = edgefirst_msgs_reason_free;
    static constexpr std::string_view name = "edgefirst_msgs_reason";
};

struct TargetTraits {
    using handle_type = edgefirst_msgs_target_t;
    static constexpr auto from_cdr = edgefirst_msgs_target_from_cdr;
    static constexpr auto free     = edgefirst_msgs_target_free;
    static constexpr auto as_cdr   = edgefirst_msgs_target_as_cdr;
    static constexpr std::string_view name = "edgefirst_msgs_target";
};

struct ObstacleTrackTraits {
    using handle_type = edgefirst_msgs_obstacle_track_t;
    static constexpr auto from_cdr = edgefirst_msgs_obstacle_track_from_cdr;
    static constexpr auto free     = edgefirst_msgs_obstacle_track_free;
    static constexpr std::string_view name = "edgefirst_msgs_obstacle_track";
};

struct ObstacleTrackArrayTraits {
    using handle_type = edgefirst_msgs_obstacle_track_array_t;
    static constexpr auto from_cdr = edgefirst_msgs_obstacle_track_array_from_cdr;
    static constexpr auto free     = edgefirst_msgs_obstacle_track_array_free;
    static constexpr auto as_cdr   = edgefirst_msgs_obstacle_track_array_as_cdr;
    static constexpr std::string_view name = "edgefirst_msgs_obstacle_track_array";
};

struct PassageTraits {
    using handle_type = edgefirst_msgs_passage_t;
    static constexpr auto from_cdr = edgefirst_msgs_passage_from_cdr;
    static constexpr auto free     = edgefirst_msgs_passage_free;
    static constexpr std::string_view name = "edgefirst_msgs_passage";
};

struct PassageArrayTraits {
    using handle_type = edgefirst_msgs_passage_array_t;
    static constexpr auto from_cdr = edgefirst_msgs_passage_array_from_cdr;
    static constexpr auto free     = edgefirst_msgs_passage_array_free;
    static constexpr auto as_cdr   = edgefirst_msgs_passage_array_as_cdr;
    static constexpr std::string_view name = "edgefirst_msgs_passage_array";
};

struct SurfaceGridTraits {
    using handle_type = edgefirst_msgs_surface_grid_t;
    static constexpr auto from_cdr = edgefirst_msgs_surface_grid_from_cdr;
    static constexpr auto free     = edgefirst_msgs_surface_grid_free;
    static constexpr auto as_cdr   = edgefirst_msgs_surface_grid_as_cdr;
    static constexpr std::string_view name = "edgefirst_msgs_surface_grid";
};

struct LidarInfoTraits {
    using handle_type = edgefirst_msgs_lidar_info_t;
    static constexpr auto from_cdr = edgefirst_msgs_lidar_info_from_cdr;
    static constexpr auto free     = edgefirst_msgs_lidar_info_free;
    static constexpr auto as_cdr   = edgefirst_msgs_lidar_info_as_cdr;
    static constexpr std::string_view name = "edgefirst_msgs_lidar_info";
};

struct ControllerStatusTraits {
    using handle_type = edgefirst_msgs_controller_status_t;
    static constexpr auto from_cdr = edgefirst_msgs_controller_status_from_cdr;
    static constexpr auto free     = edgefirst_msgs_controller_status_free;
    static constexpr auto as_cdr   = edgefirst_msgs_controller_status_as_cdr;
    static constexpr std::string_view name = "edgefirst_msgs_controller_status";
};

struct MavrosAltitudeTraits {
    using handle_type = mavros_msgs_altitude_t;
    static constexpr auto from_cdr = mavros_msgs_altitude_from_cdr;
    static constexpr auto free     = mavros_msgs_altitude_free;
    static constexpr auto as_cdr   = mavros_msgs_altitude_as_cdr;
    static constexpr std::string_view name = "mavros_msgs_altitude";
};

struct MavrosVfrHudTraits {
    using handle_type = mavros_msgs_vfrhud_t;
    static constexpr auto from_cdr = mavros_msgs_vfrhud_from_cdr;
    static constexpr auto free     = mavros_msgs_vfrhud_free;
    static constexpr auto as_cdr   = mavros_msgs_vfrhud_as_cdr;
    static constexpr std::string_view name = "mavros_msgs_vfrhud";
};

struct MavrosEstimatorStatusTraits {
    using handle_type = mavros_msgs_estimator_status_t;
    static constexpr auto from_cdr = mavros_msgs_estimator_status_from_cdr;
    static constexpr auto free     = mavros_msgs_estimator_status_free;
    static constexpr auto as_cdr   = mavros_msgs_estimator_status_as_cdr;
    static constexpr std::string_view name = "mavros_msgs_estimator_status";
};

struct MavrosExtendedStateTraits {
    using handle_type = mavros_msgs_extended_state_t;
    static constexpr auto from_cdr = mavros_msgs_extended_state_from_cdr;
    static constexpr auto free     = mavros_msgs_extended_state_free;
    static constexpr auto as_cdr   = mavros_msgs_extended_state_as_cdr;
    static constexpr std::string_view name = "mavros_msgs_extended_state";
};

struct MavrosSysStatusTraits {
    using handle_type = mavros_msgs_sys_status_t;
    static constexpr auto from_cdr = mavros_msgs_sys_status_from_cdr;
    static constexpr auto free     = mavros_msgs_sys_status_free;
    static constexpr auto as_cdr   = mavros_msgs_sys_status_as_cdr;
    static constexpr std::string_view name = "mavros_msgs_sys_status";
};

struct MavrosStateTraits {
    using handle_type = mavros_msgs_state_t;
    static constexpr auto from_cdr = mavros_msgs_state_from_cdr;
    static constexpr auto free     = mavros_msgs_state_free;
    static constexpr auto as_cdr   = mavros_msgs_state_as_cdr;
    static constexpr std::string_view name = "mavros_msgs_state";
};

struct MavrosStatusTextTraits {
    using handle_type = mavros_msgs_status_text_t;
    static constexpr auto from_cdr = mavros_msgs_status_text_from_cdr;
    static constexpr auto free     = mavros_msgs_status_text_free;
    static constexpr auto as_cdr   = mavros_msgs_status_text_as_cdr;
    static constexpr std::string_view name = "mavros_msgs_status_text";
};

struct MavrosGpsRawTraits {
    using handle_type = mavros_msgs_gps_raw_t;
    static constexpr auto from_cdr = mavros_msgs_gps_raw_from_cdr;
    static constexpr auto free     = mavros_msgs_gps_raw_free;
    static constexpr auto as_cdr   = mavros_msgs_gps_raw_as_cdr;
    static constexpr std::string_view name = "mavros_msgs_gps_raw";
};

struct MavrosTimesyncStatusTraits {
    using handle_type = mavros_msgs_timesync_status_t;
    static constexpr auto from_cdr = mavros_msgs_timesync_status_from_cdr;
    static constexpr auto free     = mavros_msgs_timesync_status_free;
    static constexpr auto as_cdr   = mavros_msgs_timesync_status_as_cdr;
    static constexpr std::string_view name = "mavros_msgs_timesync_status";
};

// DE-2781 nav_msgs / sensor_msgs view traits.

struct RelativeHumidityTraits {
    using handle_type = sensor_msgs_relative_humidity_t;
    static constexpr auto from_cdr = sensor_msgs_relative_humidity_from_cdr;
    static constexpr auto free     = sensor_msgs_relative_humidity_free;
    static constexpr auto as_cdr   = sensor_msgs_relative_humidity_as_cdr;
    static constexpr std::string_view name = "sensor_msgs_relative_humidity";
};

struct TimeReferenceTraits {
    using handle_type = sensor_msgs_time_reference_t;
    static constexpr auto from_cdr = sensor_msgs_time_reference_from_cdr;
    static constexpr auto free     = sensor_msgs_time_reference_free;
    static constexpr auto as_cdr   = sensor_msgs_time_reference_as_cdr;
    static constexpr std::string_view name = "sensor_msgs_time_reference";
};

struct GridCellsTraits {
    using handle_type = nav_msgs_grid_cells_t;
    static constexpr auto from_cdr = nav_msgs_grid_cells_from_cdr;
    static constexpr auto free     = nav_msgs_grid_cells_free;
    static constexpr auto as_cdr   = nav_msgs_grid_cells_as_cdr;
    static constexpr std::string_view name = "nav_msgs_grid_cells";
};

struct OccupancyGridTraits {
    using handle_type = nav_msgs_occupancy_grid_t;
    static constexpr auto from_cdr = nav_msgs_occupancy_grid_from_cdr;
    static constexpr auto free     = nav_msgs_occupancy_grid_free;
    static constexpr auto as_cdr   = nav_msgs_occupancy_grid_as_cdr;
    static constexpr std::string_view name = "nav_msgs_occupancy_grid";
};

struct PathTraits {
    using handle_type = nav_msgs_path_t;
    static constexpr auto from_cdr = nav_msgs_path_from_cdr;
    static constexpr auto free     = nav_msgs_path_free;
    static constexpr auto as_cdr   = nav_msgs_path_as_cdr;
    static constexpr std::string_view name = "nav_msgs_path";
};

// ---------------------------------------------------------------------------
// Builder traits structs — one per C builder type
// ---------------------------------------------------------------------------

struct HeaderBuilderTraits {
    using builder_type = std_msgs_header_builder_t;
    static constexpr auto new_fn = std_msgs_header_builder_new;
    static constexpr auto free_fn = std_msgs_header_builder_free;
    static constexpr auto build_fn = std_msgs_header_builder_build;
    static constexpr auto encode_into_fn = std_msgs_header_builder_encode_into;
    static constexpr std::string_view name = "std_msgs_header_builder";
    static constexpr std::string_view build_name = "std_msgs_header_builder_build";
    static constexpr std::string_view encode_into_name = "std_msgs_header_builder_encode_into";
};

struct ImageBuilderTraits {
    using builder_type = sensor_msgs_image_builder_t;
    static constexpr auto new_fn = sensor_msgs_image_builder_new;
    static constexpr auto free_fn = sensor_msgs_image_builder_free;
    static constexpr auto build_fn = sensor_msgs_image_builder_build;
    static constexpr auto encode_into_fn = sensor_msgs_image_builder_encode_into;
    static constexpr std::string_view name = "sensor_msgs_image_builder";
    static constexpr std::string_view build_name = "sensor_msgs_image_builder_build";
    static constexpr std::string_view encode_into_name = "sensor_msgs_image_builder_encode_into";
};

struct CompressedImageBuilderTraits {
    using builder_type = sensor_msgs_compressed_image_builder_t;
    static constexpr auto new_fn = sensor_msgs_compressed_image_builder_new;
    static constexpr auto free_fn = sensor_msgs_compressed_image_builder_free;
    static constexpr auto build_fn = sensor_msgs_compressed_image_builder_build;
    static constexpr auto encode_into_fn = sensor_msgs_compressed_image_builder_encode_into;
    static constexpr std::string_view name = "sensor_msgs_compressed_image_builder";
    static constexpr std::string_view build_name = "sensor_msgs_compressed_image_builder_build";
    static constexpr std::string_view encode_into_name = "sensor_msgs_compressed_image_builder_encode_into";
};

struct ImuBuilderTraits {
    using builder_type = sensor_msgs_imu_builder_t;
    static constexpr auto new_fn = sensor_msgs_imu_builder_new;
    static constexpr auto free_fn = sensor_msgs_imu_builder_free;
    static constexpr auto build_fn = sensor_msgs_imu_builder_build;
    static constexpr auto encode_into_fn = sensor_msgs_imu_builder_encode_into;
    static constexpr std::string_view name = "sensor_msgs_imu_builder";
    static constexpr std::string_view build_name = "sensor_msgs_imu_builder_build";
    static constexpr std::string_view encode_into_name = "sensor_msgs_imu_builder_encode_into";
};

struct NavSatFixBuilderTraits {
    using builder_type = sensor_msgs_nav_sat_fix_builder_t;
    static constexpr auto new_fn = sensor_msgs_nav_sat_fix_builder_new;
    static constexpr auto free_fn = sensor_msgs_nav_sat_fix_builder_free;
    static constexpr auto build_fn = sensor_msgs_nav_sat_fix_builder_build;
    static constexpr auto encode_into_fn = sensor_msgs_nav_sat_fix_builder_encode_into;
    static constexpr std::string_view name = "sensor_msgs_nav_sat_fix_builder";
    static constexpr std::string_view build_name = "sensor_msgs_nav_sat_fix_builder_build";
    static constexpr std::string_view encode_into_name = "sensor_msgs_nav_sat_fix_builder_encode_into";
};

struct PointFieldBuilderTraits {
    using builder_type = sensor_msgs_point_field_builder_t;
    static constexpr auto new_fn = sensor_msgs_point_field_builder_new;
    static constexpr auto free_fn = sensor_msgs_point_field_builder_free;
    static constexpr auto build_fn = sensor_msgs_point_field_builder_build;
    static constexpr auto encode_into_fn = sensor_msgs_point_field_builder_encode_into;
    static constexpr std::string_view name = "sensor_msgs_point_field_builder";
    static constexpr std::string_view build_name = "sensor_msgs_point_field_builder_build";
    static constexpr std::string_view encode_into_name = "sensor_msgs_point_field_builder_encode_into";
};

struct PointCloud2BuilderTraits {
    using builder_type = sensor_msgs_point_cloud2_builder_t;
    static constexpr auto new_fn = sensor_msgs_point_cloud2_builder_new;
    static constexpr auto free_fn = sensor_msgs_point_cloud2_builder_free;
    static constexpr auto build_fn = sensor_msgs_point_cloud2_builder_build;
    static constexpr auto encode_into_fn = sensor_msgs_point_cloud2_builder_encode_into;
    static constexpr std::string_view name = "sensor_msgs_point_cloud2_builder";
    static constexpr std::string_view build_name = "sensor_msgs_point_cloud2_builder_build";
    static constexpr std::string_view encode_into_name = "sensor_msgs_point_cloud2_builder_encode_into";
};

struct CameraInfoBuilderTraits {
    using builder_type = sensor_msgs_camera_info_builder_t;
    static constexpr auto new_fn = sensor_msgs_camera_info_builder_new;
    static constexpr auto free_fn = sensor_msgs_camera_info_builder_free;
    static constexpr auto build_fn = sensor_msgs_camera_info_builder_build;
    static constexpr auto encode_into_fn = sensor_msgs_camera_info_builder_encode_into;
    static constexpr std::string_view name = "sensor_msgs_camera_info_builder";
    static constexpr std::string_view build_name = "sensor_msgs_camera_info_builder_build";
    static constexpr std::string_view encode_into_name = "sensor_msgs_camera_info_builder_encode_into";
};

struct MagneticFieldBuilderTraits {
    using builder_type = sensor_msgs_magnetic_field_builder_t;
    static constexpr auto new_fn = sensor_msgs_magnetic_field_builder_new;
    static constexpr auto free_fn = sensor_msgs_magnetic_field_builder_free;
    static constexpr auto build_fn = sensor_msgs_magnetic_field_builder_build;
    static constexpr auto encode_into_fn = sensor_msgs_magnetic_field_builder_encode_into;
    static constexpr std::string_view name = "sensor_msgs_magnetic_field_builder";
    static constexpr std::string_view build_name = "sensor_msgs_magnetic_field_builder_build";
    static constexpr std::string_view encode_into_name = "sensor_msgs_magnetic_field_builder_encode_into";
};

struct FluidPressureBuilderTraits {
    using builder_type = sensor_msgs_fluid_pressure_builder_t;
    static constexpr auto new_fn = sensor_msgs_fluid_pressure_builder_new;
    static constexpr auto free_fn = sensor_msgs_fluid_pressure_builder_free;
    static constexpr auto build_fn = sensor_msgs_fluid_pressure_builder_build;
    static constexpr auto encode_into_fn = sensor_msgs_fluid_pressure_builder_encode_into;
    static constexpr std::string_view name = "sensor_msgs_fluid_pressure_builder";
    static constexpr std::string_view build_name = "sensor_msgs_fluid_pressure_builder_build";
    static constexpr std::string_view encode_into_name = "sensor_msgs_fluid_pressure_builder_encode_into";
};

struct TemperatureBuilderTraits {
    using builder_type = sensor_msgs_temperature_builder_t;
    static constexpr auto new_fn = sensor_msgs_temperature_builder_new;
    static constexpr auto free_fn = sensor_msgs_temperature_builder_free;
    static constexpr auto build_fn = sensor_msgs_temperature_builder_build;
    static constexpr auto encode_into_fn = sensor_msgs_temperature_builder_encode_into;
    static constexpr std::string_view name = "sensor_msgs_temperature_builder";
    static constexpr std::string_view build_name = "sensor_msgs_temperature_builder_build";
    static constexpr std::string_view encode_into_name = "sensor_msgs_temperature_builder_encode_into";
};

struct BatteryStateBuilderTraits {
    using builder_type = sensor_msgs_battery_state_builder_t;
    static constexpr auto new_fn = sensor_msgs_battery_state_builder_new;
    static constexpr auto free_fn = sensor_msgs_battery_state_builder_free;
    static constexpr auto build_fn = sensor_msgs_battery_state_builder_build;
    static constexpr auto encode_into_fn = sensor_msgs_battery_state_builder_encode_into;
    static constexpr std::string_view name = "sensor_msgs_battery_state_builder";
    static constexpr std::string_view build_name = "sensor_msgs_battery_state_builder_build";
    static constexpr std::string_view encode_into_name = "sensor_msgs_battery_state_builder_encode_into";
};

struct MaskBuilderTraits {
    using builder_type = edgefirst_msgs_mask_builder_t;
    static constexpr auto new_fn = edgefirst_msgs_mask_builder_new;
    static constexpr auto free_fn = edgefirst_msgs_mask_builder_free;
    static constexpr auto build_fn = edgefirst_msgs_mask_builder_build;
    static constexpr auto encode_into_fn = edgefirst_msgs_mask_builder_encode_into;
    static constexpr std::string_view name = "edgefirst_msgs_mask_builder";
    static constexpr std::string_view build_name = "edgefirst_msgs_mask_builder_build";
    static constexpr std::string_view encode_into_name = "edgefirst_msgs_mask_builder_encode_into";
};

struct LocalTimeBuilderTraits {
    using builder_type = edgefirst_msgs_local_time_builder_t;
    static constexpr auto new_fn = edgefirst_msgs_local_time_builder_new;
    static constexpr auto free_fn = edgefirst_msgs_local_time_builder_free;
    static constexpr auto build_fn = edgefirst_msgs_local_time_builder_build;
    static constexpr auto encode_into_fn = edgefirst_msgs_local_time_builder_encode_into;
    static constexpr std::string_view name = "edgefirst_msgs_local_time_builder";
    static constexpr std::string_view build_name = "edgefirst_msgs_local_time_builder_build";
    static constexpr std::string_view encode_into_name = "edgefirst_msgs_local_time_builder_encode_into";
};

struct RadarCubeBuilderTraits {
    using builder_type = edgefirst_msgs_radar_cube_builder_t;
    static constexpr auto new_fn = edgefirst_msgs_radar_cube_builder_new;
    static constexpr auto free_fn = edgefirst_msgs_radar_cube_builder_free;
    static constexpr auto build_fn = edgefirst_msgs_radar_cube_builder_build;
    static constexpr auto encode_into_fn = edgefirst_msgs_radar_cube_builder_encode_into;
    static constexpr std::string_view name = "edgefirst_msgs_radar_cube_builder";
    static constexpr std::string_view build_name = "edgefirst_msgs_radar_cube_builder_build";
    static constexpr std::string_view encode_into_name = "edgefirst_msgs_radar_cube_builder_encode_into";
};

struct RadarInfoBuilderTraits {
    using builder_type = edgefirst_msgs_radar_info_builder_t;
    static constexpr auto new_fn = edgefirst_msgs_radar_info_builder_new;
    static constexpr auto free_fn = edgefirst_msgs_radar_info_builder_free;
    static constexpr auto build_fn = edgefirst_msgs_radar_info_builder_build;
    static constexpr auto encode_into_fn = edgefirst_msgs_radar_info_builder_encode_into;
    static constexpr std::string_view name = "edgefirst_msgs_radar_info_builder";
    static constexpr std::string_view build_name = "edgefirst_msgs_radar_info_builder_build";
    static constexpr std::string_view encode_into_name = "edgefirst_msgs_radar_info_builder_encode_into";
};

struct TrackBuilderTraits {
    using builder_type = edgefirst_msgs_track_builder_t;
    static constexpr auto new_fn = edgefirst_msgs_track_builder_new;
    static constexpr auto free_fn = edgefirst_msgs_track_builder_free;
    static constexpr auto build_fn = edgefirst_msgs_track_builder_build;
    static constexpr auto encode_into_fn = edgefirst_msgs_track_builder_encode_into;
    static constexpr std::string_view name = "edgefirst_msgs_track_builder";
    static constexpr std::string_view build_name = "edgefirst_msgs_track_builder_build";
    static constexpr std::string_view encode_into_name = "edgefirst_msgs_track_builder_encode_into";
};

struct DetectBoxBuilderTraits {
    using builder_type = edgefirst_msgs_detect_box_builder_t;
    static constexpr auto new_fn = edgefirst_msgs_detect_box_builder_new;
    static constexpr auto free_fn = edgefirst_msgs_detect_box_builder_free;
    static constexpr auto build_fn = edgefirst_msgs_detect_box_builder_build;
    static constexpr auto encode_into_fn = edgefirst_msgs_detect_box_builder_encode_into;
    static constexpr std::string_view name = "edgefirst_msgs_detect_box_builder";
    static constexpr std::string_view build_name = "edgefirst_msgs_detect_box_builder_build";
    static constexpr std::string_view encode_into_name = "edgefirst_msgs_detect_box_builder_encode_into";
};

struct DetectBuilderTraits {
    using builder_type = edgefirst_msgs_detect_builder_t;
    static constexpr auto new_fn = edgefirst_msgs_detect_builder_new;
    static constexpr auto free_fn = edgefirst_msgs_detect_builder_free;
    static constexpr auto build_fn = edgefirst_msgs_detect_builder_build;
    static constexpr auto encode_into_fn = edgefirst_msgs_detect_builder_encode_into;
    static constexpr std::string_view name = "edgefirst_msgs_detect_builder";
    static constexpr std::string_view build_name = "edgefirst_msgs_detect_builder_build";
    static constexpr std::string_view encode_into_name = "edgefirst_msgs_detect_builder_encode_into";
};

struct ModelBuilderTraits {
    using builder_type = edgefirst_msgs_model_builder_t;
    static constexpr auto new_fn = edgefirst_msgs_model_builder_new;
    static constexpr auto free_fn = edgefirst_msgs_model_builder_free;
    static constexpr auto build_fn = edgefirst_msgs_model_builder_build;
    static constexpr auto encode_into_fn = edgefirst_msgs_model_builder_encode_into;
    static constexpr std::string_view name = "edgefirst_msgs_model_builder";
    static constexpr std::string_view build_name = "edgefirst_msgs_model_builder_build";
    static constexpr std::string_view encode_into_name = "edgefirst_msgs_model_builder_encode_into";
};

struct ModelInfoBuilderTraits {
    using builder_type = edgefirst_msgs_model_info_builder_t;
    static constexpr auto new_fn = edgefirst_msgs_model_info_builder_new;
    static constexpr auto free_fn = edgefirst_msgs_model_info_builder_free;
    static constexpr auto build_fn = edgefirst_msgs_model_info_builder_build;
    static constexpr auto encode_into_fn = edgefirst_msgs_model_info_builder_encode_into;
    static constexpr std::string_view name = "edgefirst_msgs_model_info_builder";
    static constexpr std::string_view build_name = "edgefirst_msgs_model_info_builder_build";
    static constexpr std::string_view encode_into_name = "edgefirst_msgs_model_info_builder_encode_into";
};

struct VibrationBuilderTraits {
    using builder_type = edgefirst_msgs_vibration_builder_t;
    static constexpr auto new_fn = edgefirst_msgs_vibration_builder_new;
    static constexpr auto free_fn = edgefirst_msgs_vibration_builder_free;
    static constexpr auto build_fn = edgefirst_msgs_vibration_builder_build;
    static constexpr auto encode_into_fn = edgefirst_msgs_vibration_builder_encode_into;
    static constexpr std::string_view name = "edgefirst_msgs_vibration_builder";
    static constexpr std::string_view build_name = "edgefirst_msgs_vibration_builder_build";
    static constexpr std::string_view encode_into_name = "edgefirst_msgs_vibration_builder_encode_into";
};

struct CostmapStatusBuilderTraits {
    using builder_type = edgefirst_msgs_costmap_status_builder_t;
    static constexpr auto new_fn = edgefirst_msgs_costmap_status_builder_new;
    static constexpr auto free_fn = edgefirst_msgs_costmap_status_builder_free;
    static constexpr auto build_fn = edgefirst_msgs_costmap_status_builder_build;
    static constexpr auto encode_into_fn = edgefirst_msgs_costmap_status_builder_encode_into;
    static constexpr std::string_view name = "edgefirst_msgs_costmap_status_builder";
    static constexpr std::string_view build_name = "edgefirst_msgs_costmap_status_builder_build";
    static constexpr std::string_view encode_into_name = "edgefirst_msgs_costmap_status_builder_encode_into";
};

struct PlannerStatusBuilderTraits {
    using builder_type = edgefirst_msgs_planner_status_builder_t;
    static constexpr auto new_fn = edgefirst_msgs_planner_status_builder_new;
    static constexpr auto free_fn = edgefirst_msgs_planner_status_builder_free;
    static constexpr auto build_fn = edgefirst_msgs_planner_status_builder_build;
    static constexpr auto encode_into_fn = edgefirst_msgs_planner_status_builder_encode_into;
    static constexpr std::string_view name = "edgefirst_msgs_planner_status_builder";
    static constexpr std::string_view build_name = "edgefirst_msgs_planner_status_builder_build";
    static constexpr std::string_view encode_into_name = "edgefirst_msgs_planner_status_builder_encode_into";
};

struct ReasonBuilderTraits {
    using builder_type = edgefirst_msgs_reason_builder_t;
    static constexpr auto new_fn = edgefirst_msgs_reason_builder_new;
    static constexpr auto free_fn = edgefirst_msgs_reason_builder_free;
    static constexpr auto build_fn = edgefirst_msgs_reason_builder_build;
    static constexpr auto encode_into_fn = edgefirst_msgs_reason_builder_encode_into;
    static constexpr std::string_view name = "edgefirst_msgs_reason_builder";
    static constexpr std::string_view build_name = "edgefirst_msgs_reason_builder_build";
    static constexpr std::string_view encode_into_name = "edgefirst_msgs_reason_builder_encode_into";
};

struct TargetBuilderTraits {
    using builder_type = edgefirst_msgs_target_builder_t;
    static constexpr auto new_fn = edgefirst_msgs_target_builder_new;
    static constexpr auto free_fn = edgefirst_msgs_target_builder_free;
    static constexpr auto build_fn = edgefirst_msgs_target_builder_build;
    static constexpr auto encode_into_fn = edgefirst_msgs_target_builder_encode_into;
    static constexpr std::string_view name = "edgefirst_msgs_target_builder";
    static constexpr std::string_view build_name = "edgefirst_msgs_target_builder_build";
    static constexpr std::string_view encode_into_name = "edgefirst_msgs_target_builder_encode_into";
};

struct ObstacleTrackBuilderTraits {
    using builder_type = edgefirst_msgs_obstacle_track_builder_t;
    static constexpr auto new_fn = edgefirst_msgs_obstacle_track_builder_new;
    static constexpr auto free_fn = edgefirst_msgs_obstacle_track_builder_free;
    static constexpr auto build_fn = edgefirst_msgs_obstacle_track_builder_build;
    static constexpr auto encode_into_fn = edgefirst_msgs_obstacle_track_builder_encode_into;
    static constexpr std::string_view name = "edgefirst_msgs_obstacle_track_builder";
    static constexpr std::string_view build_name = "edgefirst_msgs_obstacle_track_builder_build";
    static constexpr std::string_view encode_into_name = "edgefirst_msgs_obstacle_track_builder_encode_into";
};

struct ObstacleTrackArrayBuilderTraits {
    using builder_type = edgefirst_msgs_obstacle_track_array_builder_t;
    static constexpr auto new_fn = edgefirst_msgs_obstacle_track_array_builder_new;
    static constexpr auto free_fn = edgefirst_msgs_obstacle_track_array_builder_free;
    static constexpr auto build_fn = edgefirst_msgs_obstacle_track_array_builder_build;
    static constexpr auto encode_into_fn = edgefirst_msgs_obstacle_track_array_builder_encode_into;
    static constexpr std::string_view name = "edgefirst_msgs_obstacle_track_array_builder";
    static constexpr std::string_view build_name = "edgefirst_msgs_obstacle_track_array_builder_build";
    static constexpr std::string_view encode_into_name = "edgefirst_msgs_obstacle_track_array_builder_encode_into";
};

struct PassageBuilderTraits {
    using builder_type = edgefirst_msgs_passage_builder_t;
    static constexpr auto new_fn = edgefirst_msgs_passage_builder_new;
    static constexpr auto free_fn = edgefirst_msgs_passage_builder_free;
    static constexpr auto build_fn = edgefirst_msgs_passage_builder_build;
    static constexpr auto encode_into_fn = edgefirst_msgs_passage_builder_encode_into;
    static constexpr std::string_view name = "edgefirst_msgs_passage_builder";
    static constexpr std::string_view build_name = "edgefirst_msgs_passage_builder_build";
    static constexpr std::string_view encode_into_name = "edgefirst_msgs_passage_builder_encode_into";
};

struct PassageArrayBuilderTraits {
    using builder_type = edgefirst_msgs_passage_array_builder_t;
    static constexpr auto new_fn = edgefirst_msgs_passage_array_builder_new;
    static constexpr auto free_fn = edgefirst_msgs_passage_array_builder_free;
    static constexpr auto build_fn = edgefirst_msgs_passage_array_builder_build;
    static constexpr auto encode_into_fn = edgefirst_msgs_passage_array_builder_encode_into;
    static constexpr std::string_view name = "edgefirst_msgs_passage_array_builder";
    static constexpr std::string_view build_name = "edgefirst_msgs_passage_array_builder_build";
    static constexpr std::string_view encode_into_name = "edgefirst_msgs_passage_array_builder_encode_into";
};

struct SurfaceGridBuilderTraits {
    using builder_type = edgefirst_msgs_surface_grid_builder_t;
    static constexpr auto new_fn = edgefirst_msgs_surface_grid_builder_new;
    static constexpr auto free_fn = edgefirst_msgs_surface_grid_builder_free;
    static constexpr auto build_fn = edgefirst_msgs_surface_grid_builder_build;
    static constexpr auto encode_into_fn = edgefirst_msgs_surface_grid_builder_encode_into;
    static constexpr std::string_view name = "edgefirst_msgs_surface_grid_builder";
    static constexpr std::string_view build_name = "edgefirst_msgs_surface_grid_builder_build";
    static constexpr std::string_view encode_into_name = "edgefirst_msgs_surface_grid_builder_encode_into";
};

struct LidarInfoBuilderTraits {
    using builder_type = edgefirst_msgs_lidar_info_builder_t;
    static constexpr auto new_fn = edgefirst_msgs_lidar_info_builder_new;
    static constexpr auto free_fn = edgefirst_msgs_lidar_info_builder_free;
    static constexpr auto build_fn = edgefirst_msgs_lidar_info_builder_build;
    static constexpr auto encode_into_fn = edgefirst_msgs_lidar_info_builder_encode_into;
    static constexpr std::string_view name = "edgefirst_msgs_lidar_info_builder";
    static constexpr std::string_view build_name = "edgefirst_msgs_lidar_info_builder_build";
    static constexpr std::string_view encode_into_name = "edgefirst_msgs_lidar_info_builder_encode_into";
};

struct ControllerStatusBuilderTraits {
    using builder_type = edgefirst_msgs_controller_status_builder_t;
    static constexpr auto new_fn = edgefirst_msgs_controller_status_builder_new;
    static constexpr auto free_fn = edgefirst_msgs_controller_status_builder_free;
    static constexpr auto build_fn = edgefirst_msgs_controller_status_builder_build;
    static constexpr auto encode_into_fn = edgefirst_msgs_controller_status_builder_encode_into;
    static constexpr std::string_view name = "edgefirst_msgs_controller_status_builder";
    static constexpr std::string_view build_name = "edgefirst_msgs_controller_status_builder_build";
    static constexpr std::string_view encode_into_name = "edgefirst_msgs_controller_status_builder_encode_into";
};

struct FoxgloveCompressedVideoBuilderTraits {
    using builder_type = foxglove_msgs_compressed_video_builder_t;
    static constexpr auto new_fn = foxglove_msgs_compressed_video_builder_new;
    static constexpr auto free_fn = foxglove_msgs_compressed_video_builder_free;
    static constexpr auto build_fn = foxglove_msgs_compressed_video_builder_build;
    static constexpr auto encode_into_fn = foxglove_msgs_compressed_video_builder_encode_into;
    static constexpr std::string_view name = "foxglove_msgs_compressed_video_builder";
    static constexpr std::string_view build_name = "foxglove_msgs_compressed_video_builder_build";
    static constexpr std::string_view encode_into_name = "foxglove_msgs_compressed_video_builder_encode_into";
};

struct FoxgloveCompressedImageBuilderTraits {
    using builder_type = foxglove_msgs_compressed_image_builder_t;
    static constexpr auto new_fn = foxglove_msgs_compressed_image_builder_new;
    static constexpr auto free_fn = foxglove_msgs_compressed_image_builder_free;
    static constexpr auto build_fn = foxglove_msgs_compressed_image_builder_build;
    static constexpr auto encode_into_fn = foxglove_msgs_compressed_image_builder_encode_into;
    static constexpr std::string_view name = "foxglove_msgs_compressed_image_builder";
    static constexpr std::string_view build_name = "foxglove_msgs_compressed_image_builder_build";
    static constexpr std::string_view encode_into_name = "foxglove_msgs_compressed_image_builder_encode_into";
};

struct FoxgloveTextAnnotationBuilderTraits {
    using builder_type = foxglove_msgs_text_annotation_builder_t;
    static constexpr auto new_fn = foxglove_msgs_text_annotation_builder_new;
    static constexpr auto free_fn = foxglove_msgs_text_annotation_builder_free;
    static constexpr auto build_fn = foxglove_msgs_text_annotation_builder_build;
    static constexpr auto encode_into_fn = foxglove_msgs_text_annotation_builder_encode_into;
    static constexpr std::string_view name = "foxglove_msgs_text_annotation_builder";
    static constexpr std::string_view build_name = "foxglove_msgs_text_annotation_builder_build";
    static constexpr std::string_view encode_into_name = "foxglove_msgs_text_annotation_builder_encode_into";
};

struct FoxglovePointAnnotationBuilderTraits {
    using builder_type = foxglove_msgs_point_annotation_builder_t;
    static constexpr auto new_fn = foxglove_msgs_point_annotation_builder_new;
    static constexpr auto free_fn = foxglove_msgs_point_annotation_builder_free;
    static constexpr auto build_fn = foxglove_msgs_point_annotation_builder_build;
    static constexpr auto encode_into_fn = foxglove_msgs_point_annotation_builder_encode_into;
    static constexpr std::string_view name = "foxglove_msgs_point_annotation_builder";
    static constexpr std::string_view build_name = "foxglove_msgs_point_annotation_builder_build";
    static constexpr std::string_view encode_into_name = "foxglove_msgs_point_annotation_builder_encode_into";
};

struct FoxgloveImageAnnotationBuilderTraits {
    using builder_type = foxglove_msgs_image_annotation_builder_t;
    static constexpr auto new_fn = foxglove_msgs_image_annotation_builder_new;
    static constexpr auto free_fn = foxglove_msgs_image_annotation_builder_free;
    static constexpr auto build_fn = foxglove_msgs_image_annotation_builder_build;
    static constexpr auto encode_into_fn = foxglove_msgs_image_annotation_builder_encode_into;
    static constexpr std::string_view name = "foxglove_msgs_image_annotation_builder";
    static constexpr std::string_view build_name = "foxglove_msgs_image_annotation_builder_build";
    static constexpr std::string_view encode_into_name = "foxglove_msgs_image_annotation_builder_encode_into";
};

// DE-2781 nav_msgs / sensor_msgs builder traits.

struct RelativeHumidityBuilderTraits {
    using builder_type = sensor_msgs_relative_humidity_builder_t;
    static constexpr auto new_fn = sensor_msgs_relative_humidity_builder_new;
    static constexpr auto free_fn = sensor_msgs_relative_humidity_builder_free;
    static constexpr auto build_fn = sensor_msgs_relative_humidity_builder_build;
    static constexpr auto encode_into_fn = sensor_msgs_relative_humidity_builder_encode_into;
    static constexpr std::string_view name = "sensor_msgs_relative_humidity_builder";
    static constexpr std::string_view build_name = "sensor_msgs_relative_humidity_builder_build";
    static constexpr std::string_view encode_into_name = "sensor_msgs_relative_humidity_builder_encode_into";
};

struct TimeReferenceBuilderTraits {
    using builder_type = sensor_msgs_time_reference_builder_t;
    static constexpr auto new_fn = sensor_msgs_time_reference_builder_new;
    static constexpr auto free_fn = sensor_msgs_time_reference_builder_free;
    static constexpr auto build_fn = sensor_msgs_time_reference_builder_build;
    static constexpr auto encode_into_fn = sensor_msgs_time_reference_builder_encode_into;
    static constexpr std::string_view name = "sensor_msgs_time_reference_builder";
    static constexpr std::string_view build_name = "sensor_msgs_time_reference_builder_build";
    static constexpr std::string_view encode_into_name = "sensor_msgs_time_reference_builder_encode_into";
};

struct GridCellsBuilderTraits {
    using builder_type = nav_msgs_grid_cells_builder_t;
    static constexpr auto new_fn = nav_msgs_grid_cells_builder_new;
    static constexpr auto free_fn = nav_msgs_grid_cells_builder_free;
    static constexpr auto build_fn = nav_msgs_grid_cells_builder_build;
    static constexpr auto encode_into_fn = nav_msgs_grid_cells_builder_encode_into;
    static constexpr std::string_view name = "nav_msgs_grid_cells_builder";
    static constexpr std::string_view build_name = "nav_msgs_grid_cells_builder_build";
    static constexpr std::string_view encode_into_name = "nav_msgs_grid_cells_builder_encode_into";
};

struct OccupancyGridBuilderTraits {
    using builder_type = nav_msgs_occupancy_grid_builder_t;
    static constexpr auto new_fn = nav_msgs_occupancy_grid_builder_new;
    static constexpr auto free_fn = nav_msgs_occupancy_grid_builder_free;
    static constexpr auto build_fn = nav_msgs_occupancy_grid_builder_build;
    static constexpr auto encode_into_fn = nav_msgs_occupancy_grid_builder_encode_into;
    static constexpr std::string_view name = "nav_msgs_occupancy_grid_builder";
    static constexpr std::string_view build_name = "nav_msgs_occupancy_grid_builder_build";
    static constexpr std::string_view encode_into_name = "nav_msgs_occupancy_grid_builder_encode_into";
};

struct PathBuilderTraits {
    using builder_type = nav_msgs_path_builder_t;
    static constexpr auto new_fn = nav_msgs_path_builder_new;
    static constexpr auto free_fn = nav_msgs_path_builder_free;
    static constexpr auto build_fn = nav_msgs_path_builder_build;
    static constexpr auto encode_into_fn = nav_msgs_path_builder_encode_into;
    static constexpr std::string_view name = "nav_msgs_path_builder";
    static constexpr std::string_view build_name = "nav_msgs_path_builder_build";
    static constexpr std::string_view encode_into_name = "nav_msgs_path_builder_encode_into";
};
// Geometry / Odometry / mavros builder traits.

struct AccelStampedBuilderTraits {
    using builder_type = geometry_msgs_accel_stamped_builder_t;
    static constexpr auto new_fn = geometry_msgs_accel_stamped_builder_new;
    static constexpr auto free_fn = geometry_msgs_accel_stamped_builder_free;
    static constexpr auto build_fn = geometry_msgs_accel_stamped_builder_build;
    static constexpr auto encode_into_fn = geometry_msgs_accel_stamped_builder_encode_into;
    static constexpr std::string_view name = "geometry_msgs_accel_stamped_builder";
    static constexpr std::string_view build_name = "geometry_msgs_accel_stamped_builder_build";
    static constexpr std::string_view encode_into_name = "geometry_msgs_accel_stamped_builder_encode_into";
};

struct TwistStampedBuilderTraits {
    using builder_type = geometry_msgs_twist_stamped_builder_t;
    static constexpr auto new_fn = geometry_msgs_twist_stamped_builder_new;
    static constexpr auto free_fn = geometry_msgs_twist_stamped_builder_free;
    static constexpr auto build_fn = geometry_msgs_twist_stamped_builder_build;
    static constexpr auto encode_into_fn = geometry_msgs_twist_stamped_builder_encode_into;
    static constexpr std::string_view name = "geometry_msgs_twist_stamped_builder";
    static constexpr std::string_view build_name = "geometry_msgs_twist_stamped_builder_build";
    static constexpr std::string_view encode_into_name = "geometry_msgs_twist_stamped_builder_encode_into";
};

struct InertiaStampedBuilderTraits {
    using builder_type = geometry_msgs_inertia_stamped_builder_t;
    static constexpr auto new_fn = geometry_msgs_inertia_stamped_builder_new;
    static constexpr auto free_fn = geometry_msgs_inertia_stamped_builder_free;
    static constexpr auto build_fn = geometry_msgs_inertia_stamped_builder_build;
    static constexpr auto encode_into_fn = geometry_msgs_inertia_stamped_builder_encode_into;
    static constexpr std::string_view name = "geometry_msgs_inertia_stamped_builder";
    static constexpr std::string_view build_name = "geometry_msgs_inertia_stamped_builder_build";
    static constexpr std::string_view encode_into_name = "geometry_msgs_inertia_stamped_builder_encode_into";
};

struct PointStampedBuilderTraits {
    using builder_type = geometry_msgs_point_stamped_builder_t;
    static constexpr auto new_fn = geometry_msgs_point_stamped_builder_new;
    static constexpr auto free_fn = geometry_msgs_point_stamped_builder_free;
    static constexpr auto build_fn = geometry_msgs_point_stamped_builder_build;
    static constexpr auto encode_into_fn = geometry_msgs_point_stamped_builder_encode_into;
    static constexpr std::string_view name = "geometry_msgs_point_stamped_builder";
    static constexpr std::string_view build_name = "geometry_msgs_point_stamped_builder_build";
    static constexpr std::string_view encode_into_name = "geometry_msgs_point_stamped_builder_encode_into";
};

struct Vector3StampedBuilderTraits {
    using builder_type = geometry_msgs_vector3_stamped_builder_t;
    static constexpr auto new_fn = geometry_msgs_vector3_stamped_builder_new;
    static constexpr auto free_fn = geometry_msgs_vector3_stamped_builder_free;
    static constexpr auto build_fn = geometry_msgs_vector3_stamped_builder_build;
    static constexpr auto encode_into_fn = geometry_msgs_vector3_stamped_builder_encode_into;
    static constexpr std::string_view name = "geometry_msgs_vector3_stamped_builder";
    static constexpr std::string_view build_name = "geometry_msgs_vector3_stamped_builder_build";
    static constexpr std::string_view encode_into_name = "geometry_msgs_vector3_stamped_builder_encode_into";
};

struct PoseStampedBuilderTraits {
    using builder_type = geometry_msgs_pose_stamped_builder_t;
    static constexpr auto new_fn = geometry_msgs_pose_stamped_builder_new;
    static constexpr auto free_fn = geometry_msgs_pose_stamped_builder_free;
    static constexpr auto build_fn = geometry_msgs_pose_stamped_builder_build;
    static constexpr auto encode_into_fn = geometry_msgs_pose_stamped_builder_encode_into;
    static constexpr std::string_view name = "geometry_msgs_pose_stamped_builder";
    static constexpr std::string_view build_name = "geometry_msgs_pose_stamped_builder_build";
    static constexpr std::string_view encode_into_name = "geometry_msgs_pose_stamped_builder_encode_into";
};

struct QuaternionStampedBuilderTraits {
    using builder_type = geometry_msgs_quaternion_stamped_builder_t;
    static constexpr auto new_fn = geometry_msgs_quaternion_stamped_builder_new;
    static constexpr auto free_fn = geometry_msgs_quaternion_stamped_builder_free;
    static constexpr auto build_fn = geometry_msgs_quaternion_stamped_builder_build;
    static constexpr auto encode_into_fn = geometry_msgs_quaternion_stamped_builder_encode_into;
    static constexpr std::string_view name = "geometry_msgs_quaternion_stamped_builder";
    static constexpr std::string_view build_name = "geometry_msgs_quaternion_stamped_builder_build";
    static constexpr std::string_view encode_into_name = "geometry_msgs_quaternion_stamped_builder_encode_into";
};

struct WrenchStampedBuilderTraits {
    using builder_type = geometry_msgs_wrench_stamped_builder_t;
    static constexpr auto new_fn = geometry_msgs_wrench_stamped_builder_new;
    static constexpr auto free_fn = geometry_msgs_wrench_stamped_builder_free;
    static constexpr auto build_fn = geometry_msgs_wrench_stamped_builder_build;
    static constexpr auto encode_into_fn = geometry_msgs_wrench_stamped_builder_encode_into;
    static constexpr std::string_view name = "geometry_msgs_wrench_stamped_builder";
    static constexpr std::string_view build_name = "geometry_msgs_wrench_stamped_builder_build";
    static constexpr std::string_view encode_into_name = "geometry_msgs_wrench_stamped_builder_encode_into";
};

struct PoseWithCovarianceStampedBuilderTraits {
    using builder_type = geometry_msgs_pose_with_covariance_stamped_builder_t;
    static constexpr auto new_fn = geometry_msgs_pose_with_covariance_stamped_builder_new;
    static constexpr auto free_fn = geometry_msgs_pose_with_covariance_stamped_builder_free;
    static constexpr auto build_fn = geometry_msgs_pose_with_covariance_stamped_builder_build;
    static constexpr auto encode_into_fn = geometry_msgs_pose_with_covariance_stamped_builder_encode_into;
    static constexpr std::string_view name = "geometry_msgs_pose_with_covariance_stamped_builder";
    static constexpr std::string_view build_name = "geometry_msgs_pose_with_covariance_stamped_builder_build";
    static constexpr std::string_view encode_into_name = "geometry_msgs_pose_with_covariance_stamped_builder_encode_into";
};

struct TwistWithCovarianceStampedBuilderTraits {
    using builder_type = geometry_msgs_twist_with_covariance_stamped_builder_t;
    static constexpr auto new_fn = geometry_msgs_twist_with_covariance_stamped_builder_new;
    static constexpr auto free_fn = geometry_msgs_twist_with_covariance_stamped_builder_free;
    static constexpr auto build_fn = geometry_msgs_twist_with_covariance_stamped_builder_build;
    static constexpr auto encode_into_fn = geometry_msgs_twist_with_covariance_stamped_builder_encode_into;
    static constexpr std::string_view name = "geometry_msgs_twist_with_covariance_stamped_builder";
    static constexpr std::string_view build_name = "geometry_msgs_twist_with_covariance_stamped_builder_build";
    static constexpr std::string_view encode_into_name = "geometry_msgs_twist_with_covariance_stamped_builder_encode_into";
};

struct AccelWithCovarianceStampedBuilderTraits {
    using builder_type = geometry_msgs_accel_with_covariance_stamped_builder_t;
    static constexpr auto new_fn = geometry_msgs_accel_with_covariance_stamped_builder_new;
    static constexpr auto free_fn = geometry_msgs_accel_with_covariance_stamped_builder_free;
    static constexpr auto build_fn = geometry_msgs_accel_with_covariance_stamped_builder_build;
    static constexpr auto encode_into_fn = geometry_msgs_accel_with_covariance_stamped_builder_encode_into;
    static constexpr std::string_view name = "geometry_msgs_accel_with_covariance_stamped_builder";
    static constexpr std::string_view build_name = "geometry_msgs_accel_with_covariance_stamped_builder_build";
    static constexpr std::string_view encode_into_name = "geometry_msgs_accel_with_covariance_stamped_builder_encode_into";
};

struct TransformStampedBuilderTraits {
    using builder_type = geometry_msgs_transform_stamped_builder_t;
    static constexpr auto new_fn = geometry_msgs_transform_stamped_builder_new;
    static constexpr auto free_fn = geometry_msgs_transform_stamped_builder_free;
    static constexpr auto build_fn = geometry_msgs_transform_stamped_builder_build;
    static constexpr auto encode_into_fn = geometry_msgs_transform_stamped_builder_encode_into;
    static constexpr std::string_view name = "geometry_msgs_transform_stamped_builder";
    static constexpr std::string_view build_name = "geometry_msgs_transform_stamped_builder_build";
    static constexpr std::string_view encode_into_name = "geometry_msgs_transform_stamped_builder_encode_into";
};

struct PolygonBuilderTraits {
    using builder_type = geometry_msgs_polygon_builder_t;
    static constexpr auto new_fn = geometry_msgs_polygon_builder_new;
    static constexpr auto free_fn = geometry_msgs_polygon_builder_free;
    static constexpr auto build_fn = geometry_msgs_polygon_builder_build;
    static constexpr auto encode_into_fn = geometry_msgs_polygon_builder_encode_into;
    static constexpr std::string_view name = "geometry_msgs_polygon_builder";
    static constexpr std::string_view build_name = "geometry_msgs_polygon_builder_build";
    static constexpr std::string_view encode_into_name = "geometry_msgs_polygon_builder_encode_into";
};

struct PolygonStampedBuilderTraits {
    using builder_type = geometry_msgs_polygon_stamped_builder_t;
    static constexpr auto new_fn = geometry_msgs_polygon_stamped_builder_new;
    static constexpr auto free_fn = geometry_msgs_polygon_stamped_builder_free;
    static constexpr auto build_fn = geometry_msgs_polygon_stamped_builder_build;
    static constexpr auto encode_into_fn = geometry_msgs_polygon_stamped_builder_encode_into;
    static constexpr std::string_view name = "geometry_msgs_polygon_stamped_builder";
    static constexpr std::string_view build_name = "geometry_msgs_polygon_stamped_builder_build";
    static constexpr std::string_view encode_into_name = "geometry_msgs_polygon_stamped_builder_encode_into";
};

struct PoseArrayBuilderTraits {
    using builder_type = geometry_msgs_pose_array_builder_t;
    static constexpr auto new_fn = geometry_msgs_pose_array_builder_new;
    static constexpr auto free_fn = geometry_msgs_pose_array_builder_free;
    static constexpr auto build_fn = geometry_msgs_pose_array_builder_build;
    static constexpr auto encode_into_fn = geometry_msgs_pose_array_builder_encode_into;
    static constexpr std::string_view name = "geometry_msgs_pose_array_builder";
    static constexpr std::string_view build_name = "geometry_msgs_pose_array_builder_build";
    static constexpr std::string_view encode_into_name = "geometry_msgs_pose_array_builder_encode_into";
};

struct OdometryBuilderTraits {
    using builder_type = nav_msgs_odometry_builder_t;
    static constexpr auto new_fn = nav_msgs_odometry_builder_new;
    static constexpr auto free_fn = nav_msgs_odometry_builder_free;
    static constexpr auto build_fn = nav_msgs_odometry_builder_build;
    static constexpr auto encode_into_fn = nav_msgs_odometry_builder_encode_into;
    static constexpr std::string_view name = "nav_msgs_odometry_builder";
    static constexpr std::string_view build_name = "nav_msgs_odometry_builder_build";
    static constexpr std::string_view encode_into_name = "nav_msgs_odometry_builder_encode_into";
};

struct MavrosAltitudeBuilderTraits {
    using builder_type = mavros_msgs_altitude_builder_t;
    static constexpr auto new_fn = mavros_msgs_altitude_builder_new;
    static constexpr auto free_fn = mavros_msgs_altitude_builder_free;
    static constexpr auto build_fn = mavros_msgs_altitude_builder_build;
    static constexpr auto encode_into_fn = mavros_msgs_altitude_builder_encode_into;
    static constexpr std::string_view name = "mavros_msgs_altitude_builder";
    static constexpr std::string_view build_name = "mavros_msgs_altitude_builder_build";
    static constexpr std::string_view encode_into_name = "mavros_msgs_altitude_builder_encode_into";
};

struct MavrosVfrHudBuilderTraits {
    using builder_type = mavros_msgs_vfrhud_builder_t;
    static constexpr auto new_fn = mavros_msgs_vfrhud_builder_new;
    static constexpr auto free_fn = mavros_msgs_vfrhud_builder_free;
    static constexpr auto build_fn = mavros_msgs_vfrhud_builder_build;
    static constexpr auto encode_into_fn = mavros_msgs_vfrhud_builder_encode_into;
    static constexpr std::string_view name = "mavros_msgs_vfrhud_builder";
    static constexpr std::string_view build_name = "mavros_msgs_vfrhud_builder_build";
    static constexpr std::string_view encode_into_name = "mavros_msgs_vfrhud_builder_encode_into";
};

struct MavrosEstimatorStatusBuilderTraits {
    using builder_type = mavros_msgs_estimator_status_builder_t;
    static constexpr auto new_fn = mavros_msgs_estimator_status_builder_new;
    static constexpr auto free_fn = mavros_msgs_estimator_status_builder_free;
    static constexpr auto build_fn = mavros_msgs_estimator_status_builder_build;
    static constexpr auto encode_into_fn = mavros_msgs_estimator_status_builder_encode_into;
    static constexpr std::string_view name = "mavros_msgs_estimator_status_builder";
    static constexpr std::string_view build_name = "mavros_msgs_estimator_status_builder_build";
    static constexpr std::string_view encode_into_name = "mavros_msgs_estimator_status_builder_encode_into";
};

struct MavrosExtendedStateBuilderTraits {
    using builder_type = mavros_msgs_extended_state_builder_t;
    static constexpr auto new_fn = mavros_msgs_extended_state_builder_new;
    static constexpr auto free_fn = mavros_msgs_extended_state_builder_free;
    static constexpr auto build_fn = mavros_msgs_extended_state_builder_build;
    static constexpr auto encode_into_fn = mavros_msgs_extended_state_builder_encode_into;
    static constexpr std::string_view name = "mavros_msgs_extended_state_builder";
    static constexpr std::string_view build_name = "mavros_msgs_extended_state_builder_build";
    static constexpr std::string_view encode_into_name = "mavros_msgs_extended_state_builder_encode_into";
};

struct MavrosSysStatusBuilderTraits {
    using builder_type = mavros_msgs_sys_status_builder_t;
    static constexpr auto new_fn = mavros_msgs_sys_status_builder_new;
    static constexpr auto free_fn = mavros_msgs_sys_status_builder_free;
    static constexpr auto build_fn = mavros_msgs_sys_status_builder_build;
    static constexpr auto encode_into_fn = mavros_msgs_sys_status_builder_encode_into;
    static constexpr std::string_view name = "mavros_msgs_sys_status_builder";
    static constexpr std::string_view build_name = "mavros_msgs_sys_status_builder_build";
    static constexpr std::string_view encode_into_name = "mavros_msgs_sys_status_builder_encode_into";
};

struct MavrosStateBuilderTraits {
    using builder_type = mavros_msgs_state_builder_t;
    static constexpr auto new_fn = mavros_msgs_state_builder_new;
    static constexpr auto free_fn = mavros_msgs_state_builder_free;
    static constexpr auto build_fn = mavros_msgs_state_builder_build;
    static constexpr auto encode_into_fn = mavros_msgs_state_builder_encode_into;
    static constexpr std::string_view name = "mavros_msgs_state_builder";
    static constexpr std::string_view build_name = "mavros_msgs_state_builder_build";
    static constexpr std::string_view encode_into_name = "mavros_msgs_state_builder_encode_into";
};

struct MavrosStatusTextBuilderTraits {
    using builder_type = mavros_msgs_status_text_builder_t;
    static constexpr auto new_fn = mavros_msgs_status_text_builder_new;
    static constexpr auto free_fn = mavros_msgs_status_text_builder_free;
    static constexpr auto build_fn = mavros_msgs_status_text_builder_build;
    static constexpr auto encode_into_fn = mavros_msgs_status_text_builder_encode_into;
    static constexpr std::string_view name = "mavros_msgs_status_text_builder";
    static constexpr std::string_view build_name = "mavros_msgs_status_text_builder_build";
    static constexpr std::string_view encode_into_name = "mavros_msgs_status_text_builder_encode_into";
};

struct MavrosGpsRawBuilderTraits {
    using builder_type = mavros_msgs_gps_raw_builder_t;
    static constexpr auto new_fn = mavros_msgs_gps_raw_builder_new;
    static constexpr auto free_fn = mavros_msgs_gps_raw_builder_free;
    static constexpr auto build_fn = mavros_msgs_gps_raw_builder_build;
    static constexpr auto encode_into_fn = mavros_msgs_gps_raw_builder_encode_into;
    static constexpr std::string_view name = "mavros_msgs_gps_raw_builder";
    static constexpr std::string_view build_name = "mavros_msgs_gps_raw_builder_build";
    static constexpr std::string_view encode_into_name = "mavros_msgs_gps_raw_builder_encode_into";
};

struct MavrosTimesyncStatusBuilderTraits {
    using builder_type = mavros_msgs_timesync_status_builder_t;
    static constexpr auto new_fn = mavros_msgs_timesync_status_builder_new;
    static constexpr auto free_fn = mavros_msgs_timesync_status_builder_free;
    static constexpr auto build_fn = mavros_msgs_timesync_status_builder_build;
    static constexpr auto encode_into_fn = mavros_msgs_timesync_status_builder_encode_into;
    static constexpr std::string_view name = "mavros_msgs_timesync_status_builder";
    static constexpr std::string_view build_name = "mavros_msgs_timesync_status_builder_build";
    static constexpr std::string_view encode_into_name = "mavros_msgs_timesync_status_builder_encode_into";
};


/**
 * @internal
 * @brief Lightweight range adaptor over a parent's indexed child
 *        accessor.
 *
 * Yields `ChildView` values (either `BorrowedBoxView` or
 * `BorrowedMaskView`) when iterated. Each yielded child is non-owning and
 * borrows directly from the parent's CDR buffer — destroying the parent
 * invalidates all previously-yielded children.
 *
 * Template parameters:
 *   - `ParentHandle` : the owning handle type (e.g. `edgefirst_msgs_detect_t`).
 *   - `ChildView`    : the element type yielded by the iterator.
 *   - `GetFn`        : the C accessor type, e.g.
 *                      `decltype(&edgefirst_msgs_detect_get_box)`.
 *
 * Length is passed directly as `std::uint32_t`; there is no `LenFn`
 * parameter.
 *
 * @warning The parent view must outlive every yielded child and any
 *          references borrowed from them.
 */
template <typename ParentHandle, typename ChildView, typename GetFn>
class ChildRange {
public:
    /// @internal
    /// @brief Forward input iterator yielding `ChildView` by value.
    class iterator {
    public:
        using iterator_category = std::input_iterator_tag;
        using value_type        = ChildView;
        using difference_type   = std::ptrdiff_t;
        using pointer           = void;       // proxy iterator — dereference returns by value
        using reference         = ChildView;  // proxy reference

        constexpr iterator() noexcept = default;
        iterator(const ParentHandle* parent, std::uint32_t idx, GetFn get) noexcept
            : parent_(parent), idx_(idx), get_(get) {}

        [[nodiscard]] ChildView operator*() const noexcept {
            return ChildView{get_(parent_, idx_)};
        }

        iterator& operator++() noexcept { ++idx_; return *this; }
        iterator  operator++(int) noexcept { auto tmp = *this; ++idx_; return tmp; }

        [[nodiscard]] bool operator==(const iterator& o) const noexcept { return idx_ == o.idx_; }
        [[nodiscard]] bool operator!=(const iterator& o) const noexcept { return idx_ != o.idx_; }

    private:
        const ParentHandle* parent_{nullptr};
        std::uint32_t       idx_{0};
        GetFn               get_{};
    };

    /// @brief Construct a ChildRange bound to a parent handle.
    /// @param parent The owning parent handle; must outlive this range.
    /// @param len The number of children to expose.
    /// @param get The C accessor function pointer used to fetch each
    ///            child by index.
    ChildRange(const ParentHandle* parent, std::uint32_t len, GetFn get) noexcept
        : parent_(parent), len_(len), get_(get) {}

    /// @brief Iterator to the first child in the range.
    /// @return An iterator positioned at index 0.
    [[nodiscard]] iterator    begin()  const noexcept { return {parent_, 0,    get_}; }
    /// @brief Past-the-end iterator.
    /// @return An iterator positioned at index `size()`.
    [[nodiscard]] iterator    end()    const noexcept { return {parent_, len_, get_}; }
    /// @brief Number of children in the range.
    /// @return The length captured at construction time.
    [[nodiscard]] std::uint32_t size() const noexcept { return len_; }
    /// @brief Check whether the range is empty.
    /// @return `true` if `size() == 0`.
    [[nodiscard]] bool         empty() const noexcept { return len_ == 0; }

private:
    const ParentHandle* parent_;
    std::uint32_t       len_;
    GetFn               get_;
};

/**
 * @internal
 * @brief Non-owning accessor over a parent-borrowed `edgefirst_msgs_box_t*`.
 *
 * Yielded by `DetectView::boxes()` / `ModelView::boxes()` iteration. The
 * handle is owned by the parent view and becomes invalid when the parent
 * is destroyed. Must NOT call `edgefirst_msgs_box_free`; lifetime is tied to the
 * parent handle.
 *
 * Non-default-constructible and non-assignable to prevent dangling
 * uses. Copy/move construction is permitted so range-based for loops
 * work.
 *
 * @warning Do not store a BorrowedBoxView past the lifetime of its parent
 *          view. The parent view's CDR buffer must also remain alive for
 *          any `std::string_view` returned by `label()` / `track_id()` to
 *          remain valid.
 */
class BorrowedBoxView {
public:
    BorrowedBoxView() = delete;                                   ///< @brief Deleted: requires a valid handle.
    BorrowedBoxView(const BorrowedBoxView&) = default;            ///< @brief Trivial copy constructor.
    BorrowedBoxView& operator=(const BorrowedBoxView&) = delete;  ///< @brief Deleted: prevents storing past parent lifetime.
    BorrowedBoxView(BorrowedBoxView&&) = default;                 ///< @brief Trivial move constructor.
    BorrowedBoxView& operator=(BorrowedBoxView&&) = delete;       ///< @brief Deleted: prevents reassignment.

    /// @brief Wrap a borrowed child handle.
    /// @param h Non-null borrowed `edgefirst_msgs_box_t*` owned by the parent view.
    explicit BorrowedBoxView(const edgefirst_msgs_box_t* h) noexcept : handle_(h) {}

    /// @brief Box center X coordinate (image-space or normalized).
    /// @return The center X value from the underlying handle.
    [[nodiscard]] float            center_x()       const noexcept { return edgefirst_msgs_box_get_center_x(handle_); }
    /// @brief Box center Y coordinate.
    /// @return The center Y value from the underlying handle.
    [[nodiscard]] float            center_y()       const noexcept { return edgefirst_msgs_box_get_center_y(handle_); }
    /// @brief Box width.
    /// @return The width value from the underlying handle.
    [[nodiscard]] float            width()          const noexcept { return edgefirst_msgs_box_get_width(handle_); }
    /// @brief Box height.
    /// @return The height value from the underlying handle.
    [[nodiscard]] float            height()         const noexcept { return edgefirst_msgs_box_get_height(handle_); }
    /// @brief Class label of the detected object.
    /// @return A `std::string_view` borrowed from the parent CDR buffer.
    /// @warning Valid only while the parent view and its backing buffer
    ///          are alive.
    [[nodiscard]] std::string_view label()          const noexcept { return edgefirst_msgs_box_get_label(handle_); }
    /// @brief Detection confidence score in [0, 1].
    /// @return The score value from the underlying handle.
    [[nodiscard]] float            score()          const noexcept { return edgefirst_msgs_box_get_score(handle_); }
    /// @brief Estimated distance to the detected object (meters).
    /// @return The distance value from the underlying handle.
    [[nodiscard]] float            distance()       const noexcept { return edgefirst_msgs_box_get_distance(handle_); }
    /// @brief Estimated object speed (m/s).
    /// @return The speed value from the underlying handle.
    [[nodiscard]] float            speed()          const noexcept { return edgefirst_msgs_box_get_speed(handle_); }
    /// @brief Optional tracker identifier string.
    /// @return A `std::string_view` borrowed from the parent CDR buffer,
    ///         empty if untracked.
    /// @warning Valid only while the parent view and its backing buffer
    ///          are alive.
    [[nodiscard]] std::string_view track_id()       const noexcept { return edgefirst_msgs_box_get_track_id(handle_); }
    /// @brief Number of frames this track has been alive.
    /// @return The track lifetime value.
    [[nodiscard]] std::int32_t     track_lifetime() const noexcept { return edgefirst_msgs_box_get_track_lifetime(handle_); }
    /// @brief Time at which the track was first created.
    /// @return A Time value assembled from the handle's seconds and
    ///         nanoseconds fields.
    [[nodiscard]] Time             track_created()  const noexcept {
        return Time{edgefirst_msgs_box_get_track_created_sec(handle_),
                    edgefirst_msgs_box_get_track_created_nanosec(handle_)};
    }

private:
    const edgefirst_msgs_box_t* handle_;
};

/**
 * @internal
 * @brief Non-owning accessor over a parent-borrowed `edgefirst_msgs_mask_t*`.
 *
 * Yielded by `ModelView::masks()` iteration. The handle is owned by the
 * parent view and becomes invalid when the parent is destroyed. Must NOT
 * call `edgefirst_msgs_mask_free`; lifetime is tied to the parent handle.
 *
 * @warning Do not store a BorrowedMaskView past the lifetime of its
 *          parent view. All references returned by `encoding()` and
 *          `data()` borrow directly into the parent's CDR buffer.
 */
class BorrowedMaskView {
public:
    BorrowedMaskView() = delete;                                    ///< @brief Deleted: requires a valid handle.
    BorrowedMaskView(const BorrowedMaskView&) = default;            ///< @brief Trivial copy constructor.
    BorrowedMaskView& operator=(const BorrowedMaskView&) = delete;  ///< @brief Deleted: prevents storing past parent lifetime.
    BorrowedMaskView(BorrowedMaskView&&) = default;                 ///< @brief Trivial move constructor.
    BorrowedMaskView& operator=(BorrowedMaskView&&) = delete;       ///< @brief Deleted: prevents reassignment.

    /// @brief Wrap a borrowed child handle.
    /// @param h Non-null borrowed `edgefirst_msgs_mask_t*` owned by the parent view.
    explicit BorrowedMaskView(const edgefirst_msgs_mask_t* h) noexcept : handle_(h) {}

    /// @brief Mask height in pixels.
    /// @return The height value from the underlying handle.
    [[nodiscard]] std::uint32_t height()   const noexcept { return edgefirst_msgs_mask_get_height(handle_); }
    /// @brief Mask width in pixels.
    /// @return The width value from the underlying handle.
    [[nodiscard]] std::uint32_t width()    const noexcept { return edgefirst_msgs_mask_get_width(handle_); }
    /// @brief Raw byte length of the mask payload.
    /// @return The length value from the underlying handle.
    [[nodiscard]] std::uint32_t length()   const noexcept { return edgefirst_msgs_mask_get_length(handle_); }
    /// @brief Mask pixel encoding identifier (e.g. "mono8", "rle").
    /// @return A `std::string_view` borrowed from the parent CDR buffer.
    /// @warning Valid only while the parent view and its backing buffer
    ///          are alive.
    [[nodiscard]] std::string_view encoding() const noexcept { return edgefirst_msgs_mask_get_encoding(handle_); }
    /// @brief Raw mask payload bytes.
    /// @return A `span<const std::uint8_t>` borrowing into the parent CDR
    ///         buffer.
    /// @warning Valid only while the parent view and its backing buffer
    ///          are alive.
    [[nodiscard]] span<const std::uint8_t> data() const noexcept {
        std::size_t n = 0;
        auto* p = edgefirst_msgs_mask_get_data(handle_, &n);
        return {p, n};
    }
    /// @brief Whether the mask is constrained to a bounding box.
    /// @return `true` if the mask is stored as box-relative pixels.
    [[nodiscard]] bool boxed() const noexcept { return edgefirst_msgs_mask_get_boxed(handle_); }

private:
    const edgefirst_msgs_mask_t* handle_;
};


// ── Tensor family traits ────────────────────────────────────────────────────
// `Tensor` is the payload; `TensorStamped` and `CameraFrame` are
// byte-identical wrappers around it, so their traits differ only in the C
// symbols they name.

struct TensorTraits {
    using handle_type = edgefirst_msgs_tensor_t;
    static constexpr auto from_cdr = edgefirst_msgs_tensor_from_cdr;
    static constexpr auto free     = edgefirst_msgs_tensor_free;
    static constexpr std::string_view name = "edgefirst_msgs_tensor";
};

struct TensorStampedTraits {
    using handle_type = edgefirst_msgs_tensor_stamped_t;
    static constexpr auto from_cdr = edgefirst_msgs_tensor_stamped_from_cdr;
    static constexpr auto free     = edgefirst_msgs_tensor_stamped_free;
    static constexpr auto as_cdr   = edgefirst_msgs_tensor_stamped_get_cdr;
    static constexpr std::string_view name = "edgefirst_msgs_tensor_stamped";
};

struct CameraFrameTraits {
    using handle_type = edgefirst_msgs_camera_frame_t;
    static constexpr auto from_cdr = edgefirst_msgs_camera_frame_from_cdr;
    static constexpr auto free     = edgefirst_msgs_camera_frame_free;
    static constexpr auto as_cdr   = edgefirst_msgs_camera_frame_get_cdr;
    static constexpr std::string_view name = "edgefirst_msgs_camera_frame";
};

struct TensorBuilderTraits {
    using builder_type = edgefirst_msgs_tensor_builder_t;
    static constexpr auto new_fn = edgefirst_msgs_tensor_builder_new;
    static constexpr auto free_fn = edgefirst_msgs_tensor_builder_free;
    static constexpr auto build_fn = edgefirst_msgs_tensor_builder_build;
    static constexpr auto encode_into_fn = edgefirst_msgs_tensor_builder_encode_into;
    static constexpr std::string_view name = "edgefirst_msgs_tensor_builder";
    static constexpr std::string_view build_name = "edgefirst_msgs_tensor_builder_build";
    static constexpr std::string_view encode_into_name = "edgefirst_msgs_tensor_builder_encode_into";
};

struct TensorStampedBuilderTraits {
    using builder_type = edgefirst_msgs_tensor_stamped_builder_t;
    static constexpr auto new_fn = edgefirst_msgs_tensor_stamped_builder_new;
    static constexpr auto free_fn = edgefirst_msgs_tensor_stamped_builder_free;
    static constexpr auto build_fn = edgefirst_msgs_tensor_stamped_builder_build;
    static constexpr auto encode_into_fn = edgefirst_msgs_tensor_stamped_builder_encode_into;
    static constexpr std::string_view name = "edgefirst_msgs_tensor_stamped_builder";
    static constexpr std::string_view build_name = "edgefirst_msgs_tensor_stamped_builder_build";
    static constexpr std::string_view encode_into_name = "edgefirst_msgs_tensor_stamped_builder_encode_into";
};

struct CameraFrameBuilderTraits {
    using builder_type = edgefirst_msgs_camera_frame_builder_t;
    static constexpr auto new_fn = edgefirst_msgs_camera_frame_builder_new;
    static constexpr auto free_fn = edgefirst_msgs_camera_frame_builder_free;
    static constexpr auto build_fn = edgefirst_msgs_camera_frame_builder_build;
    static constexpr auto encode_into_fn = edgefirst_msgs_camera_frame_builder_encode_into;
    static constexpr std::string_view name = "edgefirst_msgs_camera_frame_builder";
    static constexpr std::string_view build_name = "edgefirst_msgs_camera_frame_builder_build";
    static constexpr std::string_view encode_into_name = "edgefirst_msgs_camera_frame_builder_encode_into";
};

} // namespace detail

// ============================================================================
// Concrete buffer-backed types
// ============================================================================

// ---------------------------------------------------------------------------
// std_msgs - Header
// ---------------------------------------------------------------------------


namespace std_msgs {
using ::edgefirst::schemas::builtin_interfaces::Time;
using ::edgefirst::schemas::Error;
using ::edgefirst::schemas::Released;
using ::edgefirst::schemas::span;
using ::edgefirst::schemas::expected;
using ::edgefirst::schemas::unexpected;

/**
 * @brief Non-owning, move-only view over a `std_msgs::Header` message.
 *
 * Constructed via `from_cdr(span)` over a caller-supplied CDR buffer. All
 * field accessors return values or non-owning references.
 *
 * @warning The caller's byte buffer passed to `from_cdr()` must outlive
 *          this view and every `std::string_view` returned by
 *          `frame_id()`. Using a borrowed reference after the buffer is
 *          freed is undefined behavior.
 *
 * @note Move-only. Copy construction and copy assignment are deleted to
 *       prevent double-free of the underlying C handle.
 *
 * @see Header for the owning counterpart.
 */
class HeaderView : public detail::ViewBase<HeaderView, detail::HeaderTraits> {
    using Base = detail::ViewBase<HeaderView, detail::HeaderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Header timestamp.
    /// @return A Time value assembled from the handle's stamp fields.
    [[nodiscard]] Time stamp() const noexcept {
        return {std_msgs_header_get_stamp_sec(handle()),
                std_msgs_header_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return std_msgs_header_get_frame_id(handle());
    }
};
} // namespace std_msgs


namespace std_msgs {
/**
 * @brief Owning, move-only `std_msgs::Header` instance.
 *
 * Holds both the CDR-encoded byte buffer (allocated by `encode()`) and a
 * view handle over that buffer. Move-only; the destructor frees the
 * encoded bytes via `edgefirst_schemas_bytes_free()` and releases the C handle.
 *
 * Use `encode()` to construct. Accessors forward to an internal view over
 * this instance's own buffer, so they are always valid as long as the
 * instance is alive.
 *
 * @see HeaderView for the non-owning counterpart over a caller-supplied
 *      buffer.
 */
class Header : public detail::OwnedBase<Header, detail::HeaderTraits> {
    using Base = detail::OwnedBase<Header, detail::HeaderTraits>;
    friend Base;
public:
    /// @brief Encode a fresh Header into a newly-allocated CDR buffer.
    /// @param stamp Message timestamp.
    /// @param frame_id Coordinate frame identifier (non-null UTF-8).
    /// @return A new Header instance on success, or an Error on allocator
    ///         failure or invalid UTF-8.
    [[nodiscard]] static expected<Header, Error>
    encode(Time stamp, std::string_view frame_id) noexcept {
        std_msgs_header_builder_t* b = std_msgs_header_builder_new();
        if (!b)
            return unexpected<Error>(Error::from_errno("std_msgs_header_builder_new"));
        std_msgs_header_builder_set_stamp(b, stamp.sec, stamp.nanosec);
        if (std_msgs_header_builder_set_frame_id(b, frame_id.data()) != 0) {
            std_msgs_header_builder_free(b);
            return unexpected<Error>(Error::from_errno("std_msgs_header_builder_set_frame_id"));
        }
        std::uint8_t* out = nullptr; std::size_t len = 0;
        if (std_msgs_header_builder_build(b, &out, &len) != 0) {
            std_msgs_header_builder_free(b);
            return unexpected<Error>(Error::from_errno("std_msgs_header_builder_build"));
        }
        std_msgs_header_builder_free(b);
        return make_(out, len);
    }
    /// @brief Header timestamp.
    /// @return A Time value assembled from the handle's stamp fields.
    [[nodiscard]] Time stamp() const noexcept {
        return {std_msgs_header_get_stamp_sec(handle()),
                std_msgs_header_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    /// @return A `std::string_view` borrowed from this Header's internal
    ///         CDR buffer. Valid for the lifetime of this instance.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return std_msgs_header_get_frame_id(handle());
    }
};
} // namespace std_msgs

// ---------------------------------------------------------------------------
// sensor_msgs - CompressedImage
// ---------------------------------------------------------------------------


namespace sensor_msgs {
/**
 * @brief Non-owning, move-only view over a `sensor_msgs::CompressedImage`.
 *
 * Wraps a caller-supplied CDR buffer produced by a compressed image
 * publisher (e.g. JPEG or PNG). Field accessors borrow into the buffer
 * without copying.
 *
 * @warning The caller's byte buffer passed to `from_cdr()` must outlive
 *          this view and every borrowed reference (`frame_id()`,
 *          `format()`, `data()`).
 * @note Move-only.
 * @see CompressedImage for the owning counterpart.
 */
class CompressedImageView
    : public detail::ViewBase<CompressedImageView, detail::CompressedImageTraits> {
    using Base = detail::ViewBase<CompressedImageView, detail::CompressedImageTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    /// @return The header stamp as a Time value.
    [[nodiscard]] Time stamp() const noexcept {
        return {sensor_msgs_compressed_image_get_stamp_sec(handle()),
                sensor_msgs_compressed_image_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return sensor_msgs_compressed_image_get_frame_id(handle());
    }
    /// @brief Compression format label (e.g. "jpeg", "png").
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view format() const noexcept {
        return sensor_msgs_compressed_image_get_format(handle());
    }
    /// @brief Compressed image payload.
    /// @return A `span<const std::uint8_t>` borrowed from the CDR buffer.
    /// @warning Invalidated when this view or its backing buffer is
    ///          destroyed.
    [[nodiscard]] span<const std::uint8_t> data() const noexcept {
        std::size_t n = 0;
        auto* p = sensor_msgs_compressed_image_get_data(handle(), &n);
        return {p, n};
    }
};
} // namespace sensor_msgs


namespace sensor_msgs {
/**
 * @brief Owning, move-only `sensor_msgs::CompressedImage` instance.
 *
 * Holds both the CDR-encoded byte buffer and a view handle over it.
 *
 * @see CompressedImageView for the non-owning counterpart.
 */
class CompressedImage
    : public detail::OwnedBase<CompressedImage, detail::CompressedImageTraits> {
    using Base = detail::OwnedBase<CompressedImage, detail::CompressedImageTraits>;
    friend Base;
public:
    /// @brief Encode a fresh CompressedImage into a newly-allocated CDR
    ///        buffer.
    /// @param stamp Message timestamp.
    /// @param frame_id Coordinate frame identifier (non-null UTF-8).
    /// @param format Compression format label (e.g. "jpeg", "png").
    /// @param data Compressed image bytes; copied into the encoded
    ///        buffer by the underlying C encoder.
    /// @return A new CompressedImage on success, or an Error on allocator
    ///         failure or invalid UTF-8.
    [[nodiscard]] static expected<CompressedImage, Error>
    encode(Time stamp, std::string_view frame_id, std::string_view format,
           span<const std::uint8_t> data) noexcept {
        sensor_msgs_compressed_image_builder_t* b = sensor_msgs_compressed_image_builder_new();
        if (!b)
            return unexpected<Error>(Error::from_errno("sensor_msgs_compressed_image_builder_new"));
        sensor_msgs_compressed_image_builder_set_stamp(b, stamp.sec, stamp.nanosec);
        if (sensor_msgs_compressed_image_builder_set_frame_id(b, frame_id.data()) != 0 ||
            sensor_msgs_compressed_image_builder_set_format(b, format.data()) != 0 ||
            sensor_msgs_compressed_image_builder_set_data(b, data.data(), data.size()) != 0) {
            sensor_msgs_compressed_image_builder_free(b);
            return unexpected<Error>(Error::from_errno("sensor_msgs_compressed_image_builder_set"));
        }
        std::uint8_t* out = nullptr; std::size_t len = 0;
        if (sensor_msgs_compressed_image_builder_build(b, &out, &len) != 0) {
            sensor_msgs_compressed_image_builder_free(b);
            return unexpected<Error>(Error::from_errno("sensor_msgs_compressed_image_builder_build"));
        }
        sensor_msgs_compressed_image_builder_free(b);
        return make_(out, len);
    }
    /// @brief Message timestamp.
    /// @return The header stamp as a Time value.
    [[nodiscard]] Time stamp() const noexcept {
        return {sensor_msgs_compressed_image_get_stamp_sec(handle()),
                sensor_msgs_compressed_image_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    /// @return A `std::string_view` borrowed from this instance's buffer.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return sensor_msgs_compressed_image_get_frame_id(handle());
    }
    /// @brief Compression format label.
    /// @return A `std::string_view` borrowed from this instance's buffer.
    [[nodiscard]] std::string_view format() const noexcept {
        return sensor_msgs_compressed_image_get_format(handle());
    }
    /// @brief Compressed image payload.
    /// @return A `span<const std::uint8_t>` borrowed from this instance's
    ///         buffer.
    [[nodiscard]] span<const std::uint8_t> data() const noexcept {
        std::size_t n = 0;
        auto* p = sensor_msgs_compressed_image_get_data(handle(), &n);
        return {p, n};
    }
};
} // namespace sensor_msgs

// ---------------------------------------------------------------------------
// sensor_msgs - Imu (view-only: no sensor_msgs_imu_encode in the C API)
// ---------------------------------------------------------------------------


namespace sensor_msgs {
/**
 * @brief Non-owning, move-only view over a `sensor_msgs::Imu` message.
 *
 * View-only: the C API does not provide `sensor_msgs_imu_encode`, so there is no
 * owning `Imu` counterpart.
 *
 * @warning The caller's CDR buffer passed to `from_cdr()` must outlive
 *          this view and every borrowed reference.
 * @note Move-only.
 */
class ImuView : public detail::ViewBase<ImuView, detail::ImuTraits> {
    using Base = detail::ViewBase<ImuView, detail::ImuTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    /// @return The header stamp as a Time value.
    [[nodiscard]] Time stamp() const noexcept {
        return {sensor_msgs_imu_get_stamp_sec(handle()), sensor_msgs_imu_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return sensor_msgs_imu_get_frame_id(handle());
    }
    /// @brief Orientation quaternion.
    /// @return A Quaternion value copied from the handle.
    [[nodiscard]] Quaternion orientation() const noexcept {
        Quaternion q;
        sensor_msgs_imu_get_orientation(handle(), &q.x, &q.y, &q.z, &q.w);
        return q;
    }
    /// @brief 3x3 orientation covariance matrix (row-major, 9 doubles).
    /// @return The covariance values copied into an owning
    ///         `std::array<double, 9>`.
    [[nodiscard]] std::array<double, 9> orientation_covariance() const noexcept {
        std::array<double, 9> cov{};
        sensor_msgs_imu_get_orientation_covariance(handle(), cov.data());
        return cov;
    }
    /// @brief Angular velocity (rad/s).
    /// @return A Vector3 value copied from the handle.
    [[nodiscard]] Vector3 angular_velocity() const noexcept {
        Vector3 v;
        sensor_msgs_imu_get_angular_velocity(handle(), &v.x, &v.y, &v.z);
        return v;
    }
    /// @brief 3x3 angular velocity covariance matrix (row-major).
    /// @return The covariance values copied into an owning
    ///         `std::array<double, 9>`.
    [[nodiscard]] std::array<double, 9> angular_velocity_covariance() const noexcept {
        std::array<double, 9> cov{};
        sensor_msgs_imu_get_angular_velocity_covariance(handle(), cov.data());
        return cov;
    }
    /// @brief Linear acceleration (m/s²).
    /// @return A Vector3 value copied from the handle.
    [[nodiscard]] Vector3 linear_acceleration() const noexcept {
        Vector3 v;
        sensor_msgs_imu_get_linear_acceleration(handle(), &v.x, &v.y, &v.z);
        return v;
    }
    /// @brief 3x3 linear acceleration covariance matrix (row-major).
    /// @return The covariance values copied into an owning
    ///         `std::array<double, 9>`.
    [[nodiscard]] std::array<double, 9> linear_acceleration_covariance() const noexcept {
        std::array<double, 9> cov{};
        sensor_msgs_imu_get_linear_acceleration_covariance(handle(), cov.data());
        return cov;
    }
};
} // namespace sensor_msgs

// ---------------------------------------------------------------------------
// sensor_msgs - NavSatFix (view-only: no sensor_msgs_nav_sat_fix_encode in the C API)
// ---------------------------------------------------------------------------


namespace sensor_msgs {
/**
 * @brief Non-owning, move-only view over a `sensor_msgs::NavSatFix`.
 *
 * View-only: the C API does not provide `sensor_msgs_nav_sat_fix_encode`.
 *
 * @warning Backing CDR buffer must outlive this view and any borrowed
 *          `frame_id()` string.
 * @note Move-only.
 */
class NavSatFixView : public detail::ViewBase<NavSatFixView, detail::NavSatFixTraits> {
    using Base = detail::ViewBase<NavSatFixView, detail::NavSatFixTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    /// @return The header stamp as a Time value.
    [[nodiscard]] Time stamp() const noexcept {
        return {sensor_msgs_nav_sat_fix_get_stamp_sec(handle()),
                sensor_msgs_nav_sat_fix_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return sensor_msgs_nav_sat_fix_get_frame_id(handle());
    }
    /// @brief Latitude in degrees (WGS84).
    /// @return Latitude value from the handle.
    [[nodiscard]] double latitude() const noexcept {
        return sensor_msgs_nav_sat_fix_get_latitude(handle());
    }
    /// @brief Longitude in degrees (WGS84).
    /// @return Longitude value from the handle.
    [[nodiscard]] double longitude() const noexcept {
        return sensor_msgs_nav_sat_fix_get_longitude(handle());
    }
    /// @brief Altitude in meters above the WGS84 ellipsoid.
    /// @return Altitude value from the handle.
    [[nodiscard]] double altitude() const noexcept {
        return sensor_msgs_nav_sat_fix_get_altitude(handle());
    }
};
} // namespace sensor_msgs

// ---------------------------------------------------------------------------
// sensor_msgs - CameraInfo (view-only: no sensor_msgs_camera_info_encode in the C API)
// ---------------------------------------------------------------------------


namespace sensor_msgs {
/**
 * @brief Non-owning, move-only view over a `sensor_msgs::CameraInfo`.
 *
 * Exposes intrinsic parameters and distortion model labels. View-only
 * (no encode function in the C API).
 *
 * @warning Backing CDR buffer must outlive this view and any borrowed
 *          string references.
 * @note Move-only.
 */
class CameraInfoView : public detail::ViewBase<CameraInfoView, detail::CameraInfoTraits> {
    using Base = detail::ViewBase<CameraInfoView, detail::CameraInfoTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    /// @return The header stamp as a Time value.
    [[nodiscard]] Time stamp() const noexcept {
        return {sensor_msgs_camera_info_get_stamp_sec(handle()),
                sensor_msgs_camera_info_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return sensor_msgs_camera_info_get_frame_id(handle());
    }
    /// @brief Image height in pixels.
    /// @return The height value from the handle.
    [[nodiscard]] std::uint32_t height() const noexcept {
        return sensor_msgs_camera_info_get_height(handle());
    }
    /// @brief Image width in pixels.
    /// @return The width value from the handle.
    [[nodiscard]] std::uint32_t width() const noexcept {
        return sensor_msgs_camera_info_get_width(handle());
    }
    /// @brief Distortion model name (e.g. "plumb_bob", "rational_polynomial").
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view distortion_model() const noexcept {
        return sensor_msgs_camera_info_get_distortion_model(handle());
    }
    /// @brief Horizontal binning factor (1 = unbinned).
    /// @return The binning_x value from the handle.
    [[nodiscard]] std::uint32_t binning_x() const noexcept {
        return sensor_msgs_camera_info_get_binning_x(handle());
    }
    /// @brief Vertical binning factor (1 = unbinned).
    /// @return The binning_y value from the handle.
    [[nodiscard]] std::uint32_t binning_y() const noexcept {
        return sensor_msgs_camera_info_get_binning_y(handle());
    }
};
} // namespace sensor_msgs

// ---------------------------------------------------------------------------
// geometry_msgs - TransformStamped
// ---------------------------------------------------------------------------


namespace geometry_msgs {
/**
 * @brief Non-owning, move-only view over a
 *        `geometry_msgs::TransformStamped`.
 *
 * Represents a rigid-body transform between two coordinate frames with a
 * timestamp. View-only (no encode function in the C API).
 *
 * @warning Backing CDR buffer must outlive this view and any borrowed
 *          string references.
 * @note Move-only.
 */
class TransformStampedView
    : public detail::ViewBase<TransformStampedView, detail::TransformStampedTraits> {
    using Base = detail::ViewBase<TransformStampedView, detail::TransformStampedTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    /// @return The header stamp as a Time value.
    [[nodiscard]] Time stamp() const noexcept {
        return {geometry_msgs_transform_stamped_get_stamp_sec(handle()),
                geometry_msgs_transform_stamped_get_stamp_nanosec(handle())};
    }
    /// @brief Parent coordinate frame identifier.
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return geometry_msgs_transform_stamped_get_frame_id(handle());
    }
    /// @brief Child coordinate frame identifier.
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view child_frame_id() const noexcept {
        return geometry_msgs_transform_stamped_get_child_frame_id(handle());
    }
};
} // namespace geometry_msgs

// ---------------------------------------------------------------------------
// geometry_msgs - TwistStamped
// ---------------------------------------------------------------------------


namespace geometry_msgs {
/**
 * @brief Non-owning, move-only view over a `geometry_msgs::TwistStamped`.
 *
 * @warning Backing CDR buffer must outlive this view.
 * @note Move-only.
 */
class TwistStampedView
    : public detail::ViewBase<TwistStampedView, detail::TwistStampedTraits> {
    using Base = detail::ViewBase<TwistStampedView, detail::TwistStampedTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    [[nodiscard]] Time stamp() const noexcept {
        return {geometry_msgs_twist_stamped_get_stamp_sec(handle()),
                geometry_msgs_twist_stamped_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return geometry_msgs_twist_stamped_get_frame_id(handle());
    }
};
} // namespace geometry_msgs

// ---------------------------------------------------------------------------
// geometry_msgs - AccelStamped
// ---------------------------------------------------------------------------


namespace geometry_msgs {
/**
 * @brief Non-owning, move-only view over a `geometry_msgs::AccelStamped`.
 *
 * @warning Backing CDR buffer must outlive this view.
 * @note Move-only.
 */
class AccelStampedView
    : public detail::ViewBase<AccelStampedView, detail::AccelStampedTraits> {
    using Base = detail::ViewBase<AccelStampedView, detail::AccelStampedTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    [[nodiscard]] Time stamp() const noexcept {
        return {geometry_msgs_accel_stamped_get_stamp_sec(handle()),
                geometry_msgs_accel_stamped_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return geometry_msgs_accel_stamped_get_frame_id(handle());
    }
};
} // namespace geometry_msgs

// ---------------------------------------------------------------------------
// geometry_msgs - PointStamped
// ---------------------------------------------------------------------------


namespace geometry_msgs {
/**
 * @brief Non-owning, move-only view over a `geometry_msgs::PointStamped`.
 *
 * @warning Backing CDR buffer must outlive this view.
 * @note Move-only.
 */
class PointStampedView
    : public detail::ViewBase<PointStampedView, detail::PointStampedTraits> {
    using Base = detail::ViewBase<PointStampedView, detail::PointStampedTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    [[nodiscard]] Time stamp() const noexcept {
        return {geometry_msgs_point_stamped_get_stamp_sec(handle()),
                geometry_msgs_point_stamped_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return geometry_msgs_point_stamped_get_frame_id(handle());
    }
};
} // namespace geometry_msgs

// ---------------------------------------------------------------------------
// geometry_msgs - InertiaStamped
// ---------------------------------------------------------------------------


namespace geometry_msgs {
/**
 * @brief Non-owning, move-only view over a `geometry_msgs::InertiaStamped`.
 *
 * @warning Backing CDR buffer must outlive this view.
 * @note Move-only.
 */
class InertiaStampedView
    : public detail::ViewBase<InertiaStampedView, detail::InertiaStampedTraits> {
    using Base = detail::ViewBase<InertiaStampedView, detail::InertiaStampedTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    [[nodiscard]] Time stamp() const noexcept {
        return {geometry_msgs_inertia_stamped_get_stamp_sec(handle()),
                geometry_msgs_inertia_stamped_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return geometry_msgs_inertia_stamped_get_frame_id(handle());
    }
};
} // namespace geometry_msgs

// ---------------------------------------------------------------------------
// geometry_msgs - Vector3Stamped
// ---------------------------------------------------------------------------


namespace geometry_msgs {
/**
 * @brief Non-owning, move-only view over a `geometry_msgs::Vector3Stamped`.
 *
 * @warning Backing CDR buffer must outlive this view.
 * @note Move-only.
 */
class Vector3StampedView
    : public detail::ViewBase<Vector3StampedView, detail::Vector3StampedTraits> {
    using Base = detail::ViewBase<Vector3StampedView, detail::Vector3StampedTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    [[nodiscard]] Time stamp() const noexcept {
        return {geometry_msgs_vector3_stamped_get_stamp_sec(handle()),
                geometry_msgs_vector3_stamped_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return geometry_msgs_vector3_stamped_get_frame_id(handle());
    }
};
} // namespace geometry_msgs

// ---------------------------------------------------------------------------
// geometry_msgs - PoseStamped
// ---------------------------------------------------------------------------


namespace geometry_msgs {
/**
 * @brief Non-owning, move-only view over a `geometry_msgs::PoseStamped`.
 *
 * @warning Backing CDR buffer must outlive this view.
 * @note Move-only.
 */
class PoseStampedView
    : public detail::ViewBase<PoseStampedView, detail::PoseStampedTraits> {
    using Base = detail::ViewBase<PoseStampedView, detail::PoseStampedTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    [[nodiscard]] Time stamp() const noexcept {
        return {geometry_msgs_pose_stamped_get_stamp_sec(handle()),
                geometry_msgs_pose_stamped_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return geometry_msgs_pose_stamped_get_frame_id(handle());
    }
};
} // namespace geometry_msgs

// ---------------------------------------------------------------------------
// geometry_msgs - QuaternionStamped
// ---------------------------------------------------------------------------


namespace geometry_msgs {
/**
 * @brief Non-owning, move-only view over a `geometry_msgs::QuaternionStamped`.
 *
 * @warning Backing CDR buffer must outlive this view.
 * @note Move-only.
 */
class QuaternionStampedView
    : public detail::ViewBase<QuaternionStampedView, detail::QuaternionStampedTraits> {
    using Base = detail::ViewBase<QuaternionStampedView, detail::QuaternionStampedTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    [[nodiscard]] Time stamp() const noexcept {
        return {geometry_msgs_quaternion_stamped_get_stamp_sec(handle()),
                geometry_msgs_quaternion_stamped_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return geometry_msgs_quaternion_stamped_get_frame_id(handle());
    }
};
} // namespace geometry_msgs

// ---------------------------------------------------------------------------
// geometry_msgs - WrenchStamped
// ---------------------------------------------------------------------------


namespace geometry_msgs {
/**
 * @brief Non-owning, move-only view over a `geometry_msgs::WrenchStamped`.
 *
 * @warning Backing CDR buffer must outlive this view.
 * @note Move-only.
 */
class WrenchStampedView
    : public detail::ViewBase<WrenchStampedView, detail::WrenchStampedTraits> {
    using Base = detail::ViewBase<WrenchStampedView, detail::WrenchStampedTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    [[nodiscard]] Time stamp() const noexcept {
        return {geometry_msgs_wrench_stamped_get_stamp_sec(handle()),
                geometry_msgs_wrench_stamped_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return geometry_msgs_wrench_stamped_get_frame_id(handle());
    }
};
} // namespace geometry_msgs

// ---------------------------------------------------------------------------
// geometry_msgs - PoseWithCovarianceStamped
// ---------------------------------------------------------------------------


namespace geometry_msgs {
/**
 * @brief Non-owning, move-only view over a `geometry_msgs::PoseWithCovarianceStamped`.
 *
 * @warning Backing CDR buffer must outlive this view.
 * @note Move-only.
 */
class PoseWithCovarianceStampedView
    : public detail::ViewBase<PoseWithCovarianceStampedView, detail::PoseWithCovarianceStampedTraits> {
    using Base = detail::ViewBase<PoseWithCovarianceStampedView, detail::PoseWithCovarianceStampedTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    [[nodiscard]] Time stamp() const noexcept {
        return {geometry_msgs_pose_with_covariance_stamped_get_stamp_sec(handle()),
                geometry_msgs_pose_with_covariance_stamped_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return geometry_msgs_pose_with_covariance_stamped_get_frame_id(handle());
    }
};
} // namespace geometry_msgs

// ---------------------------------------------------------------------------
// geometry_msgs - TwistWithCovarianceStamped
// ---------------------------------------------------------------------------


namespace geometry_msgs {
/**
 * @brief Non-owning, move-only view over a `geometry_msgs::TwistWithCovarianceStamped`.
 *
 * @warning Backing CDR buffer must outlive this view.
 * @note Move-only.
 */
class TwistWithCovarianceStampedView
    : public detail::ViewBase<TwistWithCovarianceStampedView, detail::TwistWithCovarianceStampedTraits> {
    using Base = detail::ViewBase<TwistWithCovarianceStampedView, detail::TwistWithCovarianceStampedTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    [[nodiscard]] Time stamp() const noexcept {
        return {geometry_msgs_twist_with_covariance_stamped_get_stamp_sec(handle()),
                geometry_msgs_twist_with_covariance_stamped_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return geometry_msgs_twist_with_covariance_stamped_get_frame_id(handle());
    }
};
} // namespace geometry_msgs

// ---------------------------------------------------------------------------
// geometry_msgs - AccelWithCovarianceStamped
// ---------------------------------------------------------------------------


namespace geometry_msgs {
/**
 * @brief Non-owning, move-only view over a `geometry_msgs::AccelWithCovarianceStamped`.
 *
 * @warning Backing CDR buffer must outlive this view.
 * @note Move-only.
 */
class AccelWithCovarianceStampedView
    : public detail::ViewBase<AccelWithCovarianceStampedView, detail::AccelWithCovarianceStampedTraits> {
    using Base = detail::ViewBase<AccelWithCovarianceStampedView, detail::AccelWithCovarianceStampedTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    [[nodiscard]] Time stamp() const noexcept {
        return {geometry_msgs_accel_with_covariance_stamped_get_stamp_sec(handle()),
                geometry_msgs_accel_with_covariance_stamped_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return geometry_msgs_accel_with_covariance_stamped_get_frame_id(handle());
    }
};
} // namespace geometry_msgs

// ---------------------------------------------------------------------------
// geometry_msgs - Polygon
// ---------------------------------------------------------------------------


namespace geometry_msgs {
/**
 * @brief Non-owning, move-only view over a `geometry_msgs::Polygon`.
 *
 * @warning Backing CDR buffer must outlive this view.
 * @note Move-only.
 */
class PolygonView
    : public detail::ViewBase<PolygonView, detail::PolygonTraits> {
    using Base = detail::ViewBase<PolygonView, detail::PolygonTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Number of points in the polygon.
    [[nodiscard]] std::size_t size() const noexcept {
        return geometry_msgs_polygon_get_len(handle());
    }

    /// @brief Get a point by index.
    /// @return The point on success, or an Error if index is out of range.
    [[nodiscard]] expected<Point32, Error> point(std::size_t index) const noexcept {
        Point32 p;
        if (geometry_msgs_polygon_get_point(handle(), index, &p.x, &p.y, &p.z) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_polygon_get_point"));
        return p;
    }
};
} // namespace geometry_msgs

// ---------------------------------------------------------------------------
// geometry_msgs - PolygonStamped
// ---------------------------------------------------------------------------


namespace geometry_msgs {
/**
 * @brief Non-owning, move-only view over a `geometry_msgs::PolygonStamped`.
 *
 * @warning Backing CDR buffer must outlive this view.
 * @note Move-only.
 */
class PolygonStampedView
    : public detail::ViewBase<PolygonStampedView, detail::PolygonStampedTraits> {
    using Base = detail::ViewBase<PolygonStampedView, detail::PolygonStampedTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    [[nodiscard]] Time stamp() const noexcept {
        return {geometry_msgs_polygon_stamped_get_stamp_sec(handle()),
                geometry_msgs_polygon_stamped_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return geometry_msgs_polygon_stamped_get_frame_id(handle());
    }
    /// @brief Number of points in the polygon.
    [[nodiscard]] std::size_t size() const noexcept {
        return geometry_msgs_polygon_stamped_get_len(handle());
    }

    /// @brief Get a point by index.
    /// @return The point on success, or an Error if index is out of range.
    [[nodiscard]] expected<Point32, Error> point(std::size_t index) const noexcept {
        Point32 p;
        if (geometry_msgs_polygon_stamped_get_point(handle(), index, &p.x, &p.y, &p.z) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_polygon_stamped_get_point"));
        return p;
    }
};
} // namespace geometry_msgs

// ---------------------------------------------------------------------------
// geometry_msgs - PoseArray
// ---------------------------------------------------------------------------


namespace geometry_msgs {
/**
 * @brief Non-owning, move-only view over a `geometry_msgs::PoseArray`.
 *
 * @warning Backing CDR buffer must outlive this view.
 * @note Move-only.
 */
class PoseArrayView
    : public detail::ViewBase<PoseArrayView, detail::PoseArrayTraits> {
    using Base = detail::ViewBase<PoseArrayView, detail::PoseArrayTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    [[nodiscard]] Time stamp() const noexcept {
        return {geometry_msgs_pose_array_get_stamp_sec(handle()),
                geometry_msgs_pose_array_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return geometry_msgs_pose_array_get_frame_id(handle());
    }
    /// @brief Number of poses in the array.
    [[nodiscard]] std::size_t size() const noexcept {
        return geometry_msgs_pose_array_get_len(handle());
    }

    /// @brief Get a pose by index.
    /// @return The pose on success, or an Error if index is out of range.
    [[nodiscard]] expected<Pose, Error> pose(std::size_t index) const noexcept {
        Pose p;
        if (geometry_msgs_pose_array_get_pose(handle(), index,
                                    &p.px, &p.py, &p.pz,
                                    &p.ox, &p.oy, &p.oz, &p.ow) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_pose_array_get_pose"));
        return p;
    }
};
} // namespace geometry_msgs

// ---------------------------------------------------------------------------
// geometry / odometry / mavros builders

/// @brief Fluent builder for `AccelStamped` messages.

namespace geometry_msgs {
class AccelStampedBuilder
    : public detail::BuilderBase<AccelStampedBuilder, detail::AccelStampedBuilderTraits> {
    using Base = detail::BuilderBase<AccelStampedBuilder, detail::AccelStampedBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    AccelStampedBuilder& stamp(Time t) noexcept {
        geometry_msgs_accel_stamped_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (geometry_msgs_accel_stamped_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_accel_stamped_builder_set_frame_id"));
        return {};
    }

    AccelStampedBuilder& linear_acceleration(double x, double y, double z) noexcept {
        geometry_msgs_accel_stamped_builder_set_linear_acceleration(ptr(), x, y, z); return *this;
    }
    AccelStampedBuilder& angular_acceleration(double x, double y, double z) noexcept {
        geometry_msgs_accel_stamped_builder_set_angular_acceleration(ptr(), x, y, z); return *this;
    }
};
} // namespace geometry_msgs

/// @brief Fluent builder for `TwistStamped` messages.

namespace geometry_msgs {
class TwistStampedBuilder
    : public detail::BuilderBase<TwistStampedBuilder, detail::TwistStampedBuilderTraits> {
    using Base = detail::BuilderBase<TwistStampedBuilder, detail::TwistStampedBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    TwistStampedBuilder& stamp(Time t) noexcept {
        geometry_msgs_twist_stamped_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (geometry_msgs_twist_stamped_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_twist_stamped_builder_set_frame_id"));
        return {};
    }

    TwistStampedBuilder& linear(double x, double y, double z) noexcept {
        geometry_msgs_twist_stamped_builder_set_linear(ptr(), x, y, z); return *this;
    }
    TwistStampedBuilder& angular(double x, double y, double z) noexcept {
        geometry_msgs_twist_stamped_builder_set_angular(ptr(), x, y, z); return *this;
    }
};
} // namespace geometry_msgs

/// @brief Fluent builder for `PointStamped` messages.

namespace geometry_msgs {
class PointStampedBuilder
    : public detail::BuilderBase<PointStampedBuilder, detail::PointStampedBuilderTraits> {
    using Base = detail::BuilderBase<PointStampedBuilder, detail::PointStampedBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    PointStampedBuilder& stamp(Time t) noexcept {
        geometry_msgs_point_stamped_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (geometry_msgs_point_stamped_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_point_stamped_builder_set_frame_id"));
        return {};
    }

    PointStampedBuilder& point(double x, double y, double z) noexcept {
        geometry_msgs_point_stamped_builder_set_point(ptr(), x, y, z); return *this;
    }
};
} // namespace geometry_msgs

/// @brief Fluent builder for `Vector3Stamped` messages.

namespace geometry_msgs {
class Vector3StampedBuilder
    : public detail::BuilderBase<Vector3StampedBuilder, detail::Vector3StampedBuilderTraits> {
    using Base = detail::BuilderBase<Vector3StampedBuilder, detail::Vector3StampedBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    Vector3StampedBuilder& stamp(Time t) noexcept {
        geometry_msgs_vector3_stamped_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (geometry_msgs_vector3_stamped_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_vector3_stamped_builder_set_frame_id"));
        return {};
    }

    Vector3StampedBuilder& vector(double x, double y, double z) noexcept {
        geometry_msgs_vector3_stamped_builder_set_vector(ptr(), x, y, z); return *this;
    }
};
} // namespace geometry_msgs

/// @brief Fluent builder for `QuaternionStamped` messages.

namespace geometry_msgs {
class QuaternionStampedBuilder
    : public detail::BuilderBase<QuaternionStampedBuilder, detail::QuaternionStampedBuilderTraits> {
    using Base = detail::BuilderBase<QuaternionStampedBuilder, detail::QuaternionStampedBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    QuaternionStampedBuilder& stamp(Time t) noexcept {
        geometry_msgs_quaternion_stamped_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (geometry_msgs_quaternion_stamped_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_quaternion_stamped_builder_set_frame_id"));
        return {};
    }

    QuaternionStampedBuilder& quaternion(double x, double y, double z, double w) noexcept {
        geometry_msgs_quaternion_stamped_builder_set_quaternion(ptr(), x, y, z, w); return *this;
    }
};
} // namespace geometry_msgs

/// @brief Fluent builder for `PoseStamped` messages.

namespace geometry_msgs {
class PoseStampedBuilder
    : public detail::BuilderBase<PoseStampedBuilder, detail::PoseStampedBuilderTraits> {
    using Base = detail::BuilderBase<PoseStampedBuilder, detail::PoseStampedBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    PoseStampedBuilder& stamp(Time t) noexcept {
        geometry_msgs_pose_stamped_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (geometry_msgs_pose_stamped_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_pose_stamped_builder_set_frame_id"));
        return {};
    }

    PoseStampedBuilder& position(double x, double y, double z) noexcept {
        geometry_msgs_pose_stamped_builder_set_position(ptr(), x, y, z); return *this;
    }
    PoseStampedBuilder& orientation(double x, double y, double z, double w) noexcept {
        geometry_msgs_pose_stamped_builder_set_orientation(ptr(), x, y, z, w); return *this;
    }
};
} // namespace geometry_msgs

/// @brief Fluent builder for `WrenchStamped` messages.

namespace geometry_msgs {
class WrenchStampedBuilder
    : public detail::BuilderBase<WrenchStampedBuilder, detail::WrenchStampedBuilderTraits> {
    using Base = detail::BuilderBase<WrenchStampedBuilder, detail::WrenchStampedBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    WrenchStampedBuilder& stamp(Time t) noexcept {
        geometry_msgs_wrench_stamped_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (geometry_msgs_wrench_stamped_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_wrench_stamped_builder_set_frame_id"));
        return {};
    }

    WrenchStampedBuilder& force(double x, double y, double z) noexcept {
        geometry_msgs_wrench_stamped_builder_set_force(ptr(), x, y, z); return *this;
    }
    WrenchStampedBuilder& torque(double x, double y, double z) noexcept {
        geometry_msgs_wrench_stamped_builder_set_torque(ptr(), x, y, z); return *this;
    }
};
} // namespace geometry_msgs

/// @brief Fluent builder for `InertiaStamped` messages.

namespace geometry_msgs {
class InertiaStampedBuilder
    : public detail::BuilderBase<InertiaStampedBuilder, detail::InertiaStampedBuilderTraits> {
    using Base = detail::BuilderBase<InertiaStampedBuilder, detail::InertiaStampedBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    InertiaStampedBuilder& stamp(Time t) noexcept {
        geometry_msgs_inertia_stamped_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (geometry_msgs_inertia_stamped_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_inertia_stamped_builder_set_frame_id"));
        return {};
    }

    InertiaStampedBuilder& mass(double v) noexcept {
        geometry_msgs_inertia_stamped_builder_set_mass(ptr(), v); return *this;
    }
    InertiaStampedBuilder& com(double x, double y, double z) noexcept {
        geometry_msgs_inertia_stamped_builder_set_com(ptr(), x, y, z); return *this;
    }
    InertiaStampedBuilder& inertia_tensor(double ixx, double ixy, double ixz,
                                          double iyy, double iyz, double izz) noexcept {
        geometry_msgs_inertia_stamped_builder_set_inertia_tensor(ptr(), ixx, ixy, ixz, iyy, iyz, izz);
        return *this;
    }
};
} // namespace geometry_msgs

/// @brief Fluent builder for `TransformStamped` messages.

namespace geometry_msgs {
class TransformStampedBuilder
    : public detail::BuilderBase<TransformStampedBuilder, detail::TransformStampedBuilderTraits> {
    using Base = detail::BuilderBase<TransformStampedBuilder, detail::TransformStampedBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    TransformStampedBuilder& stamp(Time t) noexcept {
        geometry_msgs_transform_stamped_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (geometry_msgs_transform_stamped_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_transform_stamped_builder_set_frame_id"));
        return {};
    }

    [[nodiscard]] expected<void, Error> child_frame_id(const char* s) noexcept {
        if (geometry_msgs_transform_stamped_builder_set_child_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_transform_stamped_builder_set_child_frame_id"));
        return {};
    }
    TransformStampedBuilder& translation(double x, double y, double z) noexcept {
        geometry_msgs_transform_stamped_builder_set_translation(ptr(), x, y, z); return *this;
    }
    TransformStampedBuilder& rotation(double x, double y, double z, double w) noexcept {
        geometry_msgs_transform_stamped_builder_set_rotation(ptr(), x, y, z, w); return *this;
    }
};
} // namespace geometry_msgs

/// @brief Fluent builder for `PoseWithCovarianceStamped` messages.

namespace geometry_msgs {
class PoseWithCovarianceStampedBuilder
    : public detail::BuilderBase<PoseWithCovarianceStampedBuilder, detail::PoseWithCovarianceStampedBuilderTraits> {
    using Base = detail::BuilderBase<PoseWithCovarianceStampedBuilder, detail::PoseWithCovarianceStampedBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    PoseWithCovarianceStampedBuilder& stamp(Time t) noexcept {
        geometry_msgs_pose_with_covariance_stamped_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (geometry_msgs_pose_with_covariance_stamped_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_pose_with_covariance_stamped_builder_set_frame_id"));
        return {};
    }

    PoseWithCovarianceStampedBuilder& position(double x, double y, double z) noexcept {
        geometry_msgs_pose_with_covariance_stamped_builder_set_position(ptr(), x, y, z); return *this;
    }
    PoseWithCovarianceStampedBuilder& orientation(double x, double y, double z, double w) noexcept {
        geometry_msgs_pose_with_covariance_stamped_builder_set_orientation(ptr(), x, y, z, w); return *this;
    }
    [[nodiscard]] expected<void, Error> covariance(span<const double> cov) noexcept {
        if (cov.size() < 36)
            return unexpected<Error>({EINVAL, "geometry_msgs_pose_with_covariance_stamped_builder_set_covariance"});
        if (geometry_msgs_pose_with_covariance_stamped_builder_set_covariance(ptr(), cov.data()) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_pose_with_covariance_stamped_builder_set_covariance"));
        return {};
    }
};
} // namespace geometry_msgs

/// @brief Fluent builder for `TwistWithCovarianceStamped` messages.

namespace geometry_msgs {
class TwistWithCovarianceStampedBuilder
    : public detail::BuilderBase<TwistWithCovarianceStampedBuilder, detail::TwistWithCovarianceStampedBuilderTraits> {
    using Base = detail::BuilderBase<TwistWithCovarianceStampedBuilder, detail::TwistWithCovarianceStampedBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    TwistWithCovarianceStampedBuilder& stamp(Time t) noexcept {
        geometry_msgs_twist_with_covariance_stamped_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (geometry_msgs_twist_with_covariance_stamped_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_twist_with_covariance_stamped_builder_set_frame_id"));
        return {};
    }

    TwistWithCovarianceStampedBuilder& linear(double x, double y, double z) noexcept {
        geometry_msgs_twist_with_covariance_stamped_builder_set_linear(ptr(), x, y, z); return *this;
    }
    TwistWithCovarianceStampedBuilder& angular(double x, double y, double z) noexcept {
        geometry_msgs_twist_with_covariance_stamped_builder_set_angular(ptr(), x, y, z); return *this;
    }
    [[nodiscard]] expected<void, Error> covariance(span<const double> cov) noexcept {
        if (cov.size() < 36)
            return unexpected<Error>({EINVAL, "geometry_msgs_twist_with_covariance_stamped_builder_set_covariance"});
        if (geometry_msgs_twist_with_covariance_stamped_builder_set_covariance(ptr(), cov.data()) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_twist_with_covariance_stamped_builder_set_covariance"));
        return {};
    }
};
} // namespace geometry_msgs

/// @brief Fluent builder for `AccelWithCovarianceStamped` messages.

namespace geometry_msgs {
class AccelWithCovarianceStampedBuilder
    : public detail::BuilderBase<AccelWithCovarianceStampedBuilder, detail::AccelWithCovarianceStampedBuilderTraits> {
    using Base = detail::BuilderBase<AccelWithCovarianceStampedBuilder, detail::AccelWithCovarianceStampedBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    AccelWithCovarianceStampedBuilder& stamp(Time t) noexcept {
        geometry_msgs_accel_with_covariance_stamped_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (geometry_msgs_accel_with_covariance_stamped_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_accel_with_covariance_stamped_builder_set_frame_id"));
        return {};
    }

    AccelWithCovarianceStampedBuilder& linear_acceleration(double x, double y, double z) noexcept {
        geometry_msgs_accel_with_covariance_stamped_builder_set_linear_acceleration(ptr(), x, y, z); return *this;
    }
    AccelWithCovarianceStampedBuilder& angular_acceleration(double x, double y, double z) noexcept {
        geometry_msgs_accel_with_covariance_stamped_builder_set_angular_acceleration(ptr(), x, y, z); return *this;
    }
    [[nodiscard]] expected<void, Error> covariance(span<const double> cov) noexcept {
        if (cov.size() < 36)
            return unexpected<Error>({EINVAL, "geometry_msgs_accel_with_covariance_stamped_builder_set_covariance"});
        if (geometry_msgs_accel_with_covariance_stamped_builder_set_covariance(ptr(), cov.data()) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_accel_with_covariance_stamped_builder_set_covariance"));
        return {};
    }
};
} // namespace geometry_msgs

/// @brief Fluent builder for `Polygon` messages.

namespace geometry_msgs {
class PolygonBuilder
    : public detail::BuilderBase<PolygonBuilder, detail::PolygonBuilderTraits> {
    using Base = detail::BuilderBase<PolygonBuilder, detail::PolygonBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    /// @brief Set polygon vertices from packed Point32 values.
    /// @param pts Point count; `pts[i].x/y/z` are borrowed until build/encode_into.
    [[nodiscard]] expected<void, Error> points(span<const Point32> pts) noexcept {
        const float* xyz = pts.empty() ? nullptr : &pts[0].x;
        if (geometry_msgs_polygon_builder_set_points(ptr(), xyz, pts.size()) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_polygon_builder_set_points"));
        return {};
    }
};
} // namespace geometry_msgs

/// @brief Fluent builder for `PolygonStamped` messages.

namespace geometry_msgs {
class PolygonStampedBuilder
    : public detail::BuilderBase<PolygonStampedBuilder, detail::PolygonStampedBuilderTraits> {
    using Base = detail::BuilderBase<PolygonStampedBuilder, detail::PolygonStampedBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    PolygonStampedBuilder& stamp(Time t) noexcept {
        geometry_msgs_polygon_stamped_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (geometry_msgs_polygon_stamped_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_polygon_stamped_builder_set_frame_id"));
        return {};
    }

    /// @brief Set polygon vertices from packed Point32 values.
    /// @param pts Point count; `pts[i].x/y/z` are borrowed until build/encode_into.
    [[nodiscard]] expected<void, Error> points(span<const Point32> pts) noexcept {
        const float* xyz = pts.empty() ? nullptr : &pts[0].x;
        if (geometry_msgs_polygon_stamped_builder_set_points(ptr(), xyz, pts.size()) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_polygon_stamped_builder_set_points"));
        return {};
    }
};
} // namespace geometry_msgs

/// @brief Fluent builder for `PoseArray` messages.

namespace geometry_msgs {
class PoseArrayBuilder
    : public detail::BuilderBase<PoseArrayBuilder, detail::PoseArrayBuilderTraits> {
    using Base = detail::BuilderBase<PoseArrayBuilder, detail::PoseArrayBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    PoseArrayBuilder& stamp(Time t) noexcept {
        geometry_msgs_pose_array_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (geometry_msgs_pose_array_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_pose_array_builder_set_frame_id"));
        return {};
    }

    /// @brief Set the pose sequence.
    /// @param p Pose count; `p[i].px` through `p[i].ow` are borrowed until
    ///        build/encode_into.
    [[nodiscard]] expected<void, Error> poses(span<const Pose> p) noexcept {
        const double* data = p.empty() ? nullptr : &p[0].px;
        if (geometry_msgs_pose_array_builder_set_poses(ptr(), data, p.size()) != 0)
            return unexpected<Error>(Error::from_errno("geometry_msgs_pose_array_builder_set_poses"));
        return {};
    }
};
} // namespace geometry_msgs

/// @brief Fluent builder for `Odometry` messages.

namespace nav_msgs {
class OdometryBuilder
    : public detail::BuilderBase<OdometryBuilder, detail::OdometryBuilderTraits> {
    using Base = detail::BuilderBase<OdometryBuilder, detail::OdometryBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    OdometryBuilder& stamp(Time t) noexcept {
        nav_msgs_odometry_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (nav_msgs_odometry_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("nav_msgs_odometry_builder_set_frame_id"));
        return {};
    }

    [[nodiscard]] expected<void, Error> child_frame_id(const char* s) noexcept {
        if (nav_msgs_odometry_builder_set_child_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("nav_msgs_odometry_builder_set_child_frame_id"));
        return {};
    }
    OdometryBuilder& pose(const Pose& p) noexcept {
        nav_msgs_odometry_builder_set_pose(ptr(), p.px, p.py, p.pz, p.ox, p.oy, p.oz, p.ow);
        return *this;
    }
    [[nodiscard]] expected<void, Error> pose_covariance(span<const double> cov) noexcept {
        if (cov.size() < 36)
            return unexpected<Error>({EINVAL, "nav_msgs_odometry_builder_set_pose_covariance"});
        if (nav_msgs_odometry_builder_set_pose_covariance(ptr(), cov.data()) != 0)
            return unexpected<Error>(Error::from_errno("nav_msgs_odometry_builder_set_pose_covariance"));
        return {};
    }
    OdometryBuilder& twist(double lx, double ly, double lz, double ax, double ay, double az) noexcept {
        nav_msgs_odometry_builder_set_twist(ptr(), lx, ly, lz, ax, ay, az);
        return *this;
    }
    [[nodiscard]] expected<void, Error> twist_covariance(span<const double> cov) noexcept {
        if (cov.size() < 36)
            return unexpected<Error>({EINVAL, "nav_msgs_odometry_builder_set_twist_covariance"});
        if (nav_msgs_odometry_builder_set_twist_covariance(ptr(), cov.data()) != 0)
            return unexpected<Error>(Error::from_errno("nav_msgs_odometry_builder_set_twist_covariance"));
        return {};
    }
};
} // namespace nav_msgs

/// @brief Fluent builder for `MavrosAltitude` messages.

namespace mavros_msgs {
using ::edgefirst::schemas::builtin_interfaces::Time;
using ::edgefirst::schemas::Error;
using ::edgefirst::schemas::Released;
using ::edgefirst::schemas::span;
using ::edgefirst::schemas::expected;
using ::edgefirst::schemas::unexpected;

class AltitudeBuilder
    : public detail::BuilderBase<AltitudeBuilder, detail::MavrosAltitudeBuilderTraits> {
    using Base = detail::BuilderBase<AltitudeBuilder, detail::MavrosAltitudeBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    AltitudeBuilder& stamp(Time t) noexcept {
        mavros_msgs_altitude_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (mavros_msgs_altitude_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("mavros_msgs_altitude_builder_set_frame_id"));
        return {};
    }

    AltitudeBuilder& monotonic(float v) noexcept {
        mavros_msgs_altitude_builder_set_monotonic(ptr(), v); return *this;
    }
    AltitudeBuilder& amsl(float v) noexcept {
        mavros_msgs_altitude_builder_set_amsl(ptr(), v); return *this;
    }
    AltitudeBuilder& local(float v) noexcept {
        mavros_msgs_altitude_builder_set_local(ptr(), v); return *this;
    }
    AltitudeBuilder& relative(float v) noexcept {
        mavros_msgs_altitude_builder_set_relative(ptr(), v); return *this;
    }
    AltitudeBuilder& terrain(float v) noexcept {
        mavros_msgs_altitude_builder_set_terrain(ptr(), v); return *this;
    }
    AltitudeBuilder& bottom_clearance(float v) noexcept {
        mavros_msgs_altitude_builder_set_bottom_clearance(ptr(), v); return *this;
    }
};
} // namespace mavros_msgs

/// @brief Fluent builder for `MavrosVfrHud` messages.

namespace mavros_msgs {
class VfrHudBuilder
    : public detail::BuilderBase<VfrHudBuilder, detail::MavrosVfrHudBuilderTraits> {
    using Base = detail::BuilderBase<VfrHudBuilder, detail::MavrosVfrHudBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    VfrHudBuilder& stamp(Time t) noexcept {
        mavros_msgs_vfrhud_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (mavros_msgs_vfrhud_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("mavros_msgs_vfrhud_builder_set_frame_id"));
        return {};
    }

    VfrHudBuilder& airspeed(float v) noexcept {
        mavros_msgs_vfrhud_builder_set_airspeed(ptr(), v); return *this;
    }
    VfrHudBuilder& groundspeed(float v) noexcept {
        mavros_msgs_vfrhud_builder_set_groundspeed(ptr(), v); return *this;
    }
    VfrHudBuilder& heading(std::int16_t v) noexcept {
        mavros_msgs_vfrhud_builder_set_heading(ptr(), v); return *this;
    }
    VfrHudBuilder& throttle(float v) noexcept {
        mavros_msgs_vfrhud_builder_set_throttle(ptr(), v); return *this;
    }
    VfrHudBuilder& altitude(float v) noexcept {
        mavros_msgs_vfrhud_builder_set_altitude(ptr(), v); return *this;
    }
    VfrHudBuilder& climb(float v) noexcept {
        mavros_msgs_vfrhud_builder_set_climb(ptr(), v); return *this;
    }
};
} // namespace mavros_msgs

/// @brief Fluent builder for `MavrosEstimatorStatus` messages.

namespace mavros_msgs {
class EstimatorStatusBuilder
    : public detail::BuilderBase<EstimatorStatusBuilder, detail::MavrosEstimatorStatusBuilderTraits> {
    using Base = detail::BuilderBase<EstimatorStatusBuilder, detail::MavrosEstimatorStatusBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    EstimatorStatusBuilder& stamp(Time t) noexcept {
        mavros_msgs_estimator_status_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (mavros_msgs_estimator_status_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("mavros_msgs_estimator_status_builder_set_frame_id"));
        return {};
    }

    EstimatorStatusBuilder& attitude_status_flag(bool v) noexcept {
        mavros_msgs_estimator_status_builder_set_attitude_status_flag(ptr(), v); return *this;
    }
    EstimatorStatusBuilder& velocity_horiz_status_flag(bool v) noexcept {
        mavros_msgs_estimator_status_builder_set_velocity_horiz_status_flag(ptr(), v); return *this;
    }
    EstimatorStatusBuilder& velocity_vert_status_flag(bool v) noexcept {
        mavros_msgs_estimator_status_builder_set_velocity_vert_status_flag(ptr(), v); return *this;
    }
    EstimatorStatusBuilder& pos_horiz_rel_status_flag(bool v) noexcept {
        mavros_msgs_estimator_status_builder_set_pos_horiz_rel_status_flag(ptr(), v); return *this;
    }
    EstimatorStatusBuilder& pos_horiz_abs_status_flag(bool v) noexcept {
        mavros_msgs_estimator_status_builder_set_pos_horiz_abs_status_flag(ptr(), v); return *this;
    }
    EstimatorStatusBuilder& pos_vert_abs_status_flag(bool v) noexcept {
        mavros_msgs_estimator_status_builder_set_pos_vert_abs_status_flag(ptr(), v); return *this;
    }
    EstimatorStatusBuilder& pos_vert_agl_status_flag(bool v) noexcept {
        mavros_msgs_estimator_status_builder_set_pos_vert_agl_status_flag(ptr(), v); return *this;
    }
    EstimatorStatusBuilder& const_pos_mode_status_flag(bool v) noexcept {
        mavros_msgs_estimator_status_builder_set_const_pos_mode_status_flag(ptr(), v); return *this;
    }
    EstimatorStatusBuilder& pred_pos_horiz_rel_status_flag(bool v) noexcept {
        mavros_msgs_estimator_status_builder_set_pred_pos_horiz_rel_status_flag(ptr(), v); return *this;
    }
    EstimatorStatusBuilder& pred_pos_horiz_abs_status_flag(bool v) noexcept {
        mavros_msgs_estimator_status_builder_set_pred_pos_horiz_abs_status_flag(ptr(), v); return *this;
    }
    EstimatorStatusBuilder& gps_glitch_status_flag(bool v) noexcept {
        mavros_msgs_estimator_status_builder_set_gps_glitch_status_flag(ptr(), v); return *this;
    }
    EstimatorStatusBuilder& accel_error_status_flag(bool v) noexcept {
        mavros_msgs_estimator_status_builder_set_accel_error_status_flag(ptr(), v); return *this;
    }
};
} // namespace mavros_msgs

/// @brief Fluent builder for `MavrosExtendedState` messages.

namespace mavros_msgs {
class ExtendedStateBuilder
    : public detail::BuilderBase<ExtendedStateBuilder, detail::MavrosExtendedStateBuilderTraits> {
    using Base = detail::BuilderBase<ExtendedStateBuilder, detail::MavrosExtendedStateBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    ExtendedStateBuilder& stamp(Time t) noexcept {
        mavros_msgs_extended_state_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (mavros_msgs_extended_state_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("mavros_msgs_extended_state_builder_set_frame_id"));
        return {};
    }

    ExtendedStateBuilder& vtol_state(std::uint8_t v) noexcept {
        mavros_msgs_extended_state_builder_set_vtol_state(ptr(), v); return *this;
    }
    ExtendedStateBuilder& landed_state(std::uint8_t v) noexcept {
        mavros_msgs_extended_state_builder_set_landed_state(ptr(), v); return *this;
    }
};
} // namespace mavros_msgs

/// @brief Fluent builder for `MavrosSysStatus` messages.

namespace mavros_msgs {
class SysStatusBuilder
    : public detail::BuilderBase<SysStatusBuilder, detail::MavrosSysStatusBuilderTraits> {
    using Base = detail::BuilderBase<SysStatusBuilder, detail::MavrosSysStatusBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    SysStatusBuilder& stamp(Time t) noexcept {
        mavros_msgs_sys_status_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (mavros_msgs_sys_status_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("mavros_msgs_sys_status_builder_set_frame_id"));
        return {};
    }

    SysStatusBuilder& sensors_present(std::uint32_t v) noexcept {
        mavros_msgs_sys_status_builder_set_sensors_present(ptr(), v); return *this;
    }
    SysStatusBuilder& sensors_enabled(std::uint32_t v) noexcept {
        mavros_msgs_sys_status_builder_set_sensors_enabled(ptr(), v); return *this;
    }
    SysStatusBuilder& sensors_health(std::uint32_t v) noexcept {
        mavros_msgs_sys_status_builder_set_sensors_health(ptr(), v); return *this;
    }
    SysStatusBuilder& load(std::uint16_t v) noexcept {
        mavros_msgs_sys_status_builder_set_load(ptr(), v); return *this;
    }
    SysStatusBuilder& voltage_battery(std::uint16_t v) noexcept {
        mavros_msgs_sys_status_builder_set_voltage_battery(ptr(), v); return *this;
    }
    SysStatusBuilder& current_battery(std::int16_t v) noexcept {
        mavros_msgs_sys_status_builder_set_current_battery(ptr(), v); return *this;
    }
    SysStatusBuilder& battery_remaining(std::int8_t v) noexcept {
        mavros_msgs_sys_status_builder_set_battery_remaining(ptr(), v); return *this;
    }
    SysStatusBuilder& drop_rate_comm(std::uint16_t v) noexcept {
        mavros_msgs_sys_status_builder_set_drop_rate_comm(ptr(), v); return *this;
    }
    SysStatusBuilder& errors_comm(std::uint16_t v) noexcept {
        mavros_msgs_sys_status_builder_set_errors_comm(ptr(), v); return *this;
    }
    SysStatusBuilder& errors_count1(std::uint16_t v) noexcept {
        mavros_msgs_sys_status_builder_set_errors_count1(ptr(), v); return *this;
    }
    SysStatusBuilder& errors_count2(std::uint16_t v) noexcept {
        mavros_msgs_sys_status_builder_set_errors_count2(ptr(), v); return *this;
    }
    SysStatusBuilder& errors_count3(std::uint16_t v) noexcept {
        mavros_msgs_sys_status_builder_set_errors_count3(ptr(), v); return *this;
    }
    SysStatusBuilder& errors_count4(std::uint16_t v) noexcept {
        mavros_msgs_sys_status_builder_set_errors_count4(ptr(), v); return *this;
    }
};
} // namespace mavros_msgs

/// @brief Fluent builder for `MavrosState` messages.

namespace mavros_msgs {
class StateBuilder
    : public detail::BuilderBase<StateBuilder, detail::MavrosStateBuilderTraits> {
    using Base = detail::BuilderBase<StateBuilder, detail::MavrosStateBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    StateBuilder& stamp(Time t) noexcept {
        mavros_msgs_state_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (mavros_msgs_state_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("mavros_msgs_state_builder_set_frame_id"));
        return {};
    }

    StateBuilder& connected(bool v) noexcept {
        mavros_msgs_state_builder_set_connected(ptr(), v); return *this;
    }
    StateBuilder& armed(bool v) noexcept {
        mavros_msgs_state_builder_set_armed(ptr(), v); return *this;
    }
    StateBuilder& guided(bool v) noexcept {
        mavros_msgs_state_builder_set_guided(ptr(), v); return *this;
    }
    StateBuilder& manual_input(bool v) noexcept {
        mavros_msgs_state_builder_set_manual_input(ptr(), v); return *this;
    }
    [[nodiscard]] expected<void, Error> mode(const char* s) noexcept {
        if (mavros_msgs_state_builder_set_mode(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("mavros_msgs_state_builder_set_mode"));
        return {};
    }
    StateBuilder& system_status(std::uint8_t v) noexcept {
        mavros_msgs_state_builder_set_system_status(ptr(), v); return *this;
    }
};
} // namespace mavros_msgs

/// @brief Fluent builder for `MavrosStatusText` messages.

namespace mavros_msgs {
class StatusTextBuilder
    : public detail::BuilderBase<StatusTextBuilder, detail::MavrosStatusTextBuilderTraits> {
    using Base = detail::BuilderBase<StatusTextBuilder, detail::MavrosStatusTextBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    StatusTextBuilder& stamp(Time t) noexcept {
        mavros_msgs_status_text_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (mavros_msgs_status_text_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("mavros_msgs_status_text_builder_set_frame_id"));
        return {};
    }

    StatusTextBuilder& severity(std::uint8_t v) noexcept {
        mavros_msgs_status_text_builder_set_severity(ptr(), v); return *this;
    }
    [[nodiscard]] expected<void, Error> text(const char* s) noexcept {
        if (mavros_msgs_status_text_builder_set_text(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("mavros_msgs_status_text_builder_set_text"));
        return {};
    }
};
} // namespace mavros_msgs

/// @brief Fluent builder for `MavrosGpsRaw` messages.

namespace mavros_msgs {
class GpsRawBuilder
    : public detail::BuilderBase<GpsRawBuilder, detail::MavrosGpsRawBuilderTraits> {
    using Base = detail::BuilderBase<GpsRawBuilder, detail::MavrosGpsRawBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    GpsRawBuilder& stamp(Time t) noexcept {
        mavros_msgs_gps_raw_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (mavros_msgs_gps_raw_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("mavros_msgs_gps_raw_builder_set_frame_id"));
        return {};
    }

    GpsRawBuilder& fix_type(std::uint8_t v) noexcept {
        mavros_msgs_gps_raw_builder_set_fix_type(ptr(), v); return *this;
    }
    GpsRawBuilder& lat(std::int32_t v) noexcept {
        mavros_msgs_gps_raw_builder_set_lat(ptr(), v); return *this;
    }
    GpsRawBuilder& lon(std::int32_t v) noexcept {
        mavros_msgs_gps_raw_builder_set_lon(ptr(), v); return *this;
    }
    GpsRawBuilder& alt(std::int32_t v) noexcept {
        mavros_msgs_gps_raw_builder_set_alt(ptr(), v); return *this;
    }
    GpsRawBuilder& eph(std::uint16_t v) noexcept {
        mavros_msgs_gps_raw_builder_set_eph(ptr(), v); return *this;
    }
    GpsRawBuilder& epv(std::uint16_t v) noexcept {
        mavros_msgs_gps_raw_builder_set_epv(ptr(), v); return *this;
    }
    GpsRawBuilder& vel(std::uint16_t v) noexcept {
        mavros_msgs_gps_raw_builder_set_vel(ptr(), v); return *this;
    }
    GpsRawBuilder& cog(std::uint16_t v) noexcept {
        mavros_msgs_gps_raw_builder_set_cog(ptr(), v); return *this;
    }
    GpsRawBuilder& satellites_visible(std::uint8_t v) noexcept {
        mavros_msgs_gps_raw_builder_set_satellites_visible(ptr(), v); return *this;
    }
    GpsRawBuilder& alt_ellipsoid(std::int32_t v) noexcept {
        mavros_msgs_gps_raw_builder_set_alt_ellipsoid(ptr(), v); return *this;
    }
    GpsRawBuilder& h_acc(std::uint32_t v) noexcept {
        mavros_msgs_gps_raw_builder_set_h_acc(ptr(), v); return *this;
    }
    GpsRawBuilder& v_acc(std::uint32_t v) noexcept {
        mavros_msgs_gps_raw_builder_set_v_acc(ptr(), v); return *this;
    }
    GpsRawBuilder& vel_acc(std::uint32_t v) noexcept {
        mavros_msgs_gps_raw_builder_set_vel_acc(ptr(), v); return *this;
    }
    GpsRawBuilder& hdg_acc(std::int32_t v) noexcept {
        mavros_msgs_gps_raw_builder_set_hdg_acc(ptr(), v); return *this;
    }
    GpsRawBuilder& yaw(std::uint16_t v) noexcept {
        mavros_msgs_gps_raw_builder_set_yaw(ptr(), v); return *this;
    }
    GpsRawBuilder& dgps_numch(std::uint8_t v) noexcept {
        mavros_msgs_gps_raw_builder_set_dgps_numch(ptr(), v); return *this;
    }
    GpsRawBuilder& dgps_age(std::uint32_t v) noexcept {
        mavros_msgs_gps_raw_builder_set_dgps_age(ptr(), v); return *this;
    }
};
} // namespace mavros_msgs

/// @brief Fluent builder for `MavrosTimesyncStatus` messages.

namespace mavros_msgs {
class TimesyncStatusBuilder
    : public detail::BuilderBase<TimesyncStatusBuilder, detail::MavrosTimesyncStatusBuilderTraits> {
    using Base = detail::BuilderBase<TimesyncStatusBuilder, detail::MavrosTimesyncStatusBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    TimesyncStatusBuilder& stamp(Time t) noexcept {
        mavros_msgs_timesync_status_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (mavros_msgs_timesync_status_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("mavros_msgs_timesync_status_builder_set_frame_id"));
        return {};
    }

    TimesyncStatusBuilder& remote_timestamp_ns(std::uint64_t v) noexcept {
        mavros_msgs_timesync_status_builder_set_remote_timestamp_ns(ptr(), v); return *this;
    }
    TimesyncStatusBuilder& observed_offset_ns(std::int64_t v) noexcept {
        mavros_msgs_timesync_status_builder_set_observed_offset_ns(ptr(), v); return *this;
    }
    TimesyncStatusBuilder& estimated_offset_ns(std::int64_t v) noexcept {
        mavros_msgs_timesync_status_builder_set_estimated_offset_ns(ptr(), v); return *this;
    }
    TimesyncStatusBuilder& round_trip_time_ms(float v) noexcept {
        mavros_msgs_timesync_status_builder_set_round_trip_time_ms(ptr(), v); return *this;
    }
};
} // namespace mavros_msgs

// ---------------------------------------------------------------------------
// // foxglove_msgs - CompressedVideo
// ---------------------------------------------------------------------------


namespace foxglove_msgs {
using ::edgefirst::schemas::builtin_interfaces::Time;
using ::edgefirst::schemas::Error;
using ::edgefirst::schemas::Released;
using ::edgefirst::schemas::span;
using ::edgefirst::schemas::expected;
using ::edgefirst::schemas::unexpected;

/**
 * @brief Non-owning, move-only view over a `foxglove_msgs::CompressedVideo`.
 *
 * Wraps a CDR payload carrying a compressed video frame (H.264, H.265,
 * VP9, AV1, …) together with its metadata.
 *
 * @warning Backing CDR buffer must outlive this view and every borrowed
 *          reference returned by `frame_id()`, `format()`, `data()`.
 * @note Move-only.
 * @see CompressedVideo for the owning counterpart.
 */
class CompressedVideoView
    : public detail::ViewBase<CompressedVideoView, detail::CompressedVideoTraits> {
    using Base = detail::ViewBase<CompressedVideoView, detail::CompressedVideoTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    /// @return The header stamp as a Time value.
    [[nodiscard]] Time stamp() const noexcept {
        return {foxglove_msgs_compressed_video_get_stamp_sec(handle()),
                foxglove_msgs_compressed_video_get_stamp_nanosec(handle())};
    }
    /// Alias for stamp(); matches the Foxglove schema field name.
    [[nodiscard]] Time timestamp() const noexcept { return stamp(); }
    /// @brief Coordinate frame identifier.
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return foxglove_msgs_compressed_video_get_frame_id(handle());
    }
    /// @brief Video codec identifier (e.g. "h264", "h265", "av1").
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view format() const noexcept {
        return foxglove_msgs_compressed_video_get_format(handle());
    }
    /// @brief Compressed video payload bytes.
    /// @return A `span<const std::uint8_t>` borrowed from the CDR buffer.
    /// @warning Invalidated when this view or its backing buffer is
    ///          destroyed.
    [[nodiscard]] span<const std::uint8_t> data() const noexcept {
        std::size_t n = 0;
        auto* p = foxglove_msgs_compressed_video_get_data(handle(), &n);
        return {p, n};
    }
};
} // namespace foxglove_msgs


namespace foxglove_msgs {
/**
 * @brief Owning, move-only `foxglove_msgs::CompressedVideo` instance.
 *
 * Holds both the CDR-encoded byte buffer and a view handle over it.
 *
 * @see CompressedVideoView for the non-owning counterpart.
 */
class CompressedVideo
    : public detail::OwnedBase<CompressedVideo, detail::CompressedVideoTraits> {
    using Base = detail::OwnedBase<CompressedVideo, detail::CompressedVideoTraits>;
    friend Base;
public:
    /// @brief Encode a fresh CompressedVideo into a newly-allocated CDR
    ///        buffer.
    /// @param stamp Message timestamp.
    /// @param frame_id Coordinate frame identifier (non-null UTF-8).
    /// @param data Compressed video payload; copied into the encoded
    ///        buffer by the underlying C encoder.
    /// @param format Codec identifier (e.g. "h264", "h265").
    /// @return A new CompressedVideo on success, or an Error on allocator
    ///         failure or invalid UTF-8.
    [[nodiscard]] static expected<CompressedVideo, Error>
    encode(Time stamp, std::string_view frame_id,
           span<const std::uint8_t> data, std::string_view format) noexcept {
        foxglove_msgs_compressed_video_builder_t* b =
            foxglove_msgs_compressed_video_builder_new();
        if (!b)
            return unexpected<Error>(Error::from_errno("foxglove_msgs_compressed_video_builder_new"));
        foxglove_msgs_compressed_video_builder_set_stamp(b, stamp.sec, stamp.nanosec);
        if (foxglove_msgs_compressed_video_builder_set_frame_id(b, frame_id.data()) != 0 ||
            foxglove_msgs_compressed_video_builder_set_data(b, data.data(), data.size()) != 0 ||
            foxglove_msgs_compressed_video_builder_set_format(b, format.data()) != 0) {
            foxglove_msgs_compressed_video_builder_free(b);
            return unexpected<Error>(Error::from_errno("foxglove_msgs_compressed_video_builder_set"));
        }
        std::uint8_t* out = nullptr; std::size_t len = 0;
        if (foxglove_msgs_compressed_video_builder_build(b, &out, &len) != 0) {
            foxglove_msgs_compressed_video_builder_free(b);
            return unexpected<Error>(Error::from_errno("foxglove_msgs_compressed_video_builder_build"));
        }
        foxglove_msgs_compressed_video_builder_free(b);
        return make_(out, len);
    }
    /// @brief Message timestamp.
    /// @return The header stamp as a Time value.
    [[nodiscard]] Time stamp() const noexcept {
        return {foxglove_msgs_compressed_video_get_stamp_sec(handle()),
                foxglove_msgs_compressed_video_get_stamp_nanosec(handle())};
    }
    /// Alias for stamp(); matches the Foxglove schema field name.
    [[nodiscard]] Time timestamp() const noexcept { return stamp(); }
    /// @brief Coordinate frame identifier.
    /// @return A `std::string_view` borrowed from this instance's buffer.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return foxglove_msgs_compressed_video_get_frame_id(handle());
    }
    /// @brief Codec identifier.
    /// @return A `std::string_view` borrowed from this instance's buffer.
    [[nodiscard]] std::string_view format() const noexcept {
        return foxglove_msgs_compressed_video_get_format(handle());
    }
    /// @brief Compressed video payload bytes.
    /// @return A `span<const std::uint8_t>` borrowed from this instance's
    ///         buffer.
    [[nodiscard]] span<const std::uint8_t> data() const noexcept {
        std::size_t n = 0;
        auto* p = foxglove_msgs_compressed_video_get_data(handle(), &n);
        return {p, n};
    }
};
} // namespace foxglove_msgs

// ---------------------------------------------------------------------------
// foxglove_msgs - CompressedImage
//
// Wire-identical to CompressedVideo; only the typename and the meaning of
// `format` differ. Named with a `Foxglove` prefix to avoid colliding with the
// `sensor_msgs::CompressedImage` wrapper that already occupies the
// `CompressedImage` name in this namespace.
// ---------------------------------------------------------------------------


namespace foxglove_msgs {
/**
 * @brief Non-owning, move-only view over a `foxglove_msgs::CompressedImage`.
 *
 * Wraps a CDR payload carrying a compressed still image (JPEG, PNG, WebP, …)
 * together with its metadata.
 *
 * @warning Backing CDR buffer must outlive this view and every borrowed
 *          reference returned by `frame_id()`, `format()`, `data()`.
 * @note Move-only.
 * @see CompressedImage for the owning counterpart.
 */
class CompressedImageView
    : public detail::ViewBase<CompressedImageView, detail::FoxgloveCompressedImageTraits> {
    using Base = detail::ViewBase<CompressedImageView, detail::FoxgloveCompressedImageTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    /// @return The header stamp as a Time value.
    [[nodiscard]] Time stamp() const noexcept {
        return {foxglove_msgs_compressed_image_get_stamp_sec(handle()),
                foxglove_msgs_compressed_image_get_stamp_nanosec(handle())};
    }
    /// Alias for stamp(); matches the Foxglove schema field name.
    [[nodiscard]] Time timestamp() const noexcept { return stamp(); }
    /// @brief Coordinate frame identifier.
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return foxglove_msgs_compressed_image_get_frame_id(handle());
    }
    /// @brief Image media type (e.g. "jpeg", "png", "webp").
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view format() const noexcept {
        return foxglove_msgs_compressed_image_get_format(handle());
    }
    /// @brief Compressed image payload bytes.
    /// @return A `span<const std::uint8_t>` borrowed from the CDR buffer.
    /// @warning Invalidated when this view or its backing buffer is
    ///          destroyed.
    [[nodiscard]] span<const std::uint8_t> data() const noexcept {
        std::size_t n = 0;
        auto* p = foxglove_msgs_compressed_image_get_data(handle(), &n);
        return {p, n};
    }
};
} // namespace foxglove_msgs


namespace foxglove_msgs {
/**
 * @brief Owning, move-only `foxglove_msgs::CompressedImage` instance.
 *
 * Holds both the CDR-encoded byte buffer and a view handle over it.
 *
 * @see CompressedImageView for the non-owning counterpart.
 */
class CompressedImage
    : public detail::OwnedBase<CompressedImage, detail::FoxgloveCompressedImageTraits> {
    using Base = detail::OwnedBase<CompressedImage, detail::FoxgloveCompressedImageTraits>;
    friend Base;
public:
    /// @brief Encode a fresh CompressedImage into a newly-allocated CDR
    ///        buffer.
    /// @param stamp Message timestamp.
    /// @param frame_id Coordinate frame identifier (non-null UTF-8).
    /// @param data Compressed image payload; copied into the encoded
    ///        buffer by the underlying C encoder.
    /// @param format Image media type (e.g. "jpeg", "png", "webp").
    /// @return A new CompressedImage on success, or an Error on allocator
    ///         failure or invalid UTF-8.
    [[nodiscard]] static expected<CompressedImage, Error>
    encode(Time stamp, std::string_view frame_id,
           span<const std::uint8_t> data, std::string_view format) noexcept {
        foxglove_msgs_compressed_image_builder_t* b =
            foxglove_msgs_compressed_image_builder_new();
        if (!b)
            return unexpected<Error>(Error::from_errno("foxglove_msgs_compressed_image_builder_new"));
        foxglove_msgs_compressed_image_builder_set_stamp(b, stamp.sec, stamp.nanosec);
        if (foxglove_msgs_compressed_image_builder_set_frame_id(b, frame_id.data()) != 0 ||
            foxglove_msgs_compressed_image_builder_set_data(b, data.data(), data.size()) != 0 ||
            foxglove_msgs_compressed_image_builder_set_format(b, format.data()) != 0) {
            foxglove_msgs_compressed_image_builder_free(b);
            return unexpected<Error>(Error::from_errno("foxglove_msgs_compressed_image_builder_set"));
        }
        std::uint8_t* out = nullptr; std::size_t len = 0;
        if (foxglove_msgs_compressed_image_builder_build(b, &out, &len) != 0) {
            foxglove_msgs_compressed_image_builder_free(b);
            return unexpected<Error>(Error::from_errno("foxglove_msgs_compressed_image_builder_build"));
        }
        foxglove_msgs_compressed_image_builder_free(b);
        return make_(out, len);
    }
    /// @brief Message timestamp.
    /// @return The header stamp as a Time value.
    [[nodiscard]] Time stamp() const noexcept {
        return {foxglove_msgs_compressed_image_get_stamp_sec(handle()),
                foxglove_msgs_compressed_image_get_stamp_nanosec(handle())};
    }
    /// Alias for stamp(); matches the Foxglove schema field name.
    [[nodiscard]] Time timestamp() const noexcept { return stamp(); }
    /// @brief Coordinate frame identifier.
    /// @return A `std::string_view` borrowed from this instance's buffer.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return foxglove_msgs_compressed_image_get_frame_id(handle());
    }
    /// @brief Image media type.
    /// @return A `std::string_view` borrowed from this instance's buffer.
    [[nodiscard]] std::string_view format() const noexcept {
        return foxglove_msgs_compressed_image_get_format(handle());
    }
    /// @brief Compressed image payload bytes.
    /// @return A `span<const std::uint8_t>` borrowed from this instance's
    ///         buffer.
    [[nodiscard]] span<const std::uint8_t> data() const noexcept {
        std::size_t n = 0;
        auto* p = foxglove_msgs_compressed_image_get_data(handle(), &n);
        return {p, n};
    }
};
} // namespace foxglove_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - Mask
//
// Note: edgefirst_msgs_mask_as_cdr does not exist in the C API (removed in the Task 4
// refactor).  MaskView uses ViewBaseNoCdr (no as_cdr accessor).  Mask (owning)
// uses OwnedBaseNoCdr whose as_cdr() returns the stored encoded bytes directly.
// ---------------------------------------------------------------------------


namespace edgefirst_msgs {
using ::edgefirst::schemas::builtin_interfaces::Time;
using ::edgefirst::schemas::geometry_msgs::Vector3;
using ::edgefirst::schemas::Error;
using ::edgefirst::schemas::Released;
using ::edgefirst::schemas::span;
using ::edgefirst::schemas::expected;
using ::edgefirst::schemas::unexpected;

/**
 * @brief Non-owning, move-only view over an `edgefirst_msgs::Mask` message.
 *
 * Represents a pixel mask (full-image or bounding-box relative) published
 * by segmentation or instance-masking models. Unlike most views, MaskView
 * does not expose `as_cdr()` because the underlying C API does not
 * provide `edgefirst_msgs_mask_as_cdr`.
 *
 * @warning Backing CDR buffer must outlive this view and any references
 *          returned by `encoding()` / `data()`.
 * @note Move-only.
 * @see Mask for the owning counterpart.
 */
class MaskView : public detail::ViewBaseNoCdr<MaskView, detail::MaskTraits> {
    using Base = detail::ViewBaseNoCdr<MaskView, detail::MaskTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;

    /// @brief Mask height in pixels.
    /// @return The height value from the handle.
    [[nodiscard]] std::uint32_t height() const noexcept {
        return edgefirst_msgs_mask_get_height(handle());
    }
    /// @brief Mask width in pixels.
    /// @return The width value from the handle.
    [[nodiscard]] std::uint32_t width() const noexcept {
        return edgefirst_msgs_mask_get_width(handle());
    }
    /// @brief Raw byte length of the mask payload.
    /// @return The length value from the handle.
    [[nodiscard]] std::uint32_t length() const noexcept {
        return edgefirst_msgs_mask_get_length(handle());
    }
    /// @brief Mask pixel encoding identifier.
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view encoding() const noexcept {
        return edgefirst_msgs_mask_get_encoding(handle());
    }
    /// @brief Raw mask payload bytes.
    /// @return A `span<const std::uint8_t>` borrowed from the CDR buffer.
    /// @warning Invalidated when this view or its backing buffer is
    ///          destroyed.
    [[nodiscard]] span<const std::uint8_t> data() const noexcept {
        std::size_t n = 0;
        auto* p = edgefirst_msgs_mask_get_data(handle(), &n);
        return {p, n};
    }
    /// @brief Whether the mask is stored as box-relative pixels.
    /// @return `true` if the mask is clipped to a bounding box.
    [[nodiscard]] bool boxed() const noexcept {
        return edgefirst_msgs_mask_get_boxed(handle());
    }
};
} // namespace edgefirst_msgs


namespace edgefirst_msgs {
/**
 * @brief Owning, move-only `edgefirst_msgs::Mask` instance.
 *
 * Holds both the CDR-encoded byte buffer and a view handle over it. Uses
 * `OwnedBaseNoCdr` because the C API does not expose `edgefirst_msgs_mask_as_cdr`;
 * `as_cdr()` returns the stored encoded bytes directly.
 *
 * @see MaskView for the non-owning counterpart.
 */
class Mask : public detail::OwnedBaseNoCdr<Mask, detail::MaskTraits> {
    using Base = detail::OwnedBaseNoCdr<Mask, detail::MaskTraits>;
    friend Base;
public:
    /// @brief Encode a fresh Mask into a newly-allocated CDR buffer.
    /// @param height Mask height in pixels.
    /// @param width Mask width in pixels.
    /// @param length Raw byte length of the mask payload.
    /// @param encoding Encoding identifier (e.g. "mono8", "rle").
    /// @param data Mask payload bytes; copied into the encoded buffer.
    /// @param boxed Whether the mask is stored as box-relative pixels.
    /// @return A new Mask on success, or an Error on allocator failure or
    ///         invalid UTF-8 in `encoding`.
    [[nodiscard]] static expected<Mask, Error>
    encode(std::uint32_t height, std::uint32_t width, std::uint32_t length,
           std::string_view encoding, span<const std::uint8_t> data,
           bool boxed) noexcept {
        edgefirst_msgs_mask_builder_t* b = edgefirst_msgs_mask_builder_new();
        if (!b)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_mask_builder_new"));
        edgefirst_msgs_mask_builder_set_height(b, height);
        edgefirst_msgs_mask_builder_set_width(b, width);
        edgefirst_msgs_mask_builder_set_length(b, length);
        edgefirst_msgs_mask_builder_set_boxed(b, boxed);
        if (edgefirst_msgs_mask_builder_set_encoding(b, encoding.data()) != 0 ||
            edgefirst_msgs_mask_builder_set_mask(b, data.data(), data.size()) != 0) {
            edgefirst_msgs_mask_builder_free(b);
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_mask_builder_set"));
        }
        std::uint8_t* out = nullptr; std::size_t len = 0;
        if (edgefirst_msgs_mask_builder_build(b, &out, &len) != 0) {
            edgefirst_msgs_mask_builder_free(b);
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_mask_builder_build"));
        }
        edgefirst_msgs_mask_builder_free(b);
        return make_(out, len);
    }
    /// @brief Mask height in pixels.
    /// @return The height value from the handle.
    [[nodiscard]] std::uint32_t height() const noexcept {
        return edgefirst_msgs_mask_get_height(handle());
    }
    /// @brief Mask width in pixels.
    /// @return The width value from the handle.
    [[nodiscard]] std::uint32_t width() const noexcept {
        return edgefirst_msgs_mask_get_width(handle());
    }
    /// @brief Raw byte length of the mask payload.
    /// @return The length value from the handle.
    [[nodiscard]] std::uint32_t length() const noexcept {
        return edgefirst_msgs_mask_get_length(handle());
    }
    /// @brief Mask pixel encoding identifier.
    /// @return A `std::string_view` borrowed from this instance's buffer.
    [[nodiscard]] std::string_view encoding() const noexcept {
        return edgefirst_msgs_mask_get_encoding(handle());
    }
    /// @brief Raw mask payload bytes.
    /// @return A `span<const std::uint8_t>` borrowed from this instance's
    ///         buffer.
    [[nodiscard]] span<const std::uint8_t> data() const noexcept {
        std::size_t n = 0;
        auto* p = edgefirst_msgs_mask_get_data(handle(), &n);
        return {p, n};
    }
    /// @brief Whether the mask is stored as box-relative pixels.
    /// @return `true` if the mask is clipped to a bounding box.
    [[nodiscard]] bool boxed() const noexcept {
        return edgefirst_msgs_mask_get_boxed(handle());
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - LocalTime (view-only: no edgefirst_msgs_local_time_encode in C API)
// ---------------------------------------------------------------------------


namespace edgefirst_msgs {
/**
 * @brief Non-owning, move-only view over an `edgefirst_msgs::LocalTime`
 *        message (wall-clock timestamp + timezone offset).
 *
 * View-only (no encode function in the C API).
 *
 * @warning Backing CDR buffer must outlive this view and any borrowed
 *          `frame_id()` string.
 * @note Move-only.
 */
class LocalTimeView : public detail::ViewBase<LocalTimeView, detail::LocalTimeTraits> {
    using Base = detail::ViewBase<LocalTimeView, detail::LocalTimeTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    /// @return The header stamp as a Time value.
    [[nodiscard]] Time stamp() const noexcept {
        return {edgefirst_msgs_local_time_get_stamp_sec(handle()),
                edgefirst_msgs_local_time_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return edgefirst_msgs_local_time_get_frame_id(handle());
    }
    /// @brief Timezone offset from UTC in minutes.
    /// @return The offset value from the handle.
    [[nodiscard]] std::int16_t timezone() const noexcept {
        return edgefirst_msgs_local_time_get_timezone(handle());
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - Track (view-only: no edgefirst_msgs_track_encode in C API)
// ---------------------------------------------------------------------------


namespace edgefirst_msgs {
/**
 * @brief Non-owning, move-only view over an `edgefirst_msgs::Track`
 *        standalone tracker message.
 *
 * View-only (no encode function in the C API).
 *
 * @warning Backing CDR buffer must outlive this view and any borrowed
 *          `id()` string.
 * @note Move-only.
 */
class TrackView : public detail::ViewBase<TrackView, detail::TrackTraits> {
    using Base = detail::ViewBase<TrackView, detail::TrackTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Track identifier string.
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view id() const noexcept {
        return edgefirst_msgs_track_get_id(handle());
    }
    /// @brief Track lifetime (number of frames this track has existed).
    /// @return The lifetime count from the handle.
    [[nodiscard]] std::int32_t lifetime() const noexcept {
        return edgefirst_msgs_track_get_lifetime(handle());
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// sensor_msgs - Image
// ---------------------------------------------------------------------------


namespace sensor_msgs {
/**
 * @brief Non-owning, move-only view over a `sensor_msgs::Image` message.
 *
 * Constructed via `from_cdr(span)` over a caller-supplied CDR buffer. All
 * field accessors return values or non-owning references
 * (`std::string_view` for strings, `span<const std::uint8_t>` for the
 * pixel data blob). No bytes are copied on construction or access — the
 * entire wrapper is a pointer into the caller's buffer plus an offset
 * table.
 *
 * @warning The caller's byte buffer passed to `from_cdr()` must outlive
 *          this view AND every borrowed reference returned by its
 *          accessors. Using `frame_id()`, `encoding()`, or `data()` after
 *          the buffer is freed is undefined behavior.
 *
 * @note Move-only. Copy construction and copy assignment are deleted to
 *       prevent double-free of the underlying C handle.
 *
 * @code{.cpp}
 * namespace ef = edgefirst::schemas;
 * std::vector<std::uint8_t> cdr_bytes = receive_from_wire();
 * auto img = sensor_msgs::ImageView::from_cdr({cdr_bytes.data(), cdr_bytes.size()});
 * if (!img) { log_error(img.error()); return; }
 * std::cout << img->width() << "x" << img->height()
 *           << " " << img->encoding() << "\n";
 * @endcode
 *
 * @see Image for the owning counterpart that encodes bytes at
 *      construction.
 */
class ImageView : public detail::ViewBase<ImageView, detail::ImageTraits> {
    using Base = detail::ViewBase<ImageView, detail::ImageTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp (inherited from the `std_msgs/Header`
    ///        field).
    /// @return The stamp as a Time value.
    [[nodiscard]] Time stamp() const noexcept {
        return {sensor_msgs_image_get_stamp_sec(handle()),
                sensor_msgs_image_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame name identifying the camera.
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this ImageView and its backing CDR buffer
    ///       remain alive.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return sensor_msgs_image_get_frame_id(handle());
    }
    /// @brief Image height in pixels (number of rows).
    /// @return The height value from the handle.
    [[nodiscard]] std::uint32_t height() const noexcept {
        return sensor_msgs_image_get_height(handle());
    }
    /// @brief Image width in pixels (number of columns).
    /// @return The width value from the handle.
    [[nodiscard]] std::uint32_t width() const noexcept {
        return sensor_msgs_image_get_width(handle());
    }
    /// @brief Pixel format encoding string — e.g. "rgb8", "bgr8",
    ///        "mono8".
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view encoding() const noexcept {
        return sensor_msgs_image_get_encoding(handle());
    }
    /// @brief Whether the pixel data is stored in big-endian byte order.
    /// @return Non-zero if big-endian, zero otherwise.
    [[nodiscard]] std::uint8_t is_bigendian() const noexcept {
        return sensor_msgs_image_get_is_bigendian(handle());
    }
    /// @brief Row stride in bytes (≥ `width() * bytes_per_pixel`).
    /// @return The step value from the handle.
    [[nodiscard]] std::uint32_t step() const noexcept {
        return sensor_msgs_image_get_step(handle());
    }
    /// @brief Raw pixel data payload.
    /// @return A `span<const std::uint8_t>` borrowing directly into the
    ///         CDR buffer. Length is `step() * height()`.
    /// @warning Invalidated when this ImageView or its backing CDR buffer
    ///          is destroyed.
    [[nodiscard]] span<const std::uint8_t> data() const noexcept {
        std::size_t n = 0;
        auto* p = sensor_msgs_image_get_data(handle(), &n);
        return {p, n};
    }
};
} // namespace sensor_msgs


namespace sensor_msgs {
/**
 * @brief Owning, move-only `sensor_msgs::Image` instance.
 *
 * Holds both the CDR-encoded byte buffer (allocated by `encode()`) and a
 * view handle over that buffer. Move-only; the destructor frees the
 * encoded bytes via `edgefirst_schemas_bytes_free()` and releases the C handle.
 *
 * Use `encode()` to construct. The resulting instance exposes all the
 * same accessors as `ImageView` — those accessors forward to an internal
 * view over this instance's own buffer, so they are always valid as long
 * as the instance is alive.
 *
 * @see ImageView for the non-owning counterpart over a caller-supplied
 *      buffer.
 */
class Image : public detail::OwnedBase<Image, detail::ImageTraits> {
    using Base = detail::OwnedBase<Image, detail::ImageTraits>;
    friend Base;
public:
    /**
     * @brief Encode a fresh Image into a newly-allocated CDR buffer.
     *
     * @param stamp Message timestamp.
     * @param frame_id Coordinate frame name (non-null UTF-8).
     * @param height Image height in pixels.
     * @param width Image width in pixels.
     * @param encoding Pixel format (e.g. "rgb8", "bgr8", "mono8").
     * @param is_bigendian Big-endian pixel storage flag.
     * @param step Row stride in bytes.
     * @param data Raw pixel data; the wrapper copies this into the
     *        encoded buffer (this is the single legitimate copy of pixel
     *        data, performed by the C encode function).
     * @return A new Image instance on success, or an Error on allocator
     *         failure or invalid UTF-8.
     * @note The only allocation in this function is the internal
     *       builder `build()` buffer allocation by the Rust runtime.
     */
    [[nodiscard]] static expected<Image, Error>
    encode(Time stamp, std::string_view frame_id,
           std::uint32_t height, std::uint32_t width,
           std::string_view encoding, bool is_bigendian,
           std::uint32_t step, span<const std::uint8_t> data) noexcept {
        sensor_msgs_image_builder_t* b = sensor_msgs_image_builder_new();
        if (!b)
            return unexpected<Error>(Error::from_errno("sensor_msgs_image_builder_new"));
        sensor_msgs_image_builder_set_stamp(b, stamp.sec, stamp.nanosec);
        sensor_msgs_image_builder_set_height(b, height);
        sensor_msgs_image_builder_set_width(b, width);
        sensor_msgs_image_builder_set_is_bigendian(b, static_cast<std::uint8_t>(is_bigendian));
        sensor_msgs_image_builder_set_step(b, step);
        if (sensor_msgs_image_builder_set_frame_id(b, frame_id.data()) != 0 ||
            sensor_msgs_image_builder_set_encoding(b, encoding.data()) != 0 ||
            sensor_msgs_image_builder_set_data(b, data.data(), data.size()) != 0) {
            sensor_msgs_image_builder_free(b);
            return unexpected<Error>(Error::from_errno("sensor_msgs_image_builder_set"));
        }
        std::uint8_t* out = nullptr; std::size_t len = 0;
        if (sensor_msgs_image_builder_build(b, &out, &len) != 0) {
            sensor_msgs_image_builder_free(b);
            return unexpected<Error>(Error::from_errno("sensor_msgs_image_builder_build"));
        }
        sensor_msgs_image_builder_free(b);
        return make_(out, len);
    }
    /// @brief Timestamp of the encoded message.
    /// @return The stamp as a Time value.
    [[nodiscard]] Time stamp() const noexcept {
        return {sensor_msgs_image_get_stamp_sec(handle()),
                sensor_msgs_image_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame name.
    /// @return A `std::string_view` borrowed from this instance's buffer.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return sensor_msgs_image_get_frame_id(handle());
    }
    /// @brief Height in pixels.
    /// @return The height value from the handle.
    [[nodiscard]] std::uint32_t height() const noexcept {
        return sensor_msgs_image_get_height(handle());
    }
    /// @brief Width in pixels.
    /// @return The width value from the handle.
    [[nodiscard]] std::uint32_t width() const noexcept {
        return sensor_msgs_image_get_width(handle());
    }
    /// @brief Pixel encoding string.
    /// @return A `std::string_view` borrowed from this instance's buffer.
    [[nodiscard]] std::string_view encoding() const noexcept {
        return sensor_msgs_image_get_encoding(handle());
    }
    /// @brief Big-endian flag.
    /// @return Non-zero if big-endian, zero otherwise.
    [[nodiscard]] std::uint8_t is_bigendian() const noexcept {
        return sensor_msgs_image_get_is_bigendian(handle());
    }
    /// @brief Row stride in bytes.
    /// @return The step value from the handle.
    [[nodiscard]] std::uint32_t step() const noexcept {
        return sensor_msgs_image_get_step(handle());
    }
    /// @brief Pixel data payload.
    /// @return A `span<const std::uint8_t>` borrowed from this instance's
    ///         buffer.
    [[nodiscard]] span<const std::uint8_t> data() const noexcept {
        std::size_t n = 0;
        auto* p = sensor_msgs_image_get_data(handle(), &n);
        return {p, n};
    }
};
} // namespace sensor_msgs

// ---------------------------------------------------------------------------
// sensor_msgs - PointCloud2 (view-only: no sensor_msgs_point_cloud2_encode in C API)
// ---------------------------------------------------------------------------


namespace sensor_msgs {
/**
 * @brief Non-owning, move-only view over a `sensor_msgs::PointCloud2`.
 *
 * Wraps a CDR payload describing a 2D-organized or unorganized point
 * cloud. View-only (no encode function in the C API).
 *
 * @warning Backing CDR buffer must outlive this view and any borrowed
 *          references returned by `frame_id()` / `data()`.
 * @note Move-only.
 */
class PointCloud2View
    : public detail::ViewBase<PointCloud2View, detail::PointCloud2Traits> {
    using Base = detail::ViewBase<PointCloud2View, detail::PointCloud2Traits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    /// @return The header stamp as a Time value.
    [[nodiscard]] Time stamp() const noexcept {
        return {sensor_msgs_point_cloud2_get_stamp_sec(handle()),
                sensor_msgs_point_cloud2_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return sensor_msgs_point_cloud2_get_frame_id(handle());
    }
    /// @brief Cloud height in points (rows). For unorganized clouds this
    ///        is 1.
    /// @return The height value from the handle.
    [[nodiscard]] std::uint32_t height() const noexcept {
        return sensor_msgs_point_cloud2_get_height(handle());
    }
    /// @brief Cloud width in points (columns) — total points for
    ///        unorganized clouds.
    /// @return The width value from the handle.
    [[nodiscard]] std::uint32_t width() const noexcept {
        return sensor_msgs_point_cloud2_get_width(handle());
    }
    /// @brief Length of a single point in bytes (sum of field sizes +
    ///        padding).
    /// @return The point_step value from the handle.
    [[nodiscard]] std::uint32_t point_step() const noexcept {
        return sensor_msgs_point_cloud2_get_point_step(handle());
    }
    /// @brief Length of a single row in bytes
    ///        (`point_step() * width()`).
    /// @return The row_step value from the handle.
    [[nodiscard]] std::uint32_t row_step() const noexcept {
        return sensor_msgs_point_cloud2_get_row_step(handle());
    }
    /// @brief Raw point cloud payload.
    /// @return A `span<const std::uint8_t>` borrowed from the CDR buffer.
    /// @warning Invalidated when this view or its backing buffer is
    ///          destroyed.
    [[nodiscard]] span<const std::uint8_t> data() const noexcept {
        std::size_t n = 0;
        auto* p = sensor_msgs_point_cloud2_get_data(handle(), &n);
        return {p, n};
    }
    /// @brief Whether the cloud contains no invalid / NaN points.
    /// @return `true` if dense.
    [[nodiscard]] bool is_dense() const noexcept {
        return sensor_msgs_point_cloud2_get_is_dense(handle());
    }
    /// @brief Whether field values are stored big-endian.
    /// @return `true` if big-endian.
    [[nodiscard]] bool is_bigendian() const noexcept {
        return sensor_msgs_point_cloud2_get_is_bigendian(handle());
    }
    /// @brief Number of point fields declared in the PointField array.
    /// @return The fields array length.
    [[nodiscard]] std::uint32_t fields_len() const noexcept {
        return sensor_msgs_point_cloud2_get_fields_len(handle());
    }
};
} // namespace sensor_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - RadarCube (view-only: no edgefirst_msgs_radar_cube_encode in C API)
// ---------------------------------------------------------------------------


namespace edgefirst_msgs {
/**
 * @brief Non-owning, move-only view over an `edgefirst_msgs::RadarCube`.
 *
 * Wraps a raw multidimensional radar data cube (range × Doppler × angle
 * or similar) plus its serialized layout descriptor. View-only.
 *
 * @warning Backing CDR buffer must outlive this view and any borrowed
 *          references returned by `frame_id()`, `layout()`, `cube_raw()`.
 * @note Move-only.
 */
class RadarCubeView
    : public detail::ViewBase<RadarCubeView, detail::RadarCubeTraits> {
    using Base = detail::ViewBase<RadarCubeView, detail::RadarCubeTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    /// @return The header stamp as a Time value.
    [[nodiscard]] Time stamp() const noexcept {
        return {edgefirst_msgs_radar_cube_get_stamp_sec(handle()),
                edgefirst_msgs_radar_cube_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return edgefirst_msgs_radar_cube_get_frame_id(handle());
    }
    /// @brief Hardware-supplied timestamp counter (vendor specific).
    /// @return The raw 64-bit timestamp value.
    [[nodiscard]] std::uint64_t timestamp() const noexcept {
        return edgefirst_msgs_radar_cube_get_timestamp(handle());
    }
    /// @brief Serialized layout descriptor for the cube's shape/dtype.
    /// @return A `span<const std::uint8_t>` borrowed from the CDR buffer.
    /// @warning Invalidated when this view or its backing buffer is
    ///          destroyed.
    [[nodiscard]] span<const std::uint8_t> layout() const noexcept {
        std::size_t n = 0;
        auto* p = edgefirst_msgs_radar_cube_get_layout(handle(), &n);
        return {p, n};
    }
    /// @brief Raw cube bytes as described by `layout()`.
    /// @return A `span<const std::uint8_t>` borrowed from the CDR buffer.
    /// @warning Invalidated when this view or its backing buffer is
    ///          destroyed.
    [[nodiscard]] span<const std::uint8_t> cube_raw() const noexcept {
        std::size_t n = 0;
        auto* p = edgefirst_msgs_radar_cube_get_cube_raw(handle(), &n);
        return {p, n};
    }
    /// @brief Total number of cube samples (not bytes).
    /// @return The sample count from the handle.
    [[nodiscard]] std::uint32_t cube_len() const noexcept {
        return edgefirst_msgs_radar_cube_get_cube_len(handle());
    }
    /// @brief Whether cube samples are complex (I/Q) values.
    /// @return `true` if complex-valued.
    [[nodiscard]] bool is_complex() const noexcept {
        return edgefirst_msgs_radar_cube_get_is_complex(handle());
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - RadarInfo (view-only: no edgefirst_msgs_radar_info_encode in C API)
// ---------------------------------------------------------------------------


namespace edgefirst_msgs {
/**
 * @brief Non-owning, move-only view over an `edgefirst_msgs::RadarInfo`
 *        configuration / capabilities message.
 *
 * View-only (no encode function in the C API).
 *
 * @warning Backing CDR buffer must outlive this view and any borrowed
 *          string references.
 * @note Move-only.
 */
class RadarInfoView
    : public detail::ViewBase<RadarInfoView, detail::RadarInfoTraits> {
    using Base = detail::ViewBase<RadarInfoView, detail::RadarInfoTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    /// @return The header stamp as a Time value.
    [[nodiscard]] Time stamp() const noexcept {
        return {edgefirst_msgs_radar_info_get_stamp_sec(handle()),
                edgefirst_msgs_radar_info_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return edgefirst_msgs_radar_info_get_frame_id(handle());
    }
    /// @brief Currently configured center frequency (vendor-defined
    ///        label, e.g. "77GHz").
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view center_frequency() const noexcept {
        return edgefirst_msgs_radar_info_get_center_frequency(handle());
    }
    /// @brief Current frequency-sweep configuration label.
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view frequency_sweep() const noexcept {
        return edgefirst_msgs_radar_info_get_frequency_sweep(handle());
    }
    /// @brief Current range-toggle configuration label.
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view range_toggle() const noexcept {
        return edgefirst_msgs_radar_info_get_range_toggle(handle());
    }
    /// @brief Current detection-sensitivity configuration label.
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view detection_sensitivity() const noexcept {
        return edgefirst_msgs_radar_info_get_detection_sensitivity(handle());
    }
    /// @brief Whether the radar is currently publishing raw cube data.
    /// @return `true` if cube publishing is enabled.
    [[nodiscard]] bool cube() const noexcept {
        return edgefirst_msgs_radar_info_get_cube(handle());
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - BoxView
//
// Note: edgefirst_msgs_box_as_cdr was removed in the Task 4 refactor, so BoxView uses
// ViewBaseNoCdr (no as_cdr accessor).  There is also no edgefirst_msgs_box_encode in
// the C API, so no owning Box type is provided.
// ---------------------------------------------------------------------------


namespace edgefirst_msgs {
/**
 * @brief Non-owning, move-only view over a standalone `edgefirst_msgs::Box`
 *        message.
 *
 * Unlike `detail::BorrowedBoxView` (yielded by iteration over
 * `DetectView::boxes()`), this class wraps a top-level box message
 * decoded from its own CDR buffer. View-only: neither
 * `edgefirst_msgs_box_as_cdr` nor `edgefirst_msgs_box_encode` exist in the C API, so no
 * `as_cdr()` accessor and no owning `Box` counterpart are provided.
 *
 * @warning Backing CDR buffer must outlive this view and any borrowed
 *          string references returned by `label()` / `track_id()`.
 * @note Move-only.
 */
class BoxView : public detail::ViewBaseNoCdr<BoxView, detail::BoxTraits> {
    using Base = detail::ViewBaseNoCdr<BoxView, detail::BoxTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;

    /// @brief Box center X coordinate.
    /// @return The center X value from the handle.
    [[nodiscard]] float            center_x()       const noexcept { return edgefirst_msgs_box_get_center_x(handle()); }
    /// @brief Box center Y coordinate.
    /// @return The center Y value from the handle.
    [[nodiscard]] float            center_y()       const noexcept { return edgefirst_msgs_box_get_center_y(handle()); }
    /// @brief Box width.
    /// @return The width value from the handle.
    [[nodiscard]] float            width()          const noexcept { return edgefirst_msgs_box_get_width(handle()); }
    /// @brief Box height.
    /// @return The height value from the handle.
    [[nodiscard]] float            height()         const noexcept { return edgefirst_msgs_box_get_height(handle()); }
    /// @brief Class label of the detected object.
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view label()          const noexcept { return edgefirst_msgs_box_get_label(handle()); }
    /// @brief Detection confidence score in [0, 1].
    /// @return The score value from the handle.
    [[nodiscard]] float            score()          const noexcept { return edgefirst_msgs_box_get_score(handle()); }
    /// @brief Estimated distance to the detected object (meters).
    /// @return The distance value from the handle.
    [[nodiscard]] float            distance()       const noexcept { return edgefirst_msgs_box_get_distance(handle()); }
    /// @brief Estimated object speed (m/s).
    /// @return The speed value from the handle.
    [[nodiscard]] float            speed()          const noexcept { return edgefirst_msgs_box_get_speed(handle()); }
    /// @brief Optional tracker identifier string.
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view track_id()       const noexcept { return edgefirst_msgs_box_get_track_id(handle()); }
    /// @brief Number of frames this track has been alive.
    /// @return The lifetime value from the handle.
    [[nodiscard]] std::int32_t     track_lifetime() const noexcept { return edgefirst_msgs_box_get_track_lifetime(handle()); }
    /// @brief Time at which the track was first created.
    /// @return A Time value assembled from the handle.
    [[nodiscard]] Time             track_created()  const noexcept {
        return Time{edgefirst_msgs_box_get_track_created_sec(handle()),
                    edgefirst_msgs_box_get_track_created_nanosec(handle())};
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - DetectView (view-only: no edgefirst_msgs_detect_encode in C API)
// ---------------------------------------------------------------------------


namespace edgefirst_msgs {
/**
 * @brief Non-owning, move-only view over an `edgefirst_msgs::Detect`
 *        message — a header plus an array of detection boxes.
 *
 * Detections are exposed via the `boxes()` range adaptor, which yields
 * `detail::BorrowedBoxView` values on iteration. Each yielded child
 * borrows into the parent's CDR buffer and becomes invalid when this
 * DetectView is destroyed.
 *
 * View-only (no encode function in the C API).
 *
 * @warning Backing CDR buffer must outlive this view, every yielded box
 *          child, and any borrowed references returned by accessors.
 * @note Move-only.
 *
 * @code{.cpp}
 * namespace ef = edgefirst::schemas;
 * auto det = edgefirst_msgs::DetectView::from_cdr(payload);
 * if (!det) return;
 * for (auto box : det->boxes()) {
 *     std::cout << box.label() << " score=" << box.score() << "\n";
 * }
 * @endcode
 */
class DetectView : public detail::ViewBase<DetectView, detail::DetectTraits> {
    using Base = detail::ViewBase<DetectView, detail::DetectTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    /// @return The header stamp as a Time value.
    [[nodiscard]] Time stamp() const noexcept {
        return {edgefirst_msgs_detect_get_stamp_sec(handle()),
                edgefirst_msgs_detect_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return edgefirst_msgs_detect_get_frame_id(handle());
    }
    /// @brief Number of detection boxes in this message.
    /// @return The box array length.
    [[nodiscard]] std::uint32_t boxes_len() const noexcept {
        return edgefirst_msgs_detect_get_boxes_len(handle());
    }

    /// @brief Range adaptor over the detection boxes.
    /// @return A `detail::ChildRange` yielding `detail::BorrowedBoxView`
    ///         elements; each yielded child borrows into this view's CDR
    ///         buffer and is only valid while this DetectView is alive.
    [[nodiscard]] auto boxes() const noexcept {
        return detail::ChildRange<edgefirst_msgs_detect_t,
                                  detail::BorrowedBoxView,
                                  decltype(&edgefirst_msgs_detect_get_box)>{
            handle(),
            edgefirst_msgs_detect_get_boxes_len(handle()),
            edgefirst_msgs_detect_get_box
        };
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - ModelView (view-only: no edgefirst_msgs_model_encode in C API)
// ---------------------------------------------------------------------------


namespace edgefirst_msgs {
/**
 * @brief Non-owning, move-only view over an `edgefirst_msgs::Model`
 *        combined detection + segmentation message.
 *
 * Contains both an array of detection boxes and an array of masks. Both
 * are exposed via range adaptors (`boxes()` and `masks()`) yielding
 * parent-borrowed child views.
 *
 * View-only (no encode function in the C API).
 *
 * @warning Backing CDR buffer must outlive this view, every yielded child
 *          from `boxes()` / `masks()`, and any borrowed references.
 * @note Move-only.
 *
 * @code{.cpp}
 * namespace ef = edgefirst::schemas;
 * auto m = edgefirst_msgs::ModelView::from_cdr(payload);
 * if (!m) return;
 * for (auto box : m->boxes())  { use(box);  }
 * for (auto mask : m->masks()) { use(mask); }
 * @endcode
 */
class ModelView : public detail::ViewBase<ModelView, detail::ModelTraits> {
    using Base = detail::ViewBase<ModelView, detail::ModelTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    /// @return The header stamp as a Time value.
    [[nodiscard]] Time stamp() const noexcept {
        return {edgefirst_msgs_model_get_stamp_sec(handle()),
                edgefirst_msgs_model_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return edgefirst_msgs_model_get_frame_id(handle());
    }
    /// @brief Number of detection boxes in this message.
    /// @return The box array length.
    [[nodiscard]] std::uint32_t boxes_len() const noexcept {
        return edgefirst_msgs_model_get_boxes_len(handle());
    }
    /// @brief Number of segmentation masks in this message.
    /// @return The mask array length.
    [[nodiscard]] std::uint32_t masks_len() const noexcept {
        return edgefirst_msgs_model_get_masks_len(handle());
    }

    /// @brief Range adaptor over the detection boxes.
    /// @return A `detail::ChildRange` yielding `detail::BorrowedBoxView`
    ///         children whose lifetime is tied to this ModelView.
    [[nodiscard]] auto boxes() const noexcept {
        return detail::ChildRange<edgefirst_msgs_model_t,
                                  detail::BorrowedBoxView,
                                  decltype(&edgefirst_msgs_model_get_box)>{
            handle(),
            edgefirst_msgs_model_get_boxes_len(handle()),
            edgefirst_msgs_model_get_box
        };
    }

    /// @brief Range adaptor over the segmentation masks.
    /// @return A `detail::ChildRange` yielding `detail::BorrowedMaskView`
    ///         children whose lifetime is tied to this ModelView.
    [[nodiscard]] auto masks() const noexcept {
        return detail::ChildRange<edgefirst_msgs_model_t,
                                  detail::BorrowedMaskView,
                                  decltype(&edgefirst_msgs_model_get_mask)>{
            handle(),
            edgefirst_msgs_model_get_masks_len(handle()),
            edgefirst_msgs_model_get_mask
        };
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - ModelInfoView (view-only: no edgefirst_msgs_model_info_encode in C API)
// ---------------------------------------------------------------------------


namespace edgefirst_msgs {
/**
 * @brief Non-owning, move-only view over an `edgefirst_msgs::ModelInfo`
 *        message describing a deployed inference model.
 *
 * Exposes model type/format/name, input and output shapes, and the set
 * of class labels the model was trained on. View-only (no encode
 * function in the C API).
 *
 * @warning Backing CDR buffer must outlive this view and every borrowed
 *          reference — string accessors and `input_shape()`,
 *          `output_shape()`, `label(i)` all borrow directly into the CDR
 *          buffer.
 * @note Move-only.
 */
class ModelInfoView
    : public detail::ViewBase<ModelInfoView, detail::ModelInfoTraits> {
    using Base = detail::ViewBase<ModelInfoView, detail::ModelInfoTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    /// @return The header stamp as a Time value.
    [[nodiscard]] Time stamp() const noexcept {
        return {edgefirst_msgs_model_info_get_stamp_sec(handle()),
                edgefirst_msgs_model_info_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return edgefirst_msgs_model_info_get_frame_id(handle());
    }
    /// @brief Model architecture type (e.g. "detection", "segmentation").
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view model_type() const noexcept {
        return edgefirst_msgs_model_info_get_model_type(handle());
    }
    /// @brief Model serialization format (e.g. "tflite", "onnx").
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view model_format() const noexcept {
        return edgefirst_msgs_model_info_get_model_format(handle());
    }
    /// @brief Human-readable model name.
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view model_name() const noexcept {
        return edgefirst_msgs_model_info_get_model_name(handle());
    }
    /// @brief Legacy input element type (ModelInfo-private numbering).
    /// @deprecated Use input_dtype(), which returns a HAL dtype code.
    [[nodiscard]] std::uint8_t input_type() const noexcept {
        return edgefirst_msgs_model_info_get_input_type(handle());
    }
    /// @brief Legacy output element type (ModelInfo-private numbering).
    /// @deprecated Use output_dtype(), which returns a HAL dtype code.
    [[nodiscard]] std::uint8_t output_type() const noexcept {
        return edgefirst_msgs_model_info_get_output_type(handle());
    }
    /// @brief Input HAL dtype code (`EDGEFIRST_MSGS_MODEL_INFO_DTYPE_*`).
    /// @return `EDGEFIRST_MSGS_MODEL_INFO_DTYPE_UNKNOWN` when no HAL dtype
    ///         applies. Older messages are translated from input_type.
    [[nodiscard]] std::uint8_t input_dtype() const noexcept {
        return edgefirst_msgs_model_info_get_input_dtype(handle());
    }
    /// @brief Output HAL dtype code (`EDGEFIRST_MSGS_MODEL_INFO_DTYPE_*`).
    /// @return `EDGEFIRST_MSGS_MODEL_INFO_DTYPE_UNKNOWN` when no HAL dtype
    ///         applies. Older messages are translated from output_type.
    [[nodiscard]] std::uint8_t output_dtype() const noexcept {
        return edgefirst_msgs_model_info_get_output_dtype(handle());
    }
    /// @brief Whether the message carries input_dtype / output_dtype on the
    ///        wire (false for messages encoded before those fields existed).
    [[nodiscard]] bool has_dtype_fields() const noexcept {
        return edgefirst_msgs_model_info_has_dtype_fields(handle());
    }
    /// @brief Input tensor shape as an array of dimensions.
    /// @return A `span<const std::uint32_t>` borrowed from the CDR
    ///         buffer.
    /// @warning Invalidated when this view or its backing buffer is
    ///          destroyed.
    [[nodiscard]] span<const std::uint32_t> input_shape() const noexcept {
        std::size_t n = 0;
        auto* p = edgefirst_msgs_model_info_get_input_shape(handle(), &n);
        return {p, n};
    }
    /// @brief Output tensor shape as an array of dimensions.
    /// @return A `span<const std::uint32_t>` borrowed from the CDR
    ///         buffer.
    /// @warning Invalidated when this view or its backing buffer is
    ///          destroyed.
    [[nodiscard]] span<const std::uint32_t> output_shape() const noexcept {
        std::size_t n = 0;
        auto* p = edgefirst_msgs_model_info_get_output_shape(handle(), &n);
        return {p, n};
    }
    /// @brief Number of class labels known to the model.
    /// @return The labels array length.
    [[nodiscard]] std::uint32_t labels_len() const noexcept {
        return edgefirst_msgs_model_info_get_labels_len(handle());
    }
    /// @brief Look up the class label at a given index.
    /// @param index Zero-based label index; must be less than
    ///        `labels_len()`.
    /// @return A `std::string_view` borrowed from the CDR buffer.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view label(std::uint32_t index) const noexcept {
        return edgefirst_msgs_model_info_get_label(handle(), index);
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// sensor_msgs - MagneticField (view-only)
// ---------------------------------------------------------------------------

/// @brief Non-owning, move-only view over a `sensor_msgs::MagneticField`.

namespace sensor_msgs {
class MagneticFieldView
    : public detail::ViewBase<MagneticFieldView, detail::MagneticFieldTraits> {
    using Base = detail::ViewBase<MagneticFieldView, detail::MagneticFieldTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    [[nodiscard]] Time stamp() const noexcept {
        return {sensor_msgs_magnetic_field_get_stamp_sec(handle()),
                sensor_msgs_magnetic_field_get_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return sensor_msgs_magnetic_field_get_frame_id(handle());
    }
    [[nodiscard]] Vector3 magnetic_field() const noexcept {
        Vector3 v;
        sensor_msgs_magnetic_field_get_magnetic_field(handle(), &v.x, &v.y, &v.z);
        return v;
    }
    [[nodiscard]] std::array<double, 9> magnetic_field_covariance() const noexcept {
        std::array<double, 9> cov{};
        sensor_msgs_magnetic_field_get_magnetic_field_covariance(handle(), cov.data());
        return cov;
    }
};
} // namespace sensor_msgs

// ---------------------------------------------------------------------------
// sensor_msgs - FluidPressure (view-only)
// ---------------------------------------------------------------------------


namespace sensor_msgs {
class FluidPressureView
    : public detail::ViewBase<FluidPressureView, detail::FluidPressureTraits> {
    using Base = detail::ViewBase<FluidPressureView, detail::FluidPressureTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    [[nodiscard]] Time stamp() const noexcept {
        return {sensor_msgs_fluid_pressure_get_stamp_sec(handle()),
                sensor_msgs_fluid_pressure_get_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return sensor_msgs_fluid_pressure_get_frame_id(handle());
    }
    [[nodiscard]] double fluid_pressure() const noexcept {
        return sensor_msgs_fluid_pressure_get_fluid_pressure(handle());
    }
    [[nodiscard]] double variance() const noexcept {
        return sensor_msgs_fluid_pressure_get_variance(handle());
    }
};
} // namespace sensor_msgs

// ---------------------------------------------------------------------------
// sensor_msgs - Temperature (view-only)
// ---------------------------------------------------------------------------


namespace sensor_msgs {
class TemperatureView
    : public detail::ViewBase<TemperatureView, detail::TemperatureTraits> {
    using Base = detail::ViewBase<TemperatureView, detail::TemperatureTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    [[nodiscard]] Time stamp() const noexcept {
        return {sensor_msgs_temperature_get_stamp_sec(handle()),
                sensor_msgs_temperature_get_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return sensor_msgs_temperature_get_frame_id(handle());
    }
    [[nodiscard]] double temperature() const noexcept {
        return sensor_msgs_temperature_get_temperature(handle());
    }
    [[nodiscard]] double variance() const noexcept {
        return sensor_msgs_temperature_get_variance(handle());
    }
};
} // namespace sensor_msgs

// ---------------------------------------------------------------------------
// sensor_msgs - RelativeHumidity (view; construct via RelativeHumidityBuilder)
// ---------------------------------------------------------------------------

/// @brief Zero-copy view of a `sensor_msgs::RelativeHumidity` CDR buffer.
///
/// The C API exposes no standalone `encode` entry point for this type, so
/// there is no owning value class; construct messages with
/// `RelativeHumidityBuilder`, mirroring `TemperatureView` /
/// `TemperatureBuilder`.

namespace sensor_msgs {
class RelativeHumidityView
    : public detail::ViewBase<RelativeHumidityView, detail::RelativeHumidityTraits> {
    using Base = detail::ViewBase<RelativeHumidityView, detail::RelativeHumidityTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    [[nodiscard]] Time stamp() const noexcept {
        return {sensor_msgs_relative_humidity_get_stamp_sec(handle()),
                sensor_msgs_relative_humidity_get_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return sensor_msgs_relative_humidity_get_frame_id(handle());
    }
    /// @brief Relative humidity as a dimensionless ratio in [0, 1].
    [[nodiscard]] double relative_humidity() const noexcept {
        return sensor_msgs_relative_humidity_get_relative_humidity(handle());
    }
    [[nodiscard]] double variance() const noexcept {
        return sensor_msgs_relative_humidity_get_variance(handle());
    }
};
} // namespace sensor_msgs

// ---------------------------------------------------------------------------
// sensor_msgs - TimeReference (view; construct via TimeReferenceBuilder)
// ---------------------------------------------------------------------------

/// @brief Zero-copy view of a `sensor_msgs::TimeReference` CDR buffer.
///
/// Construct messages with `TimeReferenceBuilder` (the C API has no
/// standalone `encode` entry point for this type).

namespace sensor_msgs {
class TimeReferenceView
    : public detail::ViewBase<TimeReferenceView, detail::TimeReferenceTraits> {
    using Base = detail::ViewBase<TimeReferenceView, detail::TimeReferenceTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    [[nodiscard]] Time stamp() const noexcept {
        return {sensor_msgs_time_reference_get_stamp_sec(handle()),
                sensor_msgs_time_reference_get_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return sensor_msgs_time_reference_get_frame_id(handle());
    }
    /// @brief The referenced time (the time being reported by the source).
    [[nodiscard]] Time time_ref() const noexcept {
        return {sensor_msgs_time_reference_get_time_ref_sec(handle()),
                sensor_msgs_time_reference_get_time_ref_nanosec(handle())};
    }
    /// @brief The time source description (e.g. "GPS_UTC").
    [[nodiscard]] std::string_view source() const noexcept {
        return sensor_msgs_time_reference_get_source(handle());
    }
};
} // namespace sensor_msgs

// ---------------------------------------------------------------------------
// sensor_msgs - BatteryState (view-only)
// ---------------------------------------------------------------------------


namespace sensor_msgs {
class BatteryStateView
    : public detail::ViewBase<BatteryStateView, detail::BatteryStateTraits> {
    using Base = detail::ViewBase<BatteryStateView, detail::BatteryStateTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    // power_supply_status
    static constexpr std::uint8_t POWER_SUPPLY_STATUS_UNKNOWN      = 0;
    static constexpr std::uint8_t POWER_SUPPLY_STATUS_CHARGING     = 1;
    static constexpr std::uint8_t POWER_SUPPLY_STATUS_DISCHARGING  = 2;
    static constexpr std::uint8_t POWER_SUPPLY_STATUS_NOT_CHARGING = 3;
    static constexpr std::uint8_t POWER_SUPPLY_STATUS_FULL         = 4;

    // power_supply_health
    static constexpr std::uint8_t POWER_SUPPLY_HEALTH_UNKNOWN               = 0;
    static constexpr std::uint8_t POWER_SUPPLY_HEALTH_GOOD                  = 1;
    static constexpr std::uint8_t POWER_SUPPLY_HEALTH_OVERHEAT              = 2;
    static constexpr std::uint8_t POWER_SUPPLY_HEALTH_DEAD                  = 3;
    static constexpr std::uint8_t POWER_SUPPLY_HEALTH_OVERVOLTAGE           = 4;
    static constexpr std::uint8_t POWER_SUPPLY_HEALTH_UNSPEC_FAILURE        = 5;
    static constexpr std::uint8_t POWER_SUPPLY_HEALTH_COLD                  = 6;
    static constexpr std::uint8_t POWER_SUPPLY_HEALTH_WATCHDOG_TIMER_EXPIRE = 7;
    static constexpr std::uint8_t POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE   = 8;

    // power_supply_technology
    static constexpr std::uint8_t POWER_SUPPLY_TECHNOLOGY_UNKNOWN = 0;
    static constexpr std::uint8_t POWER_SUPPLY_TECHNOLOGY_NIMH    = 1;
    static constexpr std::uint8_t POWER_SUPPLY_TECHNOLOGY_LION    = 2;
    static constexpr std::uint8_t POWER_SUPPLY_TECHNOLOGY_LIPO    = 3;
    static constexpr std::uint8_t POWER_SUPPLY_TECHNOLOGY_LIFE    = 4;
    static constexpr std::uint8_t POWER_SUPPLY_TECHNOLOGY_NICD    = 5;
    static constexpr std::uint8_t POWER_SUPPLY_TECHNOLOGY_LIMN    = 6;

    [[nodiscard]] Time stamp() const noexcept {
        return {sensor_msgs_battery_state_get_stamp_sec(handle()),
                sensor_msgs_battery_state_get_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return sensor_msgs_battery_state_get_frame_id(handle());
    }
    [[nodiscard]] float voltage() const noexcept {
        return sensor_msgs_battery_state_get_voltage(handle());
    }
    [[nodiscard]] float temperature() const noexcept {
        return sensor_msgs_battery_state_get_temperature(handle());
    }
    [[nodiscard]] float current() const noexcept {
        return sensor_msgs_battery_state_get_current(handle());
    }
    [[nodiscard]] float charge() const noexcept {
        return sensor_msgs_battery_state_get_charge(handle());
    }
    [[nodiscard]] float capacity() const noexcept {
        return sensor_msgs_battery_state_get_capacity(handle());
    }
    [[nodiscard]] float design_capacity() const noexcept {
        return sensor_msgs_battery_state_get_design_capacity(handle());
    }
    [[nodiscard]] float percentage() const noexcept {
        return sensor_msgs_battery_state_get_percentage(handle());
    }
    [[nodiscard]] std::uint8_t power_supply_status() const noexcept {
        return sensor_msgs_battery_state_get_power_supply_status(handle());
    }
    [[nodiscard]] std::uint8_t power_supply_health() const noexcept {
        return sensor_msgs_battery_state_get_power_supply_health(handle());
    }
    [[nodiscard]] std::uint8_t power_supply_technology() const noexcept {
        return sensor_msgs_battery_state_get_power_supply_technology(handle());
    }
    [[nodiscard]] bool present() const noexcept {
        return sensor_msgs_battery_state_get_present(handle());
    }
    [[nodiscard]] std::uint32_t cell_voltage_len() const noexcept {
        return sensor_msgs_battery_state_get_cell_voltage_len(handle());
    }
    /// @brief Copy up to `out.size()` cell voltages; returns total count.
    std::uint32_t cell_voltage(span<float> out) const noexcept {
        return sensor_msgs_battery_state_get_cell_voltage(handle(), out.data(), out.size());
    }
    [[nodiscard]] std::uint32_t cell_temperature_len() const noexcept {
        return sensor_msgs_battery_state_get_cell_temperature_len(handle());
    }
    std::uint32_t cell_temperature(span<float> out) const noexcept {
        return sensor_msgs_battery_state_get_cell_temperature(handle(), out.data(), out.size());
    }
    [[nodiscard]] std::string_view location() const noexcept {
        return sensor_msgs_battery_state_get_location(handle());
    }
    [[nodiscard]] std::string_view serial_number() const noexcept {
        return sensor_msgs_battery_state_get_serial_number(handle());
    }
};
} // namespace sensor_msgs

// ---------------------------------------------------------------------------
// nav_msgs - Odometry
// ---------------------------------------------------------------------------


namespace nav_msgs {
class OdometryView : public detail::ViewBase<OdometryView, detail::OdometryTraits> {
    using Base = detail::ViewBase<OdometryView, detail::OdometryTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    [[nodiscard]] Time stamp() const noexcept {
        return {nav_msgs_odometry_get_stamp_sec(handle()),
                nav_msgs_odometry_get_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return nav_msgs_odometry_get_frame_id(handle());
    }
    [[nodiscard]] std::string_view child_frame_id() const noexcept {
        return nav_msgs_odometry_get_child_frame_id(handle());
    }
    [[nodiscard]] PoseWithCovariance pose() const noexcept {
        PoseWithCovariance p;
        nav_msgs_odometry_get_pose(handle(),
                              &p.pose.px, &p.pose.py, &p.pose.pz,
                              &p.pose.ox, &p.pose.oy, &p.pose.oz, &p.pose.ow);
        nav_msgs_odometry_get_pose_covariance(handle(), p.covariance.data());
        return p;
    }
    [[nodiscard]] TwistWithCovariance twist() const noexcept {
        TwistWithCovariance t;
        nav_msgs_odometry_get_twist(handle(),
                               &t.twist.lx, &t.twist.ly, &t.twist.lz,
                               &t.twist.ax, &t.twist.ay, &t.twist.az);
        nav_msgs_odometry_get_twist_covariance(handle(), t.covariance.data());
        return t;
    }
};
} // namespace nav_msgs

// ---------------------------------------------------------------------------
// nav_msgs - GridCells (view; construct via GridCellsBuilder)
// ---------------------------------------------------------------------------

/// @brief Zero-copy view of a `nav_msgs::GridCells` CDR buffer.
///
/// Cell centre points are accessed by index via `cell()`; `size()` reports
/// the count. Construct messages with `GridCellsBuilder`.

namespace nav_msgs {
class GridCellsView
    : public detail::ViewBase<GridCellsView, detail::GridCellsTraits> {
    using Base = detail::ViewBase<GridCellsView, detail::GridCellsTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    [[nodiscard]] Time stamp() const noexcept {
        return {nav_msgs_grid_cells_get_stamp_sec(handle()),
                nav_msgs_grid_cells_get_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return nav_msgs_grid_cells_get_frame_id(handle());
    }
    /// @brief Width of each cell in metres.
    [[nodiscard]] float cell_width() const noexcept {
        return nav_msgs_grid_cells_get_cell_width(handle());
    }
    /// @brief Height of each cell in metres.
    [[nodiscard]] float cell_height() const noexcept {
        return nav_msgs_grid_cells_get_cell_height(handle());
    }
    /// @brief Number of cell centre points.
    [[nodiscard]] std::size_t size() const noexcept {
        return nav_msgs_grid_cells_get_len(handle());
    }
    /// @brief True when there are no cells.
    [[nodiscard]] bool empty() const noexcept { return size() == 0; }

    /// @brief Get a cell centre point by index.
    /// @param index Zero-based cell index in `[0, size())`.
    /// @return The cell centre as a `Point`, or an Error (`EINVAL`) if the
    ///         index is out of range.
    [[nodiscard]] expected<Point, Error> cell(std::size_t index) const noexcept {
        Point p;
        if (nav_msgs_grid_cells_get_cell(handle(), index, &p.x, &p.y, &p.z) != 0)
            return unexpected<Error>(Error::from_errno("nav_msgs_grid_cells_get_cell"));
        return p;
    }
};
} // namespace nav_msgs

// ---------------------------------------------------------------------------
// nav_msgs - OccupancyGrid (view; construct via OccupancyGridBuilder)
// ---------------------------------------------------------------------------

/// @brief Zero-copy view of a `nav_msgs::OccupancyGrid` CDR buffer.
///
/// `data()` borrows the occupancy values directly from the backing CDR
/// buffer (one `std::int8_t` per cell, row-major). Construct messages with
/// `OccupancyGridBuilder`.

namespace nav_msgs {
class OccupancyGridView
    : public detail::ViewBase<OccupancyGridView, detail::OccupancyGridTraits> {
    using Base = detail::ViewBase<OccupancyGridView, detail::OccupancyGridTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    [[nodiscard]] Time stamp() const noexcept {
        return {nav_msgs_occupancy_grid_get_stamp_sec(handle()),
                nav_msgs_occupancy_grid_get_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return nav_msgs_occupancy_grid_get_frame_id(handle());
    }
    /// @brief The map metadata block (resolution, dimensions, origin).
    [[nodiscard]] MapMetaData info() const noexcept {
        MapMetaData m;
        nav_msgs_occupancy_grid_get_info(handle(),
            &m.map_load_time.sec, &m.map_load_time.nanosec,
            &m.resolution, &m.width, &m.height,
            &m.origin.px, &m.origin.py, &m.origin.pz,
            &m.origin.ox, &m.origin.oy, &m.origin.oz, &m.origin.ow);
        return m;
    }
    /// @brief Number of occupancy cells (width * height).
    [[nodiscard]] std::size_t size() const noexcept {
        return nav_msgs_occupancy_grid_get_data_len(handle());
    }
    /// @brief True when there are no occupancy cells.
    [[nodiscard]] bool empty() const noexcept { return size() == 0; }

    /// @brief Zero-copy view of the occupancy values (one per cell).
    /// @return A span borrowing into the backing CDR buffer; valid for the
    ///         lifetime of this view. Values are in the ROS convention:
    ///         0..100 occupancy probability, -1 for unknown.
    [[nodiscard]] span<const std::int8_t> data() const noexcept {
        return {nav_msgs_occupancy_grid_get_data(handle()),
                nav_msgs_occupancy_grid_get_data_len(handle())};
    }
};
} // namespace nav_msgs

// ---------------------------------------------------------------------------
// nav_msgs - Path (view + forward iterator; construct via PathBuilder)
// ---------------------------------------------------------------------------

/// @brief Zero-copy view of a `nav_msgs::Path` CDR buffer.
///
/// The path's `PoseStamped` sequence is variable-length, so random access
/// via `pose(index)` is O(n) per call (O(n²) over the whole path). For bulk
/// traversal prefer range-based iteration, which wraps the C cursor for a
/// single O(n) pass:
///
/// @code{.cpp}
/// for (const auto& ps : *path_view) {
///     use(ps.stamp, ps.frame_id, ps.pose);
/// }
/// @endcode
///
/// @warning Iterators (and the `std::string_view` `frame_id` they yield)
///          borrow the same CDR buffer as the view and must not outlive it.

namespace nav_msgs {
class PathView : public detail::ViewBase<PathView, detail::PathTraits> {
    using Base = detail::ViewBase<PathView, detail::PathTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief One `PoseStamped` element of a Path.
    ///
    /// `frame_id` borrows from the backing CDR buffer (valid for the view
    /// lifetime); `stamp` and `pose` are plain values.
    struct PoseStamped {
        Time             stamp{};
        std::string_view frame_id{};
        Pose             pose{};
    };

    [[nodiscard]] Time stamp() const noexcept {
        return {nav_msgs_path_get_stamp_sec(handle()),
                nav_msgs_path_get_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return nav_msgs_path_get_frame_id(handle());
    }
    /// @brief Number of poses in the path.
    [[nodiscard]] std::size_t size() const noexcept {
        return nav_msgs_path_get_len(handle());
    }
    /// @brief True when the path has no poses.
    [[nodiscard]] bool empty() const noexcept { return size() == 0; }

    /// @brief Get a `PoseStamped` by index.
    /// @param index Zero-based pose index in `[0, size())`.
    /// @return The pose, or an Error (`EINVAL`) if the index is out of range.
    /// @note O(n) per call — prefer iteration for bulk traversal.
    [[nodiscard]] expected<PoseStamped, Error>
    pose(std::size_t index) const noexcept {
        PoseStamped ps;
        const char* fid = nullptr;
        if (nav_msgs_path_get_pose(handle(), index,
                              &ps.stamp.sec, &ps.stamp.nanosec, &fid,
                              &ps.pose.px, &ps.pose.py, &ps.pose.pz,
                              &ps.pose.ox, &ps.pose.oy, &ps.pose.oz, &ps.pose.ow) != 0)
            return unexpected<Error>(Error::from_errno("nav_msgs_path_get_pose"));
        ps.frame_id = fid ? std::string_view{fid} : std::string_view{};
        return ps;
    }

    /// @brief Single-pass forward input iterator over a Path's poses.
    ///
    /// Wraps the C `nav_msgs_path_iter_*` cursor so that range-based iteration is
    /// a single O(n) pass. The iterator owns the underlying cursor uniquely
    /// (move-only, like the views it borrows from) and frees it on
    /// destruction.
    ///
    /// @warning Must not outlive the `PathView` it was obtained from (nor the
    ///          CDR buffer that view was parsed from). The yielded
    ///          `PoseStamped::frame_id` borrows into that same buffer.
    class iterator {
    public:
        using iterator_category = std::input_iterator_tag;
        using value_type        = PoseStamped;
        using difference_type    = std::ptrdiff_t;
        using pointer            = const PoseStamped*;
        using reference          = const PoseStamped&;

        /// @brief Construct the past-the-end sentinel.
        iterator() noexcept = default;

        /// @brief Begin a fresh cursor over @p view and load the first pose.
        explicit iterator(const nav_msgs_path_t* view) noexcept
            : it_(nav_msgs_path_iter_new(view)) { advance(); }

        iterator(const iterator&)            = delete;
        iterator& operator=(const iterator&) = delete;

        iterator(iterator&& o) noexcept
            : it_(o.it_), cur_(o.cur_), done_(o.done_) {
            o.it_ = nullptr; o.done_ = true;
        }
        iterator& operator=(iterator&& o) noexcept {
            if (this != &o) {
                if (it_) nav_msgs_path_iter_free(it_);
                it_ = o.it_; cur_ = o.cur_; done_ = o.done_;
                o.it_ = nullptr; o.done_ = true;
            }
            return *this;
        }
        ~iterator() { if (it_) nav_msgs_path_iter_free(it_); }

        [[nodiscard]] reference operator*() const noexcept { return cur_; }
        [[nodiscard]] pointer operator->() const noexcept { return &cur_; }

        iterator& operator++() noexcept { advance(); return *this; }

        /// @brief Two iterators compare equal once both are exhausted; this
        ///        is sufficient for the `begin() != end()` range-for idiom.
        [[nodiscard]] bool operator==(const iterator& o) const noexcept {
            return done_ == o.done_;
        }
        [[nodiscard]] bool operator!=(const iterator& o) const noexcept {
            return !(*this == o);
        }

    private:
        void advance() noexcept {
            const char* fid = nullptr;
            int r = nav_msgs_path_iter_next(it_,
                        &cur_.stamp.sec, &cur_.stamp.nanosec, &fid,
                        &cur_.pose.px, &cur_.pose.py, &cur_.pose.pz,
                        &cur_.pose.ox, &cur_.pose.oy, &cur_.pose.oz, &cur_.pose.ow);
            if (r == 1) {
                cur_.frame_id = fid ? std::string_view{fid} : std::string_view{};
                done_ = false;
            } else {
                done_ = true;
            }
        }

        nav_msgs_path_iter_t* it_{nullptr};
        PoseStamped      cur_{};
        bool             done_{true};
    };

    /// @brief Forward iterator to the first pose (single O(n) pass).
    [[nodiscard]] iterator begin() const noexcept { return iterator{handle()}; }
    /// @brief Past-the-end sentinel.
    [[nodiscard]] iterator end() const noexcept { return iterator{}; }
};
} // namespace nav_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - Vibration (view-only)
// ---------------------------------------------------------------------------


namespace edgefirst_msgs {
class VibrationView : public detail::ViewBase<VibrationView, detail::VibrationTraits> {
    using Base = detail::ViewBase<VibrationView, detail::VibrationTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    // measurement_type
    static constexpr std::uint8_t MEASUREMENT_UNKNOWN      = 0;
    static constexpr std::uint8_t MEASUREMENT_RMS          = 1;
    static constexpr std::uint8_t MEASUREMENT_PEAK         = 2;
    static constexpr std::uint8_t MEASUREMENT_PEAK_TO_PEAK = 3;

    // unit
    static constexpr std::uint8_t UNIT_UNKNOWN           = 0;
    static constexpr std::uint8_t UNIT_ACCEL_M_PER_S2    = 1;
    static constexpr std::uint8_t UNIT_ACCEL_G           = 2;
    static constexpr std::uint8_t UNIT_VELOCITY_MM_PER_S = 3;
    static constexpr std::uint8_t UNIT_DISPLACEMENT_UM   = 4;
    static constexpr std::uint8_t UNIT_VELOCITY_IN_PER_S = 5;
    static constexpr std::uint8_t UNIT_DISPLACEMENT_MIL  = 6;

    [[nodiscard]] Time stamp() const noexcept {
        return {edgefirst_msgs_vibration_get_stamp_sec(handle()),
                edgefirst_msgs_vibration_get_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return edgefirst_msgs_vibration_get_frame_id(handle());
    }
    [[nodiscard]] std::uint8_t measurement_type() const noexcept {
        return edgefirst_msgs_vibration_get_measurement_type(handle());
    }
    [[nodiscard]] std::uint8_t unit() const noexcept {
        return edgefirst_msgs_vibration_get_unit(handle());
    }
    [[nodiscard]] float band_lower_hz() const noexcept {
        return edgefirst_msgs_vibration_get_band_lower_hz(handle());
    }
    [[nodiscard]] float band_upper_hz() const noexcept {
        return edgefirst_msgs_vibration_get_band_upper_hz(handle());
    }
    [[nodiscard]] Vector3 vibration() const noexcept {
        Vector3 v;
        edgefirst_msgs_vibration_get_vibration(handle(), &v.x, &v.y, &v.z);
        return v;
    }
    [[nodiscard]] std::uint32_t clipping_len() const noexcept {
        return edgefirst_msgs_vibration_get_clipping_len(handle());
    }
    /// @brief Copy up to `out.size()` clipping counters; returns total count.
    std::uint32_t clipping(span<std::uint32_t> out) const noexcept {
        return edgefirst_msgs_vibration_get_clipping(handle(), out.data(), out.size());
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - Reason (view; construct via ReasonBuilder)
// ---------------------------------------------------------------------------

namespace detail {

/**
 * @internal
 * @brief Constants of `edgefirst_msgs/Reason`.
 */
struct ReasonConstants {
    // code
    static constexpr std::uint16_t CODE_NONE                = 0;
    static constexpr std::uint16_t CODE_GOAL_NOT_FINITE     = 1;
    static constexpr std::uint16_t CODE_GOAL_OUTSIDE_GRID   = 2;
    static constexpr std::uint16_t CODE_GOAL_OUTSIDE_VIEW   = 3;
    static constexpr std::uint16_t CODE_GOAL_BLOCKED        = 4;
    static constexpr std::uint16_t CODE_GOAL_FRAME_UNKNOWN  = 5;
    static constexpr std::uint16_t CODE_GOAL_BEYOND_GRID    = 6;
    static constexpr std::uint16_t CODE_AT_STANDOFF         = 7;
    static constexpr std::uint16_t CODE_PATH_BLOCKED        = 20;
    static constexpr std::uint16_t CODE_NO_OPENING          = 21;
    static constexpr std::uint16_t CODE_START_BLOCKED       = 22;
    static constexpr std::uint16_t CODE_VIEW_OBSTRUCTED     = 23;
    static constexpr std::uint16_t CODE_UNSEEN_FLOOR        = 24;
    static constexpr std::uint16_t CODE_NO_GRID             = 25;
    static constexpr std::uint16_t CODE_GRID_REFUSED        = 26;
    static constexpr std::uint16_t CODE_COLLISION_PREDICTED = 27;
    static constexpr std::uint16_t CODE_PASSAGE_CLOSED      = 28;
    static constexpr std::uint16_t CODE_NEW_GOAL            = 40;
    static constexpr std::uint16_t CODE_REROUTED            = 41;
    static constexpr std::uint16_t CODE_SHORTER_FOUND       = 42;
    static constexpr std::uint16_t CODE_OPENED              = 43;
    static constexpr std::uint16_t CODE_CUT_BACK            = 44;
    static constexpr std::uint16_t CODE_GOAL_CLEARED        = 45;
    static constexpr std::uint16_t CODE_FRAME_CHANGED       = 46;
    static constexpr std::uint16_t CODE_OFF_PATH            = 47;
    static constexpr std::uint16_t CODE_EXTENDED            = 48;
    static constexpr std::uint16_t CODE_TARGET_SET          = 49;
    static constexpr std::uint16_t CODE_TARGET_MOVED        = 50;
    static constexpr std::uint16_t CODE_PASSAGE_OPENED      = 51;
    static constexpr std::uint16_t CODE_WILL_ENTER          = 60;
    static constexpr std::uint16_t CODE_IN_CORRIDOR         = 61;
    static constexpr std::uint16_t CODE_WILL_CLEAR          = 62;
    static constexpr std::uint16_t CODE_HELD                = 63;
    static constexpr std::uint16_t CODE_SURFACE_COST        = 64;
    static constexpr std::uint16_t CODE_YIELD               = 65;
    static constexpr std::uint16_t CODE_TARGET_HIDDEN       = 66;
    static constexpr std::uint16_t CODE_TARGET_LOST         = 67;
    static constexpr std::uint16_t CODE_TARGET_SILENT       = 68;
    static constexpr std::uint16_t CODE_UNSEEN_AHEAD        = 69;
    static constexpr std::uint16_t CODE_KEEPING_VIEW        = 70;
    static constexpr std::uint16_t CODE_PASSAGE_AHEAD       = 71;
    static constexpr std::uint16_t CODE_OBSTACLE_AHEAD      = 80;
    static constexpr std::uint16_t CODE_TURN_BLOCKED        = 81;
    static constexpr std::uint16_t CODE_DYNAMIC_MARGIN      = 82;
    static constexpr std::uint16_t CODE_UNSEEN_DIRECTION    = 83;
    static constexpr std::uint16_t CODE_DATA_STALE          = 84;
    static constexpr std::uint16_t CODE_NO_POSE             = 85;
    static constexpr std::uint16_t CODE_BAD_COMMAND         = 86;
    static constexpr std::uint16_t CODE_OPERATOR_STOP       = 87;
    static constexpr std::uint16_t CODE_WAITING             = 88;
    static constexpr std::uint16_t CODE_NO_PROGRESS         = 89;
    static constexpr std::uint16_t CODE_ARRIVED             = 90;
    static constexpr std::uint16_t CODE_NOT_IN_AUTO         = 91;
    static constexpr std::uint16_t CODE_SPEED_CAPPED        = 92;
    static constexpr std::uint16_t CODE_YIELDING            = 93;
    static constexpr std::uint16_t CODE_TURN_LIMITED        = 94;
    static constexpr std::uint16_t CODE_HOLDING             = 95;
    static constexpr std::uint16_t CODE_AT_PASSAGE          = 96;
    static constexpr std::uint16_t CODE_MANUAL_OVERRIDE     = 97;
    static constexpr std::uint16_t CODE_PREVIEW             = 98;
    static constexpr std::uint16_t CODE_MAP_STARTED         = 100;
    static constexpr std::uint16_t CODE_POSES_STARTED       = 101;
    static constexpr std::uint16_t CODE_POSES_LOST          = 102;
    static constexpr std::uint16_t CODE_POSES_RESTARTED     = 103;

    // subject
    static constexpr std::uint8_t SUBJECT_NONE      = 0;
    static constexpr std::uint8_t SUBJECT_OBSTACLE  = 1;
    static constexpr std::uint8_t SUBJECT_SURFACE   = 2;
    static constexpr std::uint8_t SUBJECT_VOID      = 3;
    static constexpr std::uint8_t SUBJECT_UNSEEN    = 4;
    static constexpr std::uint8_t SUBJECT_HIDDEN    = 5;
    static constexpr std::uint8_t SUBJECT_GRID_EDGE = 6;
    static constexpr std::uint8_t SUBJECT_SENSOR    = 7;
    static constexpr std::uint8_t SUBJECT_TARGET    = 8;
    static constexpr std::uint8_t SUBJECT_PASSAGE   = 9;

    // motion
    static constexpr std::uint8_t MOTION_UNKNOWN    = 0;
    static constexpr std::uint8_t MOTION_STATIONARY = 1;
    static constexpr std::uint8_t MOTION_TOWARDS    = 2;
    static constexpr std::uint8_t MOTION_AWAY       = 3;
    static constexpr std::uint8_t MOTION_CROSSING   = 4;
    static constexpr std::uint8_t MOTION_ALONG      = 5;
    static constexpr std::uint8_t MOTION_AGAINST    = 6;

    // side
    static constexpr std::uint8_t SIDE_UNKNOWN = 0;
    static constexpr std::uint8_t SIDE_LEFT    = 1;
    static constexpr std::uint8_t SIDE_RIGHT   = 2;
    static constexpr std::uint8_t SIDE_AHEAD   = 3;
};

/**
 * @internal
 * @brief CRTP mixin providing every Reason field accessor.
 *
 * Shared by the owning `ReasonView` and the parent-borrowed
 * `BorrowedReasonView`. `Derived` supplies `reason_handle()` returning
 * `const edgefirst_msgs_reason_t*`.
 */
template <typename Derived>
class ReasonAccessors : public ReasonConstants {
    [[nodiscard]] const edgefirst_msgs_reason_t* h() const noexcept {
        return static_cast<const Derived*>(this)->reason_handle();
    }

public:
    /// @brief One of the `CODE_*` values; `CODE_NONE` is no reason.
    [[nodiscard]] std::uint16_t code()     const noexcept { return edgefirst_msgs_reason_get_code(h()); }
    /// @brief One of the `SUBJECT_*` values.
    [[nodiscard]] std::uint8_t  subject()  const noexcept { return edgefirst_msgs_reason_get_subject(h()); }
    /// @brief One of the `MOTION_*` values.
    [[nodiscard]] std::uint8_t  motion()   const noexcept { return edgefirst_msgs_reason_get_motion(h()); }
    /// @brief One of the `SIDE_*` values.
    [[nodiscard]] std::uint8_t  side()     const noexcept { return edgefirst_msgs_reason_get_side(h()); }
    /// @brief Label of the subject's class; empty when unset.
    /// @warning Borrows the CDR buffer.
    [[nodiscard]] std::string_view label() const noexcept { return edgefirst_msgs_reason_get_label(h()); }
    /// @brief Identity of the subject; 0 when unset.
    ///
    /// `ObstacleTrack.id` for `SUBJECT_OBSTACLE`, `Target.id` for
    /// `SUBJECT_TARGET`, and `Passage.id` among the costmap's passages for
    /// `SUBJECT_PASSAGE`.
    [[nodiscard]] std::uint32_t subject_id() const noexcept { return edgefirst_msgs_reason_get_subject_id(h()); }
    /// @brief Position of the subject; NaN components when unset.
    [[nodiscard]] geometry_msgs::Point position() const noexcept {
        geometry_msgs::Point p;
        edgefirst_msgs_reason_get_position(h(), &p.x, &p.y, &p.z);
        return p;
    }
    /// @brief Distance in metres from the base to the subject along the floor; NaN when unset.
    [[nodiscard]] float distance() const noexcept { return edgefirst_msgs_reason_get_distance(h()); }
    /// @brief Distance in metres along the published path from its start; NaN when unset.
    [[nodiscard]] float along()    const noexcept { return edgefirst_msgs_reason_get_along(h()); }
    /// @brief Seconds until the subject reaches the path's corridor; NaN when unset.
    [[nodiscard]] float time_in()  const noexcept { return edgefirst_msgs_reason_get_time_in(h()); }
    /// @brief Seconds until the subject has left the path's corridor; NaN when unset.
    [[nodiscard]] float time_out() const noexcept { return edgefirst_msgs_reason_get_time_out(h()); }
    /// @brief Seconds until the base reaches the point `along` the path; NaN when unset.
    [[nodiscard]] float eta()      const noexcept { return edgefirst_msgs_reason_get_eta(h()); }
    /// @brief Magnitude of the code, in the unit the code names; NaN when unset.
    [[nodiscard]] float value()    const noexcept { return edgefirst_msgs_reason_get_value(h()); }
    /// @brief Threshold `value()` was compared with; NaN when unset.
    [[nodiscard]] float limit()    const noexcept { return edgefirst_msgs_reason_get_limit(h()); }
};

} // namespace detail

/**
 * @brief A Reason borrowed from its status message.
 *
 * Returned by `CostmapStatusView::last_change()`,
 * `PlannerStatusView::cause()`, `PlannerStatusView::last_change()`,
 * iteration of `PlannerStatusView::advisories()` and
 * `ControllerStatusView::reason()`. The handle is owned by the status view;
 * it must NOT be freed and must not outlive that view.
 *
 * @warning Do not store past the lifetime of the parent view.
 */
class BorrowedReasonView : public detail::ReasonAccessors<BorrowedReasonView> {
    friend class detail::ReasonAccessors<BorrowedReasonView>;
    [[nodiscard]] const edgefirst_msgs_reason_t* reason_handle() const noexcept { return handle_; }

public:
    BorrowedReasonView() = delete;                                    ///< @brief Deleted: requires a valid handle.
    BorrowedReasonView(const BorrowedReasonView&) = default;          ///< @brief Trivial copy constructor.
    BorrowedReasonView& operator=(const BorrowedReasonView&) = delete;  ///< @brief Deleted: prevents storing past parent lifetime.
    BorrowedReasonView(BorrowedReasonView&&) = default;               ///< @brief Trivial move constructor.
    BorrowedReasonView& operator=(BorrowedReasonView&&) = delete;     ///< @brief Deleted: prevents reassignment.

    /// @brief Wrap a borrowed child handle.
    /// @param h Non-null borrowed `edgefirst_msgs_reason_t*` owned by the status view.
    explicit BorrowedReasonView(const edgefirst_msgs_reason_t* h) noexcept : handle_(h) {}

private:
    const edgefirst_msgs_reason_t* handle_;
};

namespace edgefirst_msgs {
/// @brief Owning view over a standalone `edgefirst_msgs/Reason` message.
///
/// Why a navigation service is in a state or changed its output.
///
/// Experimental: draft schema for testing the navigation prototype; fields,
/// constants and the CDR layout are likely to change, including breaking
/// changes, until the schema is finalized.
class ReasonView : public detail::ViewBaseNoCdr<ReasonView, detail::ReasonTraits>,
                   public detail::ReasonAccessors<ReasonView> {
    using Base = detail::ViewBaseNoCdr<ReasonView, detail::ReasonTraits>;
    friend Base;
    friend class detail::ReasonAccessors<ReasonView>;
    using Base::Base;

    [[nodiscard]] const edgefirst_msgs_reason_t* reason_handle() const noexcept { return handle(); }

public:
    using Base::from_cdr;
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - Target (view; construct via TargetBuilder)
// ---------------------------------------------------------------------------

namespace detail {

/**
 * @internal
 * @brief Constants of `edgefirst_msgs/Target`.
 */
struct TargetConstants {
    // state
    static constexpr std::uint8_t STATE_NONE      = 0;
    static constexpr std::uint8_t STATE_OBSERVED  = 1;
    static constexpr std::uint8_t STATE_PREDICTED = 2;
    static constexpr std::uint8_t STATE_LOST      = 3;

    // sources
    static constexpr std::uint8_t SOURCE_LIDAR    = 1;
    static constexpr std::uint8_t SOURCE_CAMERA   = 2;
    static constexpr std::uint8_t SOURCE_RADAR    = 4;
    static constexpr std::uint8_t SOURCE_MARKER   = 8;
    static constexpr std::uint8_t SOURCE_RADIO    = 16;
    static constexpr std::uint8_t SOURCE_OPERATOR = 32;
};

/**
 * @internal
 * @brief CRTP mixin providing every Target field accessor.
 *
 * Shared by the owning `TargetView` and the parent-borrowed
 * `BorrowedTargetView`. `Derived` supplies `target_handle()` returning
 * `const edgefirst_msgs_target_t*`.
 */
template <typename Derived>
class TargetAccessors : public TargetConstants {
    [[nodiscard]] const edgefirst_msgs_target_t* h() const noexcept {
        return static_cast<const Derived*>(this)->target_handle();
    }

public:
    /// @brief Time the position is for.
    [[nodiscard]] Time stamp() const noexcept {
        return {edgefirst_msgs_target_get_stamp_sec(h()),
                edgefirst_msgs_target_get_stamp_nanosec(h())};
    }
    /// @brief Frame of `position()` and `velocity()`.
    /// @warning Borrows the CDR buffer.
    [[nodiscard]] std::string_view frame_id() const noexcept { return edgefirst_msgs_target_get_frame_id(h()); }
    /// @brief Identity of the target, chosen by its publisher.
    [[nodiscard]] std::uint32_t id() const noexcept { return edgefirst_msgs_target_get_id(h()); }
    /// @brief One of the `STATE_*` values; `STATE_NONE` is no target.
    [[nodiscard]] std::uint8_t state() const noexcept { return edgefirst_msgs_target_get_state(h()); }
    /// @brief Bitmask of `SOURCE_*` values.
    [[nodiscard]] std::uint8_t sources() const noexcept { return edgefirst_msgs_target_get_sources(h()); }
    /// @brief Label of the target's class; empty when unknown.
    /// @warning Borrows the CDR buffer.
    [[nodiscard]] std::string_view label() const noexcept { return edgefirst_msgs_target_get_label(h()); }
    /// @brief Confidence from 0 to 1 that the estimate is of the intended target; NaN when unknown.
    [[nodiscard]] float confidence() const noexcept { return edgefirst_msgs_target_get_confidence(h()); }
    /// @brief `ObstacleTrack.id` of the target among the costmap's tracks; 0 when unknown.
    [[nodiscard]] std::uint32_t track_id() const noexcept { return edgefirst_msgs_target_get_track_id(h()); }
    /// @brief Position of the centre of the target; NaN components when unknown.
    [[nodiscard]] geometry_msgs::Point position() const noexcept {
        geometry_msgs::Point p;
        edgefirst_msgs_target_get_position(h(), &p.x, &p.y, &p.z);
        return p;
    }
    /// @brief Velocity in m/s; NaN components when unknown.
    [[nodiscard]] geometry_msgs::Vector3 velocity() const noexcept {
        geometry_msgs::Vector3 v;
        edgefirst_msgs_target_get_velocity(h(), &v.x, &v.y, &v.z);
        return v;
    }
    /// @brief Covariance of position in x and y, 2 by 2, row-major, in m².
    [[nodiscard]] std::array<float, 4> position_covariance() const noexcept {
        std::array<float, 4> cov{};
        edgefirst_msgs_target_get_position_covariance(h(), cov.data());
        return cov;
    }
    /// @brief Radius in metres of the target on the floor; NaN when unknown.
    [[nodiscard]] float radius() const noexcept { return edgefirst_msgs_target_get_radius(h()); }
    /// @brief Distance in metres to keep from `position()`; 0 to go to it, NaN for the receiver's setting.
    [[nodiscard]] float standoff() const noexcept { return edgefirst_msgs_target_get_standoff(h()); }
    /// @brief Seconds since the target was last observed, 0 while observed; NaN when unknown.
    [[nodiscard]] float unseen() const noexcept { return edgefirst_msgs_target_get_unseen(h()); }
};

} // namespace detail

/**
 * @brief A Target borrowed from its status message.
 *
 * Returned by `PlannerStatusView::target()`. The handle is owned by the
 * status view; it must NOT be freed and must not outlive that view.
 *
 * @warning Do not store past the lifetime of the parent view.
 */
class BorrowedTargetView : public detail::TargetAccessors<BorrowedTargetView> {
    friend class detail::TargetAccessors<BorrowedTargetView>;
    [[nodiscard]] const edgefirst_msgs_target_t* target_handle() const noexcept { return handle_; }

public:
    BorrowedTargetView() = delete;                                    ///< @brief Deleted: requires a valid handle.
    BorrowedTargetView(const BorrowedTargetView&) = default;          ///< @brief Trivial copy constructor.
    BorrowedTargetView& operator=(const BorrowedTargetView&) = delete;  ///< @brief Deleted: prevents storing past parent lifetime.
    BorrowedTargetView(BorrowedTargetView&&) = default;               ///< @brief Trivial move constructor.
    BorrowedTargetView& operator=(BorrowedTargetView&&) = delete;     ///< @brief Deleted: prevents reassignment.

    /// @brief Wrap a borrowed child handle.
    /// @param h Non-null borrowed `edgefirst_msgs_target_t*` owned by the status view.
    explicit BorrowedTargetView(const edgefirst_msgs_target_t* h) noexcept : handle_(h) {}

private:
    const edgefirst_msgs_target_t* handle_;
};

namespace edgefirst_msgs {
/// @brief Owning view over a standalone `edgefirst_msgs/Target` message.
///
/// Something for the robot to go to and stay near.
///
/// Experimental: draft schema for testing the navigation prototype; fields,
/// constants and the CDR layout are likely to change, including breaking
/// changes, until the schema is finalized.
class TargetView : public detail::ViewBase<TargetView, detail::TargetTraits>,
                   public detail::TargetAccessors<TargetView> {
    using Base = detail::ViewBase<TargetView, detail::TargetTraits>;
    friend Base;
    friend class detail::TargetAccessors<TargetView>;
    using Base::Base;

    [[nodiscard]] const edgefirst_msgs_target_t* target_handle() const noexcept { return handle(); }

public:
    using Base::from_cdr;
    using Base::as_cdr;
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - CostmapStatus (view-only)
// ---------------------------------------------------------------------------

namespace edgefirst_msgs {
/// @brief Zero-copy view over an `edgefirst_msgs/CostmapStatus` CDR buffer.
///
/// Counters and state published by the costmap service with each grid.
///
/// Experimental: draft schema for testing the navigation prototype; fields,
/// constants and the CDR layout are likely to change, including breaking
/// changes, until the schema is finalized.
class CostmapStatusView : public detail::ViewBase<CostmapStatusView, detail::CostmapStatusTraits> {
    using Base = detail::ViewBase<CostmapStatusView, detail::CostmapStatusTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    // flags
    static constexpr std::uint32_t FLAG_POSE_EXTRAPOLATED = 1;
    static constexpr std::uint32_t FLAG_SINGLE_SCAN       = 2;
    static constexpr std::uint32_t FLAG_CLASS_MISS        = 4;
    static constexpr std::uint32_t FLAG_OBSTRUCTED        = 8;

    // pose_source
    static constexpr std::uint8_t POSE_SOURCE_UNKNOWN  = 0;
    static constexpr std::uint8_t POSE_SOURCE_ODOMETRY = 1;
    static constexpr std::uint8_t POSE_SOURCE_EXTERNAL = 2;
    static constexpr std::uint8_t POSE_SOURCE_STATIC   = 3;
    static constexpr std::uint8_t POSE_SOURCE_NONE     = 4;

    // source_mode
    static constexpr std::uint8_t SOURCE_UNKNOWN      = 0;
    static constexpr std::uint8_t SOURCE_LIDAR_CAMERA = 1;
    static constexpr std::uint8_t SOURCE_LIDAR        = 2;
    static constexpr std::uint8_t SOURCE_CAMERA       = 3;
    static constexpr std::uint8_t SOURCE_NONE         = 4;

    // lidar_health / camera_health / imu_health
    static constexpr std::uint8_t HEALTH_UNKNOWN = 0;
    static constexpr std::uint8_t HEALTH_OK      = 1;
    static constexpr std::uint8_t HEALTH_STALE   = 2;
    static constexpr std::uint8_t HEALTH_MISSING = 3;

    [[nodiscard]] Time stamp() const noexcept {
        return {edgefirst_msgs_costmap_status_get_stamp_sec(handle()),
                edgefirst_msgs_costmap_status_get_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return edgefirst_msgs_costmap_status_get_frame_id(handle());
    }
    [[nodiscard]] Time reset_stamp() const noexcept {
        return {edgefirst_msgs_costmap_status_get_reset_stamp_sec(handle()),
                edgefirst_msgs_costmap_status_get_reset_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::uint32_t scans_processed() const noexcept {
        return edgefirst_msgs_costmap_status_get_scans_processed(handle());
    }
    [[nodiscard]] std::uint32_t scans_skipped() const noexcept {
        return edgefirst_msgs_costmap_status_get_scans_skipped(handle());
    }
    [[nodiscard]] std::uint32_t scans_dropped() const noexcept {
        return edgefirst_msgs_costmap_status_get_scans_dropped(handle());
    }
    [[nodiscard]] std::uint32_t class_misses() const noexcept {
        return edgefirst_msgs_costmap_status_get_class_misses(handle());
    }
    [[nodiscard]] std::uint32_t conflicts() const noexcept {
        return edgefirst_msgs_costmap_status_get_conflicts(handle());
    }
    [[nodiscard]] std::uint32_t flags() const noexcept {
        return edgefirst_msgs_costmap_status_get_flags(handle());
    }
    [[nodiscard]] float trusted_range() const noexcept {
        return edgefirst_msgs_costmap_status_get_trusted_range(handle());
    }
    [[nodiscard]] std::uint8_t pose_source() const noexcept {
        return edgefirst_msgs_costmap_status_get_pose_source(handle());
    }
    [[nodiscard]] std::uint8_t source_mode() const noexcept {
        return edgefirst_msgs_costmap_status_get_source_mode(handle());
    }
    [[nodiscard]] std::uint8_t lidar_health() const noexcept {
        return edgefirst_msgs_costmap_status_get_lidar_health(handle());
    }
    [[nodiscard]] std::uint8_t camera_health() const noexcept {
        return edgefirst_msgs_costmap_status_get_camera_health(handle());
    }
    [[nodiscard]] std::uint8_t imu_health() const noexcept {
        return edgefirst_msgs_costmap_status_get_imu_health(handle());
    }
    [[nodiscard]] Time map_stamp() const noexcept {
        return {edgefirst_msgs_costmap_status_get_map_stamp_sec(handle()),
                edgefirst_msgs_costmap_status_get_map_stamp_nanosec(handle())};
    }
    /// @brief Why the map last began again.
    /// @return A `BorrowedReasonView` valid only while this view is alive.
    [[nodiscard]] BorrowedReasonView last_change() const noexcept {
        return BorrowedReasonView{edgefirst_msgs_costmap_status_get_last_change(handle())};
    }
    [[nodiscard]] Time last_change_stamp() const noexcept {
        return {edgefirst_msgs_costmap_status_get_last_change_stamp_sec(handle()),
                edgefirst_msgs_costmap_status_get_last_change_stamp_nanosec(handle())};
    }
    [[nodiscard]] float blind_range() const noexcept {
        return edgefirst_msgs_costmap_status_get_blind_range(handle());
    }
    [[nodiscard]] std::uint32_t tracks() const noexcept {
        return edgefirst_msgs_costmap_status_get_tracks(handle());
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - PlannerStatus (view-only)
// ---------------------------------------------------------------------------

namespace edgefirst_msgs {
/// @brief Zero-copy view over an `edgefirst_msgs/PlannerStatus` CDR buffer.
///
/// Counters and state published by the planner service each planning cycle.
///
/// Experimental: draft schema for testing the navigation prototype; fields,
/// constants and the CDR layout are likely to change, including breaking
/// changes, until the schema is finalized.
class PlannerStatusView : public detail::ViewBase<PlannerStatusView, detail::PlannerStatusTraits> {
    using Base = detail::ViewBase<PlannerStatusView, detail::PlannerStatusTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    // state
    static constexpr std::uint8_t STATE_UNKNOWN      = 0;
    static constexpr std::uint8_t STATE_NO_GOAL      = 1;
    static constexpr std::uint8_t STATE_PLANNING     = 2;
    static constexpr std::uint8_t STATE_FOLLOWING    = 3;
    static constexpr std::uint8_t STATE_REPLANNING   = 4;
    static constexpr std::uint8_t STATE_NO_PATH      = 5;
    static constexpr std::uint8_t STATE_GOAL_BLOCKED = 6;
    static constexpr std::uint8_t STATE_GOAL_REFUSED = 7;
    static constexpr std::uint8_t STATE_AT_TARGET    = 8;

    // speed_limit_term
    static constexpr std::uint8_t TERM_NONE              = 0;
    static constexpr std::uint8_t TERM_STOPPING_DISTANCE = 1;
    static constexpr std::uint8_t TERM_TIME_TO_COLLISION = 2;
    static constexpr std::uint8_t TERM_CLEARANCE         = 3;
    static constexpr std::uint8_t TERM_CURVATURE         = 4;
    static constexpr std::uint8_t TERM_YIELD             = 5;
    static constexpr std::uint8_t TERM_SEEN_FLOOR        = 6;
    static constexpr std::uint8_t TERM_TARGET            = 7;
    static constexpr std::uint8_t TERM_PASSAGE           = 8;

    [[nodiscard]] Time stamp() const noexcept {
        return {edgefirst_msgs_planner_status_get_stamp_sec(handle()),
                edgefirst_msgs_planner_status_get_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return edgefirst_msgs_planner_status_get_frame_id(handle());
    }
    [[nodiscard]] Time reset_stamp() const noexcept {
        return {edgefirst_msgs_planner_status_get_reset_stamp_sec(handle()),
                edgefirst_msgs_planner_status_get_reset_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::uint32_t plans() const noexcept {
        return edgefirst_msgs_planner_status_get_plans(handle());
    }
    [[nodiscard]] std::uint32_t failed_checks() const noexcept {
        return edgefirst_msgs_planner_status_get_failed_checks(handle());
    }
    [[nodiscard]] std::uint32_t inputs_skipped() const noexcept {
        return edgefirst_msgs_planner_status_get_inputs_skipped(handle());
    }
    [[nodiscard]] float known_free_length() const noexcept {
        return edgefirst_msgs_planner_status_get_known_free_length(handle());
    }
    [[nodiscard]] float speed_limit() const noexcept {
        return edgefirst_msgs_planner_status_get_speed_limit(handle());
    }
    [[nodiscard]] float time_to_collision() const noexcept {
        return edgefirst_msgs_planner_status_get_time_to_collision(handle());
    }
    [[nodiscard]] std::uint8_t state() const noexcept {
        return edgefirst_msgs_planner_status_get_state(handle());
    }
    [[nodiscard]] std::uint8_t speed_limit_term() const noexcept {
        return edgefirst_msgs_planner_status_get_speed_limit_term(handle());
    }
    [[nodiscard]] std::uint32_t changes() const noexcept {
        return edgefirst_msgs_planner_status_get_changes(handle());
    }
    [[nodiscard]] std::uint32_t reroutes() const noexcept {
        return edgefirst_msgs_planner_status_get_reroutes(handle());
    }
    [[nodiscard]] std::uint32_t holds() const noexcept {
        return edgefirst_msgs_planner_status_get_holds(handle());
    }
    [[nodiscard]] float length() const noexcept {
        return edgefirst_msgs_planner_status_get_length(handle());
    }
    [[nodiscard]] float cost() const noexcept {
        return edgefirst_msgs_planner_status_get_cost(handle());
    }
    /// @brief Why the state is not `STATE_FOLLOWING`; code 0 when it is.
    /// @return A `BorrowedReasonView` valid only while this view is alive.
    [[nodiscard]] BorrowedReasonView cause() const noexcept {
        return BorrowedReasonView{edgefirst_msgs_planner_status_get_cause(handle())};
    }
    /// @brief Why the published path last changed.
    /// @return A `BorrowedReasonView` valid only while this view is alive.
    [[nodiscard]] BorrowedReasonView last_change() const noexcept {
        return BorrowedReasonView{edgefirst_msgs_planner_status_get_last_change(handle())};
    }
    [[nodiscard]] Time last_change_stamp() const noexcept {
        return {edgefirst_msgs_planner_status_get_last_change_stamp_sec(handle()),
                edgefirst_msgs_planner_status_get_last_change_stamp_nanosec(handle())};
    }
    /// @brief Number of advisories in this message.
    [[nodiscard]] std::uint32_t advisories_len() const noexcept {
        return edgefirst_msgs_planner_status_get_advisories_len(handle());
    }
    /// @brief Range adaptor over the advisories, soonest first.
    /// @return A `detail::ChildRange` yielding `BorrowedReasonView`
    ///         elements; each yielded child borrows into this view's CDR
    ///         buffer and is only valid while this view is alive.
    [[nodiscard]] auto advisories() const noexcept {
        return detail::ChildRange<edgefirst_msgs_planner_status_t,
                                  BorrowedReasonView,
                                  decltype(&edgefirst_msgs_planner_status_get_advisory)>{
            handle(),
            edgefirst_msgs_planner_status_get_advisories_len(handle()),
            edgefirst_msgs_planner_status_get_advisory
        };
    }
    /// @brief Nearest position a blocked or refused goal could be moved to;
    ///        NaN components when there is none.
    [[nodiscard]] geometry_msgs::Point suggested_goal() const noexcept {
        geometry_msgs::Point p;
        edgefirst_msgs_planner_status_get_suggested_goal(handle(), &p.x, &p.y, &p.z);
        return p;
    }
    /// @brief The target the planner holds, placed in the header frame;
    ///        `state()` is `TargetView::STATE_NONE` when there is none.
    /// @return A `BorrowedTargetView` valid only while this view is alive.
    [[nodiscard]] BorrowedTargetView target() const noexcept {
        return BorrowedTargetView{edgefirst_msgs_planner_status_get_target(handle())};
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - ObstacleTrack (view; construct via ObstacleTrackBuilder)
// ---------------------------------------------------------------------------

namespace detail {

/**
 * @internal
 * @brief Constants of `edgefirst_msgs/ObstacleTrack`.
 */
struct ObstacleTrackConstants {
    // state
    static constexpr std::uint8_t STATE_UNKNOWN   = 0;
    static constexpr std::uint8_t STATE_TENTATIVE = 1;
    static constexpr std::uint8_t STATE_CONFIRMED = 2;
    static constexpr std::uint8_t STATE_COASTING  = 3;

    // sources bitmask
    static constexpr std::uint8_t SOURCE_LIDAR  = 1;
    static constexpr std::uint8_t SOURCE_CAMERA = 2;
    static constexpr std::uint8_t SOURCE_RADAR  = 4;
};

/**
 * @internal
 * @brief CRTP mixin providing every ObstacleTrack field accessor.
 *
 * Shared by the owning `ObstacleTrackView` and the parent-borrowed
 * `BorrowedObstacleTrackView`. `Derived` supplies `track_handle()` returning
 * `const edgefirst_msgs_obstacle_track_t*`.
 */
template <typename Derived>
class ObstacleTrackAccessors : public ObstacleTrackConstants {
    [[nodiscard]] const edgefirst_msgs_obstacle_track_t* h() const noexcept {
        return static_cast<const Derived*>(this)->track_handle();
    }

public:
    /// @brief Identity of the track.
    [[nodiscard]] std::uint32_t id() const noexcept { return edgefirst_msgs_obstacle_track_get_id(h()); }
    /// @brief The vision model's track of the same object; 0 when there is none.
    [[nodiscard]] std::uint32_t camera_track_id() const noexcept { return edgefirst_msgs_obstacle_track_get_camera_track_id(h()); }
    /// @brief One of the `STATE_*` values.
    [[nodiscard]] std::uint8_t state() const noexcept { return edgefirst_msgs_obstacle_track_get_state(h()); }
    /// @brief Bitmask of `SOURCE_*` values.
    [[nodiscard]] std::uint8_t sources() const noexcept { return edgefirst_msgs_obstacle_track_get_sources(h()); }
    /// @brief True when the object is expected to move.
    [[nodiscard]] bool dynamic() const noexcept { return edgefirst_msgs_obstacle_track_get_dynamic(h()); }
    /// @brief Label of the object's class; empty when unknown.
    /// @warning Borrows the CDR buffer.
    [[nodiscard]] std::string_view label() const noexcept { return edgefirst_msgs_obstacle_track_get_label(h()); }
    /// @brief Share of the track's points that carried the label, 0 to 1; NaN when unknown.
    [[nodiscard]] float confidence() const noexcept { return edgefirst_msgs_obstacle_track_get_confidence(h()); }
    /// @brief Position of the centre of the track.
    [[nodiscard]] geometry_msgs::Point position() const noexcept {
        geometry_msgs::Point p;
        edgefirst_msgs_obstacle_track_get_position(h(), &p.x, &p.y, &p.z);
        return p;
    }
    /// @brief Velocity in m/s; NaN components until known.
    [[nodiscard]] geometry_msgs::Vector3 velocity() const noexcept {
        geometry_msgs::Vector3 v;
        edgefirst_msgs_obstacle_track_get_velocity(h(), &v.x, &v.y, &v.z);
        return v;
    }
    /// @brief Covariance of position in x and y, 2 by 2, row-major, in m².
    [[nodiscard]] std::array<float, 4> position_covariance() const noexcept {
        std::array<float, 4> cov{};
        edgefirst_msgs_obstacle_track_get_position_covariance(h(), cov.data());
        return cov;
    }
    /// @brief Covariance of velocity in x and y, 2 by 2, row-major, in (m/s)².
    [[nodiscard]] std::array<float, 4> velocity_covariance() const noexcept {
        std::array<float, 4> cov{};
        edgefirst_msgs_obstacle_track_get_velocity_covariance(h(), cov.data());
        return cov;
    }
    /// @brief Radius in metres of the circle on the floor that holds the object; NaN when unknown.
    [[nodiscard]] float radius() const noexcept { return edgefirst_msgs_obstacle_track_get_radius(h()); }
    /// @brief Radius in metres the object's class is expected to have; NaN when unknown.
    [[nodiscard]] float expected_radius() const noexcept { return edgefirst_msgs_obstacle_track_get_expected_radius(h()); }
    /// @brief Length in metres, along heading, of the box on the floor that holds the object; NaN when unknown.
    [[nodiscard]] float length() const noexcept { return edgefirst_msgs_obstacle_track_get_length(h()); }
    /// @brief Width in metres, across heading, of the box on the floor that holds the object; NaN when unknown.
    [[nodiscard]] float width() const noexcept { return edgefirst_msgs_obstacle_track_get_width(h()); }
    /// @brief Direction of the box's length, in radians about z from the frame's x axis towards its y axis; NaN when unknown.
    [[nodiscard]] float heading() const noexcept { return edgefirst_msgs_obstacle_track_get_heading(h()); }
    /// @brief Height in metres of the top of the object above the floor; NaN when unknown.
    [[nodiscard]] float height() const noexcept { return edgefirst_msgs_obstacle_track_get_height(h()); }
    /// @brief Obstacle points of this scan within the radius.
    [[nodiscard]] std::uint32_t points() const noexcept { return edgefirst_msgs_obstacle_track_get_points(h()); }
    /// @brief Seconds since the track began; NaN when unknown.
    [[nodiscard]] float age() const noexcept { return edgefirst_msgs_obstacle_track_get_age(h()); }
    /// @brief Seconds since the track was last matched to a measurement; NaN when unknown.
    [[nodiscard]] float unseen() const noexcept { return edgefirst_msgs_obstacle_track_get_unseen(h()); }
    /// @brief Seconds between the entries of prediction; 0 when there is no prediction.
    [[nodiscard]] float prediction_step() const noexcept { return edgefirst_msgs_obstacle_track_get_prediction_step(h()); }
    /// @brief Number of predicted positions.
    [[nodiscard]] std::uint32_t prediction_len() const noexcept { return edgefirst_msgs_obstacle_track_get_prediction_len(h()); }
    /// @brief The predicted position after `index + 1` steps.
    /// @param index Zero-based index in `[0, prediction_len())`.
    /// @return The position, or an Error (`EINVAL`) if the index is out of
    ///         range.
    [[nodiscard]] expected<geometry_msgs::Point, Error> prediction(std::uint32_t index) const noexcept {
        geometry_msgs::Point p;
        if (edgefirst_msgs_obstacle_track_get_prediction(h(), index, &p.x, &p.y, &p.z) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_obstacle_track_get_prediction"));
        return p;
    }
    /// @brief Standard deviation in metres of each predicted position.
    /// @warning Borrows the CDR buffer.
    [[nodiscard]] span<const float> prediction_sigma() const noexcept {
        std::size_t n = 0;
        const auto* p = edgefirst_msgs_obstacle_track_get_prediction_sigma(h(), &n);
        return {p, n};
    }
};

} // namespace detail

/**
 * @brief An ObstacleTrack borrowed from its ObstacleTrackArray.
 *
 * Yielded by `ObstacleTrackArrayView::tracks()`. The handle is owned by the
 * array view; it must NOT be freed and must not outlive that view.
 *
 * @warning Do not store past the lifetime of the parent view.
 */
class BorrowedObstacleTrackView : public detail::ObstacleTrackAccessors<BorrowedObstacleTrackView> {
    friend class detail::ObstacleTrackAccessors<BorrowedObstacleTrackView>;
    [[nodiscard]] const edgefirst_msgs_obstacle_track_t* track_handle() const noexcept { return handle_; }

public:
    BorrowedObstacleTrackView() = delete;                                    ///< @brief Deleted: requires a valid handle.
    BorrowedObstacleTrackView(const BorrowedObstacleTrackView&) = default;          ///< @brief Trivial copy constructor.
    BorrowedObstacleTrackView& operator=(const BorrowedObstacleTrackView&) = delete;  ///< @brief Deleted: prevents storing past parent lifetime.
    BorrowedObstacleTrackView(BorrowedObstacleTrackView&&) = default;               ///< @brief Trivial move constructor.
    BorrowedObstacleTrackView& operator=(BorrowedObstacleTrackView&&) = delete;     ///< @brief Deleted: prevents reassignment.

    /// @brief Wrap a borrowed child handle.
    /// @param h Non-null borrowed `edgefirst_msgs_obstacle_track_t*` owned by the array view.
    explicit BorrowedObstacleTrackView(const edgefirst_msgs_obstacle_track_t* h) noexcept : handle_(h) {}

private:
    const edgefirst_msgs_obstacle_track_t* handle_;
};

namespace edgefirst_msgs {
/// @brief Owning view over a standalone `edgefirst_msgs/ObstacleTrack` message.
///
/// One object on the floor followed from scan to scan.
///
/// Experimental: draft schema for testing the navigation prototype; fields,
/// constants and the CDR layout are likely to change, including breaking
/// changes, until the schema is finalized.
class ObstacleTrackView : public detail::ViewBaseNoCdr<ObstacleTrackView, detail::ObstacleTrackTraits>,
                          public detail::ObstacleTrackAccessors<ObstacleTrackView> {
    using Base = detail::ViewBaseNoCdr<ObstacleTrackView, detail::ObstacleTrackTraits>;
    friend Base;
    friend class detail::ObstacleTrackAccessors<ObstacleTrackView>;
    using Base::Base;

    [[nodiscard]] const edgefirst_msgs_obstacle_track_t* track_handle() const noexcept { return handle(); }

public:
    using Base::from_cdr;
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - ObstacleTrackArray (view; construct via ObstacleTrackArrayBuilder)
// ---------------------------------------------------------------------------

namespace edgefirst_msgs {
/// @brief Zero-copy view over an `edgefirst_msgs/ObstacleTrackArray` CDR buffer.
///
/// The tracks of one scan.
///
/// Experimental: draft schema for testing the navigation prototype; fields,
/// constants and the CDR layout are likely to change, including breaking
/// changes, until the schema is finalized.
class ObstacleTrackArrayView
    : public detail::ViewBase<ObstacleTrackArrayView, detail::ObstacleTrackArrayTraits> {
    using Base = detail::ViewBase<ObstacleTrackArrayView, detail::ObstacleTrackArrayTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    [[nodiscard]] Time stamp() const noexcept {
        return {edgefirst_msgs_obstacle_track_array_get_stamp_sec(handle()),
                edgefirst_msgs_obstacle_track_array_get_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return edgefirst_msgs_obstacle_track_array_get_frame_id(handle());
    }
    /// @brief Number of tracks in this message.
    [[nodiscard]] std::uint32_t tracks_len() const noexcept {
        return edgefirst_msgs_obstacle_track_array_get_tracks_len(handle());
    }
    /// @brief Range adaptor over the tracks.
    /// @return A `detail::ChildRange` yielding `BorrowedObstacleTrackView`
    ///         elements; each yielded child borrows into this view's CDR
    ///         buffer and is only valid while this view is alive.
    [[nodiscard]] auto tracks() const noexcept {
        return detail::ChildRange<edgefirst_msgs_obstacle_track_array_t,
                                  BorrowedObstacleTrackView,
                                  decltype(&edgefirst_msgs_obstacle_track_array_get_track)>{
            handle(),
            edgefirst_msgs_obstacle_track_array_get_tracks_len(handle()),
            edgefirst_msgs_obstacle_track_array_get_track
        };
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - Passage (view; construct via PassageBuilder)
// ---------------------------------------------------------------------------

namespace detail {

/**
 * @internal
 * @brief Constants of `edgefirst_msgs/Passage`.
 */
struct PassageConstants {
    // kind
    static constexpr std::uint8_t KIND_UNKNOWN        = 0;
    static constexpr std::uint8_t KIND_OPENING        = 1;
    static constexpr std::uint8_t KIND_SWING          = 2;
    static constexpr std::uint8_t KIND_DOUBLE_SWING   = 3;
    static constexpr std::uint8_t KIND_SLIDING        = 4;
    static constexpr std::uint8_t KIND_DOUBLE_SLIDING = 5;
    static constexpr std::uint8_t KIND_RISING         = 6;
    static constexpr std::uint8_t KIND_REVOLVING      = 7;

    // state
    static constexpr std::uint8_t STATE_UNKNOWN     = 0;
    static constexpr std::uint8_t STATE_CLOSED      = 1;
    static constexpr std::uint8_t STATE_OPENING     = 2;
    static constexpr std::uint8_t STATE_OPEN        = 3;
    static constexpr std::uint8_t STATE_CLOSING     = 4;
    static constexpr std::uint8_t STATE_PARTLY_OPEN = 5;

    // sources bitmask
    static constexpr std::uint8_t SOURCE_LIDAR      = 1;
    static constexpr std::uint8_t SOURCE_CAMERA     = 2;
    static constexpr std::uint8_t SOURCE_RADAR      = 4;
    static constexpr std::uint8_t SOURCE_MARKER     = 8;
    static constexpr std::uint8_t SOURCE_RADIO      = 16;
    static constexpr std::uint8_t SOURCE_OPERATOR   = 32;
    static constexpr std::uint8_t SOURCE_MAP        = 64;
    static constexpr std::uint8_t SOURCE_CONTROLLER = 128;

    // opens
    static constexpr std::uint8_t OPENS_UNKNOWN     = 0;
    static constexpr std::uint8_t OPENS_ON_APPROACH = 1;
    static constexpr std::uint8_t OPENS_ON_REQUEST  = 2;
    static constexpr std::uint8_t OPENS_BY_PUSH     = 3;
    static constexpr std::uint8_t OPENS_BY_PERSON   = 4;
    static constexpr std::uint8_t OPENS_NEVER       = 5;
};

/**
 * @internal
 * @brief CRTP mixin providing every Passage field accessor.
 *
 * Shared by the owning `PassageView` and the parent-borrowed
 * `BorrowedPassageView`. `Derived` supplies `passage_handle()` returning
 * `const edgefirst_msgs_passage_t*`.
 */
template <typename Derived>
class PassageAccessors : public PassageConstants {
    [[nodiscard]] const edgefirst_msgs_passage_t* h() const noexcept {
        return static_cast<const Derived*>(this)->passage_handle();
    }

public:
    /// @brief Identity of the passage, chosen by its publisher.
    [[nodiscard]] std::uint32_t id() const noexcept { return edgefirst_msgs_passage_get_id(h()); }
    /// @brief One of the `KIND_*` values.
    [[nodiscard]] std::uint8_t kind() const noexcept { return edgefirst_msgs_passage_get_kind(h()); }
    /// @brief One of the `STATE_*` values.
    [[nodiscard]] std::uint8_t state() const noexcept { return edgefirst_msgs_passage_get_state(h()); }
    /// @brief Bitmask of `SOURCE_*` values.
    [[nodiscard]] std::uint8_t sources() const noexcept { return edgefirst_msgs_passage_get_sources(h()); }
    /// @brief One of the `OPENS_*` values.
    [[nodiscard]] std::uint8_t opens() const noexcept { return edgefirst_msgs_passage_get_opens(h()); }
    /// @brief Label of the passage's class; empty when unknown.
    /// @warning Borrows the CDR buffer.
    [[nodiscard]] std::string_view label() const noexcept { return edgefirst_msgs_passage_get_label(h()); }
    /// @brief Confidence from 0 to 1 that there is a passage here; NaN when unknown.
    [[nodiscard]] float confidence() const noexcept { return edgefirst_msgs_passage_get_confidence(h()); }
    /// @brief First end of the opening; NaN components when unknown.
    [[nodiscard]] geometry_msgs::Point start() const noexcept {
        geometry_msgs::Point p;
        edgefirst_msgs_passage_get_start(h(), &p.x, &p.y, &p.z);
        return p;
    }
    /// @brief Second end of the opening; NaN components when unknown.
    [[nodiscard]] geometry_msgs::Point end() const noexcept {
        geometry_msgs::Point p;
        edgefirst_msgs_passage_get_end(h(), &p.x, &p.y, &p.z);
        return p;
    }
    /// @brief Width in metres open now; NaN when unknown.
    [[nodiscard]] float clear_width() const noexcept { return edgefirst_msgs_passage_get_clear_width(h()); }
    /// @brief Angle in radians a leaf turns about its hinge from closed to fully open; NaN when unknown.
    ///
    /// Positive when the leaf at start opens to the left of the line from
    /// start to end. 0 when no leaf swings.
    [[nodiscard]] float swing() const noexcept { return edgefirst_msgs_passage_get_swing(h()); }
    /// @brief Angle in radians a leaf is turned from closed now, signed as swing; NaN when unknown.
    [[nodiscard]] float angle() const noexcept { return edgefirst_msgs_passage_get_angle(h()); }
    /// @brief Seconds since the passage was last observed; NaN when unknown.
    [[nodiscard]] float unseen() const noexcept { return edgefirst_msgs_passage_get_unseen(h()); }
    /// @brief Seconds since state last changed; NaN when unknown.
    [[nodiscard]] float since_change() const noexcept { return edgefirst_msgs_passage_get_since_change(h()); }
};

} // namespace detail

/**
 * @brief A Passage borrowed from its PassageArray.
 *
 * Yielded by `PassageArrayView::passages()`. The handle is owned by the
 * array view; it must NOT be freed and must not outlive that view.
 *
 * @warning Do not store past the lifetime of the parent view.
 */
class BorrowedPassageView : public detail::PassageAccessors<BorrowedPassageView> {
    friend class detail::PassageAccessors<BorrowedPassageView>;
    [[nodiscard]] const edgefirst_msgs_passage_t* passage_handle() const noexcept { return handle_; }

public:
    BorrowedPassageView() = delete;                                    ///< @brief Deleted: requires a valid handle.
    BorrowedPassageView(const BorrowedPassageView&) = default;          ///< @brief Trivial copy constructor.
    BorrowedPassageView& operator=(const BorrowedPassageView&) = delete;  ///< @brief Deleted: prevents storing past parent lifetime.
    BorrowedPassageView(BorrowedPassageView&&) = default;               ///< @brief Trivial move constructor.
    BorrowedPassageView& operator=(BorrowedPassageView&&) = delete;     ///< @brief Deleted: prevents reassignment.

    /// @brief Wrap a borrowed child handle.
    /// @param h Non-null borrowed `edgefirst_msgs_passage_t*` owned by the array view.
    explicit BorrowedPassageView(const edgefirst_msgs_passage_t* h) noexcept : handle_(h) {}

private:
    const edgefirst_msgs_passage_t* handle_;
};

namespace edgefirst_msgs {
/// @brief Owning view over a standalone `edgefirst_msgs/Passage` message.
///
/// A way through that can be open or closed: a door, a gate, a lift door or
/// a barrier.
///
/// Experimental: draft schema for testing the navigation prototype; fields,
/// constants and the CDR layout are likely to change, including breaking
/// changes, until the schema is finalized.
class PassageView : public detail::ViewBaseNoCdr<PassageView, detail::PassageTraits>,
                    public detail::PassageAccessors<PassageView> {
    using Base = detail::ViewBaseNoCdr<PassageView, detail::PassageTraits>;
    friend Base;
    friend class detail::PassageAccessors<PassageView>;
    using Base::Base;

    [[nodiscard]] const edgefirst_msgs_passage_t* passage_handle() const noexcept { return handle(); }

public:
    using Base::from_cdr;
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - PassageArray (view; construct via PassageArrayBuilder)
// ---------------------------------------------------------------------------

namespace edgefirst_msgs {
/// @brief Zero-copy view over an `edgefirst_msgs/PassageArray` CDR buffer.
///
/// Every passage one source knows.
///
/// Experimental: draft schema for testing the navigation prototype; fields,
/// constants and the CDR layout are likely to change, including breaking
/// changes, until the schema is finalized.
class PassageArrayView
    : public detail::ViewBase<PassageArrayView, detail::PassageArrayTraits> {
    using Base = detail::ViewBase<PassageArrayView, detail::PassageArrayTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    [[nodiscard]] Time stamp() const noexcept {
        return {edgefirst_msgs_passage_array_get_stamp_sec(handle()),
                edgefirst_msgs_passage_array_get_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return edgefirst_msgs_passage_array_get_frame_id(handle());
    }
    /// @brief Name of the publisher.
    /// @warning Borrows the CDR buffer.
    [[nodiscard]] std::string_view source() const noexcept {
        return edgefirst_msgs_passage_array_get_source(handle());
    }
    /// @brief Number of passages in this message.
    [[nodiscard]] std::uint32_t passages_len() const noexcept {
        return edgefirst_msgs_passage_array_get_passages_len(handle());
    }
    /// @brief Range adaptor over the passages.
    /// @return A `detail::ChildRange` yielding `BorrowedPassageView`
    ///         elements; each yielded child borrows into this view's CDR
    ///         buffer and is only valid while this view is alive.
    [[nodiscard]] auto passages() const noexcept {
        return detail::ChildRange<edgefirst_msgs_passage_array_t,
                                  BorrowedPassageView,
                                  decltype(&edgefirst_msgs_passage_array_get_passage)>{
            handle(),
            edgefirst_msgs_passage_array_get_passages_len(handle()),
            edgefirst_msgs_passage_array_get_passage
        };
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - SurfaceGrid (view; construct via SurfaceGridBuilder)
// ---------------------------------------------------------------------------

namespace edgefirst_msgs {
/// @brief Zero-copy view over an `edgefirst_msgs/SurfaceGrid` CDR buffer.
///
/// The class of floor surface in each cell of a costmap grid.
///
/// Experimental: draft schema for testing the navigation prototype; fields,
/// constants and the CDR layout are likely to change, including breaking
/// changes, until the schema is finalized.
class SurfaceGridView
    : public detail::ViewBase<SurfaceGridView, detail::SurfaceGridTraits> {
    using Base = detail::ViewBase<SurfaceGridView, detail::SurfaceGridTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    // cost
    static constexpr std::uint8_t COST_FREE       = 0;
    static constexpr std::uint8_t COST_IMPASSABLE = 100;

    // data
    static constexpr std::uint8_t CLASS_UNKNOWN = 255;

    [[nodiscard]] Time stamp() const noexcept {
        return {edgefirst_msgs_surface_grid_get_stamp_sec(handle()),
                edgefirst_msgs_surface_grid_get_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return edgefirst_msgs_surface_grid_get_frame_id(handle());
    }
    /// @brief The map metadata block (resolution, dimensions, origin).
    [[nodiscard]] nav_msgs::MapMetaData info() const noexcept {
        nav_msgs::MapMetaData m;
        edgefirst_msgs_surface_grid_get_info(handle(),
            &m.map_load_time.sec, &m.map_load_time.nanosec,
            &m.resolution, &m.width, &m.height,
            &m.origin.px, &m.origin.py, &m.origin.pz,
            &m.origin.ox, &m.origin.oy, &m.origin.oz, &m.origin.ow);
        return m;
    }
    /// @brief Number of surface class labels.
    [[nodiscard]] std::uint32_t labels_len() const noexcept {
        return edgefirst_msgs_surface_grid_get_labels_len(handle());
    }
    /// @brief Label of the surface class at an index.
    /// @param index Zero-based index.
    /// @return A `std::string_view` borrowed from the CDR buffer, empty when
    ///         @p index is out of range.
    [[nodiscard]] std::string_view label(std::uint32_t index) const noexcept {
        const char* s = edgefirst_msgs_surface_grid_get_label(handle(), index);
        return s ? std::string_view{s} : std::string_view{};
    }
    /// @brief Cost of crossing each class, indexed as the labels.
    /// @return A span borrowing into the backing CDR buffer; valid for the
    ///         lifetime of this view.
    [[nodiscard]] span<const std::uint8_t> cost() const noexcept {
        std::size_t n = 0;
        const auto* p = edgefirst_msgs_surface_grid_get_cost(handle(), &n);
        return {p, n};
    }
    /// @brief Index into the labels of each cell's class, row-major from the grid's origin.
    /// @return A span borrowing into the backing CDR buffer; valid for the
    ///         lifetime of this view.
    [[nodiscard]] span<const std::uint8_t> data() const noexcept {
        std::size_t n = 0;
        const auto* p = edgefirst_msgs_surface_grid_get_data(handle(), &n);
        return {p, n};
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - LidarInfo (view; construct via LidarInfoBuilder)
// ---------------------------------------------------------------------------

namespace edgefirst_msgs {
/// @brief Zero-copy view over an `edgefirst_msgs/LidarInfo` CDR buffer.
///
/// What a LiDAR is, how it is configured and what it is known to do.
///
/// Experimental: draft schema for testing the navigation prototype; fields,
/// constants and the CDR layout are likely to change, including breaking
/// changes, until the schema is finalized.
class LidarInfoView
    : public detail::ViewBase<LidarInfoView, detail::LidarInfoTraits> {
    using Base = detail::ViewBase<LidarInfoView, detail::LidarInfoTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    // time_sync
    static constexpr std::uint8_t TIME_SYNC_UNKNOWN = 0;
    static constexpr std::uint8_t TIME_SYNC_NONE    = 1;
    static constexpr std::uint8_t TIME_SYNC_PTP     = 2;
    static constexpr std::uint8_t TIME_SYNC_GPTP    = 3;

    [[nodiscard]] Time stamp() const noexcept {
        return {edgefirst_msgs_lidar_info_get_stamp_sec(handle()),
                edgefirst_msgs_lidar_info_get_stamp_nanosec(handle())};
    }
    /// @brief Frame of the sensor's points.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return edgefirst_msgs_lidar_info_get_frame_id(handle());
    }
    /// @brief Family of the device.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view family() const noexcept {
        return edgefirst_msgs_lidar_info_get_family(handle());
    }
    /// @brief Model of the device.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view model() const noexcept {
        return edgefirst_msgs_lidar_info_get_model(handle());
    }
    /// @brief Serial number of the device.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view serial() const noexcept {
        return edgefirst_msgs_lidar_info_get_serial(handle());
    }
    /// @brief Firmware version of the device.
    /// @note Valid only while this view and its backing buffer are alive.
    [[nodiscard]] std::string_view firmware() const noexcept {
        return edgefirst_msgs_lidar_info_get_firmware(handle());
    }
    /// @brief Number of parameter names.
    [[nodiscard]] std::uint32_t parameter_names_len() const noexcept {
        return edgefirst_msgs_lidar_info_get_parameter_names_len(handle());
    }
    /// @brief Name of the parameter at an index.
    /// @param index Zero-based index.
    /// @return A `std::string_view` borrowed from the CDR buffer, empty when
    ///         @p index is out of range.
    [[nodiscard]] std::string_view parameter_name(std::uint32_t index) const noexcept {
        const char* s = edgefirst_msgs_lidar_info_get_parameter_name(handle(), index);
        return s ? std::string_view{s} : std::string_view{};
    }
    /// @brief Number of parameter values.
    [[nodiscard]] std::uint32_t parameter_values_len() const noexcept {
        return edgefirst_msgs_lidar_info_get_parameter_values_len(handle());
    }
    /// @brief Value, as text, of the parameter at an index.
    /// @param index Zero-based index.
    /// @return A `std::string_view` borrowed from the CDR buffer, empty when
    ///         @p index is out of range.
    [[nodiscard]] std::string_view parameter_value(std::uint32_t index) const noexcept {
        const char* s = edgefirst_msgs_lidar_info_get_parameter_value(handle(), index);
        return s ? std::string_view{s} : std::string_view{};
    }
    /// @brief One of the `TIME_SYNC_*` values.
    [[nodiscard]] std::uint8_t time_sync() const noexcept {
        return edgefirst_msgs_lidar_info_get_time_sync(handle());
    }
    /// @brief Scans per second; NaN when unknown.
    [[nodiscard]] float scan_rate() const noexcept {
        return edgefirst_msgs_lidar_info_get_scan_rate(handle());
    }
    /// @brief Seconds from the first point of a scan to its last; NaN when unknown.
    [[nodiscard]] float scan_duration() const noexcept {
        return edgefirst_msgs_lidar_info_get_scan_duration(handle());
    }
    /// @brief Most points a scan holds.
    [[nodiscard]] std::uint32_t points() const noexcept {
        return edgefirst_msgs_lidar_info_get_points(handle());
    }
    /// @brief Points in a row of an organized scan; 0 when the scan is not organized.
    [[nodiscard]] std::uint32_t columns() const noexcept {
        return edgefirst_msgs_lidar_info_get_columns(handle());
    }
    /// @brief Rows of an organized scan; 0 when the scan is not organized.
    [[nodiscard]] std::uint32_t rows() const noexcept {
        return edgefirst_msgs_lidar_info_get_rows(handle());
    }
    /// @brief Returns kept for each ray.
    [[nodiscard]] std::uint8_t returns() const noexcept {
        return edgefirst_msgs_lidar_info_get_returns(handle());
    }
    /// @brief Nearest range measured, in metres; NaN when unknown.
    [[nodiscard]] float range_min() const noexcept {
        return edgefirst_msgs_lidar_info_get_range_min(handle());
    }
    /// @brief Farthest range measured, in metres; NaN when unknown.
    [[nodiscard]] float range_max() const noexcept {
        return edgefirst_msgs_lidar_info_get_range_max(handle());
    }
    /// @brief Lower bound of the horizontal field of view, in radians; NaN when unknown.
    [[nodiscard]] float azimuth_min() const noexcept {
        return edgefirst_msgs_lidar_info_get_azimuth_min(handle());
    }
    /// @brief Upper bound of the horizontal field of view, in radians; NaN when unknown.
    [[nodiscard]] float azimuth_max() const noexcept {
        return edgefirst_msgs_lidar_info_get_azimuth_max(handle());
    }
    /// @brief Lower bound of the vertical field of view where it is widest, in radians; NaN when unknown.
    [[nodiscard]] float elevation_min() const noexcept {
        return edgefirst_msgs_lidar_info_get_elevation_min(handle());
    }
    /// @brief Upper bound of the vertical field of view where it is widest, in radians; NaN when unknown.
    [[nodiscard]] float elevation_max() const noexcept {
        return edgefirst_msgs_lidar_info_get_elevation_max(handle());
    }
    /// @brief Angle in radians between the entries of `elevation_low()` and `elevation_high()`.
    [[nodiscard]] float azimuth_step() const noexcept {
        return edgefirst_msgs_lidar_info_get_azimuth_step(handle());
    }
    /// @brief Lowest ray at azimuth_min, azimuth_min + azimuth_step, and so on, in radians.
    /// @return A span borrowing into the backing CDR buffer; valid for the
    ///         lifetime of this view.
    [[nodiscard]] span<const float> elevation_low() const noexcept {
        std::size_t n = 0;
        const auto* p = edgefirst_msgs_lidar_info_get_elevation_low(handle(), &n);
        return {p, n};
    }
    /// @brief Highest ray at the same azimuths as `elevation_low()`, in radians.
    /// @return A span borrowing into the backing CDR buffer; valid for the
    ///         lifetime of this view.
    [[nodiscard]] span<const float> elevation_high() const noexcept {
        std::size_t n = 0;
        const auto* p = edgefirst_msgs_lidar_info_get_elevation_high(handle(), &n);
        return {p, n};
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - ControllerStatus (view; construct via ControllerStatusBuilder)
// ---------------------------------------------------------------------------

namespace edgefirst_msgs {
/// @brief Zero-copy view over an `edgefirst_msgs/ControllerStatus` CDR buffer.
///
/// Counters and state published by the controller service each control cycle.
///
/// Experimental: draft schema for testing the navigation prototype; fields,
/// constants and the CDR layout are likely to change, including breaking
/// changes, until the schema is finalized.
class ControllerStatusView
    : public detail::ViewBase<ControllerStatusView, detail::ControllerStatusTraits> {
    using Base = detail::ViewBase<ControllerStatusView, detail::ControllerStatusTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    // mode
    static constexpr std::uint8_t MODE_UNKNOWN = 0;
    static constexpr std::uint8_t MODE_WATCH   = 1;
    static constexpr std::uint8_t MODE_DRIVE   = 2;
    static constexpr std::uint8_t MODE_PREVIEW = 3;

    // state
    static constexpr std::uint8_t STATE_UNKNOWN    = 0;
    static constexpr std::uint8_t STATE_IDLE       = 1;
    static constexpr std::uint8_t STATE_FOLLOWING  = 2;
    static constexpr std::uint8_t STATE_YIELDING   = 3;
    static constexpr std::uint8_t STATE_BLOCKED    = 4;
    static constexpr std::uint8_t STATE_ARRIVED    = 5;
    static constexpr std::uint8_t STATE_PAUSED     = 6;
    static constexpr std::uint8_t STATE_HOLDING    = 7;
    static constexpr std::uint8_t STATE_AT_PASSAGE = 8;

    // owner
    static constexpr std::uint8_t OWNER_NONE          = 0;
    static constexpr std::uint8_t OWNER_NAVIGATION    = 1;
    static constexpr std::uint8_t OWNER_FOLLOW        = 2;
    static constexpr std::uint8_t OWNER_TELEOP        = 3;
    static constexpr std::uint8_t OWNER_OPERATOR_STOP = 4;

    // robot_mode
    static constexpr std::uint8_t ROBOT_MODE_UNKNOWN = 0;
    static constexpr std::uint8_t ROBOT_MODE_MANUAL  = 1;
    static constexpr std::uint8_t ROBOT_MODE_AUTO    = 2;
    static constexpr std::uint8_t ROBOT_MODE_HOLD    = 3;
    static constexpr std::uint8_t ROBOT_MODE_ESTOP   = 4;

    // verdict
    static constexpr std::uint8_t VERDICT_UNKNOWN = 0;
    static constexpr std::uint8_t VERDICT_ADMIT   = 1;
    static constexpr std::uint8_t VERDICT_SLOWED  = 2;
    static constexpr std::uint8_t VERDICT_STOPPED = 3;

    // speed_cap_term
    static constexpr std::uint8_t TERM_NONE        = 0;
    static constexpr std::uint8_t TERM_ROBOT_LIMIT = 1;
    static constexpr std::uint8_t TERM_PLANNER     = 2;
    static constexpr std::uint8_t TERM_CURVATURE   = 3;
    static constexpr std::uint8_t TERM_CLEARANCE   = 4;
    static constexpr std::uint8_t TERM_APPROACH    = 5;
    static constexpr std::uint8_t TERM_GUARD       = 6;
    static constexpr std::uint8_t TERM_TARGET      = 7;
    static constexpr std::uint8_t TERM_SEEN_FLOOR  = 8;
    static constexpr std::uint8_t TERM_PASSAGE     = 9;
    [[nodiscard]] Time stamp() const noexcept {
        return {edgefirst_msgs_controller_status_get_stamp_sec(handle()),
                edgefirst_msgs_controller_status_get_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return edgefirst_msgs_controller_status_get_frame_id(handle());
    }
    [[nodiscard]] Time reset_stamp() const noexcept {
        return {edgefirst_msgs_controller_status_get_reset_stamp_sec(handle()),
                edgefirst_msgs_controller_status_get_reset_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::uint32_t stops() const noexcept {
        return edgefirst_msgs_controller_status_get_stops(handle());
    }
    [[nodiscard]] std::uint32_t slowdowns() const noexcept {
        return edgefirst_msgs_controller_status_get_slowdowns(handle());
    }
    [[nodiscard]] std::uint32_t waits() const noexcept {
        return edgefirst_msgs_controller_status_get_waits(handle());
    }
    [[nodiscard]] std::uint32_t blocks() const noexcept {
        return edgefirst_msgs_controller_status_get_blocks(handle());
    }
    [[nodiscard]] std::uint8_t mode() const noexcept {
        return edgefirst_msgs_controller_status_get_mode(handle());
    }
    [[nodiscard]] std::uint8_t state() const noexcept {
        return edgefirst_msgs_controller_status_get_state(handle());
    }
    [[nodiscard]] std::uint8_t owner() const noexcept {
        return edgefirst_msgs_controller_status_get_owner(handle());
    }
    [[nodiscard]] std::uint8_t robot_mode() const noexcept {
        return edgefirst_msgs_controller_status_get_robot_mode(handle());
    }
    [[nodiscard]] std::uint8_t verdict() const noexcept {
        return edgefirst_msgs_controller_status_get_verdict(handle());
    }
    [[nodiscard]] std::uint8_t speed_cap_term() const noexcept {
        return edgefirst_msgs_controller_status_get_speed_cap_term(handle());
    }
    [[nodiscard]] float speed_cap() const noexcept {
        return edgefirst_msgs_controller_status_get_speed_cap(handle());
    }
    [[nodiscard]] float free_distance() const noexcept {
        return edgefirst_msgs_controller_status_get_free_distance(handle());
    }
    [[nodiscard]] float cross_track_error() const noexcept {
        return edgefirst_msgs_controller_status_get_cross_track_error(handle());
    }
    [[nodiscard]] float goal_distance() const noexcept {
        return edgefirst_msgs_controller_status_get_goal_distance(handle());
    }
    /// @brief Bearing in radians of the target's position from the way the
    ///        base faces, positive to the left; NaN when there is no target.
    [[nodiscard]] float target_bearing() const noexcept {
        return edgefirst_msgs_controller_status_get_target_bearing(handle());
    }
    /// @brief Command asked for by the owner; NaN components when there is none.
    [[nodiscard]] geometry_msgs::Twist requested() const noexcept {
        geometry_msgs::Twist t;
        edgefirst_msgs_controller_status_get_requested(handle(), &t.lx, &t.ly, &t.lz, &t.ax, &t.ay, &t.az);
        return t;
    }
    /// @brief Command sent to the robot; NaN components when there is none.
    [[nodiscard]] geometry_msgs::Twist sent() const noexcept {
        geometry_msgs::Twist t;
        edgefirst_msgs_controller_status_get_sent(handle(), &t.lx, &t.ly, &t.lz, &t.ax, &t.ay, &t.az);
        return t;
    }
    /// @brief Motion the robot reports; NaN components when unknown.
    [[nodiscard]] geometry_msgs::Twist measured() const noexcept {
        geometry_msgs::Twist t;
        edgefirst_msgs_controller_status_get_measured(handle(), &t.lx, &t.ly, &t.lz, &t.ax, &t.ay, &t.az);
        return t;
    }
    /// @brief Why the latest command was stopped or slowed, or why the state
    ///        is not `STATE_FOLLOWING`; code 0 when neither.
    /// @return A `BorrowedReasonView` valid only while this view is alive.
    [[nodiscard]] BorrowedReasonView reason() const noexcept {
        return BorrowedReasonView{edgefirst_msgs_controller_status_get_reason(handle())};
    }
};
} // namespace edgefirst_msgs

// ============================================================================
// Builder types — fluent RAII wrappers around the C builder API
//
// Each builder wraps an opaque C builder handle with RAII lifecycle, fluent
// setter chaining, and two build paths:
//   - build()       → expected<Released, Error>   (allocating)
//   - encode_into() → expected<std::size_t, Error> (caller buffer)
//
// Builders are move-only; create via the static `create()` factory.
//
// String arguments (const char*) must be valid null-terminated UTF-8.
// This is the same contract as the existing encode() factories.
// ============================================================================

// ---------------------------------------------------------------------------
// std_msgs - HeaderBuilder
// ---------------------------------------------------------------------------

/// @brief Fluent builder for `std_msgs::Header` messages.
///
/// @code{.cpp}
/// auto b = std_msgs::HeaderBuilder::create();
/// if (!b) { /* handle error */ }
/// b->stamp({10, 0}).frame_id("camera");
/// auto r = b->build();
/// @endcode

namespace std_msgs {
class HeaderBuilder
    : public detail::BuilderBase<HeaderBuilder, detail::HeaderBuilderTraits> {
    using Base = detail::BuilderBase<HeaderBuilder, detail::HeaderBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    /// @brief Set the stamp field.
    HeaderBuilder& stamp(Time t) noexcept {
        std_msgs_header_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    /// @brief Set the frame_id field (string copied into builder).
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (std_msgs_header_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("std_msgs_header_builder_set_frame_id"));
        return {};
    }
};
} // namespace std_msgs

// ---------------------------------------------------------------------------
// sensor_msgs - ImageBuilder
// ---------------------------------------------------------------------------

/// @brief Fluent builder for `sensor_msgs::Image` messages.

namespace sensor_msgs {
class ImageBuilder
    : public detail::BuilderBase<ImageBuilder, detail::ImageBuilderTraits> {
    using Base = detail::BuilderBase<ImageBuilder, detail::ImageBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    ImageBuilder& stamp(Time t) noexcept {
        sensor_msgs_image_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (sensor_msgs_image_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_image_builder_set_frame_id"));
        return {};
    }
    ImageBuilder& height(std::uint32_t v) noexcept {
        sensor_msgs_image_builder_set_height(ptr(), v); return *this;
    }
    ImageBuilder& width(std::uint32_t v) noexcept {
        sensor_msgs_image_builder_set_width(ptr(), v); return *this;
    }
    [[nodiscard]] expected<void, Error> encoding(const char* s) noexcept {
        if (sensor_msgs_image_builder_set_encoding(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_image_builder_set_encoding"));
        return {};
    }
    ImageBuilder& is_bigendian(std::uint8_t v) noexcept {
        sensor_msgs_image_builder_set_is_bigendian(ptr(), v); return *this;
    }
    ImageBuilder& step(std::uint32_t v) noexcept {
        sensor_msgs_image_builder_set_step(ptr(), v); return *this;
    }
    /// @brief Set the pixel data (BORROWED — must remain valid until
    ///        next setter, build, encode_into, or destruction).
    [[nodiscard]] expected<void, Error>
    data(span<const std::uint8_t> d) noexcept {
        if (sensor_msgs_image_builder_set_data(ptr(), d.data(), d.size()) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_image_builder_set_data"));
        return {};
    }
};
} // namespace sensor_msgs

// ---------------------------------------------------------------------------
// sensor_msgs - CompressedImageBuilder
// ---------------------------------------------------------------------------

/// @brief Fluent builder for `sensor_msgs::CompressedImage` messages.

namespace sensor_msgs {
class CompressedImageBuilder
    : public detail::BuilderBase<CompressedImageBuilder,
                                 detail::CompressedImageBuilderTraits> {
    using Base = detail::BuilderBase<CompressedImageBuilder,
                                     detail::CompressedImageBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    CompressedImageBuilder& stamp(Time t) noexcept {
        sensor_msgs_compressed_image_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (sensor_msgs_compressed_image_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_compressed_image_builder_set_frame_id"));
        return {};
    }
    [[nodiscard]] expected<void, Error> format(const char* s) noexcept {
        if (sensor_msgs_compressed_image_builder_set_format(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_compressed_image_builder_set_format"));
        return {};
    }
    [[nodiscard]] expected<void, Error>
    data(span<const std::uint8_t> d) noexcept {
        if (sensor_msgs_compressed_image_builder_set_data(ptr(), d.data(), d.size()) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_compressed_image_builder_set_data"));
        return {};
    }
};
} // namespace sensor_msgs

// ---------------------------------------------------------------------------
// sensor_msgs - ImuBuilder
// ---------------------------------------------------------------------------

/// @brief Fluent builder for `sensor_msgs::Imu` messages.

namespace sensor_msgs {
class ImuBuilder
    : public detail::BuilderBase<ImuBuilder, detail::ImuBuilderTraits> {
    using Base = detail::BuilderBase<ImuBuilder, detail::ImuBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    ImuBuilder& stamp(Time t) noexcept {
        sensor_msgs_imu_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (sensor_msgs_imu_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_imu_builder_set_frame_id"));
        return {};
    }
    ImuBuilder& orientation(Quaternion q) noexcept {
        sensor_msgs_imu_builder_set_orientation(ptr(), q.x, q.y, q.z, q.w);
        return *this;
    }
    [[nodiscard]] expected<void, Error>
    orientation_covariance(const std::array<double, 9>& cov) noexcept {
        if (sensor_msgs_imu_builder_set_orientation_covariance(ptr(), cov.data()) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_imu_builder_set_orientation_covariance"));
        return {};
    }
    ImuBuilder& angular_velocity(Vector3 v) noexcept {
        sensor_msgs_imu_builder_set_angular_velocity(ptr(), v.x, v.y, v.z);
        return *this;
    }
    [[nodiscard]] expected<void, Error>
    angular_velocity_covariance(const std::array<double, 9>& cov) noexcept {
        if (sensor_msgs_imu_builder_set_angular_velocity_covariance(ptr(), cov.data()) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_imu_builder_set_angular_velocity_covariance"));
        return {};
    }
    ImuBuilder& linear_acceleration(Vector3 v) noexcept {
        sensor_msgs_imu_builder_set_linear_acceleration(ptr(), v.x, v.y, v.z);
        return *this;
    }
    [[nodiscard]] expected<void, Error>
    linear_acceleration_covariance(const std::array<double, 9>& cov) noexcept {
        if (sensor_msgs_imu_builder_set_linear_acceleration_covariance(ptr(), cov.data()) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_imu_builder_set_linear_acceleration_covariance"));
        return {};
    }
};
} // namespace sensor_msgs

// ---------------------------------------------------------------------------
// sensor_msgs - NavSatFixBuilder
// ---------------------------------------------------------------------------

/// @brief Fluent builder for `sensor_msgs::NavSatFix` messages.

namespace sensor_msgs {
class NavSatFixBuilder
    : public detail::BuilderBase<NavSatFixBuilder,
                                 detail::NavSatFixBuilderTraits> {
    using Base = detail::BuilderBase<NavSatFixBuilder,
                                     detail::NavSatFixBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    NavSatFixBuilder& stamp(Time t) noexcept {
        sensor_msgs_nav_sat_fix_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (sensor_msgs_nav_sat_fix_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_nav_sat_fix_builder_set_frame_id"));
        return {};
    }
    NavSatFixBuilder& status(std::int8_t st, std::uint16_t svc) noexcept {
        sensor_msgs_nav_sat_fix_builder_set_status(ptr(), st, svc);
        return *this;
    }
    NavSatFixBuilder& latitude(double v) noexcept {
        sensor_msgs_nav_sat_fix_builder_set_latitude(ptr(), v); return *this;
    }
    NavSatFixBuilder& longitude(double v) noexcept {
        sensor_msgs_nav_sat_fix_builder_set_longitude(ptr(), v); return *this;
    }
    NavSatFixBuilder& altitude(double v) noexcept {
        sensor_msgs_nav_sat_fix_builder_set_altitude(ptr(), v); return *this;
    }
    [[nodiscard]] expected<void, Error>
    position_covariance(const std::array<double, 9>& cov) noexcept {
        if (sensor_msgs_nav_sat_fix_builder_set_position_covariance(ptr(), cov.data()) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_nav_sat_fix_builder_set_position_covariance"));
        return {};
    }
    NavSatFixBuilder& position_covariance_type(std::uint8_t v) noexcept {
        sensor_msgs_nav_sat_fix_builder_set_position_covariance_type(ptr(), v);
        return *this;
    }
};
} // namespace sensor_msgs

// ---------------------------------------------------------------------------
// sensor_msgs - PointFieldBuilder
// ---------------------------------------------------------------------------

/// @brief Fluent builder for `sensor_msgs::PointField` messages.

namespace sensor_msgs {
class PointFieldBuilder
    : public detail::BuilderBase<PointFieldBuilder,
                                 detail::PointFieldBuilderTraits> {
    using Base = detail::BuilderBase<PointFieldBuilder,
                                     detail::PointFieldBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    [[nodiscard]] expected<void, Error> name(const char* s) noexcept {
        if (sensor_msgs_point_field_builder_set_name(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_point_field_builder_set_name"));
        return {};
    }
    PointFieldBuilder& offset(std::uint32_t v) noexcept {
        sensor_msgs_point_field_builder_set_offset(ptr(), v); return *this;
    }
    PointFieldBuilder& datatype(std::uint8_t v) noexcept {
        sensor_msgs_point_field_builder_set_datatype(ptr(), v); return *this;
    }
    PointFieldBuilder& count(std::uint32_t v) noexcept {
        sensor_msgs_point_field_builder_set_count(ptr(), v); return *this;
    }
};
} // namespace sensor_msgs

// ---------------------------------------------------------------------------
// sensor_msgs - PointCloud2Builder
// ---------------------------------------------------------------------------

/// @brief Fluent builder for `sensor_msgs::PointCloud2` messages.

namespace sensor_msgs {
class PointCloud2Builder
    : public detail::BuilderBase<PointCloud2Builder,
                                 detail::PointCloud2BuilderTraits> {
    using Base = detail::BuilderBase<PointCloud2Builder,
                                     detail::PointCloud2BuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    PointCloud2Builder& stamp(Time t) noexcept {
        sensor_msgs_point_cloud2_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (sensor_msgs_point_cloud2_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_point_cloud2_builder_set_frame_id"));
        return {};
    }
    PointCloud2Builder& height(std::uint32_t v) noexcept {
        sensor_msgs_point_cloud2_builder_set_height(ptr(), v); return *this;
    }
    PointCloud2Builder& width(std::uint32_t v) noexcept {
        sensor_msgs_point_cloud2_builder_set_width(ptr(), v); return *this;
    }
    /// @brief Set the field descriptors (BORROWED — array and each
    ///        element's `name` must remain valid until next setter/build/free).
    [[nodiscard]] expected<void, Error>
    fields(span<const sensor_msgs_point_field_elem_t> f) noexcept {
        if (sensor_msgs_point_cloud2_builder_set_fields(ptr(), f.data(), f.size()) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_point_cloud2_builder_set_fields"));
        return {};
    }
    PointCloud2Builder& is_bigendian(bool v) noexcept {
        sensor_msgs_point_cloud2_builder_set_is_bigendian(ptr(), v); return *this;
    }
    PointCloud2Builder& point_step(std::uint32_t v) noexcept {
        sensor_msgs_point_cloud2_builder_set_point_step(ptr(), v); return *this;
    }
    PointCloud2Builder& row_step(std::uint32_t v) noexcept {
        sensor_msgs_point_cloud2_builder_set_row_step(ptr(), v); return *this;
    }
    /// @brief Set the data bulk (BORROWED).
    [[nodiscard]] expected<void, Error>
    data(span<const std::uint8_t> d) noexcept {
        if (sensor_msgs_point_cloud2_builder_set_data(ptr(), d.data(), d.size()) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_point_cloud2_builder_set_data"));
        return {};
    }
    PointCloud2Builder& is_dense(bool v) noexcept {
        sensor_msgs_point_cloud2_builder_set_is_dense(ptr(), v); return *this;
    }
};
} // namespace sensor_msgs

// ---------------------------------------------------------------------------
// sensor_msgs - CameraInfoBuilder
// ---------------------------------------------------------------------------

/// @brief Fluent builder for `sensor_msgs::CameraInfo` messages.

namespace sensor_msgs {
class CameraInfoBuilder
    : public detail::BuilderBase<CameraInfoBuilder,
                                 detail::CameraInfoBuilderTraits> {
    using Base = detail::BuilderBase<CameraInfoBuilder,
                                     detail::CameraInfoBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    CameraInfoBuilder& stamp(Time t) noexcept {
        sensor_msgs_camera_info_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (sensor_msgs_camera_info_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_camera_info_builder_set_frame_id"));
        return {};
    }
    CameraInfoBuilder& height(std::uint32_t v) noexcept {
        sensor_msgs_camera_info_builder_set_height(ptr(), v); return *this;
    }
    CameraInfoBuilder& width(std::uint32_t v) noexcept {
        sensor_msgs_camera_info_builder_set_width(ptr(), v); return *this;
    }
    [[nodiscard]] expected<void, Error>
    distortion_model(const char* s) noexcept {
        if (sensor_msgs_camera_info_builder_set_distortion_model(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_camera_info_builder_set_distortion_model"));
        return {};
    }
    [[nodiscard]] expected<void, Error>
    d(span<const double> v) noexcept {
        if (sensor_msgs_camera_info_builder_set_d(ptr(), v.data(), v.size()) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_camera_info_builder_set_d"));
        return {};
    }
    [[nodiscard]] expected<void, Error>
    k(const std::array<double, 9>& v) noexcept {
        if (sensor_msgs_camera_info_builder_set_k(ptr(), v.data()) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_camera_info_builder_set_k"));
        return {};
    }
    [[nodiscard]] expected<void, Error>
    r(const std::array<double, 9>& v) noexcept {
        if (sensor_msgs_camera_info_builder_set_r(ptr(), v.data()) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_camera_info_builder_set_r"));
        return {};
    }
    [[nodiscard]] expected<void, Error>
    p(const std::array<double, 12>& v) noexcept {
        if (sensor_msgs_camera_info_builder_set_p(ptr(), v.data()) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_camera_info_builder_set_p"));
        return {};
    }
    CameraInfoBuilder& binning_x(std::uint32_t v) noexcept {
        sensor_msgs_camera_info_builder_set_binning_x(ptr(), v); return *this;
    }
    CameraInfoBuilder& binning_y(std::uint32_t v) noexcept {
        sensor_msgs_camera_info_builder_set_binning_y(ptr(), v); return *this;
    }
    /// @brief Set the RegionOfInterest.
    CameraInfoBuilder& roi(std::uint32_t x_offset, std::uint32_t y_offset,
                           std::uint32_t h, std::uint32_t w,
                           bool do_rectify) noexcept {
        sensor_msgs_camera_info_builder_set_roi(ptr(), x_offset, y_offset, h, w,
                                        static_cast<std::uint8_t>(do_rectify));
        return *this;
    }
};
} // namespace sensor_msgs

// ---------------------------------------------------------------------------
// sensor_msgs - MagneticFieldBuilder
// ---------------------------------------------------------------------------

/// @brief Fluent builder for `sensor_msgs::MagneticField` messages.

namespace sensor_msgs {
class MagneticFieldBuilder
    : public detail::BuilderBase<MagneticFieldBuilder,
                                 detail::MagneticFieldBuilderTraits> {
    using Base = detail::BuilderBase<MagneticFieldBuilder,
                                     detail::MagneticFieldBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    MagneticFieldBuilder& stamp(Time t) noexcept {
        sensor_msgs_magnetic_field_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (sensor_msgs_magnetic_field_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_magnetic_field_builder_set_frame_id"));
        return {};
    }
    MagneticFieldBuilder& magnetic_field(Vector3 v) noexcept {
        sensor_msgs_magnetic_field_builder_set_magnetic_field(ptr(), v.x, v.y, v.z);
        return *this;
    }
    [[nodiscard]] expected<void, Error>
    magnetic_field_covariance(const std::array<double, 9>& cov) noexcept {
        if (sensor_msgs_magnetic_field_builder_set_magnetic_field_covariance(ptr(), cov.data()) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_magnetic_field_builder_set_magnetic_field_covariance"));
        return {};
    }
};
} // namespace sensor_msgs

// ---------------------------------------------------------------------------
// sensor_msgs - FluidPressureBuilder
// ---------------------------------------------------------------------------

/// @brief Fluent builder for `sensor_msgs::FluidPressure` messages.

namespace sensor_msgs {
class FluidPressureBuilder
    : public detail::BuilderBase<FluidPressureBuilder,
                                 detail::FluidPressureBuilderTraits> {
    using Base = detail::BuilderBase<FluidPressureBuilder,
                                     detail::FluidPressureBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    FluidPressureBuilder& stamp(Time t) noexcept {
        sensor_msgs_fluid_pressure_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (sensor_msgs_fluid_pressure_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_fluid_pressure_builder_set_frame_id"));
        return {};
    }
    FluidPressureBuilder& fluid_pressure(double v) noexcept {
        sensor_msgs_fluid_pressure_builder_set_fluid_pressure(ptr(), v); return *this;
    }
    FluidPressureBuilder& variance(double v) noexcept {
        sensor_msgs_fluid_pressure_builder_set_variance(ptr(), v); return *this;
    }
};
} // namespace sensor_msgs

// ---------------------------------------------------------------------------
// sensor_msgs - TemperatureBuilder
// ---------------------------------------------------------------------------

/// @brief Fluent builder for `sensor_msgs::Temperature` messages.

namespace sensor_msgs {
class TemperatureBuilder
    : public detail::BuilderBase<TemperatureBuilder,
                                 detail::TemperatureBuilderTraits> {
    using Base = detail::BuilderBase<TemperatureBuilder,
                                     detail::TemperatureBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    TemperatureBuilder& stamp(Time t) noexcept {
        sensor_msgs_temperature_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (sensor_msgs_temperature_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_temperature_builder_set_frame_id"));
        return {};
    }
    TemperatureBuilder& temperature(double v) noexcept {
        sensor_msgs_temperature_builder_set_temperature(ptr(), v); return *this;
    }
    TemperatureBuilder& variance(double v) noexcept {
        sensor_msgs_temperature_builder_set_variance(ptr(), v); return *this;
    }
};
} // namespace sensor_msgs

// ---------------------------------------------------------------------------
// sensor_msgs - BatteryStateBuilder
// ---------------------------------------------------------------------------

/// @brief Fluent builder for `sensor_msgs::BatteryState` messages.

namespace sensor_msgs {
class BatteryStateBuilder
    : public detail::BuilderBase<BatteryStateBuilder,
                                 detail::BatteryStateBuilderTraits> {
    using Base = detail::BuilderBase<BatteryStateBuilder,
                                     detail::BatteryStateBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    BatteryStateBuilder& stamp(Time t) noexcept {
        sensor_msgs_battery_state_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (sensor_msgs_battery_state_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_battery_state_builder_set_frame_id"));
        return {};
    }
    BatteryStateBuilder& voltage(float v) noexcept {
        sensor_msgs_battery_state_builder_set_voltage(ptr(), v); return *this;
    }
    BatteryStateBuilder& temperature(float v) noexcept {
        sensor_msgs_battery_state_builder_set_temperature(ptr(), v); return *this;
    }
    BatteryStateBuilder& current(float v) noexcept {
        sensor_msgs_battery_state_builder_set_current(ptr(), v); return *this;
    }
    BatteryStateBuilder& charge(float v) noexcept {
        sensor_msgs_battery_state_builder_set_charge(ptr(), v); return *this;
    }
    BatteryStateBuilder& capacity(float v) noexcept {
        sensor_msgs_battery_state_builder_set_capacity(ptr(), v); return *this;
    }
    BatteryStateBuilder& design_capacity(float v) noexcept {
        sensor_msgs_battery_state_builder_set_design_capacity(ptr(), v); return *this;
    }
    BatteryStateBuilder& percentage(float v) noexcept {
        sensor_msgs_battery_state_builder_set_percentage(ptr(), v); return *this;
    }
    BatteryStateBuilder& power_supply_status(std::uint8_t v) noexcept {
        sensor_msgs_battery_state_builder_set_power_supply_status(ptr(), v); return *this;
    }
    BatteryStateBuilder& power_supply_health(std::uint8_t v) noexcept {
        sensor_msgs_battery_state_builder_set_power_supply_health(ptr(), v); return *this;
    }
    BatteryStateBuilder& power_supply_technology(std::uint8_t v) noexcept {
        sensor_msgs_battery_state_builder_set_power_supply_technology(ptr(), v); return *this;
    }
    BatteryStateBuilder& present(bool v) noexcept {
        sensor_msgs_battery_state_builder_set_present(ptr(), v); return *this;
    }
    [[nodiscard]] expected<void, Error>
    cell_voltage(span<const float> v) noexcept {
        if (sensor_msgs_battery_state_builder_set_cell_voltage(ptr(), v.data(), v.size()) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_battery_state_builder_set_cell_voltage"));
        return {};
    }
    [[nodiscard]] expected<void, Error>
    cell_temperature(span<const float> v) noexcept {
        if (sensor_msgs_battery_state_builder_set_cell_temperature(ptr(), v.data(), v.size()) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_battery_state_builder_set_cell_temperature"));
        return {};
    }
    [[nodiscard]] expected<void, Error> location(const char* s) noexcept {
        if (sensor_msgs_battery_state_builder_set_location(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_battery_state_builder_set_location"));
        return {};
    }
    [[nodiscard]] expected<void, Error> serial_number(const char* s) noexcept {
        if (sensor_msgs_battery_state_builder_set_serial_number(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_battery_state_builder_set_serial_number"));
        return {};
    }
};
} // namespace sensor_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - MaskBuilder
// ---------------------------------------------------------------------------

/// @brief Fluent builder for `edgefirst_msgs::Mask` messages.

namespace edgefirst_msgs {
class MaskBuilder
    : public detail::BuilderBase<MaskBuilder, detail::MaskBuilderTraits> {
    using Base = detail::BuilderBase<MaskBuilder, detail::MaskBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    MaskBuilder& height(std::uint32_t v) noexcept {
        edgefirst_msgs_mask_builder_set_height(ptr(), v); return *this;
    }
    MaskBuilder& width(std::uint32_t v) noexcept {
        edgefirst_msgs_mask_builder_set_width(ptr(), v); return *this;
    }
    MaskBuilder& length(std::uint32_t v) noexcept {
        edgefirst_msgs_mask_builder_set_length(ptr(), v); return *this;
    }
    [[nodiscard]] expected<void, Error> encoding(const char* s) noexcept {
        if (edgefirst_msgs_mask_builder_set_encoding(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_mask_builder_set_encoding"));
        return {};
    }
    /// @brief Set mask payload (BORROWED).
    [[nodiscard]] expected<void, Error>
    mask(span<const std::uint8_t> d) noexcept {
        if (edgefirst_msgs_mask_builder_set_mask(ptr(), d.data(), d.size()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_mask_builder_set_mask"));
        return {};
    }
    MaskBuilder& boxed(bool v) noexcept {
        edgefirst_msgs_mask_builder_set_boxed(ptr(), v); return *this;
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - LocalTimeBuilder
// ---------------------------------------------------------------------------

/// @brief Fluent builder for `edgefirst_msgs::LocalTime` messages.

namespace edgefirst_msgs {
class LocalTimeBuilder
    : public detail::BuilderBase<LocalTimeBuilder,
                                 detail::LocalTimeBuilderTraits> {
    using Base = detail::BuilderBase<LocalTimeBuilder,
                                     detail::LocalTimeBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    LocalTimeBuilder& stamp(Time t) noexcept {
        edgefirst_msgs_local_time_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (edgefirst_msgs_local_time_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_local_time_builder_set_frame_id"));
        return {};
    }
    LocalTimeBuilder& date(std::uint16_t year, std::uint8_t month,
                           std::uint8_t day) noexcept {
        edgefirst_msgs_local_time_builder_set_date(ptr(), year, month, day);
        return *this;
    }
    LocalTimeBuilder& time(std::int32_t sec, std::uint32_t nsec) noexcept {
        edgefirst_msgs_local_time_builder_set_time(ptr(), sec, nsec);
        return *this;
    }
    LocalTimeBuilder& timezone(std::int16_t v) noexcept {
        edgefirst_msgs_local_time_builder_set_timezone(ptr(), v); return *this;
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - RadarCubeBuilder
// ---------------------------------------------------------------------------

/// @brief Fluent builder for `edgefirst_msgs::RadarCube` messages.

namespace edgefirst_msgs {
class RadarCubeBuilder
    : public detail::BuilderBase<RadarCubeBuilder,
                                 detail::RadarCubeBuilderTraits> {
    using Base = detail::BuilderBase<RadarCubeBuilder,
                                     detail::RadarCubeBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    RadarCubeBuilder& stamp(Time t) noexcept {
        edgefirst_msgs_radar_cube_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (edgefirst_msgs_radar_cube_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_radar_cube_builder_set_frame_id"));
        return {};
    }
    RadarCubeBuilder& timestamp(std::uint64_t v) noexcept {
        edgefirst_msgs_radar_cube_builder_set_timestamp(ptr(), v); return *this;
    }
    /// @brief Set layout descriptor (BORROWED).
    [[nodiscard]] expected<void, Error>
    layout(span<const std::uint8_t> d) noexcept {
        if (edgefirst_msgs_radar_cube_builder_set_layout(ptr(), d.data(), d.size()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_radar_cube_builder_set_layout"));
        return {};
    }
    /// @brief Set shape array (BORROWED).
    [[nodiscard]] expected<void, Error>
    shape(span<const std::uint16_t> d) noexcept {
        if (edgefirst_msgs_radar_cube_builder_set_shape(ptr(), d.data(), d.size()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_radar_cube_builder_set_shape"));
        return {};
    }
    /// @brief Set scales array (BORROWED).
    [[nodiscard]] expected<void, Error>
    scales(span<const float> d) noexcept {
        if (edgefirst_msgs_radar_cube_builder_set_scales(ptr(), d.data(), d.size()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_radar_cube_builder_set_scales"));
        return {};
    }
    /// @brief Set cube samples (BORROWED).
    [[nodiscard]] expected<void, Error>
    cube(span<const std::int16_t> d) noexcept {
        if (edgefirst_msgs_radar_cube_builder_set_cube(ptr(), d.data(), d.size()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_radar_cube_builder_set_cube"));
        return {};
    }
    RadarCubeBuilder& is_complex(bool v) noexcept {
        edgefirst_msgs_radar_cube_builder_set_is_complex(ptr(), v); return *this;
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - RadarInfoBuilder
// ---------------------------------------------------------------------------

/// @brief Fluent builder for `edgefirst_msgs::RadarInfo` messages.

namespace edgefirst_msgs {
class RadarInfoBuilder
    : public detail::BuilderBase<RadarInfoBuilder,
                                 detail::RadarInfoBuilderTraits> {
    using Base = detail::BuilderBase<RadarInfoBuilder,
                                     detail::RadarInfoBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    RadarInfoBuilder& stamp(Time t) noexcept {
        edgefirst_msgs_radar_info_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (edgefirst_msgs_radar_info_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_radar_info_builder_set_frame_id"));
        return {};
    }
    [[nodiscard]] expected<void, Error>
    center_frequency(const char* s) noexcept {
        if (edgefirst_msgs_radar_info_builder_set_center_frequency(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_radar_info_builder_set_center_frequency"));
        return {};
    }
    [[nodiscard]] expected<void, Error>
    frequency_sweep(const char* s) noexcept {
        if (edgefirst_msgs_radar_info_builder_set_frequency_sweep(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_radar_info_builder_set_frequency_sweep"));
        return {};
    }
    [[nodiscard]] expected<void, Error>
    range_toggle(const char* s) noexcept {
        if (edgefirst_msgs_radar_info_builder_set_range_toggle(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_radar_info_builder_set_range_toggle"));
        return {};
    }
    [[nodiscard]] expected<void, Error>
    detection_sensitivity(const char* s) noexcept {
        if (edgefirst_msgs_radar_info_builder_set_detection_sensitivity(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_radar_info_builder_set_detection_sensitivity"));
        return {};
    }
    RadarInfoBuilder& cube(bool v) noexcept {
        edgefirst_msgs_radar_info_builder_set_cube(ptr(), v); return *this;
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - TrackBuilder
// ---------------------------------------------------------------------------

/// @brief Fluent builder for `edgefirst_msgs::Track` messages.

namespace edgefirst_msgs {
class TrackBuilder
    : public detail::BuilderBase<TrackBuilder, detail::TrackBuilderTraits> {
    using Base = detail::BuilderBase<TrackBuilder, detail::TrackBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    [[nodiscard]] expected<void, Error> id(const char* s) noexcept {
        if (edgefirst_msgs_track_builder_set_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_track_builder_set_id"));
        return {};
    }
    TrackBuilder& lifetime(std::int32_t v) noexcept {
        edgefirst_msgs_track_builder_set_lifetime(ptr(), v); return *this;
    }
    TrackBuilder& created(Time t) noexcept {
        edgefirst_msgs_track_builder_set_created(ptr(), t.sec, t.nanosec);
        return *this;
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - DetectBoxBuilder
// ---------------------------------------------------------------------------

/// @brief Fluent builder for a standalone `edgefirst_msgs::DetectBox`.

namespace edgefirst_msgs {
class DetectBoxBuilder
    : public detail::BuilderBase<DetectBoxBuilder,
                                 detail::DetectBoxBuilderTraits> {
    using Base = detail::BuilderBase<DetectBoxBuilder,
                                     detail::DetectBoxBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    DetectBoxBuilder& center_x(float v) noexcept {
        edgefirst_msgs_detect_box_builder_set_center_x(ptr(), v); return *this;
    }
    DetectBoxBuilder& center_y(float v) noexcept {
        edgefirst_msgs_detect_box_builder_set_center_y(ptr(), v); return *this;
    }
    DetectBoxBuilder& width(float v) noexcept {
        edgefirst_msgs_detect_box_builder_set_width(ptr(), v); return *this;
    }
    DetectBoxBuilder& height(float v) noexcept {
        edgefirst_msgs_detect_box_builder_set_height(ptr(), v); return *this;
    }
    [[nodiscard]] expected<void, Error> label(const char* s) noexcept {
        if (edgefirst_msgs_detect_box_builder_set_label(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_detect_box_builder_set_label"));
        return {};
    }
    DetectBoxBuilder& score(float v) noexcept {
        edgefirst_msgs_detect_box_builder_set_score(ptr(), v); return *this;
    }
    DetectBoxBuilder& distance(float v) noexcept {
        edgefirst_msgs_detect_box_builder_set_distance(ptr(), v); return *this;
    }
    DetectBoxBuilder& speed(float v) noexcept {
        edgefirst_msgs_detect_box_builder_set_speed(ptr(), v); return *this;
    }
    [[nodiscard]] expected<void, Error> track_id(const char* s) noexcept {
        if (edgefirst_msgs_detect_box_builder_set_track_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_detect_box_builder_set_track_id"));
        return {};
    }
    DetectBoxBuilder& track_lifetime(std::int32_t v) noexcept {
        edgefirst_msgs_detect_box_builder_set_track_lifetime(ptr(), v); return *this;
    }
    DetectBoxBuilder& track_created(Time t) noexcept {
        edgefirst_msgs_detect_box_builder_set_track_created(ptr(), t.sec, t.nanosec);
        return *this;
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - DetectBuilder
// ---------------------------------------------------------------------------

/// @brief Fluent builder for `edgefirst_msgs::Detect` messages.

namespace edgefirst_msgs {
class DetectBuilder
    : public detail::BuilderBase<DetectBuilder, detail::DetectBuilderTraits> {
    using Base = detail::BuilderBase<DetectBuilder, detail::DetectBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    DetectBuilder& stamp(Time t) noexcept {
        edgefirst_msgs_detect_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (edgefirst_msgs_detect_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_detect_builder_set_frame_id"));
        return {};
    }
    DetectBuilder& input_timestamp(Time t) noexcept {
        edgefirst_msgs_detect_builder_set_input_timestamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    DetectBuilder& model_time(Time t) noexcept {
        edgefirst_msgs_detect_builder_set_model_time(ptr(), t.sec, t.nanosec);
        return *this;
    }
    DetectBuilder& output_time(Time t) noexcept {
        edgefirst_msgs_detect_builder_set_output_time(ptr(), t.sec, t.nanosec);
        return *this;
    }
    /// @brief Set the boxes array (BORROWED — each element's label and
    ///        track_id pointers must remain valid until next setter/build/free).
    [[nodiscard]] expected<void, Error>
    boxes(span<const edgefirst_msgs_detect_box_elem_t> b) noexcept {
        if (edgefirst_msgs_detect_builder_set_boxes(ptr(), b.data(), b.size()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_detect_builder_set_boxes"));
        return {};
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - ModelBuilder
// ---------------------------------------------------------------------------

/// @brief Fluent builder for `edgefirst_msgs::Model` messages.

namespace edgefirst_msgs {
class ModelBuilder
    : public detail::BuilderBase<ModelBuilder, detail::ModelBuilderTraits> {
    using Base = detail::BuilderBase<ModelBuilder, detail::ModelBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    ModelBuilder& stamp(Time t) noexcept {
        edgefirst_msgs_model_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (edgefirst_msgs_model_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_model_builder_set_frame_id"));
        return {};
    }
    ModelBuilder& input_time(Time t) noexcept {
        edgefirst_msgs_model_builder_set_input_time(ptr(), t.sec, t.nanosec);
        return *this;
    }
    ModelBuilder& model_time(Time t) noexcept {
        edgefirst_msgs_model_builder_set_model_time(ptr(), t.sec, t.nanosec);
        return *this;
    }
    ModelBuilder& output_time(Time t) noexcept {
        edgefirst_msgs_model_builder_set_output_time(ptr(), t.sec, t.nanosec);
        return *this;
    }
    ModelBuilder& decode_time(Time t) noexcept {
        edgefirst_msgs_model_builder_set_decode_time(ptr(), t.sec, t.nanosec);
        return *this;
    }
    /// @brief Set boxes (BORROWED — see DetectBuilder::boxes).
    [[nodiscard]] expected<void, Error>
    boxes(span<const edgefirst_msgs_detect_box_elem_t> b) noexcept {
        if (edgefirst_msgs_model_builder_set_boxes(ptr(), b.data(), b.size()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_model_builder_set_boxes"));
        return {};
    }
    /// @brief Set masks (BORROWED — each element's encoding/mask must
    ///        remain valid until next setter/build/free).
    [[nodiscard]] expected<void, Error>
    masks(span<const edgefirst_msgs_mask_elem_t> m) noexcept {
        if (edgefirst_msgs_model_builder_set_masks(ptr(), m.data(), m.size()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_model_builder_set_masks"));
        return {};
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - ModelInfoBuilder
// ---------------------------------------------------------------------------

/// @brief Fluent builder for `edgefirst_msgs::ModelInfo` messages.

namespace edgefirst_msgs {
class ModelInfoBuilder
    : public detail::BuilderBase<ModelInfoBuilder,
                                 detail::ModelInfoBuilderTraits> {
    using Base = detail::BuilderBase<ModelInfoBuilder,
                                     detail::ModelInfoBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    ModelInfoBuilder& stamp(Time t) noexcept {
        edgefirst_msgs_model_info_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (edgefirst_msgs_model_info_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_model_info_builder_set_frame_id"));
        return {};
    }
    /// @brief Set input shape (BORROWED).
    [[nodiscard]] expected<void, Error>
    input_shape(span<const std::uint32_t> d) noexcept {
        if (edgefirst_msgs_model_info_builder_set_input_shape(ptr(), d.data(), d.size()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_model_info_builder_set_input_shape"));
        return {};
    }
    /// @deprecated Legacy ModelInfo numbering; use input_dtype().
    ModelInfoBuilder& input_type(std::uint8_t v) noexcept {
        edgefirst_msgs_model_info_builder_set_input_type(ptr(), v); return *this;
    }
    /// @brief Set the input HAL dtype code (`EDGEFIRST_MSGS_MODEL_INFO_DTYPE_*`).
    ModelInfoBuilder& input_dtype(std::uint8_t v) noexcept {
        edgefirst_msgs_model_info_builder_set_input_dtype(ptr(), v); return *this;
    }
    /// @brief Set output shape (BORROWED).
    [[nodiscard]] expected<void, Error>
    output_shape(span<const std::uint32_t> d) noexcept {
        if (edgefirst_msgs_model_info_builder_set_output_shape(ptr(), d.data(), d.size()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_model_info_builder_set_output_shape"));
        return {};
    }
    /// @deprecated Legacy ModelInfo numbering; use output_dtype().
    ModelInfoBuilder& output_type(std::uint8_t v) noexcept {
        edgefirst_msgs_model_info_builder_set_output_type(ptr(), v); return *this;
    }
    /// @brief Set the output HAL dtype code (`EDGEFIRST_MSGS_MODEL_INFO_DTYPE_*`).
    ModelInfoBuilder& output_dtype(std::uint8_t v) noexcept {
        edgefirst_msgs_model_info_builder_set_output_dtype(ptr(), v); return *this;
    }
    /// @brief Set labels (strings are copied into the builder).
    [[nodiscard]] expected<void, Error>
    labels(const char* const* lbl, std::size_t count) noexcept {
        if (edgefirst_msgs_model_info_builder_set_labels(ptr(), lbl, count) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_model_info_builder_set_labels"));
        return {};
    }
    [[nodiscard]] expected<void, Error>
    model_type(const char* s) noexcept {
        if (edgefirst_msgs_model_info_builder_set_model_type(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_model_info_builder_set_model_type"));
        return {};
    }
    [[nodiscard]] expected<void, Error>
    model_format(const char* s) noexcept {
        if (edgefirst_msgs_model_info_builder_set_model_format(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_model_info_builder_set_model_format"));
        return {};
    }
    [[nodiscard]] expected<void, Error>
    model_name(const char* s) noexcept {
        if (edgefirst_msgs_model_info_builder_set_model_name(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_model_info_builder_set_model_name"));
        return {};
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - VibrationBuilder
// ---------------------------------------------------------------------------

/// @brief Fluent builder for `edgefirst_msgs::Vibration` messages.

namespace edgefirst_msgs {
class VibrationBuilder
    : public detail::BuilderBase<VibrationBuilder,
                                 detail::VibrationBuilderTraits> {
    using Base = detail::BuilderBase<VibrationBuilder,
                                     detail::VibrationBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    VibrationBuilder& stamp(Time t) noexcept {
        edgefirst_msgs_vibration_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (edgefirst_msgs_vibration_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_vibration_builder_set_frame_id"));
        return {};
    }
    VibrationBuilder& vibration(Vector3 v) noexcept {
        edgefirst_msgs_vibration_builder_set_vibration(ptr(), v.x, v.y, v.z);
        return *this;
    }
    VibrationBuilder& band_lower_hz(float v) noexcept {
        edgefirst_msgs_vibration_builder_set_band_lower_hz(ptr(), v); return *this;
    }
    VibrationBuilder& band_upper_hz(float v) noexcept {
        edgefirst_msgs_vibration_builder_set_band_upper_hz(ptr(), v); return *this;
    }
    VibrationBuilder& measurement_type(std::uint8_t v) noexcept {
        edgefirst_msgs_vibration_builder_set_measurement_type(ptr(), v); return *this;
    }
    VibrationBuilder& unit(std::uint8_t v) noexcept {
        edgefirst_msgs_vibration_builder_set_unit(ptr(), v); return *this;
    }
    [[nodiscard]] expected<void, Error>
    clipping(span<const std::uint32_t> d) noexcept {
        if (edgefirst_msgs_vibration_builder_set_clipping(ptr(), d.data(), d.size()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_vibration_builder_set_clipping"));
        return {};
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - ReasonBuilder
// ---------------------------------------------------------------------------

namespace edgefirst_msgs {
/// @brief Fluent builder for `edgefirst_msgs::Reason` messages.
class ReasonBuilder
    : public detail::BuilderBase<ReasonBuilder,
                                 detail::ReasonBuilderTraits> {
    using Base = detail::BuilderBase<ReasonBuilder,
                                     detail::ReasonBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    ReasonBuilder& code(std::uint16_t v) noexcept {
        edgefirst_msgs_reason_builder_set_code(ptr(), v); return *this;
    }
    ReasonBuilder& subject(std::uint8_t v) noexcept {
        edgefirst_msgs_reason_builder_set_subject(ptr(), v); return *this;
    }
    ReasonBuilder& motion(std::uint8_t v) noexcept {
        edgefirst_msgs_reason_builder_set_motion(ptr(), v); return *this;
    }
    ReasonBuilder& side(std::uint8_t v) noexcept {
        edgefirst_msgs_reason_builder_set_side(ptr(), v); return *this;
    }
    [[nodiscard]] expected<void, Error> label(const char* s) noexcept {
        if (edgefirst_msgs_reason_builder_set_label(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_reason_builder_set_label"));
        return {};
    }
    ReasonBuilder& subject_id(std::uint32_t v) noexcept {
        edgefirst_msgs_reason_builder_set_subject_id(ptr(), v); return *this;
    }
    ReasonBuilder& position(const geometry_msgs::Point& v) noexcept {
        edgefirst_msgs_reason_builder_set_position(ptr(), v.x, v.y, v.z);
        return *this;
    }
    ReasonBuilder& distance(float v) noexcept {
        edgefirst_msgs_reason_builder_set_distance(ptr(), v); return *this;
    }
    ReasonBuilder& along(float v) noexcept {
        edgefirst_msgs_reason_builder_set_along(ptr(), v); return *this;
    }
    ReasonBuilder& time_in(float v) noexcept {
        edgefirst_msgs_reason_builder_set_time_in(ptr(), v); return *this;
    }
    ReasonBuilder& time_out(float v) noexcept {
        edgefirst_msgs_reason_builder_set_time_out(ptr(), v); return *this;
    }
    ReasonBuilder& eta(float v) noexcept {
        edgefirst_msgs_reason_builder_set_eta(ptr(), v); return *this;
    }
    ReasonBuilder& value(float v) noexcept {
        edgefirst_msgs_reason_builder_set_value(ptr(), v); return *this;
    }
    ReasonBuilder& limit(float v) noexcept {
        edgefirst_msgs_reason_builder_set_limit(ptr(), v); return *this;
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - TargetBuilder
// ---------------------------------------------------------------------------

namespace edgefirst_msgs {
/// @brief Fluent builder for `edgefirst_msgs::Target` messages.
class TargetBuilder
    : public detail::BuilderBase<TargetBuilder,
                                 detail::TargetBuilderTraits> {
    using Base = detail::BuilderBase<TargetBuilder,
                                     detail::TargetBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    TargetBuilder& stamp(Time t) noexcept {
        edgefirst_msgs_target_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (edgefirst_msgs_target_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_target_builder_set_frame_id"));
        return {};
    }
    TargetBuilder& id(std::uint32_t v) noexcept {
        edgefirst_msgs_target_builder_set_id(ptr(), v); return *this;
    }
    TargetBuilder& state(std::uint8_t v) noexcept {
        edgefirst_msgs_target_builder_set_state(ptr(), v); return *this;
    }
    TargetBuilder& sources(std::uint8_t v) noexcept {
        edgefirst_msgs_target_builder_set_sources(ptr(), v); return *this;
    }
    [[nodiscard]] expected<void, Error> label(const char* s) noexcept {
        if (edgefirst_msgs_target_builder_set_label(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_target_builder_set_label"));
        return {};
    }
    TargetBuilder& confidence(float v) noexcept {
        edgefirst_msgs_target_builder_set_confidence(ptr(), v); return *this;
    }
    TargetBuilder& track_id(std::uint32_t v) noexcept {
        edgefirst_msgs_target_builder_set_track_id(ptr(), v); return *this;
    }
    TargetBuilder& position(const geometry_msgs::Point& v) noexcept {
        edgefirst_msgs_target_builder_set_position(ptr(), v.x, v.y, v.z);
        return *this;
    }
    TargetBuilder& velocity(const geometry_msgs::Vector3& v) noexcept {
        edgefirst_msgs_target_builder_set_velocity(ptr(), v.x, v.y, v.z);
        return *this;
    }
    [[nodiscard]] expected<void, Error>
    position_covariance(const std::array<float, 4>& cov) noexcept {
        if (edgefirst_msgs_target_builder_set_position_covariance(ptr(), cov.data()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_target_builder_set_position_covariance"));
        return {};
    }
    TargetBuilder& radius(float v) noexcept {
        edgefirst_msgs_target_builder_set_radius(ptr(), v); return *this;
    }
    TargetBuilder& standoff(float v) noexcept {
        edgefirst_msgs_target_builder_set_standoff(ptr(), v); return *this;
    }
    TargetBuilder& unseen(float v) noexcept {
        edgefirst_msgs_target_builder_set_unseen(ptr(), v); return *this;
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - CostmapStatusBuilder
// ---------------------------------------------------------------------------

namespace edgefirst_msgs {
/// @brief Fluent builder for `edgefirst_msgs::CostmapStatus` messages.
class CostmapStatusBuilder
    : public detail::BuilderBase<CostmapStatusBuilder,
                                 detail::CostmapStatusBuilderTraits> {
    using Base = detail::BuilderBase<CostmapStatusBuilder,
                                     detail::CostmapStatusBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    CostmapStatusBuilder& stamp(Time t) noexcept {
        edgefirst_msgs_costmap_status_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (edgefirst_msgs_costmap_status_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_costmap_status_builder_set_frame_id"));
        return {};
    }
    CostmapStatusBuilder& reset_stamp(Time t) noexcept {
        edgefirst_msgs_costmap_status_builder_set_reset_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    CostmapStatusBuilder& scans_processed(std::uint32_t v) noexcept {
        edgefirst_msgs_costmap_status_builder_set_scans_processed(ptr(), v); return *this;
    }
    CostmapStatusBuilder& scans_skipped(std::uint32_t v) noexcept {
        edgefirst_msgs_costmap_status_builder_set_scans_skipped(ptr(), v); return *this;
    }
    CostmapStatusBuilder& scans_dropped(std::uint32_t v) noexcept {
        edgefirst_msgs_costmap_status_builder_set_scans_dropped(ptr(), v); return *this;
    }
    CostmapStatusBuilder& class_misses(std::uint32_t v) noexcept {
        edgefirst_msgs_costmap_status_builder_set_class_misses(ptr(), v); return *this;
    }
    CostmapStatusBuilder& conflicts(std::uint32_t v) noexcept {
        edgefirst_msgs_costmap_status_builder_set_conflicts(ptr(), v); return *this;
    }
    CostmapStatusBuilder& flags(std::uint32_t v) noexcept {
        edgefirst_msgs_costmap_status_builder_set_flags(ptr(), v); return *this;
    }
    CostmapStatusBuilder& trusted_range(float v) noexcept {
        edgefirst_msgs_costmap_status_builder_set_trusted_range(ptr(), v); return *this;
    }
    CostmapStatusBuilder& pose_source(std::uint8_t v) noexcept {
        edgefirst_msgs_costmap_status_builder_set_pose_source(ptr(), v); return *this;
    }
    CostmapStatusBuilder& source_mode(std::uint8_t v) noexcept {
        edgefirst_msgs_costmap_status_builder_set_source_mode(ptr(), v); return *this;
    }
    CostmapStatusBuilder& lidar_health(std::uint8_t v) noexcept {
        edgefirst_msgs_costmap_status_builder_set_lidar_health(ptr(), v); return *this;
    }
    CostmapStatusBuilder& camera_health(std::uint8_t v) noexcept {
        edgefirst_msgs_costmap_status_builder_set_camera_health(ptr(), v); return *this;
    }
    CostmapStatusBuilder& imu_health(std::uint8_t v) noexcept {
        edgefirst_msgs_costmap_status_builder_set_imu_health(ptr(), v); return *this;
    }
    CostmapStatusBuilder& map_stamp(Time t) noexcept {
        edgefirst_msgs_costmap_status_builder_set_map_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    /// @brief Set the last_change reason (BORROWED — `reason` and its label
    ///        must remain valid until next setter/build/free). A null
    ///        pointer selects the unset reason.
    [[nodiscard]] expected<void, Error>
    last_change(const edgefirst_msgs_reason_elem_t* reason) noexcept {
        if (edgefirst_msgs_costmap_status_builder_set_last_change(ptr(), reason) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_costmap_status_builder_set_last_change"));
        return {};
    }
    CostmapStatusBuilder& last_change_stamp(Time t) noexcept {
        edgefirst_msgs_costmap_status_builder_set_last_change_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    CostmapStatusBuilder& blind_range(float v) noexcept {
        edgefirst_msgs_costmap_status_builder_set_blind_range(ptr(), v); return *this;
    }
    CostmapStatusBuilder& tracks(std::uint32_t v) noexcept {
        edgefirst_msgs_costmap_status_builder_set_tracks(ptr(), v); return *this;
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - PlannerStatusBuilder
// ---------------------------------------------------------------------------

namespace edgefirst_msgs {
/// @brief Fluent builder for `edgefirst_msgs::PlannerStatus` messages.
class PlannerStatusBuilder
    : public detail::BuilderBase<PlannerStatusBuilder,
                                 detail::PlannerStatusBuilderTraits> {
    using Base = detail::BuilderBase<PlannerStatusBuilder,
                                     detail::PlannerStatusBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    PlannerStatusBuilder& stamp(Time t) noexcept {
        edgefirst_msgs_planner_status_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (edgefirst_msgs_planner_status_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_planner_status_builder_set_frame_id"));
        return {};
    }
    PlannerStatusBuilder& reset_stamp(Time t) noexcept {
        edgefirst_msgs_planner_status_builder_set_reset_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    PlannerStatusBuilder& plans(std::uint32_t v) noexcept {
        edgefirst_msgs_planner_status_builder_set_plans(ptr(), v); return *this;
    }
    PlannerStatusBuilder& failed_checks(std::uint32_t v) noexcept {
        edgefirst_msgs_planner_status_builder_set_failed_checks(ptr(), v); return *this;
    }
    PlannerStatusBuilder& inputs_skipped(std::uint32_t v) noexcept {
        edgefirst_msgs_planner_status_builder_set_inputs_skipped(ptr(), v); return *this;
    }
    PlannerStatusBuilder& known_free_length(float v) noexcept {
        edgefirst_msgs_planner_status_builder_set_known_free_length(ptr(), v); return *this;
    }
    PlannerStatusBuilder& speed_limit(float v) noexcept {
        edgefirst_msgs_planner_status_builder_set_speed_limit(ptr(), v); return *this;
    }
    PlannerStatusBuilder& time_to_collision(float v) noexcept {
        edgefirst_msgs_planner_status_builder_set_time_to_collision(ptr(), v); return *this;
    }
    PlannerStatusBuilder& state(std::uint8_t v) noexcept {
        edgefirst_msgs_planner_status_builder_set_state(ptr(), v); return *this;
    }
    PlannerStatusBuilder& speed_limit_term(std::uint8_t v) noexcept {
        edgefirst_msgs_planner_status_builder_set_speed_limit_term(ptr(), v); return *this;
    }
    PlannerStatusBuilder& changes(std::uint32_t v) noexcept {
        edgefirst_msgs_planner_status_builder_set_changes(ptr(), v); return *this;
    }
    PlannerStatusBuilder& reroutes(std::uint32_t v) noexcept {
        edgefirst_msgs_planner_status_builder_set_reroutes(ptr(), v); return *this;
    }
    PlannerStatusBuilder& holds(std::uint32_t v) noexcept {
        edgefirst_msgs_planner_status_builder_set_holds(ptr(), v); return *this;
    }
    PlannerStatusBuilder& length(float v) noexcept {
        edgefirst_msgs_planner_status_builder_set_length(ptr(), v); return *this;
    }
    PlannerStatusBuilder& cost(float v) noexcept {
        edgefirst_msgs_planner_status_builder_set_cost(ptr(), v); return *this;
    }
    /// @brief Set the cause reason (BORROWED — `reason` and its label
    ///        must remain valid until next setter/build/free). A null
    ///        pointer selects the unset reason.
    [[nodiscard]] expected<void, Error>
    cause(const edgefirst_msgs_reason_elem_t* reason) noexcept {
        if (edgefirst_msgs_planner_status_builder_set_cause(ptr(), reason) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_planner_status_builder_set_cause"));
        return {};
    }
    /// @brief Set the last_change reason (BORROWED — `reason` and its label
    ///        must remain valid until next setter/build/free). A null
    ///        pointer selects the unset reason.
    [[nodiscard]] expected<void, Error>
    last_change(const edgefirst_msgs_reason_elem_t* reason) noexcept {
        if (edgefirst_msgs_planner_status_builder_set_last_change(ptr(), reason) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_planner_status_builder_set_last_change"));
        return {};
    }
    PlannerStatusBuilder& last_change_stamp(Time t) noexcept {
        edgefirst_msgs_planner_status_builder_set_last_change_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    /// @brief Set the advisories array (BORROWED — each element's label
    ///        pointer must remain valid until next setter/build/free).
    [[nodiscard]] expected<void, Error>
    advisories(span<const edgefirst_msgs_reason_elem_t> a) noexcept {
        if (edgefirst_msgs_planner_status_builder_set_advisories(ptr(), a.data(), a.size()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_planner_status_builder_set_advisories"));
        return {};
    }
    PlannerStatusBuilder& suggested_goal(const geometry_msgs::Point& v) noexcept {
        edgefirst_msgs_planner_status_builder_set_suggested_goal(ptr(), v.x, v.y, v.z);
        return *this;
    }
    /// @brief Set the target (BORROWED — `target`, its frame_id and its
    ///        label must remain valid until next setter/build/free). A null
    ///        pointer selects no target.
    [[nodiscard]] expected<void, Error>
    target(const edgefirst_msgs_target_elem_t* target) noexcept {
        if (edgefirst_msgs_planner_status_builder_set_target(ptr(), target) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_planner_status_builder_set_target"));
        return {};
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - ObstacleTrackBuilder
// ---------------------------------------------------------------------------

namespace edgefirst_msgs {
/// @brief Fluent builder for `edgefirst_msgs::ObstacleTrack` messages.
class ObstacleTrackBuilder
    : public detail::BuilderBase<ObstacleTrackBuilder,
                                 detail::ObstacleTrackBuilderTraits> {
    using Base = detail::BuilderBase<ObstacleTrackBuilder,
                                     detail::ObstacleTrackBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    ObstacleTrackBuilder& id(std::uint32_t v) noexcept {
        edgefirst_msgs_obstacle_track_builder_set_id(ptr(), v); return *this;
    }
    ObstacleTrackBuilder& camera_track_id(std::uint32_t v) noexcept {
        edgefirst_msgs_obstacle_track_builder_set_camera_track_id(ptr(), v); return *this;
    }
    ObstacleTrackBuilder& state(std::uint8_t v) noexcept {
        edgefirst_msgs_obstacle_track_builder_set_state(ptr(), v); return *this;
    }
    ObstacleTrackBuilder& sources(std::uint8_t v) noexcept {
        edgefirst_msgs_obstacle_track_builder_set_sources(ptr(), v); return *this;
    }
    ObstacleTrackBuilder& dynamic(bool v) noexcept {
        edgefirst_msgs_obstacle_track_builder_set_dynamic(ptr(), v); return *this;
    }
    [[nodiscard]] expected<void, Error> label(const char* s) noexcept {
        if (edgefirst_msgs_obstacle_track_builder_set_label(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_obstacle_track_builder_set_label"));
        return {};
    }
    ObstacleTrackBuilder& confidence(float v) noexcept {
        edgefirst_msgs_obstacle_track_builder_set_confidence(ptr(), v); return *this;
    }
    ObstacleTrackBuilder& position(const geometry_msgs::Point& v) noexcept {
        edgefirst_msgs_obstacle_track_builder_set_position(ptr(), v.x, v.y, v.z);
        return *this;
    }
    ObstacleTrackBuilder& velocity(const geometry_msgs::Vector3& v) noexcept {
        edgefirst_msgs_obstacle_track_builder_set_velocity(ptr(), v.x, v.y, v.z);
        return *this;
    }
    [[nodiscard]] expected<void, Error>
    position_covariance(const std::array<float, 4>& cov) noexcept {
        if (edgefirst_msgs_obstacle_track_builder_set_position_covariance(ptr(), cov.data()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_obstacle_track_builder_set_position_covariance"));
        return {};
    }
    [[nodiscard]] expected<void, Error>
    velocity_covariance(const std::array<float, 4>& cov) noexcept {
        if (edgefirst_msgs_obstacle_track_builder_set_velocity_covariance(ptr(), cov.data()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_obstacle_track_builder_set_velocity_covariance"));
        return {};
    }
    ObstacleTrackBuilder& radius(float v) noexcept {
        edgefirst_msgs_obstacle_track_builder_set_radius(ptr(), v); return *this;
    }
    ObstacleTrackBuilder& expected_radius(float v) noexcept {
        edgefirst_msgs_obstacle_track_builder_set_expected_radius(ptr(), v); return *this;
    }
    ObstacleTrackBuilder& length(float v) noexcept {
        edgefirst_msgs_obstacle_track_builder_set_length(ptr(), v); return *this;
    }
    ObstacleTrackBuilder& width(float v) noexcept {
        edgefirst_msgs_obstacle_track_builder_set_width(ptr(), v); return *this;
    }
    ObstacleTrackBuilder& heading(float v) noexcept {
        edgefirst_msgs_obstacle_track_builder_set_heading(ptr(), v); return *this;
    }
    ObstacleTrackBuilder& height(float v) noexcept {
        edgefirst_msgs_obstacle_track_builder_set_height(ptr(), v); return *this;
    }
    ObstacleTrackBuilder& points(std::uint32_t v) noexcept {
        edgefirst_msgs_obstacle_track_builder_set_points(ptr(), v); return *this;
    }
    ObstacleTrackBuilder& age(float v) noexcept {
        edgefirst_msgs_obstacle_track_builder_set_age(ptr(), v); return *this;
    }
    ObstacleTrackBuilder& unseen(float v) noexcept {
        edgefirst_msgs_obstacle_track_builder_set_unseen(ptr(), v); return *this;
    }
    ObstacleTrackBuilder& prediction_step(float v) noexcept {
        edgefirst_msgs_obstacle_track_builder_set_prediction_step(ptr(), v); return *this;
    }
    /// @brief Set the predicted positions from a flat (x, y, z) sequence.
    /// @param xyz `3 * count` contiguous doubles. BORROWED — must remain
    ///        valid until build/encode_into. The span size must be a
    ///        multiple of 3; otherwise the trailing remainder is ignored.
    [[nodiscard]] expected<void, Error>
    prediction(span<const double> xyz) noexcept {
        if (edgefirst_msgs_obstacle_track_builder_set_prediction(ptr(), xyz.data(), xyz.size() / 3) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_obstacle_track_builder_set_prediction"));
        return {};
    }
    /// @brief Set the standard deviation of each predicted position. BORROWED — must remain valid until
    ///        build/encode_into.
    [[nodiscard]] expected<void, Error>
    prediction_sigma(span<const float> v) noexcept {
        if (edgefirst_msgs_obstacle_track_builder_set_prediction_sigma(ptr(), v.data(), v.size()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_obstacle_track_builder_set_prediction_sigma"));
        return {};
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - ObstacleTrackArrayBuilder
// ---------------------------------------------------------------------------

namespace edgefirst_msgs {
/// @brief Fluent builder for `edgefirst_msgs::ObstacleTrackArray` messages.
class ObstacleTrackArrayBuilder
    : public detail::BuilderBase<ObstacleTrackArrayBuilder,
                                 detail::ObstacleTrackArrayBuilderTraits> {
    using Base = detail::BuilderBase<ObstacleTrackArrayBuilder,
                                     detail::ObstacleTrackArrayBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    ObstacleTrackArrayBuilder& stamp(Time t) noexcept {
        edgefirst_msgs_obstacle_track_array_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (edgefirst_msgs_obstacle_track_array_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_obstacle_track_array_builder_set_frame_id"));
        return {};
    }
    /// @brief Set the tracks array (BORROWED — each element's label,
    ///        prediction and prediction_sigma pointers must remain valid
    ///        until next setter/build/free).
    [[nodiscard]] expected<void, Error>
    tracks(span<const edgefirst_msgs_obstacle_track_elem_t> t) noexcept {
        if (edgefirst_msgs_obstacle_track_array_builder_set_tracks(ptr(), t.data(), t.size()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_obstacle_track_array_builder_set_tracks"));
        return {};
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - PassageBuilder
// ---------------------------------------------------------------------------

namespace edgefirst_msgs {
/// @brief Fluent builder for `edgefirst_msgs::Passage` messages.
class PassageBuilder
    : public detail::BuilderBase<PassageBuilder,
                                 detail::PassageBuilderTraits> {
    using Base = detail::BuilderBase<PassageBuilder,
                                     detail::PassageBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    PassageBuilder& id(std::uint32_t v) noexcept {
        edgefirst_msgs_passage_builder_set_id(ptr(), v); return *this;
    }
    PassageBuilder& kind(std::uint8_t v) noexcept {
        edgefirst_msgs_passage_builder_set_kind(ptr(), v); return *this;
    }
    PassageBuilder& state(std::uint8_t v) noexcept {
        edgefirst_msgs_passage_builder_set_state(ptr(), v); return *this;
    }
    PassageBuilder& sources(std::uint8_t v) noexcept {
        edgefirst_msgs_passage_builder_set_sources(ptr(), v); return *this;
    }
    PassageBuilder& opens(std::uint8_t v) noexcept {
        edgefirst_msgs_passage_builder_set_opens(ptr(), v); return *this;
    }
    [[nodiscard]] expected<void, Error> label(const char* s) noexcept {
        if (edgefirst_msgs_passage_builder_set_label(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_passage_builder_set_label"));
        return {};
    }
    PassageBuilder& confidence(float v) noexcept {
        edgefirst_msgs_passage_builder_set_confidence(ptr(), v); return *this;
    }
    PassageBuilder& start(const geometry_msgs::Point& v) noexcept {
        edgefirst_msgs_passage_builder_set_start(ptr(), v.x, v.y, v.z);
        return *this;
    }
    PassageBuilder& end(const geometry_msgs::Point& v) noexcept {
        edgefirst_msgs_passage_builder_set_end(ptr(), v.x, v.y, v.z);
        return *this;
    }
    PassageBuilder& clear_width(float v) noexcept {
        edgefirst_msgs_passage_builder_set_clear_width(ptr(), v); return *this;
    }
    PassageBuilder& swing(float v) noexcept {
        edgefirst_msgs_passage_builder_set_swing(ptr(), v); return *this;
    }
    PassageBuilder& angle(float v) noexcept {
        edgefirst_msgs_passage_builder_set_angle(ptr(), v); return *this;
    }
    PassageBuilder& unseen(float v) noexcept {
        edgefirst_msgs_passage_builder_set_unseen(ptr(), v); return *this;
    }
    PassageBuilder& since_change(float v) noexcept {
        edgefirst_msgs_passage_builder_set_since_change(ptr(), v); return *this;
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - PassageArrayBuilder
// ---------------------------------------------------------------------------

namespace edgefirst_msgs {
/// @brief Fluent builder for `edgefirst_msgs::PassageArray` messages.
class PassageArrayBuilder
    : public detail::BuilderBase<PassageArrayBuilder,
                                 detail::PassageArrayBuilderTraits> {
    using Base = detail::BuilderBase<PassageArrayBuilder,
                                     detail::PassageArrayBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    PassageArrayBuilder& stamp(Time t) noexcept {
        edgefirst_msgs_passage_array_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (edgefirst_msgs_passage_array_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_passage_array_builder_set_frame_id"));
        return {};
    }
    [[nodiscard]] expected<void, Error> source(const char* s) noexcept {
        if (edgefirst_msgs_passage_array_builder_set_source(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_passage_array_builder_set_source"));
        return {};
    }
    /// @brief Set the passages array (BORROWED — each element's label
    ///        pointer must remain valid until next setter/build/free).
    [[nodiscard]] expected<void, Error>
    passages(span<const edgefirst_msgs_passage_elem_t> p) noexcept {
        if (edgefirst_msgs_passage_array_builder_set_passages(ptr(), p.data(), p.size()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_passage_array_builder_set_passages"));
        return {};
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - SurfaceGridBuilder
// ---------------------------------------------------------------------------

namespace edgefirst_msgs {
/// @brief Fluent builder for `edgefirst_msgs::SurfaceGrid` messages.
class SurfaceGridBuilder
    : public detail::BuilderBase<SurfaceGridBuilder,
                                 detail::SurfaceGridBuilderTraits> {
    using Base = detail::BuilderBase<SurfaceGridBuilder,
                                     detail::SurfaceGridBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    SurfaceGridBuilder& stamp(Time t) noexcept {
        edgefirst_msgs_surface_grid_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (edgefirst_msgs_surface_grid_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_surface_grid_builder_set_frame_id"));
        return {};
    }
    /// @brief Set the MapMetaData info block (load time, resolution,
    ///        dimensions, origin pose).
    SurfaceGridBuilder& info(const nav_msgs::MapMetaData& m) noexcept {
        edgefirst_msgs_surface_grid_builder_set_info(ptr(),
            m.map_load_time.sec, m.map_load_time.nanosec,
            m.resolution, m.width, m.height,
            m.origin.px, m.origin.py, m.origin.pz,
            m.origin.ox, m.origin.oy, m.origin.oz, m.origin.ow);
        return *this;
    }
    /// @brief Set the labels of the surface classes (strings are copied into the builder).
    [[nodiscard]] expected<void, Error>
    labels(const char* const* strings, std::size_t count) noexcept {
        if (edgefirst_msgs_surface_grid_builder_set_labels(ptr(), strings, count) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_surface_grid_builder_set_labels"));
        return {};
    }
    /// @brief Set the cost of crossing each class. BORROWED — must remain valid until
    ///        build/encode_into.
    [[nodiscard]] expected<void, Error>
    cost(span<const std::uint8_t> v) noexcept {
        if (edgefirst_msgs_surface_grid_builder_set_cost(ptr(), v.data(), v.size()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_surface_grid_builder_set_cost"));
        return {};
    }
    /// @brief Set the class index of each cell. BORROWED — must remain valid until
    ///        build/encode_into.
    [[nodiscard]] expected<void, Error>
    data(span<const std::uint8_t> v) noexcept {
        if (edgefirst_msgs_surface_grid_builder_set_data(ptr(), v.data(), v.size()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_surface_grid_builder_set_data"));
        return {};
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - LidarInfoBuilder
// ---------------------------------------------------------------------------

namespace edgefirst_msgs {
/// @brief Fluent builder for `edgefirst_msgs::LidarInfo` messages.
class LidarInfoBuilder
    : public detail::BuilderBase<LidarInfoBuilder,
                                 detail::LidarInfoBuilderTraits> {
    using Base = detail::BuilderBase<LidarInfoBuilder,
                                     detail::LidarInfoBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    LidarInfoBuilder& stamp(Time t) noexcept {
        edgefirst_msgs_lidar_info_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (edgefirst_msgs_lidar_info_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_lidar_info_builder_set_frame_id"));
        return {};
    }
    [[nodiscard]] expected<void, Error> family(const char* s) noexcept {
        if (edgefirst_msgs_lidar_info_builder_set_family(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_lidar_info_builder_set_family"));
        return {};
    }
    [[nodiscard]] expected<void, Error> model(const char* s) noexcept {
        if (edgefirst_msgs_lidar_info_builder_set_model(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_lidar_info_builder_set_model"));
        return {};
    }
    [[nodiscard]] expected<void, Error> serial(const char* s) noexcept {
        if (edgefirst_msgs_lidar_info_builder_set_serial(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_lidar_info_builder_set_serial"));
        return {};
    }
    [[nodiscard]] expected<void, Error> firmware(const char* s) noexcept {
        if (edgefirst_msgs_lidar_info_builder_set_firmware(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_lidar_info_builder_set_firmware"));
        return {};
    }
    /// @brief Set the parameter names (strings are copied into the builder).
    [[nodiscard]] expected<void, Error>
    parameter_names(const char* const* strings, std::size_t count) noexcept {
        if (edgefirst_msgs_lidar_info_builder_set_parameter_names(ptr(), strings, count) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_lidar_info_builder_set_parameter_names"));
        return {};
    }
    /// @brief Set the parameter values, in the order of the names (strings are copied into the builder).
    [[nodiscard]] expected<void, Error>
    parameter_values(const char* const* strings, std::size_t count) noexcept {
        if (edgefirst_msgs_lidar_info_builder_set_parameter_values(ptr(), strings, count) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_lidar_info_builder_set_parameter_values"));
        return {};
    }
    LidarInfoBuilder& time_sync(std::uint8_t v) noexcept {
        edgefirst_msgs_lidar_info_builder_set_time_sync(ptr(), v); return *this;
    }
    LidarInfoBuilder& scan_rate(float v) noexcept {
        edgefirst_msgs_lidar_info_builder_set_scan_rate(ptr(), v); return *this;
    }
    LidarInfoBuilder& scan_duration(float v) noexcept {
        edgefirst_msgs_lidar_info_builder_set_scan_duration(ptr(), v); return *this;
    }
    LidarInfoBuilder& points(std::uint32_t v) noexcept {
        edgefirst_msgs_lidar_info_builder_set_points(ptr(), v); return *this;
    }
    LidarInfoBuilder& columns(std::uint32_t v) noexcept {
        edgefirst_msgs_lidar_info_builder_set_columns(ptr(), v); return *this;
    }
    LidarInfoBuilder& rows(std::uint32_t v) noexcept {
        edgefirst_msgs_lidar_info_builder_set_rows(ptr(), v); return *this;
    }
    LidarInfoBuilder& returns(std::uint8_t v) noexcept {
        edgefirst_msgs_lidar_info_builder_set_returns(ptr(), v); return *this;
    }
    LidarInfoBuilder& range_min(float v) noexcept {
        edgefirst_msgs_lidar_info_builder_set_range_min(ptr(), v); return *this;
    }
    LidarInfoBuilder& range_max(float v) noexcept {
        edgefirst_msgs_lidar_info_builder_set_range_max(ptr(), v); return *this;
    }
    LidarInfoBuilder& azimuth_min(float v) noexcept {
        edgefirst_msgs_lidar_info_builder_set_azimuth_min(ptr(), v); return *this;
    }
    LidarInfoBuilder& azimuth_max(float v) noexcept {
        edgefirst_msgs_lidar_info_builder_set_azimuth_max(ptr(), v); return *this;
    }
    LidarInfoBuilder& elevation_min(float v) noexcept {
        edgefirst_msgs_lidar_info_builder_set_elevation_min(ptr(), v); return *this;
    }
    LidarInfoBuilder& elevation_max(float v) noexcept {
        edgefirst_msgs_lidar_info_builder_set_elevation_max(ptr(), v); return *this;
    }
    LidarInfoBuilder& azimuth_step(float v) noexcept {
        edgefirst_msgs_lidar_info_builder_set_azimuth_step(ptr(), v); return *this;
    }
    /// @brief Set the lowest ray at each azimuth. BORROWED — must remain valid until
    ///        build/encode_into.
    [[nodiscard]] expected<void, Error>
    elevation_low(span<const float> v) noexcept {
        if (edgefirst_msgs_lidar_info_builder_set_elevation_low(ptr(), v.data(), v.size()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_lidar_info_builder_set_elevation_low"));
        return {};
    }
    /// @brief Set the highest ray at each azimuth. BORROWED — must remain valid until
    ///        build/encode_into.
    [[nodiscard]] expected<void, Error>
    elevation_high(span<const float> v) noexcept {
        if (edgefirst_msgs_lidar_info_builder_set_elevation_high(ptr(), v.data(), v.size()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_lidar_info_builder_set_elevation_high"));
        return {};
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// edgefirst_msgs - ControllerStatusBuilder
// ---------------------------------------------------------------------------

namespace edgefirst_msgs {
/// @brief Fluent builder for `edgefirst_msgs::ControllerStatus` messages.
class ControllerStatusBuilder
    : public detail::BuilderBase<ControllerStatusBuilder,
                                 detail::ControllerStatusBuilderTraits> {
    using Base = detail::BuilderBase<ControllerStatusBuilder,
                                     detail::ControllerStatusBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    ControllerStatusBuilder& stamp(Time t) noexcept {
        edgefirst_msgs_controller_status_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (edgefirst_msgs_controller_status_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_controller_status_builder_set_frame_id"));
        return {};
    }
    ControllerStatusBuilder& reset_stamp(Time t) noexcept {
        edgefirst_msgs_controller_status_builder_set_reset_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    ControllerStatusBuilder& stops(std::uint32_t v) noexcept {
        edgefirst_msgs_controller_status_builder_set_stops(ptr(), v); return *this;
    }
    ControllerStatusBuilder& slowdowns(std::uint32_t v) noexcept {
        edgefirst_msgs_controller_status_builder_set_slowdowns(ptr(), v); return *this;
    }
    ControllerStatusBuilder& waits(std::uint32_t v) noexcept {
        edgefirst_msgs_controller_status_builder_set_waits(ptr(), v); return *this;
    }
    ControllerStatusBuilder& blocks(std::uint32_t v) noexcept {
        edgefirst_msgs_controller_status_builder_set_blocks(ptr(), v); return *this;
    }
    ControllerStatusBuilder& mode(std::uint8_t v) noexcept {
        edgefirst_msgs_controller_status_builder_set_mode(ptr(), v); return *this;
    }
    ControllerStatusBuilder& state(std::uint8_t v) noexcept {
        edgefirst_msgs_controller_status_builder_set_state(ptr(), v); return *this;
    }
    ControllerStatusBuilder& owner(std::uint8_t v) noexcept {
        edgefirst_msgs_controller_status_builder_set_owner(ptr(), v); return *this;
    }
    ControllerStatusBuilder& robot_mode(std::uint8_t v) noexcept {
        edgefirst_msgs_controller_status_builder_set_robot_mode(ptr(), v); return *this;
    }
    ControllerStatusBuilder& verdict(std::uint8_t v) noexcept {
        edgefirst_msgs_controller_status_builder_set_verdict(ptr(), v); return *this;
    }
    ControllerStatusBuilder& speed_cap_term(std::uint8_t v) noexcept {
        edgefirst_msgs_controller_status_builder_set_speed_cap_term(ptr(), v); return *this;
    }
    ControllerStatusBuilder& speed_cap(float v) noexcept {
        edgefirst_msgs_controller_status_builder_set_speed_cap(ptr(), v); return *this;
    }
    ControllerStatusBuilder& free_distance(float v) noexcept {
        edgefirst_msgs_controller_status_builder_set_free_distance(ptr(), v); return *this;
    }
    ControllerStatusBuilder& cross_track_error(float v) noexcept {
        edgefirst_msgs_controller_status_builder_set_cross_track_error(ptr(), v); return *this;
    }
    ControllerStatusBuilder& goal_distance(float v) noexcept {
        edgefirst_msgs_controller_status_builder_set_goal_distance(ptr(), v); return *this;
    }
    ControllerStatusBuilder& target_bearing(float v) noexcept {
        edgefirst_msgs_controller_status_builder_set_target_bearing(ptr(), v); return *this;
    }
    ControllerStatusBuilder& requested(const geometry_msgs::Twist& t) noexcept {
        edgefirst_msgs_controller_status_builder_set_requested(ptr(), t.lx, t.ly, t.lz, t.ax, t.ay, t.az);
        return *this;
    }
    ControllerStatusBuilder& sent(const geometry_msgs::Twist& t) noexcept {
        edgefirst_msgs_controller_status_builder_set_sent(ptr(), t.lx, t.ly, t.lz, t.ax, t.ay, t.az);
        return *this;
    }
    ControllerStatusBuilder& measured(const geometry_msgs::Twist& t) noexcept {
        edgefirst_msgs_controller_status_builder_set_measured(ptr(), t.lx, t.ly, t.lz, t.ax, t.ay, t.az);
        return *this;
    }
    /// @brief Set the reason (BORROWED — `reason` and its label must remain
    ///        valid until next setter/build/free). A null pointer selects
    ///        the unset reason.
    [[nodiscard]] expected<void, Error>
    reason(const edgefirst_msgs_reason_elem_t* reason) noexcept {
        if (edgefirst_msgs_controller_status_builder_set_reason(ptr(), reason) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_controller_status_builder_set_reason"));
        return {};
    }
};
} // namespace edgefirst_msgs

// ---------------------------------------------------------------------------
// foxglove_msgs - FoxgloveCompressedVideoBuilder
// ---------------------------------------------------------------------------

/// @brief Fluent builder for `foxglove_msgs::CompressedVideo` messages.

namespace foxglove_msgs {
class CompressedVideoBuilder
    : public detail::BuilderBase<CompressedVideoBuilder,
                                 detail::FoxgloveCompressedVideoBuilderTraits> {
    using Base = detail::BuilderBase<CompressedVideoBuilder,
                                     detail::FoxgloveCompressedVideoBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    CompressedVideoBuilder& stamp(Time t) noexcept {
        foxglove_msgs_compressed_video_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    /// Alias for stamp(); matches the Foxglove schema field name.
    CompressedVideoBuilder& timestamp(Time t) noexcept { return stamp(t); }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (foxglove_msgs_compressed_video_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("foxglove_msgs_compressed_video_builder_set_frame_id"));
        return {};
    }
    [[nodiscard]] expected<void, Error>
    data(span<const std::uint8_t> d) noexcept {
        if (foxglove_msgs_compressed_video_builder_set_data(ptr(), d.data(), d.size()) != 0)
            return unexpected<Error>(Error::from_errno("foxglove_msgs_compressed_video_builder_set_data"));
        return {};
    }
    [[nodiscard]] expected<void, Error> format(const char* s) noexcept {
        if (foxglove_msgs_compressed_video_builder_set_format(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("foxglove_msgs_compressed_video_builder_set_format"));
        return {};
    }
};
} // namespace foxglove_msgs

// ---------------------------------------------------------------------------
// foxglove_msgs - FoxgloveCompressedImageBuilder
// ---------------------------------------------------------------------------

/// @brief Fluent builder for `foxglove_msgs::CompressedImage` messages.

namespace foxglove_msgs {
class CompressedImageBuilder
    : public detail::BuilderBase<CompressedImageBuilder,
                                 detail::FoxgloveCompressedImageBuilderTraits> {
    using Base = detail::BuilderBase<CompressedImageBuilder,
                                     detail::FoxgloveCompressedImageBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    CompressedImageBuilder& stamp(Time t) noexcept {
        foxglove_msgs_compressed_image_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    /// Alias for stamp(); matches the Foxglove schema field name.
    CompressedImageBuilder& timestamp(Time t) noexcept { return stamp(t); }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (foxglove_msgs_compressed_image_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("foxglove_msgs_compressed_image_builder_set_frame_id"));
        return {};
    }
    [[nodiscard]] expected<void, Error>
    data(span<const std::uint8_t> d) noexcept {
        if (foxglove_msgs_compressed_image_builder_set_data(ptr(), d.data(), d.size()) != 0)
            return unexpected<Error>(Error::from_errno("foxglove_msgs_compressed_image_builder_set_data"));
        return {};
    }
    [[nodiscard]] expected<void, Error> format(const char* s) noexcept {
        if (foxglove_msgs_compressed_image_builder_set_format(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("foxglove_msgs_compressed_image_builder_set_format"));
        return {};
    }
};
} // namespace foxglove_msgs

// ---------------------------------------------------------------------------
// foxglove_msgs - FoxgloveTextAnnotationBuilder
// ---------------------------------------------------------------------------

/// @brief Fluent builder for `foxglove_msgs::TextAnnotation` messages.

namespace foxglove_msgs {
class TextAnnotationBuilder
    : public detail::BuilderBase<TextAnnotationBuilder,
                                 detail::FoxgloveTextAnnotationBuilderTraits> {
    using Base = detail::BuilderBase<TextAnnotationBuilder,
                                     detail::FoxgloveTextAnnotationBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    TextAnnotationBuilder& timestamp(Time t) noexcept {
        foxglove_msgs_text_annotation_builder_set_timestamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    TextAnnotationBuilder& position(double x, double y) noexcept {
        foxglove_msgs_text_annotation_builder_set_position(ptr(), x, y);
        return *this;
    }
    [[nodiscard]] expected<void, Error> text(const char* s) noexcept {
        if (foxglove_msgs_text_annotation_builder_set_text(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("foxglove_msgs_text_annotation_builder_set_text"));
        return {};
    }
    TextAnnotationBuilder& font_size(double v) noexcept {
        foxglove_msgs_text_annotation_builder_set_font_size(ptr(), v);
        return *this;
    }
    TextAnnotationBuilder& text_color(double r, double g,
                                              double b, double a) noexcept {
        foxglove_msgs_text_annotation_builder_set_text_color(ptr(), r, g, b, a);
        return *this;
    }
    TextAnnotationBuilder& background_color(double r, double g,
                                                    double b, double a) noexcept {
        foxglove_msgs_text_annotation_builder_set_background_color(ptr(), r, g, b, a);
        return *this;
    }
};
} // namespace foxglove_msgs

// ---------------------------------------------------------------------------
// foxglove_msgs - FoxglovePointAnnotationBuilder
// ---------------------------------------------------------------------------

/// @brief Fluent builder for `foxglove_msgs::PointsAnnotation` messages.

namespace foxglove_msgs {
class PointAnnotationBuilder
    : public detail::BuilderBase<PointAnnotationBuilder,
                                 detail::FoxglovePointAnnotationBuilderTraits> {
    using Base = detail::BuilderBase<PointAnnotationBuilder,
                                     detail::FoxglovePointAnnotationBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    PointAnnotationBuilder& timestamp(Time t) noexcept {
        foxglove_msgs_point_annotation_builder_set_timestamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    PointAnnotationBuilder& type(std::uint8_t v) noexcept {
        foxglove_msgs_point_annotation_builder_set_type(ptr(), v);
        return *this;
    }
    /// @brief Set points array (BORROWED).
    [[nodiscard]] expected<void, Error>
    points(span<const foxglove_msgs_point2_elem_t> pts) noexcept {
        if (foxglove_msgs_point_annotation_builder_set_points(ptr(), pts.data(), pts.size()) != 0)
            return unexpected<Error>(Error::from_errno("foxglove_msgs_point_annotation_builder_set_points"));
        return {};
    }
    PointAnnotationBuilder& outline_color(double r, double g,
                                                  double b, double a) noexcept {
        foxglove_msgs_point_annotation_builder_set_outline_color(ptr(), r, g, b, a);
        return *this;
    }
    /// @brief Set per-point outline colors (BORROWED).
    [[nodiscard]] expected<void, Error>
    outline_colors(span<const foxglove_msgs_color_elem_t> colors) noexcept {
        if (foxglove_msgs_point_annotation_builder_set_outline_colors(ptr(), colors.data(), colors.size()) != 0)
            return unexpected<Error>(Error::from_errno("foxglove_msgs_point_annotation_builder_set_outline_colors"));
        return {};
    }
    PointAnnotationBuilder& fill_color(double r, double g,
                                               double b, double a) noexcept {
        foxglove_msgs_point_annotation_builder_set_fill_color(ptr(), r, g, b, a);
        return *this;
    }
    PointAnnotationBuilder& thickness(double v) noexcept {
        foxglove_msgs_point_annotation_builder_set_thickness(ptr(), v);
        return *this;
    }
};
} // namespace foxglove_msgs

// ---------------------------------------------------------------------------
// foxglove_msgs - FoxgloveImageAnnotationBuilder
// ---------------------------------------------------------------------------

/// @brief Fluent builder for `foxglove_msgs::ImageAnnotations` messages.

namespace foxglove_msgs {
class ImageAnnotationBuilder
    : public detail::BuilderBase<ImageAnnotationBuilder,
                                 detail::FoxgloveImageAnnotationBuilderTraits> {
    using Base = detail::BuilderBase<ImageAnnotationBuilder,
                                     detail::FoxgloveImageAnnotationBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    /// @brief Set circle annotations (BORROWED).
    [[nodiscard]] expected<void, Error>
    circles(span<const foxglove_msgs_circle_annotation_elem_t> c) noexcept {
        if (foxglove_msgs_image_annotation_builder_set_circles(ptr(), c.data(), c.size()) != 0)
            return unexpected<Error>(Error::from_errno("foxglove_msgs_image_annotation_builder_set_circles"));
        return {};
    }
    /// @brief Set point annotations (BORROWED — inner arrays also borrowed).
    [[nodiscard]] expected<void, Error>
    points(span<const foxglove_msgs_point_annotation_elem_t> p) noexcept {
        if (foxglove_msgs_image_annotation_builder_set_points(ptr(), p.data(), p.size()) != 0)
            return unexpected<Error>(Error::from_errno("foxglove_msgs_image_annotation_builder_set_points"));
        return {};
    }
    /// @brief Set text annotations (BORROWED — each element's text must
    ///        remain valid).
    [[nodiscard]] expected<void, Error>
    texts(span<const foxglove_msgs_text_annotation_elem_t> t) noexcept {
        if (foxglove_msgs_image_annotation_builder_set_texts(ptr(), t.data(), t.size()) != 0)
            return unexpected<Error>(Error::from_errno("foxglove_msgs_image_annotation_builder_set_texts"));
        return {};
    }
};
} // namespace foxglove_msgs

// ---------------------------------------------------------------------------
// DE-2781 nav_msgs / sensor_msgs builders
// ---------------------------------------------------------------------------

/// @brief Fluent builder for `sensor_msgs::RelativeHumidity` messages.

namespace sensor_msgs {
class RelativeHumidityBuilder
    : public detail::BuilderBase<RelativeHumidityBuilder,
                                 detail::RelativeHumidityBuilderTraits> {
    using Base = detail::BuilderBase<RelativeHumidityBuilder,
                                     detail::RelativeHumidityBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    RelativeHumidityBuilder& stamp(Time t) noexcept {
        sensor_msgs_relative_humidity_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (sensor_msgs_relative_humidity_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_relative_humidity_builder_set_frame_id"));
        return {};
    }
    /// @brief Set the relative humidity (dimensionless ratio in [0, 1]).
    RelativeHumidityBuilder& relative_humidity(double v) noexcept {
        sensor_msgs_relative_humidity_builder_set_relative_humidity(ptr(), v); return *this;
    }
    RelativeHumidityBuilder& variance(double v) noexcept {
        sensor_msgs_relative_humidity_builder_set_variance(ptr(), v); return *this;
    }
};
} // namespace sensor_msgs

/// @brief Fluent builder for `sensor_msgs::TimeReference` messages.

namespace sensor_msgs {
class TimeReferenceBuilder
    : public detail::BuilderBase<TimeReferenceBuilder,
                                 detail::TimeReferenceBuilderTraits> {
    using Base = detail::BuilderBase<TimeReferenceBuilder,
                                     detail::TimeReferenceBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    TimeReferenceBuilder& stamp(Time t) noexcept {
        sensor_msgs_time_reference_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (sensor_msgs_time_reference_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_time_reference_builder_set_frame_id"));
        return {};
    }
    /// @brief Set the referenced time (the time being reported).
    TimeReferenceBuilder& time_ref(Time t) noexcept {
        sensor_msgs_time_reference_builder_set_time_ref(ptr(), t.sec, t.nanosec);
        return *this;
    }
    /// @brief Set the time source description (string copied into builder).
    [[nodiscard]] expected<void, Error> source(const char* s) noexcept {
        if (sensor_msgs_time_reference_builder_set_source(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("sensor_msgs_time_reference_builder_set_source"));
        return {};
    }
};
} // namespace sensor_msgs

/// @brief Fluent builder for `nav_msgs::GridCells` messages.

namespace nav_msgs {
class GridCellsBuilder
    : public detail::BuilderBase<GridCellsBuilder, detail::GridCellsBuilderTraits> {
    using Base = detail::BuilderBase<GridCellsBuilder, detail::GridCellsBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    GridCellsBuilder& stamp(Time t) noexcept {
        nav_msgs_grid_cells_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (nav_msgs_grid_cells_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("nav_msgs_grid_cells_builder_set_frame_id"));
        return {};
    }
    GridCellsBuilder& cell_width(float v) noexcept {
        nav_msgs_grid_cells_builder_set_cell_width(ptr(), v); return *this;
    }
    GridCellsBuilder& cell_height(float v) noexcept {
        nav_msgs_grid_cells_builder_set_cell_height(ptr(), v); return *this;
    }
    /// @brief Set the cell centre points from a flat (x, y, z) sequence.
    /// @param xyz `3 * cell_count` contiguous doubles. BORROWED — must
    ///        remain valid until build/encode_into. The span size must be a
    ///        multiple of 3; otherwise the trailing remainder is ignored.
    [[nodiscard]] expected<void, Error>
    cells(span<const double> xyz) noexcept {
        if (nav_msgs_grid_cells_builder_set_cells(ptr(), xyz.data(), xyz.size() / 3) != 0)
            return unexpected<Error>(Error::from_errno("nav_msgs_grid_cells_builder_set_cells"));
        return {};
    }
};
} // namespace nav_msgs

/// @brief Fluent builder for `nav_msgs::OccupancyGrid` messages.

namespace nav_msgs {
class OccupancyGridBuilder
    : public detail::BuilderBase<OccupancyGridBuilder,
                                 detail::OccupancyGridBuilderTraits> {
    using Base = detail::BuilderBase<OccupancyGridBuilder,
                                     detail::OccupancyGridBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    OccupancyGridBuilder& stamp(Time t) noexcept {
        nav_msgs_occupancy_grid_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (nav_msgs_occupancy_grid_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("nav_msgs_occupancy_grid_builder_set_frame_id"));
        return {};
    }
    /// @brief Set the MapMetaData info block (load time, resolution,
    ///        dimensions, origin pose).
    OccupancyGridBuilder& info(const MapMetaData& m) noexcept {
        nav_msgs_occupancy_grid_builder_set_info(ptr(),
            m.map_load_time.sec, m.map_load_time.nanosec,
            m.resolution, m.width, m.height,
            m.origin.px, m.origin.py, m.origin.pz,
            m.origin.ox, m.origin.oy, m.origin.oz, m.origin.ow);
        return *this;
    }
    /// @brief Set the occupancy values (one int8_t per cell). BORROWED —
    ///        must remain valid until build/encode_into.
    [[nodiscard]] expected<void, Error>
    data(span<const std::int8_t> d) noexcept {
        if (nav_msgs_occupancy_grid_builder_set_data(ptr(), d.data(), d.size()) != 0)
            return unexpected<Error>(Error::from_errno("nav_msgs_occupancy_grid_builder_set_data"));
        return {};
    }
};
} // namespace nav_msgs

/// @brief Fluent builder for `nav_msgs::Path` messages.
///
/// Poses are appended one at a time with `add_pose()`, each carrying its own
/// per-element `PoseStamped` header (stamp + frame_id).

namespace nav_msgs {
class PathBuilder
    : public detail::BuilderBase<PathBuilder, detail::PathBuilderTraits> {
    using Base = detail::BuilderBase<PathBuilder, detail::PathBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    PathBuilder& stamp(Time t) noexcept {
        nav_msgs_path_builder_set_stamp(ptr(), t.sec, t.nanosec);
        return *this;
    }
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (nav_msgs_path_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("nav_msgs_path_builder_set_frame_id"));
        return {};
    }
    /// @brief Append one `PoseStamped` to the path.
    /// @param stamp Per-element header stamp.
    /// @param frame_id Per-element header frame_id (copied into the builder).
    /// @param pose The pose (position + orientation quaternion).
    /// @return Empty on success, or an Error (`EINVAL`) if @p frame_id is
    ///         NULL or not valid UTF-8.
    [[nodiscard]] expected<void, Error>
    add_pose(Time stamp, const char* frame_id, Pose pose) noexcept {
        if (nav_msgs_path_builder_add_pose(ptr(), stamp.sec, stamp.nanosec, frame_id,
                                      pose.px, pose.py, pose.pz,
                                      pose.ox, pose.oy, pose.oz, pose.ow) != 0)
            return unexpected<Error>(Error::from_errno("nav_msgs_path_builder_add_pose"));
        return {};
    }
};
} // namespace nav_msgs

// =============================================================================
// mavros_msgs View classes
// =============================================================================

/// @brief Zero-copy view of a mavros_msgs/Altitude CDR buffer.

namespace mavros_msgs {
class AltitudeView : public detail::ViewBase<AltitudeView, detail::MavrosAltitudeTraits> {
    using Base = detail::ViewBase<AltitudeView, detail::MavrosAltitudeTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    [[nodiscard]] Time stamp() const noexcept {
        return {mavros_msgs_altitude_get_stamp_sec(handle()),
                mavros_msgs_altitude_get_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return mavros_msgs_altitude_get_frame_id(handle());
    }
    [[nodiscard]] float monotonic() const noexcept {
        return mavros_msgs_altitude_get_monotonic(handle());
    }
    [[nodiscard]] float amsl() const noexcept {
        return mavros_msgs_altitude_get_amsl(handle());
    }
    [[nodiscard]] float local() const noexcept {
        return mavros_msgs_altitude_get_local(handle());
    }
    [[nodiscard]] float relative() const noexcept {
        return mavros_msgs_altitude_get_relative(handle());
    }
    [[nodiscard]] float terrain() const noexcept {
        return mavros_msgs_altitude_get_terrain(handle());
    }
    [[nodiscard]] float bottom_clearance() const noexcept {
        return mavros_msgs_altitude_get_bottom_clearance(handle());
    }
};
} // namespace mavros_msgs

/// @brief Zero-copy view of a mavros_msgs/VfrHud CDR buffer.

namespace mavros_msgs {
class VfrHudView : public detail::ViewBase<VfrHudView, detail::MavrosVfrHudTraits> {
    using Base = detail::ViewBase<VfrHudView, detail::MavrosVfrHudTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    [[nodiscard]] Time stamp() const noexcept {
        return {mavros_msgs_vfrhud_get_stamp_sec(handle()),
                mavros_msgs_vfrhud_get_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return mavros_msgs_vfrhud_get_frame_id(handle());
    }
    [[nodiscard]] float airspeed() const noexcept {
        return mavros_msgs_vfrhud_get_airspeed(handle());
    }
    [[nodiscard]] float groundspeed() const noexcept {
        return mavros_msgs_vfrhud_get_groundspeed(handle());
    }
    [[nodiscard]] std::int16_t heading() const noexcept {
        return mavros_msgs_vfrhud_get_heading(handle());
    }
    [[nodiscard]] float throttle() const noexcept {
        return mavros_msgs_vfrhud_get_throttle(handle());
    }
    [[nodiscard]] float altitude() const noexcept {
        return mavros_msgs_vfrhud_get_altitude(handle());
    }
    [[nodiscard]] float climb() const noexcept {
        return mavros_msgs_vfrhud_get_climb(handle());
    }
};
} // namespace mavros_msgs

/// @brief Zero-copy view of a mavros_msgs/EstimatorStatus CDR buffer.

namespace mavros_msgs {
class EstimatorStatusView : public detail::ViewBase<EstimatorStatusView, detail::MavrosEstimatorStatusTraits> {
    using Base = detail::ViewBase<EstimatorStatusView, detail::MavrosEstimatorStatusTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    [[nodiscard]] Time stamp() const noexcept {
        return {mavros_msgs_estimator_status_get_stamp_sec(handle()),
                mavros_msgs_estimator_status_get_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return mavros_msgs_estimator_status_get_frame_id(handle());
    }
    [[nodiscard]] bool attitude_status_flag() const noexcept {
        return mavros_msgs_estimator_status_get_attitude_status_flag(handle());
    }
    [[nodiscard]] bool velocity_horiz_status_flag() const noexcept {
        return mavros_msgs_estimator_status_get_velocity_horiz_status_flag(handle());
    }
    [[nodiscard]] bool velocity_vert_status_flag() const noexcept {
        return mavros_msgs_estimator_status_get_velocity_vert_status_flag(handle());
    }
    [[nodiscard]] bool pos_horiz_rel_status_flag() const noexcept {
        return mavros_msgs_estimator_status_get_pos_horiz_rel_status_flag(handle());
    }
    [[nodiscard]] bool pos_horiz_abs_status_flag() const noexcept {
        return mavros_msgs_estimator_status_get_pos_horiz_abs_status_flag(handle());
    }
    [[nodiscard]] bool pos_vert_abs_status_flag() const noexcept {
        return mavros_msgs_estimator_status_get_pos_vert_abs_status_flag(handle());
    }
    [[nodiscard]] bool pos_vert_agl_status_flag() const noexcept {
        return mavros_msgs_estimator_status_get_pos_vert_agl_status_flag(handle());
    }
    [[nodiscard]] bool const_pos_mode_status_flag() const noexcept {
        return mavros_msgs_estimator_status_get_const_pos_mode_status_flag(handle());
    }
    [[nodiscard]] bool pred_pos_horiz_rel_status_flag() const noexcept {
        return mavros_msgs_estimator_status_get_pred_pos_horiz_rel_status_flag(handle());
    }
    [[nodiscard]] bool pred_pos_horiz_abs_status_flag() const noexcept {
        return mavros_msgs_estimator_status_get_pred_pos_horiz_abs_status_flag(handle());
    }
    [[nodiscard]] bool gps_glitch_status_flag() const noexcept {
        return mavros_msgs_estimator_status_get_gps_glitch_status_flag(handle());
    }
    [[nodiscard]] bool accel_error_status_flag() const noexcept {
        return mavros_msgs_estimator_status_get_accel_error_status_flag(handle());
    }
};
} // namespace mavros_msgs

/// @brief Zero-copy view of a mavros_msgs/ExtendedState CDR buffer.

namespace mavros_msgs {
class ExtendedStateView : public detail::ViewBase<ExtendedStateView, detail::MavrosExtendedStateTraits> {
    using Base = detail::ViewBase<ExtendedStateView, detail::MavrosExtendedStateTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    static constexpr std::uint8_t VTOL_STATE_UNDEFINED        = 0;
    static constexpr std::uint8_t VTOL_STATE_TRANSITION_TO_FW = 1;
    static constexpr std::uint8_t VTOL_STATE_TRANSITION_TO_MC = 2;
    static constexpr std::uint8_t VTOL_STATE_MC               = 3;
    static constexpr std::uint8_t VTOL_STATE_FW               = 4;

    static constexpr std::uint8_t LANDED_STATE_UNDEFINED  = 0;
    static constexpr std::uint8_t LANDED_STATE_ON_GROUND  = 1;
    static constexpr std::uint8_t LANDED_STATE_IN_AIR     = 2;
    static constexpr std::uint8_t LANDED_STATE_TAKEOFF    = 3;
    static constexpr std::uint8_t LANDED_STATE_LANDING    = 4;

    [[nodiscard]] Time stamp() const noexcept {
        return {mavros_msgs_extended_state_get_stamp_sec(handle()),
                mavros_msgs_extended_state_get_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return mavros_msgs_extended_state_get_frame_id(handle());
    }
    [[nodiscard]] std::uint8_t vtol_state() const noexcept {
        return mavros_msgs_extended_state_get_vtol_state(handle());
    }
    [[nodiscard]] std::uint8_t landed_state() const noexcept {
        return mavros_msgs_extended_state_get_landed_state(handle());
    }
};
} // namespace mavros_msgs

/// @brief Zero-copy view of a mavros_msgs/SysStatus CDR buffer.
///
/// Field units follow the raw MAVLink SYS_STATUS message definition —
/// no conversions are applied.
/// @see https://mavlink.io/en/messages/common.html#SYS_STATUS

namespace mavros_msgs {
class SysStatusView : public detail::ViewBase<SysStatusView, detail::MavrosSysStatusTraits> {
    using Base = detail::ViewBase<SysStatusView, detail::MavrosSysStatusTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    [[nodiscard]] Time stamp() const noexcept {
        return {mavros_msgs_sys_status_get_stamp_sec(handle()),
                mavros_msgs_sys_status_get_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return mavros_msgs_sys_status_get_frame_id(handle());
    }
    /// Bitmask of onboard sensors present.
    [[nodiscard]] std::uint32_t sensors_present() const noexcept {
        return mavros_msgs_sys_status_get_sensors_present(handle());
    }
    /// Bitmask of onboard sensors enabled.
    [[nodiscard]] std::uint32_t sensors_enabled() const noexcept {
        return mavros_msgs_sys_status_get_sensors_enabled(handle());
    }
    /// Bitmask of onboard sensors reporting healthy.
    [[nodiscard]] std::uint32_t sensors_health() const noexcept {
        return mavros_msgs_sys_status_get_sensors_health(handle());
    }
    /// Maximum CPU/MCU usage in per-mille (0–1000).
    [[nodiscard]] std::uint16_t load() const noexcept {
        return mavros_msgs_sys_status_get_load(handle());
    }
    /// Battery voltage in millivolts (mV). UINT16_MAX if unknown.
    [[nodiscard]] std::uint16_t voltage_battery() const noexcept {
        return mavros_msgs_sys_status_get_voltage_battery(handle());
    }
    /// Battery current in centi-amperes (cA, 10 mA steps). -1 if unknown.
    [[nodiscard]] std::int16_t current_battery() const noexcept {
        return mavros_msgs_sys_status_get_current_battery(handle());
    }
    /// Battery remaining, 0–100 (%). -1 if not estimated.
    [[nodiscard]] std::int8_t battery_remaining() const noexcept {
        return mavros_msgs_sys_status_get_battery_remaining(handle());
    }
    /// Communication drop rate in per-mille.
    [[nodiscard]] std::uint16_t drop_rate_comm() const noexcept {
        return mavros_msgs_sys_status_get_drop_rate_comm(handle());
    }
    /// Communication error count.
    [[nodiscard]] std::uint16_t errors_comm() const noexcept {
        return mavros_msgs_sys_status_get_errors_comm(handle());
    }
    /// Autopilot-specific error count 1.
    [[nodiscard]] std::uint16_t errors_count1() const noexcept {
        return mavros_msgs_sys_status_get_errors_count1(handle());
    }
    /// Autopilot-specific error count 2.
    [[nodiscard]] std::uint16_t errors_count2() const noexcept {
        return mavros_msgs_sys_status_get_errors_count2(handle());
    }
    /// Autopilot-specific error count 3.
    [[nodiscard]] std::uint16_t errors_count3() const noexcept {
        return mavros_msgs_sys_status_get_errors_count3(handle());
    }
    /// Autopilot-specific error count 4.
    [[nodiscard]] std::uint16_t errors_count4() const noexcept {
        return mavros_msgs_sys_status_get_errors_count4(handle());
    }
};
} // namespace mavros_msgs

/// @brief Zero-copy view of a mavros_msgs/State CDR buffer.

namespace mavros_msgs {
class StateView : public detail::ViewBase<StateView, detail::MavrosStateTraits> {
    using Base = detail::ViewBase<StateView, detail::MavrosStateTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    static constexpr std::uint8_t MAV_STATE_UNINIT             = 0;
    static constexpr std::uint8_t MAV_STATE_BOOT               = 1;
    static constexpr std::uint8_t MAV_STATE_CALIBRATING        = 2;
    static constexpr std::uint8_t MAV_STATE_STANDBY            = 3;
    static constexpr std::uint8_t MAV_STATE_ACTIVE             = 4;
    static constexpr std::uint8_t MAV_STATE_CRITICAL           = 5;
    static constexpr std::uint8_t MAV_STATE_EMERGENCY          = 6;
    static constexpr std::uint8_t MAV_STATE_POWEROFF           = 7;
    static constexpr std::uint8_t MAV_STATE_FLIGHT_TERMINATION = 8;

    [[nodiscard]] Time stamp() const noexcept {
        return {mavros_msgs_state_get_stamp_sec(handle()),
                mavros_msgs_state_get_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return mavros_msgs_state_get_frame_id(handle());
    }
    [[nodiscard]] bool connected() const noexcept {
        return mavros_msgs_state_get_connected(handle());
    }
    [[nodiscard]] bool armed() const noexcept {
        return mavros_msgs_state_get_armed(handle());
    }
    [[nodiscard]] bool guided() const noexcept {
        return mavros_msgs_state_get_guided(handle());
    }
    [[nodiscard]] bool manual_input() const noexcept {
        return mavros_msgs_state_get_manual_input(handle());
    }
    [[nodiscard]] std::string_view mode() const noexcept {
        return mavros_msgs_state_get_mode(handle());
    }
    [[nodiscard]] std::uint8_t system_status() const noexcept {
        return mavros_msgs_state_get_system_status(handle());
    }
};
} // namespace mavros_msgs

/// @brief Zero-copy view of a mavros_msgs/StatusText CDR buffer.

namespace mavros_msgs {
class StatusTextView : public detail::ViewBase<StatusTextView, detail::MavrosStatusTextTraits> {
    using Base = detail::ViewBase<StatusTextView, detail::MavrosStatusTextTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    static constexpr std::uint8_t SEVERITY_EMERGENCY = 0;
    static constexpr std::uint8_t SEVERITY_ALERT     = 1;
    static constexpr std::uint8_t SEVERITY_CRITICAL  = 2;
    static constexpr std::uint8_t SEVERITY_ERROR     = 3;
    static constexpr std::uint8_t SEVERITY_WARNING   = 4;
    static constexpr std::uint8_t SEVERITY_NOTICE    = 5;
    static constexpr std::uint8_t SEVERITY_INFO      = 6;
    static constexpr std::uint8_t SEVERITY_DEBUG     = 7;

    [[nodiscard]] Time stamp() const noexcept {
        return {mavros_msgs_status_text_get_stamp_sec(handle()),
                mavros_msgs_status_text_get_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return mavros_msgs_status_text_get_frame_id(handle());
    }
    [[nodiscard]] std::uint8_t severity() const noexcept {
        return mavros_msgs_status_text_get_severity(handle());
    }
    [[nodiscard]] std::string_view text() const noexcept {
        return mavros_msgs_status_text_get_text(handle());
    }
};
} // namespace mavros_msgs

/// @brief Zero-copy view of a mavros_msgs/GPSRAW CDR buffer.
///
/// Field units follow the raw MAVLink GPS_RAW_INT message definition —
/// no conversions are applied.
/// @see https://mavlink.io/en/messages/common.html#GPS_RAW_INT

namespace mavros_msgs {
class GpsRawView : public detail::ViewBase<GpsRawView, detail::MavrosGpsRawTraits> {
    using Base = detail::ViewBase<GpsRawView, detail::MavrosGpsRawTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    static constexpr std::uint8_t GPS_FIX_TYPE_NO_GPS    = 0;
    static constexpr std::uint8_t GPS_FIX_TYPE_NO_FIX    = 1;
    static constexpr std::uint8_t GPS_FIX_TYPE_2D_FIX    = 2;
    static constexpr std::uint8_t GPS_FIX_TYPE_3D_FIX    = 3;
    static constexpr std::uint8_t GPS_FIX_TYPE_DGPS      = 4;
    static constexpr std::uint8_t GPS_FIX_TYPE_RTK_FLOAT = 5;
    static constexpr std::uint8_t GPS_FIX_TYPE_RTK_FIXED = 6;
    static constexpr std::uint8_t GPS_FIX_TYPE_STATIC    = 7;
    static constexpr std::uint8_t GPS_FIX_TYPE_PPP       = 8;

    [[nodiscard]] Time stamp() const noexcept {
        return {mavros_msgs_gps_raw_get_stamp_sec(handle()),
                mavros_msgs_gps_raw_get_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return mavros_msgs_gps_raw_get_frame_id(handle());
    }
    /// GPS fix type (see GPS_FIX_TYPE_* constants).
    [[nodiscard]] std::uint8_t fix_type() const noexcept {
        return mavros_msgs_gps_raw_get_fix_type(handle());
    }
    /// Latitude in degrees * 1e7 (degE7).
    [[nodiscard]] std::int32_t lat() const noexcept {
        return mavros_msgs_gps_raw_get_lat(handle());
    }
    /// Longitude in degrees * 1e7 (degE7).
    [[nodiscard]] std::int32_t lon() const noexcept {
        return mavros_msgs_gps_raw_get_lon(handle());
    }
    /// Altitude above MSL in millimetres (mm).
    [[nodiscard]] std::int32_t alt() const noexcept {
        return mavros_msgs_gps_raw_get_alt(handle());
    }
    /// GPS HDOP in cm. UINT16_MAX if unknown.
    [[nodiscard]] std::uint16_t eph() const noexcept {
        return mavros_msgs_gps_raw_get_eph(handle());
    }
    /// GPS VDOP in cm. UINT16_MAX if unknown.
    [[nodiscard]] std::uint16_t epv() const noexcept {
        return mavros_msgs_gps_raw_get_epv(handle());
    }
    /// GPS ground speed in cm/s. UINT16_MAX if unknown.
    [[nodiscard]] std::uint16_t vel() const noexcept {
        return mavros_msgs_gps_raw_get_vel(handle());
    }
    /// Course over ground in centidegrees (0-35999). UINT16_MAX if unknown.
    [[nodiscard]] std::uint16_t cog() const noexcept {
        return mavros_msgs_gps_raw_get_cog(handle());
    }
    /// Number of satellites visible. UINT8_MAX if unknown.
    [[nodiscard]] std::uint8_t satellites_visible() const noexcept {
        return mavros_msgs_gps_raw_get_satellites_visible(handle());
    }
    /// Altitude above WGS84 ellipsoid in millimetres (mm).
    [[nodiscard]] std::int32_t alt_ellipsoid() const noexcept {
        return mavros_msgs_gps_raw_get_alt_ellipsoid(handle());
    }
    /// Horizontal position uncertainty in millimetres (mm).
    [[nodiscard]] std::uint32_t h_acc() const noexcept {
        return mavros_msgs_gps_raw_get_h_acc(handle());
    }
    /// Vertical position uncertainty in millimetres (mm).
    [[nodiscard]] std::uint32_t v_acc() const noexcept {
        return mavros_msgs_gps_raw_get_v_acc(handle());
    }
    /// Speed uncertainty in mm/s.
    [[nodiscard]] std::uint32_t vel_acc() const noexcept {
        return mavros_msgs_gps_raw_get_vel_acc(handle());
    }
    /// Heading uncertainty in centidegrees.
    [[nodiscard]] std::int32_t hdg_acc() const noexcept {
        return mavros_msgs_gps_raw_get_hdg_acc(handle());
    }
    /// Yaw in centidegrees. 0 if unknown.
    [[nodiscard]] std::uint16_t yaw() const noexcept {
        return mavros_msgs_gps_raw_get_yaw(handle());
    }
    /// Number of DGPS satellites.
    [[nodiscard]] std::uint8_t dgps_numch() const noexcept {
        return mavros_msgs_gps_raw_get_dgps_numch(handle());
    }
    /// Age of DGPS correction in milliseconds (ms).
    [[nodiscard]] std::uint32_t dgps_age() const noexcept {
        return mavros_msgs_gps_raw_get_dgps_age(handle());
    }
};
} // namespace mavros_msgs

/// @brief Zero-copy view of a mavros_msgs/TimesyncStatus CDR buffer.

namespace mavros_msgs {
class TimesyncStatusView : public detail::ViewBase<TimesyncStatusView, detail::MavrosTimesyncStatusTraits> {
    using Base = detail::ViewBase<TimesyncStatusView, detail::MavrosTimesyncStatusTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    [[nodiscard]] Time stamp() const noexcept {
        return {mavros_msgs_timesync_status_get_stamp_sec(handle()),
                mavros_msgs_timesync_status_get_stamp_nanosec(handle())};
    }
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return mavros_msgs_timesync_status_get_frame_id(handle());
    }
    [[nodiscard]] std::uint64_t remote_timestamp_ns() const noexcept {
        return mavros_msgs_timesync_status_get_remote_timestamp_ns(handle());
    }
    [[nodiscard]] std::int64_t observed_offset_ns() const noexcept {
        return mavros_msgs_timesync_status_get_observed_offset_ns(handle());
    }
    [[nodiscard]] std::int64_t estimated_offset_ns() const noexcept {
        return mavros_msgs_timesync_status_get_estimated_offset_ns(handle());
    }
    [[nodiscard]] float round_trip_time_ms() const noexcept {
        return mavros_msgs_timesync_status_get_round_trip_time_ms(handle());
    }
};
} // namespace mavros_msgs

// ===========================================================================
// edgefirst_msgs :: Tensor family
// ===========================================================================
//
// `Tensor` is the payload; `TensorStamped` and `CameraFrame` are
// byte-identical wrappers around it. These bindings mirror that composition:
// the tensor accessors are written once, in a CRTP mixin, and shared by the
// owning `TensorView` and the parent-borrowed `BorrowedTensorView` a wrapper
// hands out.
//
//     auto f = CameraFrameView::from_cdr(bytes);
//     auto t = f->tensor();                       // borrowed, no copy
//     for (auto p : t.planes()) { ... }           // borrowed, no allocation
//
// Lifetime: `tensor()` and the planes it yields borrow into the parent's CDR
// buffer. They must not outlive the parent view, and the CDR bytes must stay
// alive for any `span`/`string_view` taken from them.


/**
 * @brief A single plane of a Tensor, borrowed from its parent.
 *
 * Yielded by `TensorView::planes()` / `BorrowedTensorView::planes()`. The
 * handle is owned by the parent tensor and becomes invalid when the parent
 * (or the parent's wrapper) is destroyed. Must NOT be freed.
 *
 * Two exclusive transport modes:
 *  - `handle() >= 0` — the bytes live behind the platform handle and
 *    `data()` is empty.
 *  - `handle() == -1` — the bytes are inline in `data()`; `is_inline()` is
 *    true, `size() == data().size()`, and `modifier()` is 0.
 *
 * @warning Do not store past the lifetime of the parent view.
 */
class BorrowedTensorPlaneView {
public:
    BorrowedTensorPlaneView() = delete;                                        ///< @brief Deleted: requires a valid handle.
    BorrowedTensorPlaneView(const BorrowedTensorPlaneView&) = default;         ///< @brief Trivial copy constructor.
    BorrowedTensorPlaneView& operator=(const BorrowedTensorPlaneView&) = delete;  ///< @brief Deleted: prevents storing past parent lifetime.
    BorrowedTensorPlaneView(BorrowedTensorPlaneView&&) = default;              ///< @brief Trivial move constructor.
    BorrowedTensorPlaneView& operator=(BorrowedTensorPlaneView&&) = delete;    ///< @brief Deleted: prevents reassignment.

    /// @brief Wrap a borrowed child handle.
    /// @param h Non-null borrowed `edgefirst_msgs_tensor_plane_t*` owned by the parent.
    explicit BorrowedTensorPlaneView(const edgefirst_msgs_tensor_plane_t* h) noexcept : handle_(h) {}

    /// @brief Platform handle; -1 means the bytes are inline in `data()`.
    [[nodiscard]] std::int64_t  handle()   const noexcept { return edgefirst_msgs_tensor_plane_get_handle(handle_); }
    /// @brief Byte offset of this plane within its allocation.
    [[nodiscard]] std::uint64_t offset()   const noexcept { return edgefirst_msgs_tensor_plane_get_offset(handle_); }
    /// @brief Row stride, in bytes.
    [[nodiscard]] std::uint64_t stride()   const noexcept { return edgefirst_msgs_tensor_plane_get_stride(handle_); }
    /// @brief Allocated size of the plane, in bytes.
    [[nodiscard]] std::uint64_t size()     const noexcept { return edgefirst_msgs_tensor_plane_get_size(handle_); }
    /// @brief Bytes actually populated; always <= `size()`.
    [[nodiscard]] std::uint64_t used()     const noexcept { return edgefirst_msgs_tensor_plane_get_used(handle_); }
    /// @brief Format modifier (tiling/compression); 0 for linear.
    [[nodiscard]] std::uint64_t modifier() const noexcept { return edgefirst_msgs_tensor_plane_get_modifier(handle_); }
    /// @brief True when this plane's bytes travel inline rather than by handle.
    [[nodiscard]] bool          is_inline() const noexcept { return edgefirst_msgs_tensor_plane_is_inline(handle_); }

    /// @brief Opaque platform handle bytes (empty for an inline plane).
    /// @warning Borrows the parent's CDR buffer.
    [[nodiscard]] span<const std::uint8_t> handle_bytes() const noexcept {
        std::size_t n = 0;
        const auto* p = edgefirst_msgs_tensor_plane_get_handle_bytes(handle_, &n);
        return {p, n};
    }
    /// @brief Inlined plane bytes (populated only when `handle() == -1`).
    /// @warning Borrows the parent's CDR buffer.
    [[nodiscard]] span<const std::uint8_t> data() const noexcept {
        std::size_t n = 0;
        const auto* p = edgefirst_msgs_tensor_plane_get_data(handle_, &n);
        return {p, n};
    }

private:
    const edgefirst_msgs_tensor_plane_t* handle_;
};

namespace detail {

/**
 * @internal
 * @brief CRTP mixin providing every Tensor field accessor.
 *
 * Shared by the owning `TensorView` and the parent-borrowed
 * `BorrowedTensorView` so the ~20 accessors exist once. `Derived` supplies
 * `tensor_handle()` returning `const edgefirst_msgs_tensor_t*`.
 */
template <typename Derived>
class TensorAccessors {
    [[nodiscard]] const edgefirst_msgs_tensor_t* h() const noexcept {
        return static_cast<const Derived*>(this)->tensor_handle();
    }

public:
    /// @brief Storage class shared by every plane (HAL storage_kind codes).
    [[nodiscard]] std::uint32_t storage_kind() const noexcept { return edgefirst_msgs_tensor_get_storage_kind(h()); }
    /// @brief Producer PID, for handle resolution; 0 when not applicable.
    [[nodiscard]] std::uint32_t pid()          const noexcept { return edgefirst_msgs_tensor_get_pid(h()); }
    /// @brief ACQUIRE fence fd; -1 when there is no fence.
    [[nodiscard]] std::int32_t  fence_fd()     const noexcept { return edgefirst_msgs_tensor_get_fence_fd(h()); }
    /// @brief Element type (HAL dtype codes).
    [[nodiscard]] std::uint32_t dtype()        const noexcept { return edgefirst_msgs_tensor_get_dtype(h()); }
    /// @brief Quantization axis; -2 when unquantized, -1 when per-tensor.
    [[nodiscard]] std::int32_t  quant_axis()   const noexcept { return edgefirst_msgs_tensor_get_quant_axis(h()); }
    /// @brief Number of planes.
    [[nodiscard]] std::uint32_t num_planes()   const noexcept { return edgefirst_msgs_tensor_get_num_planes(h()); }

    /// @brief Pixel/element format string. @warning Borrows the CDR buffer.
    [[nodiscard]] std::string_view format()         const noexcept { return edgefirst_msgs_tensor_get_format(h()); }
    /// @brief Colour primaries; empty when unset. @warning Borrows the CDR buffer.
    [[nodiscard]] std::string_view color_space()    const noexcept { return edgefirst_msgs_tensor_get_color_space(h()); }
    /// @brief Transfer characteristics; empty when unset.
    [[nodiscard]] std::string_view color_transfer() const noexcept { return edgefirst_msgs_tensor_get_color_transfer(h()); }
    /// @brief Matrix coefficients; empty when unset.
    [[nodiscard]] std::string_view color_encoding() const noexcept { return edgefirst_msgs_tensor_get_color_encoding(h()); }
    /// @brief Full/limited range; empty when unset.
    [[nodiscard]] std::string_view color_range()    const noexcept { return edgefirst_msgs_tensor_get_color_range(h()); }

    /// @brief Number of dimensions in `shape`.
    [[nodiscard]] std::uint32_t shape_len()   const noexcept { return edgefirst_msgs_tensor_get_shape_len(h()); }
    /// @brief Number of entries in `strides` (0, or equal to `shape_len()`).
    [[nodiscard]] std::uint32_t strides_len() const noexcept { return edgefirst_msgs_tensor_get_strides_len(h()); }

    /// @brief One `shape` element.
    /// @return The dimension, or an Error if `index` is out of range.
    ///
    /// @note `shape` is the addressing grid, NOT the byte layout: an NV12
    ///       frame carries shape [h, w] with dtype U8 against an h*w*3/2
    ///       allocation.
    [[nodiscard]] expected<std::uint64_t, Error> shape_at(std::uint32_t index) const noexcept {
        std::uint64_t v = 0;
        if (edgefirst_msgs_tensor_get_shape_at(h(), index, &v) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_tensor_get_shape_at"));
        return v;
    }
    /// @brief One `strides` element, in BYTES.
    /// @return The stride, or an Error if `index` is out of range.
    [[nodiscard]] expected<std::int64_t, Error> strides_at(std::uint32_t index) const noexcept {
        std::int64_t v = 0;
        if (edgefirst_msgs_tensor_get_strides_at(h(), index, &v) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_tensor_get_strides_at"));
        return v;
    }

    /// @brief The whole `shape` sequence, materialized.
    ///
    /// Copies rather than borrowing, deliberately: CDR 8-byte alignment is
    /// relative to the data start at absolute offset 4, so these elements sit
    /// at absolute offset ≡ 4 (mod 8) and can never satisfy
    /// `alignof(std::uint64_t)`. A borrowed `span<const std::uint64_t>` there
    /// would be misaligned. The copy is O(n) for the whole sequence.
    [[nodiscard]] std::vector<std::uint64_t> shape() const noexcept {
        std::vector<std::uint64_t> out(shape_len());
        if (!out.empty()) edgefirst_msgs_tensor_copy_shape(h(), out.data(), out.size());
        return out;
    }
    /// @brief The whole `strides` sequence (in bytes), materialized.
    /// @see shape() for why this copies rather than borrows.
    [[nodiscard]] std::vector<std::int64_t> strides() const noexcept {
        std::vector<std::int64_t> out(strides_len());
        if (!out.empty()) edgefirst_msgs_tensor_copy_strides(h(), out.data(), out.size());
        return out;
    }

    /// @brief Quantization scales, borrowed from the CDR buffer.
    ///
    /// Unlike shape/strides these are 4-byte elements whose CDR alignment
    /// coincides with their natural alignment, so they can be borrowed.
    [[nodiscard]] span<const float> quant_scales() const noexcept {
        std::size_t n = 0;
        const auto* p = edgefirst_msgs_tensor_get_quant_scales(h(), &n);
        return {p, n};
    }
    /// @brief Quantization zero points, borrowed from the CDR buffer.
    [[nodiscard]] span<const std::int32_t> quant_zero_points() const noexcept {
        std::size_t n = 0;
        const auto* p = edgefirst_msgs_tensor_get_quant_zero_points(h(), &n);
        return {p, n};
    }

    /// @brief Range adaptor over the planes.
    /// @return A `detail::ChildRange` yielding `BorrowedTensorPlaneView`
    ///         elements, each borrowing into this tensor's CDR buffer and
    ///         valid only while the owning view is alive.
    [[nodiscard]] auto planes() const noexcept {
        return detail::ChildRange<edgefirst_msgs_tensor_t,
                                  BorrowedTensorPlaneView,
                                  decltype(&edgefirst_msgs_tensor_get_plane)>{
            h(), edgefirst_msgs_tensor_get_num_planes(h()), edgefirst_msgs_tensor_get_plane
        };
    }

    /// @brief This tensor's own bytes, from its base to the end of the buffer.
    /// @warning Borrows the CDR buffer.
    [[nodiscard]] span<const std::uint8_t> tensor_bytes() const noexcept {
        std::size_t n = 0;
        const auto* p = edgefirst_msgs_tensor_get_tensor_bytes(h(), &n);
        return {p, n};
    }

    /// @brief Re-head this tensor as a standalone Tensor CDR message.
    ///
    /// The republish path — forwarding a camera frame's tensor onto a tensor
    /// topic. Copies metadata only; plane payloads stay behind their handles.
    /// Because the layout is position-independent the result is
    /// byte-identical to encoding the same tensor standalone from scratch.
    /// @return A `Released` POD the caller frees via `edgefirst_schemas_bytes_free`.
    [[nodiscard]] expected<Released, Error> to_standalone_cdr() const noexcept {
        std::uint8_t* out = nullptr;
        std::size_t len = 0;
        if (edgefirst_msgs_tensor_to_standalone_cdr(h(), &out, &len) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_tensor_to_standalone_cdr"));
        return Released{out, len};
    }
};

} // namespace detail

/**
 * @brief A Tensor borrowed from its wrapper message.
 *
 * Returned by `TensorStampedView::tensor()` and `CameraFrameView::tensor()`.
 * The handle is owned by the wrapper; it must NOT be freed and must not
 * outlive the wrapper.
 */
class BorrowedTensorView : public detail::TensorAccessors<BorrowedTensorView> {
    friend class detail::TensorAccessors<BorrowedTensorView>;
    [[nodiscard]] const edgefirst_msgs_tensor_t* tensor_handle() const noexcept { return handle_; }

public:
    BorrowedTensorView() = delete;                                    ///< @brief Deleted: requires a valid handle.
    BorrowedTensorView(const BorrowedTensorView&) = default;          ///< @brief Trivial copy constructor.
    BorrowedTensorView& operator=(const BorrowedTensorView&) = delete;  ///< @brief Deleted: prevents storing past parent lifetime.
    BorrowedTensorView(BorrowedTensorView&&) = default;               ///< @brief Trivial move constructor.
    BorrowedTensorView& operator=(BorrowedTensorView&&) = delete;     ///< @brief Deleted: prevents reassignment.

    /// @brief Wrap a borrowed tensor handle.
    /// @param h Non-null borrowed `edgefirst_msgs_tensor_t*` owned by the wrapper.
    explicit BorrowedTensorView(const edgefirst_msgs_tensor_t* h) noexcept : handle_(h) {}

private:
    const edgefirst_msgs_tensor_t* handle_;
};


namespace edgefirst_msgs {
/**
 * @brief Owning view over a standalone `edgefirst_msgs/Tensor` message.
 */
class TensorView : public detail::ViewBaseNoCdr<TensorView, detail::TensorTraits>,
                   public detail::TensorAccessors<TensorView> {
    using Base = detail::ViewBaseNoCdr<TensorView, detail::TensorTraits>;
    friend Base;
    friend class detail::TensorAccessors<TensorView>;
    using Base::Base;

    [[nodiscard]] const edgefirst_msgs_tensor_t* tensor_handle() const noexcept { return handle(); }

public:
    using Base::from_cdr;
};
} // namespace edgefirst_msgs


namespace edgefirst_msgs {
/**
 * @brief Builder for `edgefirst_msgs/Tensor`.
 *
 * Defaults are NOT all zero: `fence_fd` starts at -1 (no fence) and
 * `quant_axis` at -2 (unquantized), matching the schema's "absent" values.
 *
 * Sequence setters BORROW the caller's storage; it must stay valid until
 * `build()` / `encode_into()` or destruction.
 */
class TensorBuilder
    : public detail::BuilderBase<TensorBuilder, detail::TensorBuilderTraits> {
    using Base = detail::BuilderBase<TensorBuilder, detail::TensorBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    /// @brief Set the storage class shared by every plane.
    TensorBuilder& storage_kind(std::uint32_t v) noexcept {
        edgefirst_msgs_tensor_builder_set_storage_kind(ptr(), v); return *this;
    }
    /// @brief Set the producer PID.
    TensorBuilder& pid(std::uint32_t v) noexcept {
        edgefirst_msgs_tensor_builder_set_pid(ptr(), v); return *this;
    }
    /// @brief Set the ACQUIRE fence fd (-1 for none).
    TensorBuilder& fence_fd(std::int32_t v) noexcept {
        edgefirst_msgs_tensor_builder_set_fence_fd(ptr(), v); return *this;
    }
    /// @brief Set the element dtype.
    TensorBuilder& dtype(std::uint32_t v) noexcept {
        edgefirst_msgs_tensor_builder_set_dtype(ptr(), v); return *this;
    }
    /// @brief Set the quantization axis (-2 unquantized, -1 per-tensor, >=0 per-axis).
    TensorBuilder& quant_axis(std::int32_t v) noexcept {
        edgefirst_msgs_tensor_builder_set_quant_axis(ptr(), v); return *this;
    }

    /// @brief Set the format string (copied).
    [[nodiscard]] expected<void, Error> format(const char* s) noexcept {
        if (edgefirst_msgs_tensor_builder_set_format(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_tensor_builder_set_format"));
        return {};
    }
    /// @brief Set colour primaries (copied).
    [[nodiscard]] expected<void, Error> color_space(const char* s) noexcept {
        if (edgefirst_msgs_tensor_builder_set_color_space(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_tensor_builder_set_color_space"));
        return {};
    }
    /// @brief Set transfer characteristics (copied).
    [[nodiscard]] expected<void, Error> color_transfer(const char* s) noexcept {
        if (edgefirst_msgs_tensor_builder_set_color_transfer(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_tensor_builder_set_color_transfer"));
        return {};
    }
    /// @brief Set matrix coefficients (copied).
    [[nodiscard]] expected<void, Error> color_encoding(const char* s) noexcept {
        if (edgefirst_msgs_tensor_builder_set_color_encoding(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_tensor_builder_set_color_encoding"));
        return {};
    }
    /// @brief Set full/limited range (copied).
    [[nodiscard]] expected<void, Error> color_range(const char* s) noexcept {
        if (edgefirst_msgs_tensor_builder_set_color_range(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_tensor_builder_set_color_range"));
        return {};
    }

    /// @brief Set the addressing grid (BORROWED).
    /// @note `shape` is the addressing grid, NOT the byte layout, and is
    ///       deliberately never validated against any buffer size.
    [[nodiscard]] expected<void, Error> shape(span<const std::uint64_t> d) noexcept {
        if (edgefirst_msgs_tensor_builder_set_shape(ptr(), d.data(), d.size()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_tensor_builder_set_shape"));
        return {};
    }
    /// @brief Set strides in BYTES (BORROWED); empty, or as long as `shape`.
    [[nodiscard]] expected<void, Error> strides(span<const std::int64_t> d) noexcept {
        if (edgefirst_msgs_tensor_builder_set_strides(ptr(), d.data(), d.size()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_tensor_builder_set_strides"));
        return {};
    }
    /// @brief Set quantization scales (BORROWED).
    [[nodiscard]] expected<void, Error> quant_scales(span<const float> d) noexcept {
        if (edgefirst_msgs_tensor_builder_set_quant_scales(ptr(), d.data(), d.size()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_tensor_builder_set_quant_scales"));
        return {};
    }
    /// @brief Set quantization zero points (BORROWED).
    [[nodiscard]] expected<void, Error> quant_zero_points(span<const std::int32_t> d) noexcept {
        if (edgefirst_msgs_tensor_builder_set_quant_zero_points(ptr(), d.data(), d.size()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_tensor_builder_set_quant_zero_points"));
        return {};
    }
    /// @brief Set the plane array (BORROWED).
    [[nodiscard]] expected<void, Error> planes(span<const edgefirst_msgs_tensor_plane_elem_t> d) noexcept {
        if (edgefirst_msgs_tensor_builder_set_planes(ptr(), d.data(), d.size()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_tensor_builder_set_planes"));
        return {};
    }

private:
    // The wrapper builders need the underlying C handle to attach this payload;
    // nobody else does. Friendship keeps it out of the public API rather than
    // exposing a public accessor marked @internal — which it was, and which
    // Doxygen reports as undocumented because INTERNAL_DOCS is off.
    friend class TensorStampedBuilder;
    friend class CameraFrameBuilder;

    [[nodiscard]] const edgefirst_msgs_tensor_builder_t* raw() const noexcept { return ptr(); }
};
} // namespace edgefirst_msgs


namespace edgefirst_msgs {
/**
 * @brief Owning view over an `edgefirst_msgs/TensorStamped` message.
 *
 * A header (`stamp`, `frame_id`), a `seq`, and an embedded Tensor reached
 * through `tensor()`.
 */
class TensorStampedView : public detail::ViewBase<TensorStampedView, detail::TensorStampedTraits> {
    using Base = detail::ViewBase<TensorStampedView, detail::TensorStampedTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    [[nodiscard]] Time stamp() const noexcept {
        return {edgefirst_msgs_tensor_stamped_get_stamp_sec(handle()),
                edgefirst_msgs_tensor_stamped_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    /// @warning Borrows the CDR buffer.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return edgefirst_msgs_tensor_stamped_get_frame_id(handle());
    }
    /// @brief Monotonic sequence number, for drop detection.
    ///
    /// Also load-bearing for the wire layout: `seq` is a uint64 that forces
    /// the embedded Tensor to an 8-aligned offset regardless of `frame_id`
    /// length, which is what makes the nested layout byte-identical across
    /// wrappers.
    [[nodiscard]] std::uint64_t seq() const noexcept {
        return edgefirst_msgs_tensor_stamped_get_seq(handle());
    }

    /// @brief The embedded tensor, borrowed.
    /// @warning The returned view is owned by this one: it must not outlive
    ///          this TensorStampedView, and must never be freed.
    [[nodiscard]] BorrowedTensorView tensor() const noexcept {
        return BorrowedTensorView{edgefirst_msgs_tensor_stamped_get_tensor(handle())};
    }
};
} // namespace edgefirst_msgs


namespace edgefirst_msgs {
/**
 * @brief Owning view over an `edgefirst_msgs/CameraFrame` message.
 *
 * A header (`stamp`, `frame_id`), a `seq`, and an embedded Tensor reached
 * through `tensor()`.
 */
class CameraFrameView : public detail::ViewBase<CameraFrameView, detail::CameraFrameTraits> {
    using Base = detail::ViewBase<CameraFrameView, detail::CameraFrameTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::from_cdr;
    using Base::as_cdr;

    /// @brief Message timestamp.
    [[nodiscard]] Time stamp() const noexcept {
        return {edgefirst_msgs_camera_frame_get_stamp_sec(handle()),
                edgefirst_msgs_camera_frame_get_stamp_nanosec(handle())};
    }
    /// @brief Coordinate frame identifier.
    /// @warning Borrows the CDR buffer.
    [[nodiscard]] std::string_view frame_id() const noexcept {
        return edgefirst_msgs_camera_frame_get_frame_id(handle());
    }
    /// @brief Monotonic sequence number, for drop detection.
    ///
    /// Also load-bearing for the wire layout: `seq` is a uint64 that forces
    /// the embedded Tensor to an 8-aligned offset regardless of `frame_id`
    /// length, which is what makes the nested layout byte-identical across
    /// wrappers.
    [[nodiscard]] std::uint64_t seq() const noexcept {
        return edgefirst_msgs_camera_frame_get_seq(handle());
    }

    /// @brief The embedded tensor, borrowed.
    /// @warning The returned view is owned by this one: it must not outlive
    ///          this CameraFrameView, and must never be freed.
    [[nodiscard]] BorrowedTensorView tensor() const noexcept {
        return BorrowedTensorView{edgefirst_msgs_camera_frame_get_tensor(handle())};
    }
};
} // namespace edgefirst_msgs


namespace edgefirst_msgs {
/**
 * @brief Builder for `edgefirst_msgs/TensorStamped`.
 *
 * Compose with a `TensorBuilder` for the payload:
 * @code
 * auto tb = TensorBuilder::create().value();
 * // ... configure tb ...
 * auto fb = TensorStampedBuilder::create().value();
 * fb.seq(1);
 * (void) fb.tensor(tb);
 * auto bytes = fb.build().value();
 * @endcode
 */
class TensorStampedBuilder
    : public detail::BuilderBase<TensorStampedBuilder, detail::TensorStampedBuilderTraits> {
    using Base = detail::BuilderBase<TensorStampedBuilder, detail::TensorStampedBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    /// @brief Set the timestamp.
    TensorStampedBuilder& stamp(Time t) noexcept {
        edgefirst_msgs_tensor_stamped_builder_set_stamp(ptr(), t.sec, t.nanosec); return *this;
    }
    /// @brief Set the coordinate frame id (copied).
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (edgefirst_msgs_tensor_stamped_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_tensor_stamped_builder_set_frame_id"));
        return {};
    }
    /// @brief Set the sequence number.
    TensorStampedBuilder& seq(std::uint64_t v) noexcept {
        edgefirst_msgs_tensor_stamped_builder_set_seq(ptr(), v); return *this;
    }
    /// @brief Attach the tensor payload (BORROWED).
    /// @warning The TensorBuilder must outlive this builder's `build()` /
    ///          `encode_into()` call.
    [[nodiscard]] expected<void, Error> tensor(const TensorBuilder& t) noexcept {
        if (edgefirst_msgs_tensor_stamped_builder_set_tensor(ptr(), t.raw()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_tensor_stamped_builder_set_tensor"));
        return {};
    }
};
} // namespace edgefirst_msgs


namespace edgefirst_msgs {
/**
 * @brief Builder for `edgefirst_msgs/CameraFrame`.
 *
 * Compose with a `TensorBuilder` for the payload:
 * @code
 * auto tb = TensorBuilder::create().value();
 * // ... configure tb ...
 * auto fb = CameraFrameBuilder::create().value();
 * fb.seq(1);
 * (void) fb.tensor(tb);
 * auto bytes = fb.build().value();
 * @endcode
 */
class CameraFrameBuilder
    : public detail::BuilderBase<CameraFrameBuilder, detail::CameraFrameBuilderTraits> {
    using Base = detail::BuilderBase<CameraFrameBuilder, detail::CameraFrameBuilderTraits>;
    friend Base;
    using Base::Base;
public:
    using Base::create;
    using Base::build;
    using Base::encode_into;

    /// @brief Set the timestamp.
    CameraFrameBuilder& stamp(Time t) noexcept {
        edgefirst_msgs_camera_frame_builder_set_stamp(ptr(), t.sec, t.nanosec); return *this;
    }
    /// @brief Set the coordinate frame id (copied).
    [[nodiscard]] expected<void, Error> frame_id(const char* s) noexcept {
        if (edgefirst_msgs_camera_frame_builder_set_frame_id(ptr(), s) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_camera_frame_builder_set_frame_id"));
        return {};
    }
    /// @brief Set the sequence number.
    CameraFrameBuilder& seq(std::uint64_t v) noexcept {
        edgefirst_msgs_camera_frame_builder_set_seq(ptr(), v); return *this;
    }
    /// @brief Attach the tensor payload (BORROWED).
    /// @warning The TensorBuilder must outlive this builder's `build()` /
    ///          `encode_into()` call.
    [[nodiscard]] expected<void, Error> tensor(const TensorBuilder& t) noexcept {
        if (edgefirst_msgs_camera_frame_builder_set_tensor(ptr(), t.raw()) != 0)
            return unexpected<Error>(Error::from_errno("edgefirst_msgs_camera_frame_builder_set_tensor"));
        return {};
    }
};
} // namespace edgefirst_msgs

} // namespace edgefirst::schemas

#endif // EDGEFIRST_SCHEMAS_HPP
