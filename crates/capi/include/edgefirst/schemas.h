/**
 * @file schemas.h
 * @brief EdgeFirst Schemas C API
 *
 * SPDX-License-Identifier: Apache-2.0
 * Copyright (c) 2025 Au-Zone Technologies. All Rights Reserved.
 *
 * C API for EdgeFirst Perception middleware message schemas with CDR serialization.
 *
 * @section Overview
 *
 * This library provides C bindings to the EdgeFirst Rust schema library, offering:
 * - Zero-copy CDR encode/decode for fixed-size types (Time, Duration, Vector3, etc.)
 * - Opaque buffer-backed view handles for variable-size types (Image, Detect, etc.)
 * - O(1) field accessors on view handles (string pointers borrow into the CDR buffer)
 * - Encode functions that allocate and return serialized CDR bytes
 * - Memory management via edgefirst_schemas_bytes_free() for encode output
 *
 * @section API Patterns
 *
 * **CdrFixed types** (Time, Duration, Bool, UInt8, Vector3, Point, Quaternion, Pose,
 * Transform, Twist, Accel, NavSatStatus):
 *   - `<package>_<type>_encode(buf, cap, &written, ...fields)` -- write CDR to caller buffer
 *   - `<package>_<type>_decode(data, len, ...out_fields)` -- read fields from CDR
 *   - Pass `buf = NULL` to query the required size via `written`.
 *
 * **Buffer-backed types** (Header, Image, CompressedImage, CompressedVideo, Mask,
 * Imu, NavSatFix, TransformStamped, RadarCube, RadarInfo, Detect,
 * Model, ModelInfo, PointCloud2, CameraInfo, Track, Box, LocalTime):
 *   - `<package>_<type>_from_cdr(data, len)` -- create an opaque handle from CDR bytes
 *   - `<package>_<type>_get_<field>(handle)` -- O(1) field access
 *   - `<package>_<type>_as_cdr(handle, &out_len)` -- borrow the raw CDR bytes
 *   - `<package>_<type>_free(handle)` -- release the handle
 *   - `<package>_<type>_builder_build(b, &out_bytes, &out_len)` -- allocate + write CDR
 *
 * @section Error Handling
 *
 * Functions that can fail use standard POSIX errno conventions:
 * - Functions returning int: 0 on success, -1 on error (errno set)
 * - Functions returning pointers: valid pointer on success, NULL on error (errno set)
 *
 * Standard errno codes used:
 * - EINVAL: Invalid argument (NULL pointer, bad UTF-8, invalid parameter)
 * - ENOBUFS: Buffer too small (for CdrFixed encode with insufficient capacity)
 * - EBADMSG: Bad message (deserialization/decoding failure)
 *
 * Thread Safety: errno is thread-local in POSIX systems. Functions are thread-safe
 * for distinct message instances. Shared instances require external synchronization.
 *
 * @section Memory
 *
 * - View handles are owned by the caller and must be freed with `<package>_<type>_free()`.
 * - String getters return `const char*` pointing into the CDR buffer (zero-copy,
 *   valid as long as the handle lives). Callers must NOT free these pointers.
 * - Byte blob getters return `const uint8_t*` with an `out_len` parameter,
 *   also borrowing into the CDR buffer.
 * - Builder `build()` output is allocated via `uint8_t**` and
 *   `size_t*`; callers must free with `edgefirst_schemas_bytes_free()`.
 *
 * **Parent-borrowed child handles.** Functions like edgefirst_msgs_detect_get_box() and
 * edgefirst_msgs_model_get_box() / edgefirst_msgs_model_get_mask() return borrowed child handles whose
 * lifetime is tied to the parent handle. These pointers become invalid when
 * the parent is freed via its corresponding _free function. Do NOT pass them
 * to edgefirst_msgs_box_free() / edgefirst_msgs_mask_free() — the parent owns their storage. The
 * parent's underlying CDR buffer (passed to the parent's _from_cdr function)
 * must also remain valid for as long as the child pointers are used. The same
 * rule applies to the edgefirst_msgs_reason_t handles returned by the
 * CostmapStatus, PlannerStatus and ControllerStatus getters, to the
 * edgefirst_msgs_target_t handle returned by
 * edgefirst_msgs_planner_status_get_target(), to the
 * edgefirst_msgs_obstacle_track_t handles returned by
 * edgefirst_msgs_obstacle_track_array_get_track() and to the
 * edgefirst_msgs_passage_t handles returned by
 * edgefirst_msgs_passage_array_get_passage().
 *
 * @subsection Example
 * @code
 * #include <edgefirst/schemas.h>
 * #include <errno.h>
 * #include <stdio.h>
 * #include <string.h>
 *
 * // Build a Header to CDR
 * std_msgs_header_builder_t* b = std_msgs_header_builder_new();
 * std_msgs_header_builder_set_stamp(b, 1234, 0);
 * std_msgs_header_builder_set_frame_id(b, "camera");
 * uint8_t* bytes = NULL;
 * size_t len = 0;
 * if (std_msgs_header_builder_build(b, &bytes, &len) != 0) {
 *     perror("std_msgs_header_builder_build");
 *     std_msgs_header_builder_free(b);
 *     return 1;
 * }
 * std_msgs_header_builder_free(b);
 *
 * // Decode from CDR
 * std_msgs_header_t* hdr = std_msgs_header_from_cdr(bytes, len);
 * if (!hdr) {
 *     perror("std_msgs_header_from_cdr");
 *     edgefirst_schemas_bytes_free(bytes, len);
 *     return 1;
 * }
 *
 * // Access fields (zero-copy, borrowed pointer)
 * const char* frame_id = std_msgs_header_get_frame_id(hdr);
 * printf("Frame ID: %s\n", frame_id);
 * printf("Stamp: %d.%u\n", std_msgs_header_get_stamp_sec(hdr),
 *        std_msgs_header_get_stamp_nanosec(hdr));
 *
 * // Cleanup
 * std_msgs_header_free(hdr);
 * edgefirst_schemas_bytes_free(bytes, len);
 * @endcode
 */

#ifndef EDGEFIRST_SCHEMAS_H
#define EDGEFIRST_SCHEMAS_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * Opaque Handle Types (buffer-backed views)
 * ========================================================================= */

/* std_msgs */
/** @brief Opaque buffer-backed view handle for std_msgs::Header. */
typedef struct std_msgs_header_t std_msgs_header_t;

/* sensor_msgs */
/** @brief Opaque buffer-backed view handle for sensor_msgs::Image. */
typedef struct sensor_msgs_image_t sensor_msgs_image_t;
/** @brief Opaque buffer-backed view handle for sensor_msgs::CompressedImage. */
typedef struct sensor_msgs_compressed_image_t sensor_msgs_compressed_image_t;
/** @brief Opaque buffer-backed view handle for sensor_msgs::Imu. */
typedef struct sensor_msgs_imu_t sensor_msgs_imu_t;
/** @brief Opaque buffer-backed view handle for sensor_msgs::NavSatFix. */
typedef struct sensor_msgs_nav_sat_fix_t sensor_msgs_nav_sat_fix_t;
/** @brief Opaque buffer-backed view handle for sensor_msgs::PointCloud2. */
typedef struct sensor_msgs_point_cloud2_t sensor_msgs_point_cloud2_t;
/** @brief Opaque buffer-backed view handle for sensor_msgs::CameraInfo. */
typedef struct sensor_msgs_camera_info_t sensor_msgs_camera_info_t;

/* geometry_msgs */
/** @brief Opaque buffer-backed view handle for geometry_msgs::TransformStamped. */
typedef struct geometry_msgs_transform_stamped_t geometry_msgs_transform_stamped_t;
/** @brief Opaque buffer-backed view handle for geometry_msgs::TwistStamped. */
typedef struct geometry_msgs_twist_stamped_t geometry_msgs_twist_stamped_t;
/** @brief Opaque buffer-backed view handle for geometry_msgs::AccelStamped. */
typedef struct geometry_msgs_accel_stamped_t geometry_msgs_accel_stamped_t;
/** @brief Opaque buffer-backed view handle for geometry_msgs::PointStamped. */
typedef struct geometry_msgs_point_stamped_t geometry_msgs_point_stamped_t;
/** @brief Opaque buffer-backed view handle for geometry_msgs::InertiaStamped. */
typedef struct geometry_msgs_inertia_stamped_t geometry_msgs_inertia_stamped_t;
/** @brief Opaque buffer-backed view handle for geometry_msgs::Vector3Stamped. */
typedef struct geometry_msgs_vector3_stamped_t geometry_msgs_vector3_stamped_t;
/** @brief Opaque buffer-backed view handle for geometry_msgs::PoseStamped. */
typedef struct geometry_msgs_pose_stamped_t geometry_msgs_pose_stamped_t;
/** @brief Opaque buffer-backed view handle for geometry_msgs::QuaternionStamped. */
typedef struct geometry_msgs_quaternion_stamped_t geometry_msgs_quaternion_stamped_t;
/** @brief Opaque buffer-backed view handle for geometry_msgs::WrenchStamped. */
typedef struct geometry_msgs_wrench_stamped_t geometry_msgs_wrench_stamped_t;
/** @brief Opaque buffer-backed view handle for geometry_msgs::PoseWithCovarianceStamped. */
typedef struct geometry_msgs_pose_with_covariance_stamped_t geometry_msgs_pose_with_covariance_stamped_t;
/** @brief Opaque buffer-backed view handle for geometry_msgs::TwistWithCovarianceStamped. */
typedef struct geometry_msgs_twist_with_covariance_stamped_t geometry_msgs_twist_with_covariance_stamped_t;
/** @brief Opaque buffer-backed view handle for geometry_msgs::AccelWithCovarianceStamped. */
typedef struct geometry_msgs_accel_with_covariance_stamped_t geometry_msgs_accel_with_covariance_stamped_t;
/** @brief Opaque buffer-backed view handle for geometry_msgs::Polygon. */
typedef struct geometry_msgs_polygon_t geometry_msgs_polygon_t;
/** @brief Opaque buffer-backed view handle for geometry_msgs::PolygonStamped. */
typedef struct geometry_msgs_polygon_stamped_t geometry_msgs_polygon_stamped_t;
/** @brief Opaque buffer-backed view handle for geometry_msgs::PoseArray. */
typedef struct geometry_msgs_pose_array_t geometry_msgs_pose_array_t;

/* foxglove_msgs */
/** @brief Opaque buffer-backed view handle for foxglove_msgs::CompressedVideo. */
typedef struct foxglove_msgs_compressed_video_t foxglove_msgs_compressed_video_t;
/** @brief Opaque buffer-backed view handle for foxglove_msgs::CompressedImage. */
typedef struct foxglove_msgs_compressed_image_t foxglove_msgs_compressed_image_t;

/* edgefirst_msgs */
/**
 * @brief Opaque view handle for an edgefirst_msgs::Mask.
 *
 * Handles may be either standalone-owned (returned by
 * edgefirst_msgs_mask_from_cdr() and freed via edgefirst_msgs_mask_free()) or parent-borrowed
 * (returned by edgefirst_msgs_model_get_mask() — lifetime tied to the parent
 * edgefirst_msgs_model_t, must NOT be passed to edgefirst_msgs_mask_free(); see Memory
 * Management Rule 5). The same typedef covers both cases; edgefirst_msgs_mask_free()
 * internally detects borrowed handles and safely no-ops with errno=EINVAL
 * instead of corrupting the parent's internal storage.
 */
typedef struct edgefirst_msgs_mask_t edgefirst_msgs_mask_t;
/** @brief Opaque buffer-backed view handle for edgefirst_msgs::RadarCube. */
typedef struct edgefirst_msgs_radar_cube_t edgefirst_msgs_radar_cube_t;
/** @brief Opaque buffer-backed view handle for edgefirst_msgs::RadarInfo. */
typedef struct edgefirst_msgs_radar_info_t edgefirst_msgs_radar_info_t;
/** @brief Opaque buffer-backed view handle for edgefirst_msgs::Detect. */
typedef struct edgefirst_msgs_detect_t edgefirst_msgs_detect_t;
/** @brief Opaque buffer-backed view handle for edgefirst_msgs::Model. */
typedef struct edgefirst_msgs_model_t edgefirst_msgs_model_t;
/** @brief Opaque buffer-backed view handle for edgefirst_msgs::ModelInfo. */
typedef struct edgefirst_msgs_model_info_t edgefirst_msgs_model_info_t;
/** @brief Opaque buffer-backed view handle for edgefirst_msgs::Track. */
typedef struct edgefirst_msgs_track_t edgefirst_msgs_track_t;
/**
 * @brief Opaque view handle for an edgefirst_msgs::DetectBox.
 *
 * Handles may be either standalone-owned (returned by edgefirst_msgs_box_from_cdr()
 * and freed via edgefirst_msgs_box_free()) or parent-borrowed (returned by
 * edgefirst_msgs_detect_get_box() / edgefirst_msgs_model_get_box() — lifetime tied to the parent
 * edgefirst_msgs_detect_t / edgefirst_msgs_model_t, must NOT be passed to edgefirst_msgs_box_free(); see
 * Memory Management Rule 5). The same typedef covers both cases;
 * edgefirst_msgs_box_free() internally detects borrowed handles and safely no-ops
 * with errno=EINVAL instead of corrupting the parent's internal storage.
 */
typedef struct edgefirst_msgs_box_t edgefirst_msgs_box_t;
/** @brief Opaque buffer-backed view handle for edgefirst_msgs::LocalTime. */
typedef struct edgefirst_msgs_local_time_t edgefirst_msgs_local_time_t;
/** @brief Opaque buffer-backed view handle for edgefirst_msgs::Tensor. */
typedef struct edgefirst_msgs_tensor_t edgefirst_msgs_tensor_t;
/**
 * @brief Opaque view handle for a single edgefirst_msgs::TensorPlane.
 *
 * Returned by edgefirst_msgs_tensor_get_plane() as a parent-borrowed handle: its
 * lifetime is tied to the owning edgefirst_msgs_tensor_t (and, for an embedded
 * tensor, to that tensor's wrapper). It must NOT be passed to
 * edgefirst_msgs_tensor_plane_free(); see Memory Management Rule 5. That function
 * detects borrowed handles and safely no-ops with errno=EINVAL rather
 * than corrupting the parent's storage.
 */
typedef struct edgefirst_msgs_tensor_plane_t edgefirst_msgs_tensor_plane_t;
/** @brief Opaque buffer-backed view handle for edgefirst_msgs::TensorStamped. */
typedef struct edgefirst_msgs_tensor_stamped_t edgefirst_msgs_tensor_stamped_t;
/** @brief Opaque buffer-backed view handle for edgefirst_msgs::CameraFrame. */
typedef struct edgefirst_msgs_camera_frame_t edgefirst_msgs_camera_frame_t;

/* ============================================================================
 * Memory Management
 * ========================================================================= */

/**
 * @brief Free a byte buffer returned by any <package>_*_encode() function.
 * @param bytes Pointer previously returned by an encode function (NULL is safe)
 * @param len Length that was returned alongside the pointer
 *
 * Passing NULL is a no-op. Passing any pointer not returned by an encode
 * function is undefined behaviour.
 */
void edgefirst_schemas_bytes_free(uint8_t* bytes, size_t len);

/* ============================================================================
 * builtin_interfaces - Time (CdrFixed)
 * ========================================================================= */

/**
 * @brief Encode a Time message to CDR.
 * @param buf Destination buffer, or NULL to query required size
 * @param cap Capacity of buf in bytes (ignored when buf is NULL)
 * @param written Receives the number of bytes written (or required)
 * @param sec Seconds since epoch
 * @param nanosec Nanoseconds component
 * @return 0 on success, -1 on error
 *
 * @par Errors (errno):
 * - ENOBUFS: buf is non-NULL but cap is too small
 * - EBADMSG: Encoding failure
 */
int builtin_interfaces_time_encode(uint8_t* buf, size_t cap, size_t* written,
                    int32_t sec, uint32_t nanosec);

/**
 * @brief Decode a Time message from CDR.
 * @param data CDR encoded bytes
 * @param len Length of data
 * @param sec Receives seconds (may be NULL)
 * @param nanosec Receives nanoseconds (may be NULL)
 * @return 0 on success, -1 on error
 *
 * @par Errors (errno):
 * - EBADMSG: Decoding failure
 */
int builtin_interfaces_time_decode(const uint8_t* data, size_t len,
                    int32_t* sec, uint32_t* nanosec);

/* ============================================================================
 * builtin_interfaces - Duration (CdrFixed)
 * ========================================================================= */

/**
 * @brief Encode a Duration message to CDR.
 * @param buf Destination buffer, or NULL to query required size
 * @param cap Capacity of buf in bytes
 * @param written Receives the number of bytes written (or required)
 * @param sec Seconds
 * @param nanosec Nanoseconds
 * @return 0 on success, -1 on error
 *
 * @par Errors (errno):
 * - ENOBUFS: buf is non-NULL but cap is too small
 * - EBADMSG: Encoding failure
 */
int builtin_interfaces_duration_encode(uint8_t* buf, size_t cap, size_t* written,
                        int32_t sec, uint32_t nanosec);

/**
 * @brief Decode a Duration message from CDR.
 * @param data CDR encoded bytes
 * @param len Length of data
 * @param sec Receives seconds (may be NULL)
 * @param nanosec Receives nanoseconds (may be NULL)
 * @return 0 on success, -1 on error
 *
 * @par Errors (errno):
 * - EBADMSG: Decoding failure
 */
int builtin_interfaces_duration_decode(const uint8_t* data, size_t len,
                        int32_t* sec, uint32_t* nanosec);

/* ============================================================================
 * std_msgs - Bool (CdrFixed)
 * ========================================================================= */

/**
 * @brief Encode a Bool message to CDR.
 * @param buf Destination buffer, or NULL to query required size
 * @param cap Capacity of buf in bytes (ignored when buf is NULL)
 * @param written Receives the number of bytes written (or required)
 * @param data Value of the message
 * @return 0 on success, -1 on error
 *
 * @par Errors (errno):
 * - ENOBUFS: buf is non-NULL but cap is too small
 * - EBADMSG: Encoding failure
 */
int std_msgs_bool_encode(uint8_t* buf, size_t cap, size_t* written, bool data);

/**
 * @brief Decode a Bool message from CDR.
 * @param data CDR encoded bytes
 * @param len Length of data
 * @param value Receives the value (may be NULL)
 * @return 0 on success, -1 on error
 *
 * @par Errors (errno):
 * - EINVAL: data is NULL
 * - EBADMSG: Decoding failure, including a data byte other than 0 or 1
 */
int std_msgs_bool_decode(const uint8_t* data, size_t len, bool* value);

/* ============================================================================
 * std_msgs - UInt8 (CdrFixed)
 * ========================================================================= */

/**
 * @brief Encode a UInt8 message to CDR.
 * @param buf Destination buffer, or NULL to query required size
 * @param cap Capacity of buf in bytes (ignored when buf is NULL)
 * @param written Receives the number of bytes written (or required)
 * @param data Value of the message
 * @return 0 on success, -1 on error
 *
 * @par Errors (errno):
 * - ENOBUFS: buf is non-NULL but cap is too small
 * - EBADMSG: Encoding failure
 */
int std_msgs_uint8_encode(uint8_t* buf, size_t cap, size_t* written, uint8_t data);

/**
 * @brief Decode a UInt8 message from CDR.
 * @param data CDR encoded bytes
 * @param len Length of data
 * @param value Receives the value (may be NULL)
 * @return 0 on success, -1 on error
 *
 * @par Errors (errno):
 * - EINVAL: data is NULL
 * - EBADMSG: Decoding failure
 */
int std_msgs_uint8_decode(const uint8_t* data, size_t len, uint8_t* value);

/* ============================================================================
 * geometry_msgs - Vector3 (CdrFixed)
 * ========================================================================= */

/**
 * @brief Encode a Vector3 message to CDR.
 * @param buf Destination buffer, or NULL to query required size
 * @param cap Capacity of buf in bytes
 * @param written Receives the number of bytes written (or required)
 * @param x X component
 * @param y Y component
 * @param z Z component
 * @return 0 on success, -1 on error
 */
int geometry_msgs_vector3_encode(uint8_t* buf, size_t cap, size_t* written,
                       double x, double y, double z);

/**
 * @brief Decode a Vector3 message from CDR.
 * @param data CDR encoded bytes
 * @param len Length of data
 * @param x Receives X (may be NULL)
 * @param y Receives Y (may be NULL)
 * @param z Receives Z (may be NULL)
 * @return 0 on success, -1 on error
 */
int geometry_msgs_vector3_decode(const uint8_t* data, size_t len,
                       double* x, double* y, double* z);

/* ============================================================================
 * geometry_msgs - Point (CdrFixed)
 * ========================================================================= */

/**
 * @brief Encode a Point message to CDR.
 * @param buf Destination buffer, or NULL to query required size
 * @param cap Capacity of buf in bytes
 * @param written Receives the number of bytes written (or required)
 * @param x X coordinate
 * @param y Y coordinate
 * @param z Z coordinate
 * @return 0 on success, -1 on error
 */
int geometry_msgs_point_encode(uint8_t* buf, size_t cap, size_t* written,
                     double x, double y, double z);

/**
 * @brief Decode a Point message from CDR.
 * @param data CDR encoded bytes
 * @param len Length of data
 * @param x Receives X (may be NULL)
 * @param y Receives Y (may be NULL)
 * @param z Receives Z (may be NULL)
 * @return 0 on success, -1 on error
 */
int geometry_msgs_point_decode(const uint8_t* data, size_t len,
                     double* x, double* y, double* z);

/* ============================================================================
 * geometry_msgs - Quaternion (CdrFixed)
 * ========================================================================= */

/**
 * @brief Encode a Quaternion message to CDR.
 * @param buf Destination buffer, or NULL to query required size
 * @param cap Capacity of buf in bytes
 * @param written Receives the number of bytes written (or required)
 * @param x X component
 * @param y Y component
 * @param z Z component
 * @param w W component
 * @return 0 on success, -1 on error
 */
int geometry_msgs_quaternion_encode(uint8_t* buf, size_t cap, size_t* written,
                          double x, double y, double z, double w);

/**
 * @brief Decode a Quaternion message from CDR.
 * @param data CDR encoded bytes
 * @param len Length of data
 * @param x Receives X (may be NULL)
 * @param y Receives Y (may be NULL)
 * @param z Receives Z (may be NULL)
 * @param w Receives W (may be NULL)
 * @return 0 on success, -1 on error
 */
int geometry_msgs_quaternion_decode(const uint8_t* data, size_t len,
                          double* x, double* y, double* z, double* w);

/* ============================================================================
 * geometry_msgs - Pose (CdrFixed)
 * ========================================================================= */

/**
 * @brief Encode a Pose message to CDR.
 * @param buf Destination buffer, or NULL to query required size
 * @param cap Capacity of buf in bytes
 * @param written Receives the number of bytes written (or required)
 * @param px Position X
 * @param py Position Y
 * @param pz Position Z
 * @param ox Orientation X
 * @param oy Orientation Y
 * @param oz Orientation Z
 * @param ow Orientation W
 * @return 0 on success, -1 on error
 */
int geometry_msgs_pose_encode(uint8_t* buf, size_t cap, size_t* written,
                    double px, double py, double pz,
                    double ox, double oy, double oz, double ow);

/**
 * @brief Decode a Pose message from CDR.
 * @param data CDR encoded bytes
 * @param len Length of data
 * @param px Receives position X (may be NULL)
 * @param py Receives position Y (may be NULL)
 * @param pz Receives position Z (may be NULL)
 * @param ox Receives orientation X (may be NULL)
 * @param oy Receives orientation Y (may be NULL)
 * @param oz Receives orientation Z (may be NULL)
 * @param ow Receives orientation W (may be NULL)
 * @return 0 on success, -1 on error
 */
int geometry_msgs_pose_decode(const uint8_t* data, size_t len,
                    double* px, double* py, double* pz,
                    double* ox, double* oy, double* oz, double* ow);

/* ============================================================================
 * geometry_msgs - Transform (CdrFixed)
 * ========================================================================= */

/**
 * @brief Encode a Transform message to CDR.
 * @param buf Destination buffer, or NULL to query required size
 * @param cap Capacity of buf in bytes
 * @param written Receives the number of bytes written (or required)
 * @param tx Translation X
 * @param ty Translation Y
 * @param tz Translation Z
 * @param rx Rotation X
 * @param ry Rotation Y
 * @param rz Rotation Z
 * @param rw Rotation W
 * @return 0 on success, -1 on error
 */
int geometry_msgs_transform_encode(uint8_t* buf, size_t cap, size_t* written,
                         double tx, double ty, double tz,
                         double rx, double ry, double rz, double rw);

/**
 * @brief Decode a Transform message from CDR.
 * @param data CDR encoded bytes
 * @param len Length of data
 * @param tx Receives translation X (may be NULL)
 * @param ty Receives translation Y (may be NULL)
 * @param tz Receives translation Z (may be NULL)
 * @param rx Receives rotation X (may be NULL)
 * @param ry Receives rotation Y (may be NULL)
 * @param rz Receives rotation Z (may be NULL)
 * @param rw Receives rotation W (may be NULL)
 * @return 0 on success, -1 on error
 */
int geometry_msgs_transform_decode(const uint8_t* data, size_t len,
                         double* tx, double* ty, double* tz,
                         double* rx, double* ry, double* rz, double* rw);

/* ============================================================================
 * geometry_msgs - Twist (CdrFixed)
 * ========================================================================= */

/**
 * @brief Encode a Twist message to CDR.
 * @param buf Destination buffer, or NULL to query required size
 * @param cap Capacity of buf in bytes
 * @param written Receives the number of bytes written (or required)
 * @param lx Linear velocity X
 * @param ly Linear velocity Y
 * @param lz Linear velocity Z
 * @param ax Angular velocity X
 * @param ay Angular velocity Y
 * @param az Angular velocity Z
 * @return 0 on success, -1 on error
 */
int geometry_msgs_twist_encode(uint8_t* buf, size_t cap, size_t* written,
                     double lx, double ly, double lz,
                     double ax, double ay, double az);

/**
 * @brief Decode a Twist message from CDR.
 * @param data CDR encoded bytes
 * @param len Length of data
 * @param lx Receives linear X (may be NULL)
 * @param ly Receives linear Y (may be NULL)
 * @param lz Receives linear Z (may be NULL)
 * @param ax Receives angular X (may be NULL)
 * @param ay Receives angular Y (may be NULL)
 * @param az Receives angular Z (may be NULL)
 * @return 0 on success, -1 on error
 */
int geometry_msgs_twist_decode(const uint8_t* data, size_t len,
                     double* lx, double* ly, double* lz,
                     double* ax, double* ay, double* az);

/* ============================================================================
 * geometry_msgs - Accel (CdrFixed)
 * ========================================================================= */

/**
 * @brief Encode an Accel message to CDR.
 * @param buf Destination buffer, or NULL to query required size
 * @param cap Capacity of buf in bytes
 * @param written Receives the number of bytes written (or required)
 * @param lx Linear acceleration X
 * @param ly Linear acceleration Y
 * @param lz Linear acceleration Z
 * @param ax Angular acceleration X
 * @param ay Angular acceleration Y
 * @param az Angular acceleration Z
 * @return 0 on success, -1 on error
 */
int geometry_msgs_accel_encode(uint8_t* buf, size_t cap, size_t* written,
                     double lx, double ly, double lz,
                     double ax, double ay, double az);

/**
 * @brief Decode an Accel message from CDR.
 * @param data CDR encoded bytes
 * @param len Length of data
 * @param lx Receives linear X (may be NULL)
 * @param ly Receives linear Y (may be NULL)
 * @param lz Receives linear Z (may be NULL)
 * @param ax Receives angular X (may be NULL)
 * @param ay Receives angular Y (may be NULL)
 * @param az Receives angular Z (may be NULL)
 * @return 0 on success, -1 on error
 */
int geometry_msgs_accel_decode(const uint8_t* data, size_t len,
                     double* lx, double* ly, double* lz,
                     double* ax, double* ay, double* az);

/* ============================================================================
 * geometry_msgs - Wrench (CdrFixed)
 * ========================================================================= */

/**
 * @brief Encode a Wrench message to CDR.
 * @param buf Destination buffer, or NULL to query required size
 * @param cap Capacity of buf in bytes
 * @param written Receives the number of bytes written (or required)
 * @param fx Force X
 * @param fy Force Y
 * @param fz Force Z
 * @param tx Torque X
 * @param ty Torque Y
 * @param tz Torque Z
 * @return 0 on success, -1 on error
 */
int geometry_msgs_wrench_encode(uint8_t* buf, size_t cap, size_t* written,
                      double fx, double fy, double fz,
                      double tx, double ty, double tz);

/**
 * @brief Decode a Wrench message from CDR.
 * @param data CDR encoded bytes
 * @param len Length of data
 * @param fx Receives force X (may be NULL)
 * @param fy Receives force Y (may be NULL)
 * @param fz Receives force Z (may be NULL)
 * @param tx Receives torque X (may be NULL)
 * @param ty Receives torque Y (may be NULL)
 * @param tz Receives torque Z (may be NULL)
 * @return 0 on success, -1 on error
 */
int geometry_msgs_wrench_decode(const uint8_t* data, size_t len,
                      double* fx, double* fy, double* fz,
                      double* tx, double* ty, double* tz);

/* ============================================================================
 * geometry_msgs - AccelWithCovariance (CdrFixed)
 * ========================================================================= */

/**
 * @brief Encode an AccelWithCovariance message to CDR.
 * @param buf Destination buffer, or NULL to query required size
 * @param cap Capacity of buf in bytes
 * @param written Receives the number of bytes written (or required)
 * @param lx Linear acceleration X
 * @param ly Linear acceleration Y
 * @param lz Linear acceleration Z
 * @param ax Angular acceleration X
 * @param ay Angular acceleration Y
 * @param az Angular acceleration Z
 * @param covariance Pointer to 36 doubles (row-major 6x6 covariance)
 * @return 0 on success, -1 on error (sets errno to EINVAL if covariance is NULL)
 */
int geometry_msgs_accel_with_covariance_encode(uint8_t* buf, size_t cap, size_t* written,
                                     double lx, double ly, double lz,
                                     double ax, double ay, double az,
                                     const double* covariance);

/**
 * @brief Decode an AccelWithCovariance message from CDR.
 * @param data CDR encoded bytes
 * @param len Length of data
 * @param lx Receives linear X (may be NULL)
 * @param ly Receives linear Y (may be NULL)
 * @param lz Receives linear Z (may be NULL)
 * @param ax Receives angular X (may be NULL)
 * @param ay Receives angular Y (may be NULL)
 * @param az Receives angular Z (may be NULL)
 * @param covariance_out Receives 36 doubles of covariance (may be NULL)
 * @return 0 on success, -1 on error
 */
int geometry_msgs_accel_with_covariance_decode(const uint8_t* data, size_t len,
                                     double* lx, double* ly, double* lz,
                                     double* ax, double* ay, double* az,
                                     double* covariance_out);

/* ============================================================================
 * sensor_msgs - NavSatStatus (CdrFixed)
 * ========================================================================= */

/**
 * @brief Encode a NavSatStatus message to CDR.
 * @param buf Destination buffer, or NULL to query required size
 * @param cap Capacity of buf in bytes
 * @param written Receives the number of bytes written (or required)
 * @param status Status field (int8)
 * @param service Service bitmask (uint16)
 * @return 0 on success, -1 on error
 */
int sensor_msgs_nav_sat_status_encode(uint8_t* buf, size_t cap, size_t* written,
                              int8_t status, uint16_t service);

/**
 * @brief Decode a NavSatStatus message from CDR.
 * @param data CDR encoded bytes
 * @param len Length of data
 * @param status Receives status (may be NULL)
 * @param service Receives service bitmask (may be NULL)
 * @return 0 on success, -1 on error
 */
int sensor_msgs_nav_sat_status_decode(const uint8_t* data, size_t len,
                              int8_t* status, uint16_t* service);

/* ============================================================================
 * std_msgs - Header (buffer-backed)
 * ========================================================================= */

/**
 * @brief Create a Header view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error
 *
 * @par Errors (errno):
 * - EINVAL: data is NULL
 * - EBADMSG: CDR decoding failed
 */
std_msgs_header_t* std_msgs_header_from_cdr(const uint8_t* data, size_t len);

/**
 * @brief Free a Header view handle.
 * @param view Handle to free (NULL is safe)
 */
void std_msgs_header_free(std_msgs_header_t* view);

/** @brief Get stamp seconds. */
int32_t std_msgs_header_get_stamp_sec(const std_msgs_header_t* view);

/** @brief Get stamp nanoseconds. */
uint32_t std_msgs_header_get_stamp_nanosec(const std_msgs_header_t* view);

/**
 * @brief Get frame_id string (borrowed, valid while handle lives).
 * @param view Header handle
 * @return C string pointer or NULL if view is NULL
 */
const char* std_msgs_header_get_frame_id(const std_msgs_header_t* view);

/**
 * @brief Borrow the raw CDR bytes from the handle.
 * @param view Header handle
 * @param out_len Receives byte count
 * @return Pointer to CDR bytes (valid while handle lives) or NULL
 */
const uint8_t* std_msgs_header_as_cdr(const std_msgs_header_t* view, size_t* out_len);

/* ----------------------------------------------------------------------------
 * std_msgs - Header (builder, 3.2.0+)
 * --------------------------------------------------------------------------*/

/** @brief Opaque builder handle for std_msgs_header_t messages. */
typedef struct std_msgs_header_builder_s std_msgs_header_builder_t;

/**
 * @brief Create a new Header builder with zero-valued defaults.
 * @return Opaque handle, or NULL on allocation failure. Free with
 *         std_msgs_header_builder_free.
 */
std_msgs_header_builder_t* std_msgs_header_builder_new(void);

/** @brief Free a Header builder handle. NULL-safe. */
void std_msgs_header_builder_free(std_msgs_header_builder_t* b);

/** @brief Set the stamp field. */
void std_msgs_header_builder_set_stamp(std_msgs_header_builder_t* b,
                                  int32_t sec, uint32_t nsec);

/**
 * @brief Set the frame_id field (string is copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle,
 *         NULL `s`, or non-UTF-8 `s`).
 */
int  std_msgs_header_builder_set_frame_id(std_msgs_header_builder_t* b, const char* s);

/**
 * @brief Allocate a fresh CDR buffer and encode the message.
 * @return 0 on success (out_bytes/out_len written; free via edgefirst_schemas_bytes_free),
 *         -1 on error (errno set: EINVAL for NULL handle, EBADMSG on encoder error).
 */
int  std_msgs_header_builder_build(std_msgs_header_builder_t* b,
                              uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode the message into a caller-owned buffer.
 * @return 0 on success (out_len written), -1 on error (errno: EINVAL for
 *         NULL args, ENOBUFS for buffer too small, EBADMSG for encoding error).
 */
int  std_msgs_header_builder_encode_into(std_msgs_header_builder_t* b,
                                    uint8_t* buf, size_t cap,
                                    size_t* out_len);

/* ============================================================================
 * sensor_msgs - Image (buffer-backed)
 * ========================================================================= */

/**
 * @brief Create an Image view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error
 */
sensor_msgs_image_t* sensor_msgs_image_from_cdr(const uint8_t* data, size_t len);

/** @brief Free an Image view handle. */
void sensor_msgs_image_free(sensor_msgs_image_t* view);

/** @brief Get stamp seconds. */
int32_t sensor_msgs_image_get_stamp_sec(const sensor_msgs_image_t* view);

/** @brief Get stamp nanoseconds. */
uint32_t sensor_msgs_image_get_stamp_nanosec(const sensor_msgs_image_t* view);

/** @brief Get frame_id (borrowed). */
const char* sensor_msgs_image_get_frame_id(const sensor_msgs_image_t* view);

/** @brief Get image height in pixels. */
uint32_t sensor_msgs_image_get_height(const sensor_msgs_image_t* view);

/** @brief Get image width in pixels. */
uint32_t sensor_msgs_image_get_width(const sensor_msgs_image_t* view);

/** @brief Get encoding string (borrowed), e.g. "rgb8", "bgr8". */
const char* sensor_msgs_image_get_encoding(const sensor_msgs_image_t* view);

/** @brief Get big-endian flag. */
uint8_t sensor_msgs_image_get_is_bigendian(const sensor_msgs_image_t* view);

/** @brief Get row step (bytes per row). */
uint32_t sensor_msgs_image_get_step(const sensor_msgs_image_t* view);

/**
 * @brief Get image pixel data (borrowed).
 * @param view Image handle
 * @param out_len Receives byte count
 * @return Pointer to pixel data or NULL
 */
const uint8_t* sensor_msgs_image_get_data(const sensor_msgs_image_t* view, size_t* out_len);

/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* sensor_msgs_image_as_cdr(const sensor_msgs_image_t* view, size_t* out_len);

/* ----------------------------------------------------------------------------
 * sensor_msgs - Image (builder, 3.2.0+)
 * --------------------------------------------------------------------------*/

/** @brief Opaque builder handle for sensor_msgs_image_t messages. */
typedef struct sensor_msgs_image_builder_s sensor_msgs_image_builder_t;

/**
 * @brief Create a new Image builder with zero-valued defaults.
 * @return Opaque handle, or NULL on allocation failure. Free with
 *         sensor_msgs_image_builder_free.
 */
sensor_msgs_image_builder_t* sensor_msgs_image_builder_new(void);

/** @brief Free an Image builder handle. NULL-safe. */
void sensor_msgs_image_builder_free(sensor_msgs_image_builder_t* b);

/** @brief Set the stamp field. */
void sensor_msgs_image_builder_set_stamp(sensor_msgs_image_builder_t* b,
                                 int32_t sec, uint32_t nsec);

/**
 * @brief Set the frame_id field (string is copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle,
 *         NULL `s`, or non-UTF-8 `s`).
 */
int  sensor_msgs_image_builder_set_frame_id(sensor_msgs_image_builder_t* b, const char* s);

/** @brief Set the height field. */
void sensor_msgs_image_builder_set_height(sensor_msgs_image_builder_t* b, uint32_t v);

/** @brief Set the width field. */
void sensor_msgs_image_builder_set_width(sensor_msgs_image_builder_t* b, uint32_t v);

/**
 * @brief Set the encoding field (string is copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle,
 *         NULL `s`, or non-UTF-8 `s`).
 */
int  sensor_msgs_image_builder_set_encoding(sensor_msgs_image_builder_t* b, const char* s);

/** @brief Set the is_bigendian field. */
void sensor_msgs_image_builder_set_is_bigendian(sensor_msgs_image_builder_t* b, uint8_t v);

/** @brief Set the step (row stride in bytes) field. */
void sensor_msgs_image_builder_set_step(sensor_msgs_image_builder_t* b, uint32_t v);

/**
 * @brief Set the data bulk byte sequence (BORROWED — must remain valid
 *        until the next setter, build, encode_into, or free call).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  sensor_msgs_image_builder_set_data(sensor_msgs_image_builder_t* b,
                                const uint8_t* data, size_t len);

/**
 * @brief Allocate a fresh CDR buffer and encode the message.
 * @return 0 on success (out_bytes/out_len written; free via edgefirst_schemas_bytes_free),
 *         -1 on error (errno set: EINVAL for NULL handle, EBADMSG on encoder error).
 */
int  sensor_msgs_image_builder_build(sensor_msgs_image_builder_t* b,
                             uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode the message into a caller-owned buffer.
 * @return 0 on success (out_len written), -1 on error (errno: EINVAL for
 *         NULL args, ENOBUFS for buffer too small, EBADMSG for encoding error).
 */
int  sensor_msgs_image_builder_encode_into(sensor_msgs_image_builder_t* b,
                                   uint8_t* buf, size_t cap,
                                   size_t* out_len);

/* ============================================================================
 * sensor_msgs - CompressedImage (buffer-backed)
 * ========================================================================= */

/**
 * @brief Create a CompressedImage view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error
 */
sensor_msgs_compressed_image_t* sensor_msgs_compressed_image_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a CompressedImage view handle. */
void sensor_msgs_compressed_image_free(sensor_msgs_compressed_image_t* view);

/** @brief Get stamp seconds. */
int32_t sensor_msgs_compressed_image_get_stamp_sec(const sensor_msgs_compressed_image_t* view);

/** @brief Get stamp nanoseconds. */
uint32_t sensor_msgs_compressed_image_get_stamp_nanosec(const sensor_msgs_compressed_image_t* view);

/** @brief Get frame_id (borrowed). */
const char* sensor_msgs_compressed_image_get_frame_id(const sensor_msgs_compressed_image_t* view);

/** @brief Get format string (borrowed), e.g. "jpeg", "png". */
const char* sensor_msgs_compressed_image_get_format(const sensor_msgs_compressed_image_t* view);

/**
 * @brief Get compressed image data (borrowed).
 * @param view CompressedImage handle
 * @param out_len Receives byte count
 * @return Pointer to compressed data or NULL
 */
const uint8_t* sensor_msgs_compressed_image_get_data(const sensor_msgs_compressed_image_t* view, size_t* out_len);

/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* sensor_msgs_compressed_image_as_cdr(const sensor_msgs_compressed_image_t* view, size_t* out_len);

/* ----------------------------------------------------------------------------
 * sensor_msgs - CompressedImage (builder, 3.2.0+)
 * --------------------------------------------------------------------------*/

/** @brief Opaque builder handle for sensor_msgs_compressed_image_t messages. */
typedef struct sensor_msgs_compressed_image_builder_s sensor_msgs_compressed_image_builder_t;

/**
 * @brief Create a new CompressedImage builder with zero-valued defaults.
 * @return Opaque handle, or NULL on allocation failure. Free with
 *         sensor_msgs_compressed_image_builder_free.
 */
sensor_msgs_compressed_image_builder_t* sensor_msgs_compressed_image_builder_new(void);

/** @brief Free a CompressedImage builder handle. NULL-safe. */
void sensor_msgs_compressed_image_builder_free(sensor_msgs_compressed_image_builder_t* b);

/** @brief Set the stamp field. */
void sensor_msgs_compressed_image_builder_set_stamp(sensor_msgs_compressed_image_builder_t* b,
                                            int32_t sec, uint32_t nsec);

/**
 * @brief Set the frame_id field (string is copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle,
 *         NULL `s`, or non-UTF-8 `s`).
 */
int  sensor_msgs_compressed_image_builder_set_frame_id(
    sensor_msgs_compressed_image_builder_t* b, const char* s);

/**
 * @brief Set the format field (string is copied), e.g. "jpeg", "png".
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle,
 *         NULL `s`, or non-UTF-8 `s`).
 */
int  sensor_msgs_compressed_image_builder_set_format(
    sensor_msgs_compressed_image_builder_t* b, const char* s);

/**
 * @brief Set the compressed data bulk byte sequence (BORROWED — must remain
 *        valid until the next setter, build, encode_into, or free call).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  sensor_msgs_compressed_image_builder_set_data(sensor_msgs_compressed_image_builder_t* b,
                                           const uint8_t* data, size_t len);

/**
 * @brief Allocate a fresh CDR buffer and encode the message.
 * @return 0 on success (out_bytes/out_len written; free via edgefirst_schemas_bytes_free),
 *         -1 on error (errno set: EINVAL for NULL handle, EBADMSG on encoder error).
 */
int  sensor_msgs_compressed_image_builder_build(sensor_msgs_compressed_image_builder_t* b,
                                        uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode the message into a caller-owned buffer.
 * @return 0 on success (out_len written), -1 on error (errno: EINVAL for
 *         NULL args, ENOBUFS for buffer too small, EBADMSG for encoding error).
 */
int  sensor_msgs_compressed_image_builder_encode_into(
    sensor_msgs_compressed_image_builder_t* b, uint8_t* buf, size_t cap,
    size_t* out_len);

/* ============================================================================
 * foxglove_msgs - CompressedVideo (buffer-backed)
 * ========================================================================= */

/**
 * @brief Create a CompressedVideo view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error
 */
foxglove_msgs_compressed_video_t* foxglove_msgs_compressed_video_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a CompressedVideo view handle. */
void foxglove_msgs_compressed_video_free(foxglove_msgs_compressed_video_t* view);

/** @brief Get stamp seconds. */
int32_t foxglove_msgs_compressed_video_get_stamp_sec(const foxglove_msgs_compressed_video_t* view);

/** @brief Get stamp nanoseconds. */
uint32_t foxglove_msgs_compressed_video_get_stamp_nanosec(const foxglove_msgs_compressed_video_t* view);

/** @brief Alias for foxglove_msgs_compressed_video_get_stamp_sec; matches Foxglove schema naming. */
int32_t foxglove_msgs_compressed_video_get_timestamp_sec(const foxglove_msgs_compressed_video_t* view);

/** @brief Alias for foxglove_msgs_compressed_video_get_stamp_nanosec; matches Foxglove schema naming. */
uint32_t foxglove_msgs_compressed_video_get_timestamp_nanosec(const foxglove_msgs_compressed_video_t* view);

/** @brief Get frame_id (borrowed). */
const char* foxglove_msgs_compressed_video_get_frame_id(const foxglove_msgs_compressed_video_t* view);

/**
 * @brief Get compressed video data (borrowed).
 * @param view CompressedVideo handle
 * @param out_len Receives byte count
 * @return Pointer to video data or NULL
 */
const uint8_t* foxglove_msgs_compressed_video_get_data(const foxglove_msgs_compressed_video_t* view, size_t* out_len);

/** @brief Get format string (borrowed), e.g. "h264", "h265". */
const char* foxglove_msgs_compressed_video_get_format(const foxglove_msgs_compressed_video_t* view);

/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* foxglove_msgs_compressed_video_as_cdr(const foxglove_msgs_compressed_video_t* view, size_t* out_len);

/* ============================================================================
 * foxglove_msgs - CompressedImage (buffer-backed)
 * ========================================================================= */

/**
 * @brief Create a Foxglove CompressedImage view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error
 *
 * @note Wire-identical to CompressedVideo; only the typename and the meaning
 *       of `format` differ (image media types vs. video codecs). The short
 *       `sensor_msgs_compressed_image_` prefix belongs to sensor_msgs::CompressedImage,
 *       so the Foxglove variant uses the `foxglove_msgs_compressed_image_` prefix.
 */
foxglove_msgs_compressed_image_t* foxglove_msgs_compressed_image_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a Foxglove CompressedImage view handle. */
void foxglove_msgs_compressed_image_free(foxglove_msgs_compressed_image_t* view);

/** @brief Get stamp seconds. */
int32_t foxglove_msgs_compressed_image_get_stamp_sec(const foxglove_msgs_compressed_image_t* view);

/** @brief Get stamp nanoseconds. */
uint32_t foxglove_msgs_compressed_image_get_stamp_nanosec(const foxglove_msgs_compressed_image_t* view);

/** @brief Alias for foxglove_msgs_compressed_image_get_stamp_sec; matches Foxglove schema naming. */
int32_t foxglove_msgs_compressed_image_get_timestamp_sec(const foxglove_msgs_compressed_image_t* view);

/** @brief Alias for foxglove_msgs_compressed_image_get_stamp_nanosec; matches Foxglove schema naming. */
uint32_t foxglove_msgs_compressed_image_get_timestamp_nanosec(const foxglove_msgs_compressed_image_t* view);

/** @brief Get frame_id (borrowed). */
const char* foxglove_msgs_compressed_image_get_frame_id(const foxglove_msgs_compressed_image_t* view);

/**
 * @brief Get compressed image data (borrowed).
 * @param view CompressedImage handle
 * @param out_len Receives byte count
 * @return Pointer to image data or NULL
 */
const uint8_t* foxglove_msgs_compressed_image_get_data(const foxglove_msgs_compressed_image_t* view, size_t* out_len);

/** @brief Get format string (borrowed), e.g. "jpeg", "png", "webp". */
const char* foxglove_msgs_compressed_image_get_format(const foxglove_msgs_compressed_image_t* view);

/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* foxglove_msgs_compressed_image_as_cdr(const foxglove_msgs_compressed_image_t* view, size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - Mask (buffer-backed)
 * ========================================================================= */

/**
 * @brief Create a Mask view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error
 */
edgefirst_msgs_mask_t* edgefirst_msgs_mask_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a Mask view handle. */
void edgefirst_msgs_mask_free(edgefirst_msgs_mask_t* view);

/** @brief Get mask height. */
uint32_t edgefirst_msgs_mask_get_height(const edgefirst_msgs_mask_t* view);

/** @brief Get mask width. */
uint32_t edgefirst_msgs_mask_get_width(const edgefirst_msgs_mask_t* view);

/** @brief Get mask length. */
uint32_t edgefirst_msgs_mask_get_length(const edgefirst_msgs_mask_t* view);

/** @brief Get encoding string (borrowed). */
const char* edgefirst_msgs_mask_get_encoding(const edgefirst_msgs_mask_t* view);

/**
 * @brief Get mask data (borrowed).
 * @param view Mask handle
 * @param out_len Receives byte count
 * @return Pointer to mask data or NULL
 */
const uint8_t* edgefirst_msgs_mask_get_data(const edgefirst_msgs_mask_t* view, size_t* out_len);

/** @brief Get boxed flag. */
bool edgefirst_msgs_mask_get_boxed(const edgefirst_msgs_mask_t* view);

/* ============================================================================
 * sensor_msgs - Imu (buffer-backed)
 * ========================================================================= */

/**
 * @brief Create an Imu view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error
 */
sensor_msgs_imu_t* sensor_msgs_imu_from_cdr(const uint8_t* data, size_t len);

/** @brief Free an Imu view handle. */
void sensor_msgs_imu_free(sensor_msgs_imu_t* view);

/** @brief Get stamp seconds. */
int32_t sensor_msgs_imu_get_stamp_sec(const sensor_msgs_imu_t* view);

/** @brief Get stamp nanoseconds. */
uint32_t sensor_msgs_imu_get_stamp_nanosec(const sensor_msgs_imu_t* view);

/** @brief Get frame_id (borrowed). */
const char* sensor_msgs_imu_get_frame_id(const sensor_msgs_imu_t* view);

/**
 * @brief Get orientation quaternion (x, y, z, w).
 * @param view Imu handle
 * @param x Receives X (may be NULL)
 * @param y Receives Y (may be NULL)
 * @param z Receives Z (may be NULL)
 * @param w Receives W (may be NULL)
 */
void sensor_msgs_imu_get_orientation(const sensor_msgs_imu_t* view,
                             double* x, double* y, double* z, double* w);

/**
 * @brief Get 9-element orientation covariance (row-major 3x3).
 * @param view Imu handle
 * @param out Pointer to double[9] array to receive covariance values
 */
void sensor_msgs_imu_get_orientation_covariance(const sensor_msgs_imu_t* view, double* out);

/**
 * @brief Get angular velocity (x, y, z).
 * @param view Imu handle
 * @param x Receives X (may be NULL)
 * @param y Receives Y (may be NULL)
 * @param z Receives Z (may be NULL)
 */
void sensor_msgs_imu_get_angular_velocity(const sensor_msgs_imu_t* view,
                                  double* x, double* y, double* z);

/**
 * @brief Get 9-element angular velocity covariance (row-major 3x3).
 * @param view Imu handle
 * @param out Pointer to double[9] array to receive covariance values
 */
void sensor_msgs_imu_get_angular_velocity_covariance(const sensor_msgs_imu_t* view, double* out);

/**
 * @brief Get linear acceleration (x, y, z).
 * @param view Imu handle
 * @param x Receives X (may be NULL)
 * @param y Receives Y (may be NULL)
 * @param z Receives Z (may be NULL)
 */
void sensor_msgs_imu_get_linear_acceleration(const sensor_msgs_imu_t* view,
                                     double* x, double* y, double* z);

/**
 * @brief Get 9-element linear acceleration covariance (row-major 3x3).
 * @param view Imu handle
 * @param out Pointer to double[9] array to receive covariance values
 */
void sensor_msgs_imu_get_linear_acceleration_covariance(const sensor_msgs_imu_t* view, double* out);

/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* sensor_msgs_imu_as_cdr(const sensor_msgs_imu_t* view, size_t* out_len);

/* ----------------------------------------------------------------------------
 * sensor_msgs - Imu (builder, 3.2.0+)
 * --------------------------------------------------------------------------*/

/** @brief Opaque builder handle for sensor_msgs_imu_t messages. */
typedef struct sensor_msgs_imu_builder_s sensor_msgs_imu_builder_t;

/**
 * @brief Create a new Imu builder with zero-valued defaults.
 * @return Opaque handle, or NULL on allocation failure. Free with
 *         sensor_msgs_imu_builder_free.
 */
sensor_msgs_imu_builder_t* sensor_msgs_imu_builder_new(void);

/** @brief Free an Imu builder handle. NULL-safe. */
void sensor_msgs_imu_builder_free(sensor_msgs_imu_builder_t* b);

/** @brief Set the stamp field. */
void sensor_msgs_imu_builder_set_stamp(sensor_msgs_imu_builder_t* b,
                               int32_t sec, uint32_t nsec);

/**
 * @brief Set the frame_id field (string is copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle,
 *         NULL `s`, or non-UTF-8 `s`).
 */
int  sensor_msgs_imu_builder_set_frame_id(sensor_msgs_imu_builder_t* b, const char* s);

/** @brief Set the orientation quaternion (x, y, z, w). */
void sensor_msgs_imu_builder_set_orientation(sensor_msgs_imu_builder_t* b,
                                     double x, double y, double z, double w);

/**
 * @brief Copy 9 f64 covariance values (row-major 3x3) into the builder.
 * @param cov Pointer to a double[9] buffer. The caller must ensure at least
 *            9 valid f64 elements are readable; values are copied.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  sensor_msgs_imu_builder_set_orientation_covariance(sensor_msgs_imu_builder_t* b,
                                                const double* cov);

/** @brief Set the angular_velocity (rad/s, x, y, z). */
void sensor_msgs_imu_builder_set_angular_velocity(sensor_msgs_imu_builder_t* b,
                                          double x, double y, double z);

/** @brief Copy 9 f64 covariance values for angular velocity.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  sensor_msgs_imu_builder_set_angular_velocity_covariance(sensor_msgs_imu_builder_t* b,
                                                     const double* cov);

/** @brief Set the linear_acceleration (m/s², x, y, z). */
void sensor_msgs_imu_builder_set_linear_acceleration(sensor_msgs_imu_builder_t* b,
                                             double x, double y, double z);

/** @brief Copy 9 f64 covariance values for linear acceleration.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  sensor_msgs_imu_builder_set_linear_acceleration_covariance(sensor_msgs_imu_builder_t* b,
                                                        const double* cov);

/**
 * @brief Allocate a fresh CDR buffer and encode the message.
 * @return 0 on success (out_bytes/out_len written; free via edgefirst_schemas_bytes_free),
 *         -1 on error (errno set: EINVAL for NULL handle, EBADMSG on encoder error).
 */
int  sensor_msgs_imu_builder_build(sensor_msgs_imu_builder_t* b,
                           uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode the message into a caller-owned buffer.
 * @return 0 on success (out_len written), -1 on error (errno: EINVAL for
 *         NULL args, ENOBUFS for buffer too small, EBADMSG for encoding error).
 */
int  sensor_msgs_imu_builder_encode_into(sensor_msgs_imu_builder_t* b,
                                 uint8_t* buf, size_t cap,
                                 size_t* out_len);

/* ============================================================================
 * sensor_msgs - NavSatFix (buffer-backed)
 * ========================================================================= */

/**
 * @brief Create a NavSatFix view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error
 */
sensor_msgs_nav_sat_fix_t* sensor_msgs_nav_sat_fix_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a NavSatFix view handle. */
void sensor_msgs_nav_sat_fix_free(sensor_msgs_nav_sat_fix_t* view);

/** @brief Get stamp seconds. */
int32_t sensor_msgs_nav_sat_fix_get_stamp_sec(const sensor_msgs_nav_sat_fix_t* view);

/** @brief Get stamp nanoseconds. */
uint32_t sensor_msgs_nav_sat_fix_get_stamp_nanosec(const sensor_msgs_nav_sat_fix_t* view);

/** @brief Get frame_id (borrowed). */
const char* sensor_msgs_nav_sat_fix_get_frame_id(const sensor_msgs_nav_sat_fix_t* view);

/** @brief Get latitude in degrees. */
double sensor_msgs_nav_sat_fix_get_latitude(const sensor_msgs_nav_sat_fix_t* view);

/** @brief Get longitude in degrees. */
double sensor_msgs_nav_sat_fix_get_longitude(const sensor_msgs_nav_sat_fix_t* view);

/** @brief Get altitude in metres. */
double sensor_msgs_nav_sat_fix_get_altitude(const sensor_msgs_nav_sat_fix_t* view);

/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* sensor_msgs_nav_sat_fix_as_cdr(const sensor_msgs_nav_sat_fix_t* view, size_t* out_len);

/* ----------------------------------------------------------------------------
 * sensor_msgs - NavSatFix (builder, 3.2.0+)
 * --------------------------------------------------------------------------*/

/** @brief Opaque builder handle for sensor_msgs_nav_sat_fix_t messages. */
typedef struct sensor_msgs_nav_sat_fix_builder_s sensor_msgs_nav_sat_fix_builder_t;

/**
 * @brief Create a new NavSatFix builder with zero-valued defaults.
 * @return Opaque handle, or NULL on allocation failure. Free with
 *         sensor_msgs_nav_sat_fix_builder_free.
 */
sensor_msgs_nav_sat_fix_builder_t* sensor_msgs_nav_sat_fix_builder_new(void);

/** @brief Free a NavSatFix builder handle. NULL-safe. */
void sensor_msgs_nav_sat_fix_builder_free(sensor_msgs_nav_sat_fix_builder_t* b);

/** @brief Set the stamp field. */
void sensor_msgs_nav_sat_fix_builder_set_stamp(sensor_msgs_nav_sat_fix_builder_t* b,
                                       int32_t sec, uint32_t nsec);

/**
 * @brief Set the frame_id field (string is copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle,
 *         NULL `s`, or non-UTF-8 `s`).
 */
int  sensor_msgs_nav_sat_fix_builder_set_frame_id(sensor_msgs_nav_sat_fix_builder_t* b,
                                          const char* s);

/**
 * @brief Set the status field (NavSatStatus: int8 status + uint16 service).
 */
void sensor_msgs_nav_sat_fix_builder_set_status(sensor_msgs_nav_sat_fix_builder_t* b,
                                        int8_t status, uint16_t service);

/** @brief Set the latitude field (degrees). */
void sensor_msgs_nav_sat_fix_builder_set_latitude(sensor_msgs_nav_sat_fix_builder_t* b,
                                          double v);

/** @brief Set the longitude field (degrees). */
void sensor_msgs_nav_sat_fix_builder_set_longitude(sensor_msgs_nav_sat_fix_builder_t* b,
                                           double v);

/** @brief Set the altitude field (metres). */
void sensor_msgs_nav_sat_fix_builder_set_altitude(sensor_msgs_nav_sat_fix_builder_t* b,
                                          double v);

/** @brief Copy 9 f64 position covariance values (row-major 3x3).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  sensor_msgs_nav_sat_fix_builder_set_position_covariance(
    sensor_msgs_nav_sat_fix_builder_t* b, const double* cov);

/** @brief Set the position_covariance_type field. */
void sensor_msgs_nav_sat_fix_builder_set_position_covariance_type(
    sensor_msgs_nav_sat_fix_builder_t* b, uint8_t v);

/**
 * @brief Allocate a fresh CDR buffer and encode the message.
 * @return 0 on success (out_bytes/out_len written; free via edgefirst_schemas_bytes_free),
 *         -1 on error (errno set: EINVAL for NULL handle, EBADMSG on encoder error).
 */
int  sensor_msgs_nav_sat_fix_builder_build(sensor_msgs_nav_sat_fix_builder_t* b,
                                   uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode the message into a caller-owned buffer.
 * @return 0 on success (out_len written), -1 on error (errno: EINVAL for
 *         NULL args, ENOBUFS for buffer too small, EBADMSG for encoding error).
 */
int  sensor_msgs_nav_sat_fix_builder_encode_into(sensor_msgs_nav_sat_fix_builder_t* b,
                                         uint8_t* buf, size_t cap,
                                         size_t* out_len);

/* ============================================================================
 * geometry_msgs - TransformStamped (buffer-backed)
 * ========================================================================= */

/**
 * @brief Create a TransformStamped view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error
 */
geometry_msgs_transform_stamped_t* geometry_msgs_transform_stamped_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a TransformStamped view handle. */
void geometry_msgs_transform_stamped_free(geometry_msgs_transform_stamped_t* view);

/** @brief Get stamp seconds. */
int32_t geometry_msgs_transform_stamped_get_stamp_sec(const geometry_msgs_transform_stamped_t* view);

/** @brief Get stamp nanoseconds. */
uint32_t geometry_msgs_transform_stamped_get_stamp_nanosec(const geometry_msgs_transform_stamped_t* view);

/** @brief Get frame_id (borrowed). */
const char* geometry_msgs_transform_stamped_get_frame_id(const geometry_msgs_transform_stamped_t* view);

/** @brief Get child_frame_id (borrowed). */
const char* geometry_msgs_transform_stamped_get_child_frame_id(const geometry_msgs_transform_stamped_t* view);

/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* geometry_msgs_transform_stamped_as_cdr(const geometry_msgs_transform_stamped_t* view, size_t* out_len);
/** @brief Opaque builder handle for geometry_msgs_transform_stamped_t messages. */
typedef struct geometry_msgs_transform_stamped_builder_s geometry_msgs_transform_stamped_builder_t;
geometry_msgs_transform_stamped_builder_t* geometry_msgs_transform_stamped_builder_new(void);
void geometry_msgs_transform_stamped_builder_free(geometry_msgs_transform_stamped_builder_t* b);
void geometry_msgs_transform_stamped_builder_set_stamp(geometry_msgs_transform_stamped_builder_t* b, int32_t sec, uint32_t nanosec);
int  geometry_msgs_transform_stamped_builder_set_frame_id(geometry_msgs_transform_stamped_builder_t* b, const char* s);
int  geometry_msgs_transform_stamped_builder_set_child_frame_id(geometry_msgs_transform_stamped_builder_t* b, const char* s);
void geometry_msgs_transform_stamped_builder_set_translation(geometry_msgs_transform_stamped_builder_t* b, double x, double y, double z);
void geometry_msgs_transform_stamped_builder_set_rotation(geometry_msgs_transform_stamped_builder_t* b, double x, double y, double z, double w);
int  geometry_msgs_transform_stamped_builder_build(geometry_msgs_transform_stamped_builder_t* b, uint8_t** out_bytes, size_t* out_len);
int  geometry_msgs_transform_stamped_builder_encode_into(geometry_msgs_transform_stamped_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);


/* ============================================================================
 * geometry_msgs - TwistStamped (buffer-backed)
 * ========================================================================= */

/** @brief Create a TwistStamped view from CDR bytes. */
geometry_msgs_twist_stamped_t* geometry_msgs_twist_stamped_from_cdr(const uint8_t* data, size_t len);
/** @brief Free a TwistStamped view handle. */
void geometry_msgs_twist_stamped_free(geometry_msgs_twist_stamped_t* view);
/** @brief Get stamp seconds. */
int32_t geometry_msgs_twist_stamped_get_stamp_sec(const geometry_msgs_twist_stamped_t* view);
/** @brief Get stamp nanoseconds. */
uint32_t geometry_msgs_twist_stamped_get_stamp_nanosec(const geometry_msgs_twist_stamped_t* view);
/** @brief Get frame_id (borrowed). */
const char* geometry_msgs_twist_stamped_get_frame_id(const geometry_msgs_twist_stamped_t* view);
/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* geometry_msgs_twist_stamped_as_cdr(const geometry_msgs_twist_stamped_t* view, size_t* out_len);
/** @brief Opaque builder handle for geometry_msgs_twist_stamped_t messages. */
typedef struct geometry_msgs_twist_stamped_builder_s geometry_msgs_twist_stamped_builder_t;
geometry_msgs_twist_stamped_builder_t* geometry_msgs_twist_stamped_builder_new(void);
void geometry_msgs_twist_stamped_builder_free(geometry_msgs_twist_stamped_builder_t* b);
void geometry_msgs_twist_stamped_builder_set_stamp(geometry_msgs_twist_stamped_builder_t* b, int32_t sec, uint32_t nanosec);
int  geometry_msgs_twist_stamped_builder_set_frame_id(geometry_msgs_twist_stamped_builder_t* b, const char* s);
void geometry_msgs_twist_stamped_builder_set_linear(geometry_msgs_twist_stamped_builder_t* b, double x, double y, double z);
void geometry_msgs_twist_stamped_builder_set_angular(geometry_msgs_twist_stamped_builder_t* b, double x, double y, double z);
int  geometry_msgs_twist_stamped_builder_build(geometry_msgs_twist_stamped_builder_t* b, uint8_t** out_bytes, size_t* out_len);
int  geometry_msgs_twist_stamped_builder_encode_into(geometry_msgs_twist_stamped_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);


/* ============================================================================
 * geometry_msgs - AccelStamped (buffer-backed)
 * ========================================================================= */

/** @brief Create an AccelStamped view from CDR bytes. */
geometry_msgs_accel_stamped_t* geometry_msgs_accel_stamped_from_cdr(const uint8_t* data, size_t len);
/** @brief Free an AccelStamped view handle. */
void geometry_msgs_accel_stamped_free(geometry_msgs_accel_stamped_t* view);
/** @brief Get stamp seconds. */
int32_t geometry_msgs_accel_stamped_get_stamp_sec(const geometry_msgs_accel_stamped_t* view);
/** @brief Get stamp nanoseconds. */
uint32_t geometry_msgs_accel_stamped_get_stamp_nanosec(const geometry_msgs_accel_stamped_t* view);
/** @brief Get frame_id (borrowed). */
const char* geometry_msgs_accel_stamped_get_frame_id(const geometry_msgs_accel_stamped_t* view);
/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* geometry_msgs_accel_stamped_as_cdr(const geometry_msgs_accel_stamped_t* view, size_t* out_len);
/** @brief Opaque builder handle for geometry_msgs_accel_stamped_t messages. */
typedef struct geometry_msgs_accel_stamped_builder_s geometry_msgs_accel_stamped_builder_t;
geometry_msgs_accel_stamped_builder_t* geometry_msgs_accel_stamped_builder_new(void);
void geometry_msgs_accel_stamped_builder_free(geometry_msgs_accel_stamped_builder_t* b);
void geometry_msgs_accel_stamped_builder_set_stamp(geometry_msgs_accel_stamped_builder_t* b, int32_t sec, uint32_t nanosec);
int  geometry_msgs_accel_stamped_builder_set_frame_id(geometry_msgs_accel_stamped_builder_t* b, const char* s);
void geometry_msgs_accel_stamped_builder_set_linear_acceleration(geometry_msgs_accel_stamped_builder_t* b, double x, double y, double z);
void geometry_msgs_accel_stamped_builder_set_angular_acceleration(geometry_msgs_accel_stamped_builder_t* b, double x, double y, double z);
int  geometry_msgs_accel_stamped_builder_build(geometry_msgs_accel_stamped_builder_t* b, uint8_t** out_bytes, size_t* out_len);
int  geometry_msgs_accel_stamped_builder_encode_into(geometry_msgs_accel_stamped_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);


/* ============================================================================
 * geometry_msgs - PointStamped (buffer-backed)
 * ========================================================================= */

/** @brief Create a PointStamped view from CDR bytes. */
geometry_msgs_point_stamped_t* geometry_msgs_point_stamped_from_cdr(const uint8_t* data, size_t len);
/** @brief Free a PointStamped view handle. */
void geometry_msgs_point_stamped_free(geometry_msgs_point_stamped_t* view);
/** @brief Get stamp seconds. */
int32_t geometry_msgs_point_stamped_get_stamp_sec(const geometry_msgs_point_stamped_t* view);
/** @brief Get stamp nanoseconds. */
uint32_t geometry_msgs_point_stamped_get_stamp_nanosec(const geometry_msgs_point_stamped_t* view);
/** @brief Get frame_id (borrowed). */
const char* geometry_msgs_point_stamped_get_frame_id(const geometry_msgs_point_stamped_t* view);
/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* geometry_msgs_point_stamped_as_cdr(const geometry_msgs_point_stamped_t* view, size_t* out_len);
/** @brief Opaque builder handle for geometry_msgs_point_stamped_t messages. */
typedef struct geometry_msgs_point_stamped_builder_s geometry_msgs_point_stamped_builder_t;
geometry_msgs_point_stamped_builder_t* geometry_msgs_point_stamped_builder_new(void);
void geometry_msgs_point_stamped_builder_free(geometry_msgs_point_stamped_builder_t* b);
void geometry_msgs_point_stamped_builder_set_stamp(geometry_msgs_point_stamped_builder_t* b, int32_t sec, uint32_t nanosec);
int  geometry_msgs_point_stamped_builder_set_frame_id(geometry_msgs_point_stamped_builder_t* b, const char* s);
void geometry_msgs_point_stamped_builder_set_point(geometry_msgs_point_stamped_builder_t* b, double x, double y, double z);
int  geometry_msgs_point_stamped_builder_build(geometry_msgs_point_stamped_builder_t* b, uint8_t** out_bytes, size_t* out_len);
int  geometry_msgs_point_stamped_builder_encode_into(geometry_msgs_point_stamped_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);


/* ============================================================================
 * geometry_msgs - InertiaStamped (buffer-backed)
 * ========================================================================= */

/** @brief Create an InertiaStamped view from CDR bytes. */
geometry_msgs_inertia_stamped_t* geometry_msgs_inertia_stamped_from_cdr(const uint8_t* data, size_t len);
/** @brief Free an InertiaStamped view handle. */
void geometry_msgs_inertia_stamped_free(geometry_msgs_inertia_stamped_t* view);
/** @brief Get stamp seconds. */
int32_t geometry_msgs_inertia_stamped_get_stamp_sec(const geometry_msgs_inertia_stamped_t* view);
/** @brief Get stamp nanoseconds. */
uint32_t geometry_msgs_inertia_stamped_get_stamp_nanosec(const geometry_msgs_inertia_stamped_t* view);
/** @brief Get frame_id (borrowed). */
const char* geometry_msgs_inertia_stamped_get_frame_id(const geometry_msgs_inertia_stamped_t* view);
/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* geometry_msgs_inertia_stamped_as_cdr(const geometry_msgs_inertia_stamped_t* view, size_t* out_len);
/** @brief Opaque builder handle for geometry_msgs_inertia_stamped_t messages. */
typedef struct geometry_msgs_inertia_stamped_builder_s geometry_msgs_inertia_stamped_builder_t;
geometry_msgs_inertia_stamped_builder_t* geometry_msgs_inertia_stamped_builder_new(void);
void geometry_msgs_inertia_stamped_builder_free(geometry_msgs_inertia_stamped_builder_t* b);
void geometry_msgs_inertia_stamped_builder_set_stamp(geometry_msgs_inertia_stamped_builder_t* b, int32_t sec, uint32_t nanosec);
int  geometry_msgs_inertia_stamped_builder_set_frame_id(geometry_msgs_inertia_stamped_builder_t* b, const char* s);
void geometry_msgs_inertia_stamped_builder_set_mass(geometry_msgs_inertia_stamped_builder_t* b, double m);
void geometry_msgs_inertia_stamped_builder_set_com(geometry_msgs_inertia_stamped_builder_t* b, double x, double y, double z);
void geometry_msgs_inertia_stamped_builder_set_inertia_tensor(geometry_msgs_inertia_stamped_builder_t* b, double ixx, double ixy, double ixz, double iyy, double iyz, double izz);
int  geometry_msgs_inertia_stamped_builder_build(geometry_msgs_inertia_stamped_builder_t* b, uint8_t** out_bytes, size_t* out_len);
int  geometry_msgs_inertia_stamped_builder_encode_into(geometry_msgs_inertia_stamped_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);


/* ============================================================================
 * geometry_msgs - Vector3Stamped (buffer-backed)
 * ========================================================================= */

/** @brief Create a Vector3Stamped view from CDR bytes. */
geometry_msgs_vector3_stamped_t* geometry_msgs_vector3_stamped_from_cdr(const uint8_t* data, size_t len);
/** @brief Free a Vector3Stamped view handle. */
void geometry_msgs_vector3_stamped_free(geometry_msgs_vector3_stamped_t* view);
/** @brief Get stamp seconds. */
int32_t geometry_msgs_vector3_stamped_get_stamp_sec(const geometry_msgs_vector3_stamped_t* view);
/** @brief Get stamp nanoseconds. */
uint32_t geometry_msgs_vector3_stamped_get_stamp_nanosec(const geometry_msgs_vector3_stamped_t* view);
/** @brief Get frame_id (borrowed). */
const char* geometry_msgs_vector3_stamped_get_frame_id(const geometry_msgs_vector3_stamped_t* view);
/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* geometry_msgs_vector3_stamped_as_cdr(const geometry_msgs_vector3_stamped_t* view, size_t* out_len);
/** @brief Opaque builder handle for geometry_msgs_vector3_stamped_t messages. */
typedef struct geometry_msgs_vector3_stamped_builder_s geometry_msgs_vector3_stamped_builder_t;
geometry_msgs_vector3_stamped_builder_t* geometry_msgs_vector3_stamped_builder_new(void);
void geometry_msgs_vector3_stamped_builder_free(geometry_msgs_vector3_stamped_builder_t* b);
void geometry_msgs_vector3_stamped_builder_set_stamp(geometry_msgs_vector3_stamped_builder_t* b, int32_t sec, uint32_t nanosec);
int  geometry_msgs_vector3_stamped_builder_set_frame_id(geometry_msgs_vector3_stamped_builder_t* b, const char* s);
void geometry_msgs_vector3_stamped_builder_set_vector(geometry_msgs_vector3_stamped_builder_t* b, double x, double y, double z);
int  geometry_msgs_vector3_stamped_builder_build(geometry_msgs_vector3_stamped_builder_t* b, uint8_t** out_bytes, size_t* out_len);
int  geometry_msgs_vector3_stamped_builder_encode_into(geometry_msgs_vector3_stamped_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);


/* ============================================================================
 * geometry_msgs - PoseStamped (buffer-backed)
 * ========================================================================= */

/** @brief Create a PoseStamped view from CDR bytes. */
geometry_msgs_pose_stamped_t* geometry_msgs_pose_stamped_from_cdr(const uint8_t* data, size_t len);
/** @brief Free a PoseStamped view handle. */
void geometry_msgs_pose_stamped_free(geometry_msgs_pose_stamped_t* view);
/** @brief Get stamp seconds. */
int32_t geometry_msgs_pose_stamped_get_stamp_sec(const geometry_msgs_pose_stamped_t* view);
/** @brief Get stamp nanoseconds. */
uint32_t geometry_msgs_pose_stamped_get_stamp_nanosec(const geometry_msgs_pose_stamped_t* view);
/** @brief Get frame_id (borrowed). */
const char* geometry_msgs_pose_stamped_get_frame_id(const geometry_msgs_pose_stamped_t* view);
/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* geometry_msgs_pose_stamped_as_cdr(const geometry_msgs_pose_stamped_t* view, size_t* out_len);
/** @brief Opaque builder handle for geometry_msgs_pose_stamped_t messages. */
typedef struct geometry_msgs_pose_stamped_builder_s geometry_msgs_pose_stamped_builder_t;
geometry_msgs_pose_stamped_builder_t* geometry_msgs_pose_stamped_builder_new(void);
void geometry_msgs_pose_stamped_builder_free(geometry_msgs_pose_stamped_builder_t* b);
void geometry_msgs_pose_stamped_builder_set_stamp(geometry_msgs_pose_stamped_builder_t* b, int32_t sec, uint32_t nanosec);
int  geometry_msgs_pose_stamped_builder_set_frame_id(geometry_msgs_pose_stamped_builder_t* b, const char* s);
void geometry_msgs_pose_stamped_builder_set_position(geometry_msgs_pose_stamped_builder_t* b, double x, double y, double z);
void geometry_msgs_pose_stamped_builder_set_orientation(geometry_msgs_pose_stamped_builder_t* b, double x, double y, double z, double w);
int  geometry_msgs_pose_stamped_builder_build(geometry_msgs_pose_stamped_builder_t* b, uint8_t** out_bytes, size_t* out_len);
int  geometry_msgs_pose_stamped_builder_encode_into(geometry_msgs_pose_stamped_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);


/* ============================================================================
 * geometry_msgs - QuaternionStamped (buffer-backed)
 * ========================================================================= */

/** @brief Create a QuaternionStamped view from CDR bytes. */
geometry_msgs_quaternion_stamped_t* geometry_msgs_quaternion_stamped_from_cdr(const uint8_t* data, size_t len);
/** @brief Free a QuaternionStamped view handle. */
void geometry_msgs_quaternion_stamped_free(geometry_msgs_quaternion_stamped_t* view);
/** @brief Get stamp seconds. */
int32_t geometry_msgs_quaternion_stamped_get_stamp_sec(const geometry_msgs_quaternion_stamped_t* view);
/** @brief Get stamp nanoseconds. */
uint32_t geometry_msgs_quaternion_stamped_get_stamp_nanosec(const geometry_msgs_quaternion_stamped_t* view);
/** @brief Get frame_id (borrowed). */
const char* geometry_msgs_quaternion_stamped_get_frame_id(const geometry_msgs_quaternion_stamped_t* view);
/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* geometry_msgs_quaternion_stamped_as_cdr(const geometry_msgs_quaternion_stamped_t* view, size_t* out_len);
/** @brief Opaque builder handle for geometry_msgs_quaternion_stamped_t messages. */
typedef struct geometry_msgs_quaternion_stamped_builder_s geometry_msgs_quaternion_stamped_builder_t;
geometry_msgs_quaternion_stamped_builder_t* geometry_msgs_quaternion_stamped_builder_new(void);
void geometry_msgs_quaternion_stamped_builder_free(geometry_msgs_quaternion_stamped_builder_t* b);
void geometry_msgs_quaternion_stamped_builder_set_stamp(geometry_msgs_quaternion_stamped_builder_t* b, int32_t sec, uint32_t nanosec);
int  geometry_msgs_quaternion_stamped_builder_set_frame_id(geometry_msgs_quaternion_stamped_builder_t* b, const char* s);
void geometry_msgs_quaternion_stamped_builder_set_quaternion(geometry_msgs_quaternion_stamped_builder_t* b, double x, double y, double z, double w);
int  geometry_msgs_quaternion_stamped_builder_build(geometry_msgs_quaternion_stamped_builder_t* b, uint8_t** out_bytes, size_t* out_len);
int  geometry_msgs_quaternion_stamped_builder_encode_into(geometry_msgs_quaternion_stamped_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);


/* ============================================================================
 * geometry_msgs - WrenchStamped (buffer-backed)
 * ========================================================================= */

/** @brief Create a WrenchStamped view from CDR bytes. */
geometry_msgs_wrench_stamped_t* geometry_msgs_wrench_stamped_from_cdr(const uint8_t* data, size_t len);
/** @brief Free a WrenchStamped view handle. */
void geometry_msgs_wrench_stamped_free(geometry_msgs_wrench_stamped_t* view);
/** @brief Get stamp seconds. */
int32_t geometry_msgs_wrench_stamped_get_stamp_sec(const geometry_msgs_wrench_stamped_t* view);
/** @brief Get stamp nanoseconds. */
uint32_t geometry_msgs_wrench_stamped_get_stamp_nanosec(const geometry_msgs_wrench_stamped_t* view);
/** @brief Get frame_id (borrowed). */
const char* geometry_msgs_wrench_stamped_get_frame_id(const geometry_msgs_wrench_stamped_t* view);
/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* geometry_msgs_wrench_stamped_as_cdr(const geometry_msgs_wrench_stamped_t* view, size_t* out_len);
/** @brief Opaque builder handle for geometry_msgs_wrench_stamped_t messages. */
typedef struct geometry_msgs_wrench_stamped_builder_s geometry_msgs_wrench_stamped_builder_t;
geometry_msgs_wrench_stamped_builder_t* geometry_msgs_wrench_stamped_builder_new(void);
void geometry_msgs_wrench_stamped_builder_free(geometry_msgs_wrench_stamped_builder_t* b);
void geometry_msgs_wrench_stamped_builder_set_stamp(geometry_msgs_wrench_stamped_builder_t* b, int32_t sec, uint32_t nanosec);
int  geometry_msgs_wrench_stamped_builder_set_frame_id(geometry_msgs_wrench_stamped_builder_t* b, const char* s);
void geometry_msgs_wrench_stamped_builder_set_force(geometry_msgs_wrench_stamped_builder_t* b, double x, double y, double z);
void geometry_msgs_wrench_stamped_builder_set_torque(geometry_msgs_wrench_stamped_builder_t* b, double x, double y, double z);
int  geometry_msgs_wrench_stamped_builder_build(geometry_msgs_wrench_stamped_builder_t* b, uint8_t** out_bytes, size_t* out_len);
int  geometry_msgs_wrench_stamped_builder_encode_into(geometry_msgs_wrench_stamped_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);


/* ============================================================================
 * geometry_msgs - PoseWithCovarianceStamped (buffer-backed)
 * ========================================================================= */

/** @brief Create a PoseWithCovarianceStamped view from CDR bytes. */
geometry_msgs_pose_with_covariance_stamped_t* geometry_msgs_pose_with_covariance_stamped_from_cdr(const uint8_t* data, size_t len);
/** @brief Free a PoseWithCovarianceStamped view handle. */
void geometry_msgs_pose_with_covariance_stamped_free(geometry_msgs_pose_with_covariance_stamped_t* view);
/** @brief Get stamp seconds. */
int32_t geometry_msgs_pose_with_covariance_stamped_get_stamp_sec(const geometry_msgs_pose_with_covariance_stamped_t* view);
/** @brief Get stamp nanoseconds. */
uint32_t geometry_msgs_pose_with_covariance_stamped_get_stamp_nanosec(const geometry_msgs_pose_with_covariance_stamped_t* view);
/** @brief Get frame_id (borrowed). */
const char* geometry_msgs_pose_with_covariance_stamped_get_frame_id(const geometry_msgs_pose_with_covariance_stamped_t* view);
/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* geometry_msgs_pose_with_covariance_stamped_as_cdr(const geometry_msgs_pose_with_covariance_stamped_t* view, size_t* out_len);
/** @brief Opaque builder handle for geometry_msgs_pose_with_covariance_stamped_t messages. */
typedef struct geometry_msgs_pose_with_covariance_stamped_builder_s geometry_msgs_pose_with_covariance_stamped_builder_t;
geometry_msgs_pose_with_covariance_stamped_builder_t* geometry_msgs_pose_with_covariance_stamped_builder_new(void);
void geometry_msgs_pose_with_covariance_stamped_builder_free(geometry_msgs_pose_with_covariance_stamped_builder_t* b);
void geometry_msgs_pose_with_covariance_stamped_builder_set_stamp(geometry_msgs_pose_with_covariance_stamped_builder_t* b, int32_t sec, uint32_t nanosec);
int  geometry_msgs_pose_with_covariance_stamped_builder_set_frame_id(geometry_msgs_pose_with_covariance_stamped_builder_t* b, const char* s);
void geometry_msgs_pose_with_covariance_stamped_builder_set_position(geometry_msgs_pose_with_covariance_stamped_builder_t* b, double x, double y, double z);
void geometry_msgs_pose_with_covariance_stamped_builder_set_orientation(geometry_msgs_pose_with_covariance_stamped_builder_t* b, double x, double y, double z, double w);
int  geometry_msgs_pose_with_covariance_stamped_builder_set_covariance(geometry_msgs_pose_with_covariance_stamped_builder_t* b, const double* cov);
int  geometry_msgs_pose_with_covariance_stamped_builder_build(geometry_msgs_pose_with_covariance_stamped_builder_t* b, uint8_t** out_bytes, size_t* out_len);
int  geometry_msgs_pose_with_covariance_stamped_builder_encode_into(geometry_msgs_pose_with_covariance_stamped_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);


/* ============================================================================
 * geometry_msgs - TwistWithCovarianceStamped (buffer-backed)
 * ========================================================================= */

/** @brief Create a TwistWithCovarianceStamped view from CDR bytes. */
geometry_msgs_twist_with_covariance_stamped_t* geometry_msgs_twist_with_covariance_stamped_from_cdr(const uint8_t* data, size_t len);
/** @brief Free a TwistWithCovarianceStamped view handle. */
void geometry_msgs_twist_with_covariance_stamped_free(geometry_msgs_twist_with_covariance_stamped_t* view);
/** @brief Get stamp seconds. */
int32_t geometry_msgs_twist_with_covariance_stamped_get_stamp_sec(const geometry_msgs_twist_with_covariance_stamped_t* view);
/** @brief Get stamp nanoseconds. */
uint32_t geometry_msgs_twist_with_covariance_stamped_get_stamp_nanosec(const geometry_msgs_twist_with_covariance_stamped_t* view);
/** @brief Get frame_id (borrowed). */
const char* geometry_msgs_twist_with_covariance_stamped_get_frame_id(const geometry_msgs_twist_with_covariance_stamped_t* view);
/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* geometry_msgs_twist_with_covariance_stamped_as_cdr(const geometry_msgs_twist_with_covariance_stamped_t* view, size_t* out_len);
/** @brief Opaque builder handle for geometry_msgs_twist_with_covariance_stamped_t messages. */
typedef struct geometry_msgs_twist_with_covariance_stamped_builder_s geometry_msgs_twist_with_covariance_stamped_builder_t;
geometry_msgs_twist_with_covariance_stamped_builder_t* geometry_msgs_twist_with_covariance_stamped_builder_new(void);
void geometry_msgs_twist_with_covariance_stamped_builder_free(geometry_msgs_twist_with_covariance_stamped_builder_t* b);
void geometry_msgs_twist_with_covariance_stamped_builder_set_stamp(geometry_msgs_twist_with_covariance_stamped_builder_t* b, int32_t sec, uint32_t nanosec);
int  geometry_msgs_twist_with_covariance_stamped_builder_set_frame_id(geometry_msgs_twist_with_covariance_stamped_builder_t* b, const char* s);
void geometry_msgs_twist_with_covariance_stamped_builder_set_linear(geometry_msgs_twist_with_covariance_stamped_builder_t* b, double x, double y, double z);
void geometry_msgs_twist_with_covariance_stamped_builder_set_angular(geometry_msgs_twist_with_covariance_stamped_builder_t* b, double x, double y, double z);
int  geometry_msgs_twist_with_covariance_stamped_builder_set_covariance(geometry_msgs_twist_with_covariance_stamped_builder_t* b, const double* cov);
int  geometry_msgs_twist_with_covariance_stamped_builder_build(geometry_msgs_twist_with_covariance_stamped_builder_t* b, uint8_t** out_bytes, size_t* out_len);
int  geometry_msgs_twist_with_covariance_stamped_builder_encode_into(geometry_msgs_twist_with_covariance_stamped_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);


/* ============================================================================
 * geometry_msgs - AccelWithCovarianceStamped (buffer-backed)
 * ========================================================================= */

/** @brief Create an AccelWithCovarianceStamped view from CDR bytes. */
geometry_msgs_accel_with_covariance_stamped_t* geometry_msgs_accel_with_covariance_stamped_from_cdr(const uint8_t* data, size_t len);
/** @brief Free an AccelWithCovarianceStamped view handle. */
void geometry_msgs_accel_with_covariance_stamped_free(geometry_msgs_accel_with_covariance_stamped_t* view);
/** @brief Get stamp seconds. */
int32_t geometry_msgs_accel_with_covariance_stamped_get_stamp_sec(const geometry_msgs_accel_with_covariance_stamped_t* view);
/** @brief Get stamp nanoseconds. */
uint32_t geometry_msgs_accel_with_covariance_stamped_get_stamp_nanosec(const geometry_msgs_accel_with_covariance_stamped_t* view);
/** @brief Get frame_id (borrowed). */
const char* geometry_msgs_accel_with_covariance_stamped_get_frame_id(const geometry_msgs_accel_with_covariance_stamped_t* view);
/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* geometry_msgs_accel_with_covariance_stamped_as_cdr(const geometry_msgs_accel_with_covariance_stamped_t* view, size_t* out_len);
/** @brief Opaque builder handle for geometry_msgs_accel_with_covariance_stamped_t messages. */
typedef struct geometry_msgs_accel_with_covariance_stamped_builder_s geometry_msgs_accel_with_covariance_stamped_builder_t;
geometry_msgs_accel_with_covariance_stamped_builder_t* geometry_msgs_accel_with_covariance_stamped_builder_new(void);
void geometry_msgs_accel_with_covariance_stamped_builder_free(geometry_msgs_accel_with_covariance_stamped_builder_t* b);
void geometry_msgs_accel_with_covariance_stamped_builder_set_stamp(geometry_msgs_accel_with_covariance_stamped_builder_t* b, int32_t sec, uint32_t nanosec);
int  geometry_msgs_accel_with_covariance_stamped_builder_set_frame_id(geometry_msgs_accel_with_covariance_stamped_builder_t* b, const char* s);
void geometry_msgs_accel_with_covariance_stamped_builder_set_linear_acceleration(geometry_msgs_accel_with_covariance_stamped_builder_t* b, double x, double y, double z);
void geometry_msgs_accel_with_covariance_stamped_builder_set_angular_acceleration(geometry_msgs_accel_with_covariance_stamped_builder_t* b, double x, double y, double z);
int  geometry_msgs_accel_with_covariance_stamped_builder_set_covariance(geometry_msgs_accel_with_covariance_stamped_builder_t* b, const double* cov);
int  geometry_msgs_accel_with_covariance_stamped_builder_build(geometry_msgs_accel_with_covariance_stamped_builder_t* b, uint8_t** out_bytes, size_t* out_len);
int  geometry_msgs_accel_with_covariance_stamped_builder_encode_into(geometry_msgs_accel_with_covariance_stamped_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);


/* ============================================================================
 * geometry_msgs - Polygon (buffer-backed, sequence type)
 * ========================================================================= */

/** @brief Create a Polygon view from CDR bytes. */
geometry_msgs_polygon_t* geometry_msgs_polygon_from_cdr(const uint8_t* data, size_t len);
/** @brief Free a Polygon view handle. */
void geometry_msgs_polygon_free(geometry_msgs_polygon_t* view);
/** @brief Get the number of points. */
size_t geometry_msgs_polygon_get_len(const geometry_msgs_polygon_t* view);
/**
 * @brief Get a point by index.
 * @return 0 on success, -1 if index out of range or NULL view.
 */
int geometry_msgs_polygon_get_point(const geometry_msgs_polygon_t* view, size_t index,
                          float* x, float* y, float* z);
/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* geometry_msgs_polygon_as_cdr(const geometry_msgs_polygon_t* view, size_t* out_len);
/** @brief Opaque builder handle for geometry_msgs_polygon_t messages. */
typedef struct geometry_msgs_polygon_builder_s geometry_msgs_polygon_builder_t;
geometry_msgs_polygon_builder_t* geometry_msgs_polygon_builder_new(void);
void geometry_msgs_polygon_builder_free(geometry_msgs_polygon_builder_t* b);
/**
 * @brief Set the polygon vertices.
 *
 *  @p xyz points at @p count contiguous Point32 values (x, y, z per point;
 *  @p count * 3 floats). The pointer is borrowed and must stay valid until
 *  build/encode_into. Passing NULL with count == 0 clears the points; NULL
 *  with count > 0 returns -1 (errno: EINVAL). Returns 0 on success.
 */
int  geometry_msgs_polygon_builder_set_points(geometry_msgs_polygon_builder_t* b, const float* xyz, size_t count);
int  geometry_msgs_polygon_builder_build(geometry_msgs_polygon_builder_t* b, uint8_t** out_bytes, size_t* out_len);
int  geometry_msgs_polygon_builder_encode_into(geometry_msgs_polygon_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);


/* ============================================================================
 * geometry_msgs - PolygonStamped (buffer-backed)
 * ========================================================================= */

/** @brief Create a PolygonStamped view from CDR bytes. */
geometry_msgs_polygon_stamped_t* geometry_msgs_polygon_stamped_from_cdr(const uint8_t* data, size_t len);
/** @brief Free a PolygonStamped view handle. */
void geometry_msgs_polygon_stamped_free(geometry_msgs_polygon_stamped_t* view);
/** @brief Get stamp seconds. */
int32_t geometry_msgs_polygon_stamped_get_stamp_sec(const geometry_msgs_polygon_stamped_t* view);
/** @brief Get stamp nanoseconds. */
uint32_t geometry_msgs_polygon_stamped_get_stamp_nanosec(const geometry_msgs_polygon_stamped_t* view);
/** @brief Get frame_id (borrowed). */
const char* geometry_msgs_polygon_stamped_get_frame_id(const geometry_msgs_polygon_stamped_t* view);
/** @brief Get the number of points. */
size_t geometry_msgs_polygon_stamped_get_len(const geometry_msgs_polygon_stamped_t* view);
/**
 * @brief Get a point by index.
 * @return 0 on success, -1 if index out of range or NULL view.
 */
int geometry_msgs_polygon_stamped_get_point(const geometry_msgs_polygon_stamped_t* view, size_t index,
                                  float* x, float* y, float* z);
/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* geometry_msgs_polygon_stamped_as_cdr(const geometry_msgs_polygon_stamped_t* view, size_t* out_len);
/** @brief Opaque builder handle for geometry_msgs_polygon_stamped_t messages. */
typedef struct geometry_msgs_polygon_stamped_builder_s geometry_msgs_polygon_stamped_builder_t;
geometry_msgs_polygon_stamped_builder_t* geometry_msgs_polygon_stamped_builder_new(void);
void geometry_msgs_polygon_stamped_builder_free(geometry_msgs_polygon_stamped_builder_t* b);
void geometry_msgs_polygon_stamped_builder_set_stamp(geometry_msgs_polygon_stamped_builder_t* b, int32_t sec, uint32_t nanosec);
int  geometry_msgs_polygon_stamped_builder_set_frame_id(geometry_msgs_polygon_stamped_builder_t* b, const char* s);
/**
 * @brief Set the polygon vertices.
 *
 *  @p xyz points at @p count contiguous Point32 values (x, y, z per point;
 *  @p count * 3 floats). The pointer is borrowed and must stay valid until
 *  build/encode_into. Passing NULL with count == 0 clears the points; NULL
 *  with count > 0 returns -1 (errno: EINVAL). Returns 0 on success.
 */
int  geometry_msgs_polygon_stamped_builder_set_points(geometry_msgs_polygon_stamped_builder_t* b, const float* xyz, size_t count);
int  geometry_msgs_polygon_stamped_builder_build(geometry_msgs_polygon_stamped_builder_t* b, uint8_t** out_bytes, size_t* out_len);
int  geometry_msgs_polygon_stamped_builder_encode_into(geometry_msgs_polygon_stamped_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);


/* ============================================================================
 * geometry_msgs - PoseArray (buffer-backed)
 * ========================================================================= */

/** @brief Create a PoseArray view from CDR bytes. */
geometry_msgs_pose_array_t* geometry_msgs_pose_array_from_cdr(const uint8_t* data, size_t len);
/** @brief Free a PoseArray view handle. */
void geometry_msgs_pose_array_free(geometry_msgs_pose_array_t* view);
/** @brief Get stamp seconds. */
int32_t geometry_msgs_pose_array_get_stamp_sec(const geometry_msgs_pose_array_t* view);
/** @brief Get stamp nanoseconds. */
uint32_t geometry_msgs_pose_array_get_stamp_nanosec(const geometry_msgs_pose_array_t* view);
/** @brief Get frame_id (borrowed). */
const char* geometry_msgs_pose_array_get_frame_id(const geometry_msgs_pose_array_t* view);
/** @brief Get the number of poses. */
size_t geometry_msgs_pose_array_get_len(const geometry_msgs_pose_array_t* view);
/**
 * @brief Get a pose by index.
 * @return 0 on success, -1 if index out of range or NULL view.
 */
int geometry_msgs_pose_array_get_pose(const geometry_msgs_pose_array_t* view, size_t index,
                            double* px, double* py, double* pz,
                            double* ox, double* oy, double* oz, double* ow);
/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* geometry_msgs_pose_array_as_cdr(const geometry_msgs_pose_array_t* view, size_t* out_len);
/** @brief Opaque builder handle for geometry_msgs_pose_array_t messages. */
typedef struct geometry_msgs_pose_array_builder_s geometry_msgs_pose_array_builder_t;
geometry_msgs_pose_array_builder_t* geometry_msgs_pose_array_builder_new(void);
void geometry_msgs_pose_array_builder_free(geometry_msgs_pose_array_builder_t* b);
void geometry_msgs_pose_array_builder_set_stamp(geometry_msgs_pose_array_builder_t* b, int32_t sec, uint32_t nanosec);
int  geometry_msgs_pose_array_builder_set_frame_id(geometry_msgs_pose_array_builder_t* b, const char* s);
/**
 * @brief Set the pose sequence.
 *
 *  @p poses points at @p count contiguous Pose values (7 doubles per pose:
 *  px, py, pz, ox, oy, oz, ow). The pointer is borrowed and must stay valid
 *  until build/encode_into. Passing NULL with count == 0 clears the poses;
 *  NULL with count > 0 returns -1 (errno: EINVAL). Returns 0 on success.
 */
int  geometry_msgs_pose_array_builder_set_poses(geometry_msgs_pose_array_builder_t* b, const double* poses, size_t count);
int  geometry_msgs_pose_array_builder_build(geometry_msgs_pose_array_builder_t* b, uint8_t** out_bytes, size_t* out_len);
int  geometry_msgs_pose_array_builder_encode_into(geometry_msgs_pose_array_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);


/* ============================================================================
 * edgefirst_msgs - RadarCube (buffer-backed)
 * ========================================================================= */

/**
 * @brief Create a RadarCube view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error
 */
edgefirst_msgs_radar_cube_t* edgefirst_msgs_radar_cube_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a RadarCube view handle. */
void edgefirst_msgs_radar_cube_free(edgefirst_msgs_radar_cube_t* view);

/** @brief Get stamp seconds. */
int32_t edgefirst_msgs_radar_cube_get_stamp_sec(const edgefirst_msgs_radar_cube_t* view);

/** @brief Get stamp nanoseconds. */
uint32_t edgefirst_msgs_radar_cube_get_stamp_nanosec(const edgefirst_msgs_radar_cube_t* view);

/** @brief Get frame_id (borrowed). */
const char* edgefirst_msgs_radar_cube_get_frame_id(const edgefirst_msgs_radar_cube_t* view);

/** @brief Get radar timestamp. */
uint64_t edgefirst_msgs_radar_cube_get_timestamp(const edgefirst_msgs_radar_cube_t* view);

/**
 * @brief Get layout data (borrowed).
 * @param view RadarCube handle
 * @param out_len Receives byte count
 * @return Pointer to layout data or NULL
 */
const uint8_t* edgefirst_msgs_radar_cube_get_layout(const edgefirst_msgs_radar_cube_t* view, size_t* out_len);

/**
 * @brief Get raw cube data (borrowed).
 * @param view RadarCube handle
 * @param out_len Receives byte count
 * @return Pointer to raw cube data or NULL
 */
const uint8_t* edgefirst_msgs_radar_cube_get_cube_raw(const edgefirst_msgs_radar_cube_t* view, size_t* out_len);

/** @brief Get cube length. */
uint32_t edgefirst_msgs_radar_cube_get_cube_len(const edgefirst_msgs_radar_cube_t* view);

/** @brief Get is_complex flag. */
bool edgefirst_msgs_radar_cube_get_is_complex(const edgefirst_msgs_radar_cube_t* view);

/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* edgefirst_msgs_radar_cube_as_cdr(const edgefirst_msgs_radar_cube_t* view, size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - RadarInfo (buffer-backed)
 * ========================================================================= */

/**
 * @brief Create a RadarInfo view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error
 */
edgefirst_msgs_radar_info_t* edgefirst_msgs_radar_info_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a RadarInfo view handle. */
void edgefirst_msgs_radar_info_free(edgefirst_msgs_radar_info_t* view);

/** @brief Get stamp seconds. */
int32_t edgefirst_msgs_radar_info_get_stamp_sec(const edgefirst_msgs_radar_info_t* view);

/** @brief Get stamp nanoseconds. */
uint32_t edgefirst_msgs_radar_info_get_stamp_nanosec(const edgefirst_msgs_radar_info_t* view);

/** @brief Get frame_id (borrowed). */
const char* edgefirst_msgs_radar_info_get_frame_id(const edgefirst_msgs_radar_info_t* view);

/** @brief Get center frequency string (borrowed). */
const char* edgefirst_msgs_radar_info_get_center_frequency(const edgefirst_msgs_radar_info_t* view);

/** @brief Get frequency sweep string (borrowed). */
const char* edgefirst_msgs_radar_info_get_frequency_sweep(const edgefirst_msgs_radar_info_t* view);

/** @brief Get range toggle string (borrowed). */
const char* edgefirst_msgs_radar_info_get_range_toggle(const edgefirst_msgs_radar_info_t* view);

/** @brief Get detection sensitivity string (borrowed). */
const char* edgefirst_msgs_radar_info_get_detection_sensitivity(const edgefirst_msgs_radar_info_t* view);

/** @brief Get cube enabled flag. */
bool edgefirst_msgs_radar_info_get_cube(const edgefirst_msgs_radar_info_t* view);

/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* edgefirst_msgs_radar_info_as_cdr(const edgefirst_msgs_radar_info_t* view, size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - Detect (buffer-backed)
 * ========================================================================= */

/**
 * @brief Create a Detect view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error
 */
edgefirst_msgs_detect_t* edgefirst_msgs_detect_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a Detect view handle. */
void edgefirst_msgs_detect_free(edgefirst_msgs_detect_t* view);

/** @brief Get stamp seconds. */
int32_t edgefirst_msgs_detect_get_stamp_sec(const edgefirst_msgs_detect_t* view);

/** @brief Get stamp nanoseconds. */
uint32_t edgefirst_msgs_detect_get_stamp_nanosec(const edgefirst_msgs_detect_t* view);

/** @brief Get frame_id (borrowed). */
const char* edgefirst_msgs_detect_get_frame_id(const edgefirst_msgs_detect_t* view);

/** @brief Get number of detection boxes. */
uint32_t edgefirst_msgs_detect_get_boxes_len(const edgefirst_msgs_detect_t* view);

/**
 * @brief Get a borrowed view of the i-th detection box.
 * @param view Detect handle
 * @param index Zero-based box index (must be < edgefirst_msgs_detect_get_boxes_len(view))
 * @return Borrowed edgefirst_msgs_box_t* whose lifetime is tied to the parent Detect handle,
 *         or NULL on error (errno set to EINVAL).
 *
 * @warning Do NOT pass the returned pointer to edgefirst_msgs_box_free(). The parent handle
 *          owns the child's storage. The pointer becomes invalid when the parent
 *          is freed via edgefirst_msgs_detect_free().
 */
const edgefirst_msgs_box_t* edgefirst_msgs_detect_get_box(const edgefirst_msgs_detect_t* view, uint32_t index);

/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* edgefirst_msgs_detect_as_cdr(const edgefirst_msgs_detect_t* view, size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - Model (buffer-backed)
 * ========================================================================= */

/**
 * @brief Create a Model view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error
 */
edgefirst_msgs_model_t* edgefirst_msgs_model_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a Model view handle. */
void edgefirst_msgs_model_free(edgefirst_msgs_model_t* view);

/** @brief Get stamp seconds. */
int32_t edgefirst_msgs_model_get_stamp_sec(const edgefirst_msgs_model_t* view);

/** @brief Get stamp nanoseconds. */
uint32_t edgefirst_msgs_model_get_stamp_nanosec(const edgefirst_msgs_model_t* view);

/** @brief Get frame_id (borrowed). */
const char* edgefirst_msgs_model_get_frame_id(const edgefirst_msgs_model_t* view);

/** @brief Get number of detection boxes. */
uint32_t edgefirst_msgs_model_get_boxes_len(const edgefirst_msgs_model_t* view);

/** @brief Get number of masks. */
uint32_t edgefirst_msgs_model_get_masks_len(const edgefirst_msgs_model_t* view);

/**
 * @brief Get a borrowed view of the i-th model box.
 * @param view Model handle
 * @param index Zero-based box index (must be < edgefirst_msgs_model_get_boxes_len(view))
 * @return Borrowed edgefirst_msgs_box_t* whose lifetime is tied to the parent Model handle,
 *         or NULL on error (errno set to EINVAL).
 *
 * @warning Do NOT pass the returned pointer to edgefirst_msgs_box_free(). The parent handle
 *          owns the child's storage. The pointer becomes invalid when the parent
 *          is freed via edgefirst_msgs_model_free().
 */
const edgefirst_msgs_box_t* edgefirst_msgs_model_get_box(const edgefirst_msgs_model_t* view, uint32_t index);

/**
 * @brief Get a borrowed view of the i-th model mask.
 * @param view Model handle
 * @param index Zero-based mask index (must be < edgefirst_msgs_model_get_masks_len(view))
 * @return Borrowed edgefirst_msgs_mask_t* whose lifetime is tied to the parent Model handle,
 *         or NULL on error (errno set to EINVAL).
 *
 * @warning Do NOT pass the returned pointer to edgefirst_msgs_mask_free(). The parent handle
 *          owns the child's storage. The pointer becomes invalid when the parent
 *          is freed via edgefirst_msgs_model_free().
 */
const edgefirst_msgs_mask_t* edgefirst_msgs_model_get_mask(const edgefirst_msgs_model_t* view, uint32_t index);

/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* edgefirst_msgs_model_as_cdr(const edgefirst_msgs_model_t* view, size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - ModelInfo (buffer-backed)
 * ========================================================================= */

/**
 * @name ModelInfo dtype codes
 *
 * Values of `input_dtype` / `output_dtype`. They are the EdgeFirst HAL tensor
 * dtype codes and share their names with `EF_DTYPE_*` in HAL's
 * `<edgefirst/tensor.h>` (`edgefirst_tensor_abi::EfDtype`); the schemas test
 * suite fails if any value here differs from HAL. HAL has no code for an
 * unknown or opaque element type, so `..._DTYPE_UNKNOWN` sits outside the HAL
 * range.
 * @{
 */
#define EDGEFIRST_MSGS_MODEL_INFO_DTYPE_U8       0
#define EDGEFIRST_MSGS_MODEL_INFO_DTYPE_I8       1
#define EDGEFIRST_MSGS_MODEL_INFO_DTYPE_U16      2
#define EDGEFIRST_MSGS_MODEL_INFO_DTYPE_I16      3
#define EDGEFIRST_MSGS_MODEL_INFO_DTYPE_U32      4
#define EDGEFIRST_MSGS_MODEL_INFO_DTYPE_I32      5
#define EDGEFIRST_MSGS_MODEL_INFO_DTYPE_U64      6
#define EDGEFIRST_MSGS_MODEL_INFO_DTYPE_I64      7
#define EDGEFIRST_MSGS_MODEL_INFO_DTYPE_F16      8
#define EDGEFIRST_MSGS_MODEL_INFO_DTYPE_F32      9
#define EDGEFIRST_MSGS_MODEL_INFO_DTYPE_F64      10
#define EDGEFIRST_MSGS_MODEL_INFO_DTYPE_UNKNOWN  255
/** @} */

/**
 * @brief Create a ModelInfo view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error
 */
edgefirst_msgs_model_info_t* edgefirst_msgs_model_info_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a ModelInfo view handle. */
void edgefirst_msgs_model_info_free(edgefirst_msgs_model_info_t* view);

/** @brief Get stamp seconds. */
int32_t edgefirst_msgs_model_info_get_stamp_sec(const edgefirst_msgs_model_info_t* view);

/** @brief Get stamp nanoseconds. */
uint32_t edgefirst_msgs_model_info_get_stamp_nanosec(const edgefirst_msgs_model_info_t* view);

/** @brief Get frame_id (borrowed). */
const char* edgefirst_msgs_model_info_get_frame_id(const edgefirst_msgs_model_info_t* view);

/** @brief Get model type string (borrowed). */
const char* edgefirst_msgs_model_info_get_model_type(const edgefirst_msgs_model_info_t* view);

/** @brief Get model format string (borrowed). */
const char* edgefirst_msgs_model_info_get_model_format(const edgefirst_msgs_model_info_t* view);

/** @brief Get model name string (borrowed). */
const char* edgefirst_msgs_model_info_get_model_name(const edgefirst_msgs_model_info_t* view);

/**
 * @brief Get the legacy input_type (ModelInfo-private numbering, RAW=0 ... STRING=12).
 * @deprecated Use edgefirst_msgs_model_info_get_input_dtype().
 */
uint8_t edgefirst_msgs_model_info_get_input_type(const edgefirst_msgs_model_info_t* view);

/**
 * @brief Get the legacy output_type (ModelInfo-private numbering, RAW=0 ... STRING=12).
 * @deprecated Use edgefirst_msgs_model_info_get_output_dtype().
 */
uint8_t edgefirst_msgs_model_info_get_output_type(const edgefirst_msgs_model_info_t* view);

/**
 * @brief Get the input HAL dtype code (EDGEFIRST_MSGS_MODEL_INFO_DTYPE_*).
 *
 * Messages encoded before the dtype fields existed are translated from the
 * legacy input_type. Returns EDGEFIRST_MSGS_MODEL_INFO_DTYPE_UNKNOWN when no
 * HAL dtype applies, or for a NULL view (errno EINVAL).
 */
uint8_t edgefirst_msgs_model_info_get_input_dtype(const edgefirst_msgs_model_info_t* view);

/**
 * @brief Get the output HAL dtype code (EDGEFIRST_MSGS_MODEL_INFO_DTYPE_*).
 *
 * Messages encoded before the dtype fields existed are translated from the
 * legacy output_type. Returns EDGEFIRST_MSGS_MODEL_INFO_DTYPE_UNKNOWN when no
 * HAL dtype applies, or for a NULL view (errno EINVAL).
 */
uint8_t edgefirst_msgs_model_info_get_output_dtype(const edgefirst_msgs_model_info_t* view);

/**
 * @brief Whether the message carries input_dtype / output_dtype on the wire.
 * @return false for messages encoded before those fields existed, or for a
 *         NULL view (errno EINVAL).
 */
bool edgefirst_msgs_model_info_has_dtype_fields(const edgefirst_msgs_model_info_t* view);

/** @brief Get input shape array (zero-copy pointer into CDR buffer). */
const uint32_t* edgefirst_msgs_model_info_get_input_shape(const edgefirst_msgs_model_info_t* view, size_t* out_len);

/** @brief Get output shape array (zero-copy pointer into CDR buffer). */
const uint32_t* edgefirst_msgs_model_info_get_output_shape(const edgefirst_msgs_model_info_t* view, size_t* out_len);

/** @brief Get number of labels. */
uint32_t edgefirst_msgs_model_info_get_labels_len(const edgefirst_msgs_model_info_t* view);

/** @brief Get label at index (zero-copy pointer into CDR buffer). Sets errno EINVAL if out of bounds. */
const char* edgefirst_msgs_model_info_get_label(const edgefirst_msgs_model_info_t* view, uint32_t index);

/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* edgefirst_msgs_model_info_as_cdr(const edgefirst_msgs_model_info_t* view, size_t* out_len);

/* ============================================================================
 * sensor_msgs - PointCloud2 (buffer-backed)
 * ========================================================================= */

/**
 * @brief Create a PointCloud2 view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error
 */
sensor_msgs_point_cloud2_t* sensor_msgs_point_cloud2_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a PointCloud2 view handle. */
void sensor_msgs_point_cloud2_free(sensor_msgs_point_cloud2_t* view);

/** @brief Get stamp seconds. */
int32_t sensor_msgs_point_cloud2_get_stamp_sec(const sensor_msgs_point_cloud2_t* view);

/** @brief Get stamp nanoseconds. */
uint32_t sensor_msgs_point_cloud2_get_stamp_nanosec(const sensor_msgs_point_cloud2_t* view);

/** @brief Get frame_id (borrowed). */
const char* sensor_msgs_point_cloud2_get_frame_id(const sensor_msgs_point_cloud2_t* view);

/** @brief Get cloud height (number of rows). */
uint32_t sensor_msgs_point_cloud2_get_height(const sensor_msgs_point_cloud2_t* view);

/** @brief Get cloud width (number of points per row). */
uint32_t sensor_msgs_point_cloud2_get_width(const sensor_msgs_point_cloud2_t* view);

/** @brief Get point step (bytes per point). */
uint32_t sensor_msgs_point_cloud2_get_point_step(const sensor_msgs_point_cloud2_t* view);

/** @brief Get row step (bytes per row). */
uint32_t sensor_msgs_point_cloud2_get_row_step(const sensor_msgs_point_cloud2_t* view);

/**
 * @brief Get point cloud data (borrowed).
 * @param view PointCloud2 handle
 * @param out_len Receives byte count
 * @return Pointer to point data or NULL
 */
const uint8_t* sensor_msgs_point_cloud2_get_data(const sensor_msgs_point_cloud2_t* view, size_t* out_len);

/** @brief Get is_dense flag (true if no invalid points). */
bool sensor_msgs_point_cloud2_get_is_dense(const sensor_msgs_point_cloud2_t* view);

/** @brief Get is_bigendian flag. */
bool sensor_msgs_point_cloud2_get_is_bigendian(const sensor_msgs_point_cloud2_t* view);

/** @brief Get number of point fields. */
uint32_t sensor_msgs_point_cloud2_get_fields_len(const sensor_msgs_point_cloud2_t* view);

/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* sensor_msgs_point_cloud2_as_cdr(const sensor_msgs_point_cloud2_t* view, size_t* out_len);

/* ----------------------------------------------------------------------------
 * sensor_msgs - PointField (builder, 3.2.0+)
 * --------------------------------------------------------------------------*/

/**
 * @name PointField datatype codes
 *
 * ROS 2 sensor_msgs/PointField.msg datatype constants. The schemas test
 * suite fails if any value here differs from the Rust `point_field` module.
 * @{
 */
#define SENSOR_MSGS_POINT_FIELD_INT8     1
#define SENSOR_MSGS_POINT_FIELD_UINT8    2
#define SENSOR_MSGS_POINT_FIELD_INT16    3
#define SENSOR_MSGS_POINT_FIELD_UINT16   4
#define SENSOR_MSGS_POINT_FIELD_INT32    5
#define SENSOR_MSGS_POINT_FIELD_UINT32   6
#define SENSOR_MSGS_POINT_FIELD_FLOAT32  7
#define SENSOR_MSGS_POINT_FIELD_FLOAT64  8
/** @} */

/** @brief Opaque builder handle for standalone PointField messages. */
typedef struct sensor_msgs_point_field_builder_s sensor_msgs_point_field_builder_t;

/**
 * @brief Create a new PointField builder with zero-valued defaults.
 * @return Opaque handle, or NULL on allocation failure. Free with
 *         sensor_msgs_point_field_builder_free.
 */
sensor_msgs_point_field_builder_t* sensor_msgs_point_field_builder_new(void);

/** @brief Free a PointField builder handle. NULL-safe. */
void sensor_msgs_point_field_builder_free(sensor_msgs_point_field_builder_t* b);

/**
 * @brief Set the name field (string is copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle,
 *         NULL `s`, or non-UTF-8 `s`).
 */
int  sensor_msgs_point_field_builder_set_name(sensor_msgs_point_field_builder_t* b,
                                      const char* s);

/** @brief Set the byte offset of this field within a point. */
void sensor_msgs_point_field_builder_set_offset(sensor_msgs_point_field_builder_t* b,
                                        uint32_t v);

/** @brief Set the datatype code (SENSOR_MSGS_POINT_FIELD_*). */
void sensor_msgs_point_field_builder_set_datatype(sensor_msgs_point_field_builder_t* b,
                                          uint8_t v);

/** @brief Set the number of elements of this datatype per point. */
void sensor_msgs_point_field_builder_set_count(sensor_msgs_point_field_builder_t* b,
                                       uint32_t v);

/**
 * @brief Allocate a fresh CDR buffer and encode the message.
 * @return 0 on success (out_bytes/out_len written; free via edgefirst_schemas_bytes_free),
 *         -1 on error (errno set: EINVAL for NULL handle, EBADMSG on encoder error).
 */
int  sensor_msgs_point_field_builder_build(sensor_msgs_point_field_builder_t* b,
                                   uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode the message into a caller-owned buffer.
 * @return 0 on success (out_len written), -1 on error (errno: EINVAL for
 *         NULL args, ENOBUFS for buffer too small, EBADMSG for encoding error).
 */
int  sensor_msgs_point_field_builder_encode_into(sensor_msgs_point_field_builder_t* b,
                                         uint8_t* buf, size_t cap,
                                         size_t* out_len);

/* ----------------------------------------------------------------------------
 * sensor_msgs - PointCloud2 (builder, 3.2.0+)
 * --------------------------------------------------------------------------*/

/**
 * @brief C-POD descriptor for one element of a PointCloud2 `fields` sequence.
 *
 * The `name` pointer is BORROWED: the caller must keep the backing
 * NUL-terminated string alive (and the enclosing array) until the next
 * `sensor_msgs_point_cloud2_builder_set_fields` call on the builder, the next
 * `build`/`encode_into`, or `free`.
 *
 * `name` must be a valid non-NULL NUL-terminated UTF-8 string; NULL or
 * invalid UTF-8 causes the subsequent `build` / `encode_into` call to
 * fail with `-1` and `errno = EINVAL`.
 */
typedef struct sensor_msgs_point_field_elem_s {
    const char* name;
    uint32_t    offset;
    uint8_t     datatype;
    uint32_t    count;
} sensor_msgs_point_field_elem_t;

/** @brief Opaque builder handle for sensor_msgs_point_cloud2_t messages. */
typedef struct sensor_msgs_point_cloud2_builder_s sensor_msgs_point_cloud2_builder_t;

/**
 * @brief Create a new PointCloud2 builder with zero-valued defaults.
 * @return Opaque handle, or NULL on allocation failure. Free with
 *         sensor_msgs_point_cloud2_builder_free.
 */
sensor_msgs_point_cloud2_builder_t* sensor_msgs_point_cloud2_builder_new(void);

/** @brief Free a PointCloud2 builder handle. NULL-safe. */
void sensor_msgs_point_cloud2_builder_free(sensor_msgs_point_cloud2_builder_t* b);

/** @brief Set the stamp field. */
void sensor_msgs_point_cloud2_builder_set_stamp(sensor_msgs_point_cloud2_builder_t* b,
                                        int32_t sec, uint32_t nsec);

/**
 * @brief Set the frame_id field (string is copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle,
 *         NULL `s`, or non-UTF-8 `s`).
 */
int  sensor_msgs_point_cloud2_builder_set_frame_id(sensor_msgs_point_cloud2_builder_t* b,
                                           const char* s);

/** @brief Set the cloud height (number of rows). */
void sensor_msgs_point_cloud2_builder_set_height(sensor_msgs_point_cloud2_builder_t* b,
                                         uint32_t v);

/** @brief Set the cloud width (number of points per row). */
void sensor_msgs_point_cloud2_builder_set_width(sensor_msgs_point_cloud2_builder_t* b,
                                        uint32_t v);

/**
 * @brief Set the field descriptor array (BORROWED — both the array and
 *        each element's `name` pointer must remain valid until the next
 *        setter on this slot, build, encode_into, or free call).
 * @param fields Array of `count` sensor_msgs_point_field_elem_t descriptors
 * @param count  Number of descriptors
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  sensor_msgs_point_cloud2_builder_set_fields(
    sensor_msgs_point_cloud2_builder_t* b,
    const sensor_msgs_point_field_elem_t* fields, size_t count);

/** @brief Set the is_bigendian flag. */
void sensor_msgs_point_cloud2_builder_set_is_bigendian(
    sensor_msgs_point_cloud2_builder_t* b, bool v);

/** @brief Set the point_step (bytes per point). */
void sensor_msgs_point_cloud2_builder_set_point_step(sensor_msgs_point_cloud2_builder_t* b,
                                             uint32_t v);

/** @brief Set the row_step (bytes per row). */
void sensor_msgs_point_cloud2_builder_set_row_step(sensor_msgs_point_cloud2_builder_t* b,
                                           uint32_t v);

/**
 * @brief Set the data bulk byte sequence (BORROWED — must remain valid
 *        until the next setter, build, encode_into, or free call).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  sensor_msgs_point_cloud2_builder_set_data(sensor_msgs_point_cloud2_builder_t* b,
                                       const uint8_t* data, size_t len);

/** @brief Set the is_dense flag (true iff no invalid points). */
void sensor_msgs_point_cloud2_builder_set_is_dense(sensor_msgs_point_cloud2_builder_t* b,
                                           bool v);

/**
 * @brief Allocate a fresh CDR buffer and encode the message.
 * @return 0 on success (out_bytes/out_len written; free via edgefirst_schemas_bytes_free),
 *         -1 on error (errno set: EINVAL for NULL handle, EBADMSG on encoder error).
 */
int  sensor_msgs_point_cloud2_builder_build(sensor_msgs_point_cloud2_builder_t* b,
                                    uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode the message into a caller-owned buffer.
 * @return 0 on success (out_len written), -1 on error (errno: EINVAL for
 *         NULL args, ENOBUFS for buffer too small, EBADMSG for encoding error).
 */
int  sensor_msgs_point_cloud2_builder_encode_into(sensor_msgs_point_cloud2_builder_t* b,
                                          uint8_t* buf, size_t cap,
                                          size_t* out_len);

/* ============================================================================
 * sensor_msgs - CameraInfo (buffer-backed)
 * ========================================================================= */

/**
 * @brief Create a CameraInfo view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error
 */
sensor_msgs_camera_info_t* sensor_msgs_camera_info_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a CameraInfo view handle. */
void sensor_msgs_camera_info_free(sensor_msgs_camera_info_t* view);

/** @brief Get stamp seconds. */
int32_t sensor_msgs_camera_info_get_stamp_sec(const sensor_msgs_camera_info_t* view);

/** @brief Get stamp nanoseconds. */
uint32_t sensor_msgs_camera_info_get_stamp_nanosec(const sensor_msgs_camera_info_t* view);

/** @brief Get frame_id (borrowed). */
const char* sensor_msgs_camera_info_get_frame_id(const sensor_msgs_camera_info_t* view);

/** @brief Get image height. */
uint32_t sensor_msgs_camera_info_get_height(const sensor_msgs_camera_info_t* view);

/** @brief Get image width. */
uint32_t sensor_msgs_camera_info_get_width(const sensor_msgs_camera_info_t* view);

/** @brief Get distortion model string (borrowed). */
const char* sensor_msgs_camera_info_get_distortion_model(const sensor_msgs_camera_info_t* view);

/** @brief Get horizontal binning factor. */
uint32_t sensor_msgs_camera_info_get_binning_x(const sensor_msgs_camera_info_t* view);

/** @brief Get vertical binning factor. */
uint32_t sensor_msgs_camera_info_get_binning_y(const sensor_msgs_camera_info_t* view);

/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* sensor_msgs_camera_info_as_cdr(const sensor_msgs_camera_info_t* view, size_t* out_len);

/* ----------------------------------------------------------------------------
 * sensor_msgs - CameraInfo (builder, 3.2.0+)
 * --------------------------------------------------------------------------*/

/** @brief Opaque builder handle for sensor_msgs_camera_info_t messages. */
typedef struct sensor_msgs_camera_info_builder_s sensor_msgs_camera_info_builder_t;

/**
 * @brief Create a new CameraInfo builder with zero-valued defaults.
 * @return Opaque handle, or NULL on allocation failure. Free with
 *         sensor_msgs_camera_info_builder_free.
 */
sensor_msgs_camera_info_builder_t* sensor_msgs_camera_info_builder_new(void);

/** @brief Free a CameraInfo builder handle. NULL-safe. */
void sensor_msgs_camera_info_builder_free(sensor_msgs_camera_info_builder_t* b);

/** @brief Set the stamp field. */
void sensor_msgs_camera_info_builder_set_stamp(sensor_msgs_camera_info_builder_t* b,
                                       int32_t sec, uint32_t nsec);

/**
 * @brief Set the frame_id field (string is copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle,
 *         NULL `s`, or non-UTF-8 `s`).
 */
int  sensor_msgs_camera_info_builder_set_frame_id(sensor_msgs_camera_info_builder_t* b,
                                          const char* s);

/** @brief Set the image height in pixels. */
void sensor_msgs_camera_info_builder_set_height(sensor_msgs_camera_info_builder_t* b,
                                        uint32_t v);

/** @brief Set the image width in pixels. */
void sensor_msgs_camera_info_builder_set_width(sensor_msgs_camera_info_builder_t* b,
                                       uint32_t v);

/**
 * @brief Set the distortion model string (copied), e.g. "plumb_bob".
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle,
 *         NULL `s`, or non-UTF-8 `s`).
 */
int  sensor_msgs_camera_info_builder_set_distortion_model(
    sensor_msgs_camera_info_builder_t* b, const char* s);

/**
 * @brief Set the distortion coefficients `d` (BORROWED `double[len]` — the
 *        pointer must remain valid until the next setter on this slot,
 *        build, encode_into, or free call).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  sensor_msgs_camera_info_builder_set_d(sensor_msgs_camera_info_builder_t* b,
                                   const double* data, size_t len);

/** @brief Copy 9 f64 intrinsics matrix elements (row-major 3x3).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  sensor_msgs_camera_info_builder_set_k(sensor_msgs_camera_info_builder_t* b,
                                   const double* k);

/** @brief Copy 9 f64 rectification matrix elements (row-major 3x3).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  sensor_msgs_camera_info_builder_set_r(sensor_msgs_camera_info_builder_t* b,
                                   const double* r);

/** @brief Copy 12 f64 projection matrix elements (row-major 3x4).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  sensor_msgs_camera_info_builder_set_p(sensor_msgs_camera_info_builder_t* b,
                                   const double* p);

/** @brief Set the horizontal binning factor. */
void sensor_msgs_camera_info_builder_set_binning_x(sensor_msgs_camera_info_builder_t* b,
                                           uint32_t v);

/** @brief Set the vertical binning factor. */
void sensor_msgs_camera_info_builder_set_binning_y(sensor_msgs_camera_info_builder_t* b,
                                           uint32_t v);

/**
 * @brief Set the RegionOfInterest (ROI) via its primitive fields.
 * @param do_rectify Non-zero = true, zero = false.
 */
void sensor_msgs_camera_info_builder_set_roi(sensor_msgs_camera_info_builder_t* b,
                                     uint32_t x_offset, uint32_t y_offset,
                                     uint32_t height, uint32_t width,
                                     uint8_t do_rectify);

/**
 * @brief Allocate a fresh CDR buffer and encode the message.
 * @return 0 on success (out_bytes/out_len written; free via edgefirst_schemas_bytes_free),
 *         -1 on error (errno set: EINVAL for NULL handle, EBADMSG on encoder error).
 */
int  sensor_msgs_camera_info_builder_build(sensor_msgs_camera_info_builder_t* b,
                                   uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode the message into a caller-owned buffer.
 * @return 0 on success (out_len written), -1 on error (errno: EINVAL for
 *         NULL args, ENOBUFS for buffer too small, EBADMSG for encoding error).
 */
int  sensor_msgs_camera_info_builder_encode_into(sensor_msgs_camera_info_builder_t* b,
                                         uint8_t* buf, size_t cap,
                                         size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - Track (buffer-backed)
 * ========================================================================= */

/**
 * @brief Create a Track view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error
 */
edgefirst_msgs_track_t* edgefirst_msgs_track_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a Track view handle. */
void edgefirst_msgs_track_free(edgefirst_msgs_track_t* view);

/** @brief Get track ID string (borrowed). */
const char* edgefirst_msgs_track_get_id(const edgefirst_msgs_track_t* view);

/** @brief Get track lifetime. */
int32_t edgefirst_msgs_track_get_lifetime(const edgefirst_msgs_track_t* view);

/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* edgefirst_msgs_track_as_cdr(const edgefirst_msgs_track_t* view, size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - DetectBox (buffer-backed)
 * ========================================================================= */

/**
 * @brief Create a DetectBox view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error
 */
edgefirst_msgs_box_t* edgefirst_msgs_box_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a DetectBox view handle. */
void edgefirst_msgs_box_free(edgefirst_msgs_box_t* view);

/** @brief Get bounding box center X. */
float edgefirst_msgs_box_get_center_x(const edgefirst_msgs_box_t* view);

/** @brief Get bounding box center Y. */
float edgefirst_msgs_box_get_center_y(const edgefirst_msgs_box_t* view);

/** @brief Get bounding box width. */
float edgefirst_msgs_box_get_width(const edgefirst_msgs_box_t* view);

/** @brief Get bounding box height. */
float edgefirst_msgs_box_get_height(const edgefirst_msgs_box_t* view);

/** @brief Get label string (borrowed). */
const char* edgefirst_msgs_box_get_label(const edgefirst_msgs_box_t* view);

/** @brief Get detection score/confidence. */
float edgefirst_msgs_box_get_score(const edgefirst_msgs_box_t* view);

/** @brief Get distance. */
float edgefirst_msgs_box_get_distance(const edgefirst_msgs_box_t* view);

/** @brief Get speed. */
float edgefirst_msgs_box_get_speed(const edgefirst_msgs_box_t* view);

/** @brief Get track ID string (borrowed). */
const char* edgefirst_msgs_box_get_track_id(const edgefirst_msgs_box_t* view);

/** @brief Get track lifetime. */
int32_t edgefirst_msgs_box_get_track_lifetime(const edgefirst_msgs_box_t* view);

/** @brief Get the box's track_created timestamp seconds component. */
int32_t edgefirst_msgs_box_get_track_created_sec(const edgefirst_msgs_box_t* view);

/** @brief Get the box's track_created timestamp nanoseconds component. */
uint32_t edgefirst_msgs_box_get_track_created_nanosec(const edgefirst_msgs_box_t* view);

/* ============================================================================
 * edgefirst_msgs - LocalTime (buffer-backed)
 * ========================================================================= */

/**
 * @brief Create a LocalTime view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error
 */
edgefirst_msgs_local_time_t* edgefirst_msgs_local_time_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a LocalTime view handle. */
void edgefirst_msgs_local_time_free(edgefirst_msgs_local_time_t* view);

/** @brief Get stamp seconds. */
int32_t edgefirst_msgs_local_time_get_stamp_sec(const edgefirst_msgs_local_time_t* view);

/** @brief Get stamp nanoseconds. */
uint32_t edgefirst_msgs_local_time_get_stamp_nanosec(const edgefirst_msgs_local_time_t* view);

/** @brief Get frame_id (borrowed). */
const char* edgefirst_msgs_local_time_get_frame_id(const edgefirst_msgs_local_time_t* view);

/** @brief Get timezone offset in minutes from UTC. */
int16_t edgefirst_msgs_local_time_get_timezone(const edgefirst_msgs_local_time_t* view);

/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* edgefirst_msgs_local_time_as_cdr(const edgefirst_msgs_local_time_t* view, size_t* out_len);

/* =========================================================================
 * geometry_msgs/PoseWithCovariance  (CdrFixed)
 * Pose(56 B) + float64[36] covariance = 344 bytes on the wire.
 * =========================================================================
 */
int32_t geometry_msgs_pose_with_covariance_encode(
    uint8_t* buf, size_t cap, size_t* written,
    double px, double py, double pz,
    double ox, double oy, double oz, double ow,
    const double* covariance);

int32_t geometry_msgs_pose_with_covariance_decode(
    const uint8_t* data, size_t len,
    double* px, double* py, double* pz,
    double* ox, double* oy, double* oz, double* ow,
    double* covariance_out);

/* =========================================================================
 * geometry_msgs/TwistWithCovariance  (CdrFixed)
 * Twist(48 B) + float64[36] covariance = 336 bytes on the wire.
 * =========================================================================
 */
int32_t geometry_msgs_twist_with_covariance_encode(
    uint8_t* buf, size_t cap, size_t* written,
    double lx, double ly, double lz,
    double ax, double ay, double az,
    const double* covariance);

int32_t geometry_msgs_twist_with_covariance_decode(
    const uint8_t* data, size_t len,
    double* lx, double* ly, double* lz,
    double* ax, double* ay, double* az,
    double* covariance_out);

/* =========================================================================
 * sensor_msgs/MagneticField  (buffer-backed, decode-only)
 * =========================================================================
 */
typedef struct sensor_msgs_magnetic_field_t sensor_msgs_magnetic_field_t;

sensor_msgs_magnetic_field_t* sensor_msgs_magnetic_field_from_cdr(const uint8_t* data, size_t len);
void sensor_msgs_magnetic_field_free(sensor_msgs_magnetic_field_t* view);
int32_t sensor_msgs_magnetic_field_get_stamp_sec(const sensor_msgs_magnetic_field_t* view);
uint32_t sensor_msgs_magnetic_field_get_stamp_nanosec(const sensor_msgs_magnetic_field_t* view);
const char* sensor_msgs_magnetic_field_get_frame_id(const sensor_msgs_magnetic_field_t* view);
void sensor_msgs_magnetic_field_get_magnetic_field(const sensor_msgs_magnetic_field_t* view,
                                           double* x, double* y, double* z);
void sensor_msgs_magnetic_field_get_magnetic_field_covariance(
    const sensor_msgs_magnetic_field_t* view, double* out);
/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* sensor_msgs_magnetic_field_as_cdr(const sensor_msgs_magnetic_field_t* view, size_t* out_len);

/* ----------------------------------------------------------------------------
 * sensor_msgs - MagneticField (builder, 3.2.0+)
 * --------------------------------------------------------------------------*/

/** @brief Opaque builder handle for sensor_msgs_magnetic_field_t messages. */
typedef struct sensor_msgs_magnetic_field_builder_s sensor_msgs_magnetic_field_builder_t;

/**
 * @brief Create a new MagneticField builder with zero-valued defaults.
 * @return Opaque handle, or NULL on allocation failure. Free with
 *         sensor_msgs_magnetic_field_builder_free.
 */
sensor_msgs_magnetic_field_builder_t* sensor_msgs_magnetic_field_builder_new(void);

/** @brief Free a MagneticField builder handle. NULL-safe. */
void sensor_msgs_magnetic_field_builder_free(sensor_msgs_magnetic_field_builder_t* b);

/** @brief Set the stamp field. */
void sensor_msgs_magnetic_field_builder_set_stamp(sensor_msgs_magnetic_field_builder_t* b,
                                          int32_t sec, uint32_t nsec);

/**
 * @brief Set the frame_id field (string is copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle,
 *         NULL `s`, or non-UTF-8 `s`).
 */
int  sensor_msgs_magnetic_field_builder_set_frame_id(
    sensor_msgs_magnetic_field_builder_t* b, const char* s);

/** @brief Set the magnetic_field vector (Tesla, x, y, z). */
void sensor_msgs_magnetic_field_builder_set_magnetic_field(
    sensor_msgs_magnetic_field_builder_t* b, double x, double y, double z);

/** @brief Copy 9 f64 covariance values (row-major 3x3).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  sensor_msgs_magnetic_field_builder_set_magnetic_field_covariance(
    sensor_msgs_magnetic_field_builder_t* b, const double* cov);

/**
 * @brief Allocate a fresh CDR buffer and encode the message.
 * @return 0 on success (out_bytes/out_len written; free via edgefirst_schemas_bytes_free),
 *         -1 on error (errno set: EINVAL for NULL handle, EBADMSG on encoder error).
 */
int  sensor_msgs_magnetic_field_builder_build(sensor_msgs_magnetic_field_builder_t* b,
                                      uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode the message into a caller-owned buffer.
 * @return 0 on success (out_len written), -1 on error (errno: EINVAL for
 *         NULL args, ENOBUFS for buffer too small, EBADMSG for encoding error).
 */
int  sensor_msgs_magnetic_field_builder_encode_into(
    sensor_msgs_magnetic_field_builder_t* b, uint8_t* buf, size_t cap,
    size_t* out_len);

/* =========================================================================
 * sensor_msgs/FluidPressure  (buffer-backed, decode-only)
 * =========================================================================
 */
typedef struct sensor_msgs_fluid_pressure_t sensor_msgs_fluid_pressure_t;

sensor_msgs_fluid_pressure_t* sensor_msgs_fluid_pressure_from_cdr(const uint8_t* data, size_t len);
void sensor_msgs_fluid_pressure_free(sensor_msgs_fluid_pressure_t* view);
int32_t sensor_msgs_fluid_pressure_get_stamp_sec(const sensor_msgs_fluid_pressure_t* view);
uint32_t sensor_msgs_fluid_pressure_get_stamp_nanosec(const sensor_msgs_fluid_pressure_t* view);
const char* sensor_msgs_fluid_pressure_get_frame_id(const sensor_msgs_fluid_pressure_t* view);
double sensor_msgs_fluid_pressure_get_fluid_pressure(const sensor_msgs_fluid_pressure_t* view);
double sensor_msgs_fluid_pressure_get_variance(const sensor_msgs_fluid_pressure_t* view);
const uint8_t* sensor_msgs_fluid_pressure_as_cdr(const sensor_msgs_fluid_pressure_t* view, size_t* out_len);

/* ----------------------------------------------------------------------------
 * sensor_msgs - FluidPressure (builder, 3.2.0+)
 * --------------------------------------------------------------------------*/

/** @brief Opaque builder handle for sensor_msgs_fluid_pressure_t messages. */
typedef struct sensor_msgs_fluid_pressure_builder_s sensor_msgs_fluid_pressure_builder_t;

/**
 * @brief Create a new FluidPressure builder with zero-valued defaults.
 * @return Opaque handle, or NULL on allocation failure. Free with
 *         sensor_msgs_fluid_pressure_builder_free.
 */
sensor_msgs_fluid_pressure_builder_t* sensor_msgs_fluid_pressure_builder_new(void);

/** @brief Free a FluidPressure builder handle. NULL-safe. */
void sensor_msgs_fluid_pressure_builder_free(sensor_msgs_fluid_pressure_builder_t* b);

/** @brief Set the stamp field. */
void sensor_msgs_fluid_pressure_builder_set_stamp(sensor_msgs_fluid_pressure_builder_t* b,
                                          int32_t sec, uint32_t nsec);

/**
 * @brief Set the frame_id field (string is copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle,
 *         NULL `s`, or non-UTF-8 `s`).
 */
int  sensor_msgs_fluid_pressure_builder_set_frame_id(sensor_msgs_fluid_pressure_builder_t* b,
                                             const char* s);

/** @brief Set the fluid_pressure field (Pascals). */
void sensor_msgs_fluid_pressure_builder_set_fluid_pressure(
    sensor_msgs_fluid_pressure_builder_t* b, double v);

/** @brief Set the variance field (0 indicates unknown). */
void sensor_msgs_fluid_pressure_builder_set_variance(sensor_msgs_fluid_pressure_builder_t* b,
                                             double v);

/**
 * @brief Allocate a fresh CDR buffer and encode the message.
 * @return 0 on success (out_bytes/out_len written; free via edgefirst_schemas_bytes_free),
 *         -1 on error (errno set: EINVAL for NULL handle, EBADMSG on encoder error).
 */
int  sensor_msgs_fluid_pressure_builder_build(sensor_msgs_fluid_pressure_builder_t* b,
                                      uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode the message into a caller-owned buffer.
 * @return 0 on success (out_len written), -1 on error (errno: EINVAL for
 *         NULL args, ENOBUFS for buffer too small, EBADMSG for encoding error).
 */
int  sensor_msgs_fluid_pressure_builder_encode_into(sensor_msgs_fluid_pressure_builder_t* b,
                                            uint8_t* buf, size_t cap,
                                            size_t* out_len);

/* =========================================================================
 * sensor_msgs/Temperature  (buffer-backed, decode-only)
 * =========================================================================
 */
typedef struct sensor_msgs_temperature_t sensor_msgs_temperature_t;

sensor_msgs_temperature_t* sensor_msgs_temperature_from_cdr(const uint8_t* data, size_t len);
void sensor_msgs_temperature_free(sensor_msgs_temperature_t* view);
int32_t sensor_msgs_temperature_get_stamp_sec(const sensor_msgs_temperature_t* view);
uint32_t sensor_msgs_temperature_get_stamp_nanosec(const sensor_msgs_temperature_t* view);
const char* sensor_msgs_temperature_get_frame_id(const sensor_msgs_temperature_t* view);
double sensor_msgs_temperature_get_temperature(const sensor_msgs_temperature_t* view);
double sensor_msgs_temperature_get_variance(const sensor_msgs_temperature_t* view);
const uint8_t* sensor_msgs_temperature_as_cdr(const sensor_msgs_temperature_t* view, size_t* out_len);

/* ----------------------------------------------------------------------------
 * sensor_msgs - Temperature (builder, 3.2.0+)
 * --------------------------------------------------------------------------*/

/** @brief Opaque builder handle for sensor_msgs_temperature_t messages. */
typedef struct sensor_msgs_temperature_builder_s sensor_msgs_temperature_builder_t;

/**
 * @brief Create a new Temperature builder with zero-valued defaults.
 * @return Opaque handle, or NULL on allocation failure. Free with
 *         sensor_msgs_temperature_builder_free.
 */
sensor_msgs_temperature_builder_t* sensor_msgs_temperature_builder_new(void);

/** @brief Free a Temperature builder handle. NULL-safe. */
void sensor_msgs_temperature_builder_free(sensor_msgs_temperature_builder_t* b);

/** @brief Set the stamp field. */
void sensor_msgs_temperature_builder_set_stamp(sensor_msgs_temperature_builder_t* b,
                                       int32_t sec, uint32_t nsec);

/**
 * @brief Set the frame_id field (string is copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle,
 *         NULL `s`, or non-UTF-8 `s`).
 */
int  sensor_msgs_temperature_builder_set_frame_id(sensor_msgs_temperature_builder_t* b,
                                          const char* s);

/** @brief Set the temperature field (Celsius). */
void sensor_msgs_temperature_builder_set_temperature(sensor_msgs_temperature_builder_t* b,
                                             double v);

/** @brief Set the variance field (0 indicates unknown). */
void sensor_msgs_temperature_builder_set_variance(sensor_msgs_temperature_builder_t* b,
                                          double v);

/**
 * @brief Allocate a fresh CDR buffer and encode the message.
 * @return 0 on success (out_bytes/out_len written; free via edgefirst_schemas_bytes_free),
 *         -1 on error (errno set: EINVAL for NULL handle, EBADMSG on encoder error).
 */
int  sensor_msgs_temperature_builder_build(sensor_msgs_temperature_builder_t* b,
                                   uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode the message into a caller-owned buffer.
 * @return 0 on success (out_len written), -1 on error (errno: EINVAL for
 *         NULL args, ENOBUFS for buffer too small, EBADMSG for encoding error).
 */
int  sensor_msgs_temperature_builder_encode_into(sensor_msgs_temperature_builder_t* b,
                                         uint8_t* buf, size_t cap,
                                         size_t* out_len);

/* =========================================================================
 * sensor_msgs/BatteryState  (buffer-backed, decode-only)
 * =========================================================================
 */
/** power_supply_status values. */
#define ROS_BATTERY_STATE_POWER_SUPPLY_STATUS_UNKNOWN      0
#define ROS_BATTERY_STATE_POWER_SUPPLY_STATUS_CHARGING     1
#define ROS_BATTERY_STATE_POWER_SUPPLY_STATUS_DISCHARGING  2
#define ROS_BATTERY_STATE_POWER_SUPPLY_STATUS_NOT_CHARGING 3
#define ROS_BATTERY_STATE_POWER_SUPPLY_STATUS_FULL         4

/** power_supply_health values. */
#define ROS_BATTERY_STATE_POWER_SUPPLY_HEALTH_UNKNOWN               0
#define ROS_BATTERY_STATE_POWER_SUPPLY_HEALTH_GOOD                  1
#define ROS_BATTERY_STATE_POWER_SUPPLY_HEALTH_OVERHEAT              2
#define ROS_BATTERY_STATE_POWER_SUPPLY_HEALTH_DEAD                  3
#define ROS_BATTERY_STATE_POWER_SUPPLY_HEALTH_OVERVOLTAGE           4
#define ROS_BATTERY_STATE_POWER_SUPPLY_HEALTH_UNSPEC_FAILURE        5
#define ROS_BATTERY_STATE_POWER_SUPPLY_HEALTH_COLD                  6
#define ROS_BATTERY_STATE_POWER_SUPPLY_HEALTH_WATCHDOG_TIMER_EXPIRE 7
#define ROS_BATTERY_STATE_POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE   8

/** power_supply_technology values. */
#define ROS_BATTERY_STATE_POWER_SUPPLY_TECHNOLOGY_UNKNOWN 0
#define ROS_BATTERY_STATE_POWER_SUPPLY_TECHNOLOGY_NIMH    1
#define ROS_BATTERY_STATE_POWER_SUPPLY_TECHNOLOGY_LION    2
#define ROS_BATTERY_STATE_POWER_SUPPLY_TECHNOLOGY_LIPO    3
#define ROS_BATTERY_STATE_POWER_SUPPLY_TECHNOLOGY_LIFE    4
#define ROS_BATTERY_STATE_POWER_SUPPLY_TECHNOLOGY_NICD    5
#define ROS_BATTERY_STATE_POWER_SUPPLY_TECHNOLOGY_LIMN    6

typedef struct sensor_msgs_battery_state_t sensor_msgs_battery_state_t;

sensor_msgs_battery_state_t* sensor_msgs_battery_state_from_cdr(const uint8_t* data, size_t len);
void sensor_msgs_battery_state_free(sensor_msgs_battery_state_t* view);
int32_t sensor_msgs_battery_state_get_stamp_sec(const sensor_msgs_battery_state_t* view);
uint32_t sensor_msgs_battery_state_get_stamp_nanosec(const sensor_msgs_battery_state_t* view);
const char* sensor_msgs_battery_state_get_frame_id(const sensor_msgs_battery_state_t* view);
float sensor_msgs_battery_state_get_voltage(const sensor_msgs_battery_state_t* view);
float sensor_msgs_battery_state_get_temperature(const sensor_msgs_battery_state_t* view);
float sensor_msgs_battery_state_get_current(const sensor_msgs_battery_state_t* view);
float sensor_msgs_battery_state_get_charge(const sensor_msgs_battery_state_t* view);
float sensor_msgs_battery_state_get_capacity(const sensor_msgs_battery_state_t* view);
float sensor_msgs_battery_state_get_design_capacity(const sensor_msgs_battery_state_t* view);
float sensor_msgs_battery_state_get_percentage(const sensor_msgs_battery_state_t* view);
uint8_t sensor_msgs_battery_state_get_power_supply_status(const sensor_msgs_battery_state_t* view);
uint8_t sensor_msgs_battery_state_get_power_supply_health(const sensor_msgs_battery_state_t* view);
uint8_t sensor_msgs_battery_state_get_power_supply_technology(const sensor_msgs_battery_state_t* view);
bool sensor_msgs_battery_state_get_present(const sensor_msgs_battery_state_t* view);
uint32_t sensor_msgs_battery_state_get_cell_voltage_len(const sensor_msgs_battery_state_t* view);
/** Copy up to `cap` cell voltages into `out`; returns total element count. */
uint32_t sensor_msgs_battery_state_get_cell_voltage(const sensor_msgs_battery_state_t* view,
                                            float* out, size_t cap);
uint32_t sensor_msgs_battery_state_get_cell_temperature_len(const sensor_msgs_battery_state_t* view);
uint32_t sensor_msgs_battery_state_get_cell_temperature(const sensor_msgs_battery_state_t* view,
                                                float* out, size_t cap);
const char* sensor_msgs_battery_state_get_location(const sensor_msgs_battery_state_t* view);
const char* sensor_msgs_battery_state_get_serial_number(const sensor_msgs_battery_state_t* view);
const uint8_t* sensor_msgs_battery_state_as_cdr(const sensor_msgs_battery_state_t* view, size_t* out_len);

/* ----------------------------------------------------------------------------
 * sensor_msgs - BatteryState (builder, 3.2.0+)
 * --------------------------------------------------------------------------*/

/** @brief Opaque builder handle for sensor_msgs_battery_state_t messages. */
typedef struct sensor_msgs_battery_state_builder_s sensor_msgs_battery_state_builder_t;

/**
 * @brief Create a new BatteryState builder with zero-valued defaults.
 * @return Opaque handle, or NULL on allocation failure. Free with
 *         sensor_msgs_battery_state_builder_free.
 */
sensor_msgs_battery_state_builder_t* sensor_msgs_battery_state_builder_new(void);

/** @brief Free a BatteryState builder handle. NULL-safe. */
void sensor_msgs_battery_state_builder_free(sensor_msgs_battery_state_builder_t* b);

/** @brief Set the stamp field. */
void sensor_msgs_battery_state_builder_set_stamp(sensor_msgs_battery_state_builder_t* b,
                                         int32_t sec, uint32_t nsec);

/**
 * @brief Set the frame_id field (string is copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle,
 *         NULL `s`, or non-UTF-8 `s`).
 */
int  sensor_msgs_battery_state_builder_set_frame_id(
    sensor_msgs_battery_state_builder_t* b, const char* s);

/** @brief Set the pack voltage (volts). */
void sensor_msgs_battery_state_builder_set_voltage(sensor_msgs_battery_state_builder_t* b, float v);
/** @brief Set the pack temperature (Celsius). */
void sensor_msgs_battery_state_builder_set_temperature(sensor_msgs_battery_state_builder_t* b, float v);
/** @brief Set the instantaneous current (amps; negative = discharging). */
void sensor_msgs_battery_state_builder_set_current(sensor_msgs_battery_state_builder_t* b, float v);
/** @brief Set the current charge (amp-hours). */
void sensor_msgs_battery_state_builder_set_charge(sensor_msgs_battery_state_builder_t* b, float v);
/** @brief Set the pack capacity (amp-hours). */
void sensor_msgs_battery_state_builder_set_capacity(sensor_msgs_battery_state_builder_t* b, float v);
/** @brief Set the design capacity (amp-hours). */
void sensor_msgs_battery_state_builder_set_design_capacity(sensor_msgs_battery_state_builder_t* b, float v);
/** @brief Set the charge percentage (0.0 to 1.0). */
void sensor_msgs_battery_state_builder_set_percentage(sensor_msgs_battery_state_builder_t* b, float v);
/** @brief Set the power_supply_status enum (see ROS_BATTERY_STATE_POWER_SUPPLY_STATUS_*). */
void sensor_msgs_battery_state_builder_set_power_supply_status(
    sensor_msgs_battery_state_builder_t* b, uint8_t v);
/** @brief Set the power_supply_health enum (see ROS_BATTERY_STATE_POWER_SUPPLY_HEALTH_*). */
void sensor_msgs_battery_state_builder_set_power_supply_health(
    sensor_msgs_battery_state_builder_t* b, uint8_t v);
/** @brief Set the power_supply_technology enum (see ROS_BATTERY_STATE_POWER_SUPPLY_TECHNOLOGY_*). */
void sensor_msgs_battery_state_builder_set_power_supply_technology(
    sensor_msgs_battery_state_builder_t* b, uint8_t v);
/** @brief Set the present flag. */
void sensor_msgs_battery_state_builder_set_present(
    sensor_msgs_battery_state_builder_t* b, bool v);

/**
 * @brief Set the cell_voltage array (BORROWED `float[len]` — must remain
 *        valid until the next setter on this slot, build, encode_into, or free).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  sensor_msgs_battery_state_builder_set_cell_voltage(
    sensor_msgs_battery_state_builder_t* b, const float* data, size_t len);

/**
 * @brief Set the cell_temperature array (BORROWED `float[len]` — must remain
 *        valid until the next setter on this slot, build, encode_into, or free).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  sensor_msgs_battery_state_builder_set_cell_temperature(
    sensor_msgs_battery_state_builder_t* b, const float* data, size_t len);

/**
 * @brief Set the location field (string is copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle,
 *         NULL `s`, or non-UTF-8 `s`).
 */
int  sensor_msgs_battery_state_builder_set_location(
    sensor_msgs_battery_state_builder_t* b, const char* s);

/**
 * @brief Set the serial_number field (string is copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle,
 *         NULL `s`, or non-UTF-8 `s`).
 */
int  sensor_msgs_battery_state_builder_set_serial_number(
    sensor_msgs_battery_state_builder_t* b, const char* s);

/**
 * @brief Allocate a fresh CDR buffer and encode the message.
 * @return 0 on success (out_bytes/out_len written; free via edgefirst_schemas_bytes_free),
 *         -1 on error (errno set: EINVAL for NULL handle, EBADMSG on encoder error).
 */
int  sensor_msgs_battery_state_builder_build(sensor_msgs_battery_state_builder_t* b,
                                     uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode the message into a caller-owned buffer.
 * @return 0 on success (out_len written), -1 on error (errno: EINVAL for
 *         NULL args, ENOBUFS for buffer too small, EBADMSG for encoding error).
 */
int  sensor_msgs_battery_state_builder_encode_into(
    sensor_msgs_battery_state_builder_t* b, uint8_t* buf, size_t cap,
    size_t* out_len);

/* =========================================================================
 * sensor_msgs/RelativeHumidity  (buffer-backed)
 * =========================================================================
 */

/** @brief Opaque view handle for RelativeHumidity messages. */
typedef struct sensor_msgs_relative_humidity_t sensor_msgs_relative_humidity_t;

/** @brief Parse CDR bytes into a RelativeHumidity view handle.
 *
 *  Returns NULL on error (errno: EINVAL for NULL data, EBADMSG for invalid CDR).
 *  The caller must keep the CDR buffer alive for the lifetime of the handle.
 */
sensor_msgs_relative_humidity_t* sensor_msgs_relative_humidity_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a RelativeHumidity view handle. */
void sensor_msgs_relative_humidity_free(sensor_msgs_relative_humidity_t* view);

int32_t     sensor_msgs_relative_humidity_get_stamp_sec(const sensor_msgs_relative_humidity_t* view);
uint32_t    sensor_msgs_relative_humidity_get_stamp_nanosec(const sensor_msgs_relative_humidity_t* view);
const char* sensor_msgs_relative_humidity_get_frame_id(const sensor_msgs_relative_humidity_t* view);
double      sensor_msgs_relative_humidity_get_relative_humidity(const sensor_msgs_relative_humidity_t* view);
double      sensor_msgs_relative_humidity_get_variance(const sensor_msgs_relative_humidity_t* view);

/** @brief Borrow the raw CDR bytes of the RelativeHumidity message. */
const uint8_t* sensor_msgs_relative_humidity_as_cdr(const sensor_msgs_relative_humidity_t* view, size_t* out_len);

/** @brief Opaque builder handle for sensor_msgs_relative_humidity_t messages. */
typedef struct sensor_msgs_relative_humidity_builder_s sensor_msgs_relative_humidity_builder_t;

/**
 * @brief Allocate a new RelativeHumidity builder with zero-valued defaults.
 *
 *  Must be freed with sensor_msgs_relative_humidity_builder_free.
 */
sensor_msgs_relative_humidity_builder_t* sensor_msgs_relative_humidity_builder_new(void);

/** @brief Free a RelativeHumidity builder. */
void sensor_msgs_relative_humidity_builder_free(sensor_msgs_relative_humidity_builder_t* b);

/** @brief Set the header stamp (sec, nanosec). */
void sensor_msgs_relative_humidity_builder_set_stamp(sensor_msgs_relative_humidity_builder_t* b,
                                              int32_t sec, uint32_t nanosec);

/**
 * @brief Set the frame_id string.
 *
 *  Returns 0 on success, -1 on error (errno: EINVAL for NULL builder or bad UTF-8).
 */
int  sensor_msgs_relative_humidity_builder_set_frame_id(sensor_msgs_relative_humidity_builder_t* b,
                                                 const char* s);

/** @brief Set the relative_humidity field (dimensionless ratio 0..1). */
void sensor_msgs_relative_humidity_builder_set_relative_humidity(sensor_msgs_relative_humidity_builder_t* b,
                                                          double v);

/** @brief Set the variance field. */
void sensor_msgs_relative_humidity_builder_set_variance(sensor_msgs_relative_humidity_builder_t* b, double v);

/**
 * @brief Build a RelativeHumidity CDR message into a heap allocation.
 *
 *  Returns 0 on success, -1 on error.
 *  Call edgefirst_schemas_bytes_free(*out_bytes) to release.
 */
int  sensor_msgs_relative_humidity_builder_build(sensor_msgs_relative_humidity_builder_t* b,
                                          uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode a RelativeHumidity CDR message into a caller-supplied buffer.
 *
 *  Returns 0 on success, -1 on error (errno: EINVAL for NULL args,
 *  ENOBUFS for buffer too small, EBADMSG for encoding error).
 */
int  sensor_msgs_relative_humidity_builder_encode_into(sensor_msgs_relative_humidity_builder_t* b,
                                                uint8_t* buf, size_t cap,
                                                size_t* out_len);

/* =========================================================================
 * sensor_msgs/TimeReference  (buffer-backed)
 * =========================================================================
 */

/** @brief Opaque view handle for TimeReference messages. */
typedef struct sensor_msgs_time_reference_t sensor_msgs_time_reference_t;

/** @brief Parse CDR bytes into a TimeReference view handle.
 *
 *  Returns NULL on error (errno: EINVAL for NULL data, EBADMSG for invalid CDR).
 *  The caller must keep the CDR buffer alive for the lifetime of the handle.
 */
sensor_msgs_time_reference_t* sensor_msgs_time_reference_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a TimeReference view handle. */
void sensor_msgs_time_reference_free(sensor_msgs_time_reference_t* view);

int32_t         sensor_msgs_time_reference_get_stamp_sec(const sensor_msgs_time_reference_t* view);
uint32_t        sensor_msgs_time_reference_get_stamp_nanosec(const sensor_msgs_time_reference_t* view);
const char*     sensor_msgs_time_reference_get_frame_id(const sensor_msgs_time_reference_t* view);
int32_t         sensor_msgs_time_reference_get_time_ref_sec(const sensor_msgs_time_reference_t* view);
uint32_t        sensor_msgs_time_reference_get_time_ref_nanosec(const sensor_msgs_time_reference_t* view);
const char*     sensor_msgs_time_reference_get_source(const sensor_msgs_time_reference_t* view);

/** @brief Borrow the raw CDR bytes of the TimeReference message. */
const uint8_t*  sensor_msgs_time_reference_as_cdr(const sensor_msgs_time_reference_t* view, size_t* out_len);

/** @brief Opaque builder handle for sensor_msgs_time_reference_t messages. */
typedef struct sensor_msgs_time_reference_builder_s sensor_msgs_time_reference_builder_t;

/**
 * @brief Allocate a new TimeReference builder with zero-valued defaults.
 *
 *  Must be freed with sensor_msgs_time_reference_builder_free.
 */
sensor_msgs_time_reference_builder_t* sensor_msgs_time_reference_builder_new(void);

/** @brief Free a TimeReference builder. */
void sensor_msgs_time_reference_builder_free(sensor_msgs_time_reference_builder_t* b);

/** @brief Set the header stamp (sec, nanosec). */
void sensor_msgs_time_reference_builder_set_stamp(sensor_msgs_time_reference_builder_t* b,
                                          int32_t sec, uint32_t nanosec);

/**
 * @brief Set the frame_id string.
 *
 *  Returns 0 on success, -1 on error (errno: EINVAL for NULL builder or bad UTF-8).
 */
int  sensor_msgs_time_reference_builder_set_frame_id(sensor_msgs_time_reference_builder_t* b,
                                             const char* s);

/** @brief Set the time_ref field (the referenced time as sec, nanosec). */
void sensor_msgs_time_reference_builder_set_time_ref(sensor_msgs_time_reference_builder_t* b,
                                             int32_t sec, uint32_t nanosec);

/**
 * @brief Set the source string (the time source description).
 *
 *  Returns 0 on success, -1 on error (errno: EINVAL for NULL builder or bad UTF-8).
 */
int  sensor_msgs_time_reference_builder_set_source(sensor_msgs_time_reference_builder_t* b,
                                           const char* s);

/**
 * @brief Build a TimeReference CDR message into a heap allocation.
 *
 *  Returns 0 on success, -1 on error.
 *  Call edgefirst_schemas_bytes_free(*out_bytes) to release.
 */
int  sensor_msgs_time_reference_builder_build(sensor_msgs_time_reference_builder_t* b,
                                      uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode a TimeReference CDR message into a caller-supplied buffer.
 *
 *  Returns 0 on success, -1 on error (errno: EINVAL for NULL args,
 *  ENOBUFS for buffer too small, EBADMSG for encoding error).
 */
int  sensor_msgs_time_reference_builder_encode_into(sensor_msgs_time_reference_builder_t* b,
                                            uint8_t* buf, size_t cap,
                                            size_t* out_len);

/* =========================================================================
 * nav_msgs/Odometry  (buffer-backed)
 * =========================================================================
 */
typedef struct nav_msgs_odometry_t nav_msgs_odometry_t;

nav_msgs_odometry_t* nav_msgs_odometry_from_cdr(const uint8_t* data, size_t len);
void nav_msgs_odometry_free(nav_msgs_odometry_t* view);
int32_t nav_msgs_odometry_get_stamp_sec(const nav_msgs_odometry_t* view);
uint32_t nav_msgs_odometry_get_stamp_nanosec(const nav_msgs_odometry_t* view);
const char* nav_msgs_odometry_get_frame_id(const nav_msgs_odometry_t* view);
const char* nav_msgs_odometry_get_child_frame_id(const nav_msgs_odometry_t* view);
void nav_msgs_odometry_get_pose(const nav_msgs_odometry_t* view,
                           double* px, double* py, double* pz,
                           double* ox, double* oy, double* oz, double* ow);
void nav_msgs_odometry_get_pose_covariance(const nav_msgs_odometry_t* view, double* out);
void nav_msgs_odometry_get_twist(const nav_msgs_odometry_t* view,
                            double* lx, double* ly, double* lz,
                            double* ax, double* ay, double* az);
void nav_msgs_odometry_get_twist_covariance(const nav_msgs_odometry_t* view, double* out);
const uint8_t* nav_msgs_odometry_as_cdr(const nav_msgs_odometry_t* view, size_t* out_len);
/** @brief Opaque builder handle for nav_msgs_odometry_t messages. */
typedef struct nav_msgs_odometry_builder_s nav_msgs_odometry_builder_t;
nav_msgs_odometry_builder_t* nav_msgs_odometry_builder_new(void);
void nav_msgs_odometry_builder_free(nav_msgs_odometry_builder_t* b);
void nav_msgs_odometry_builder_set_stamp(nav_msgs_odometry_builder_t* b, int32_t sec, uint32_t nanosec);
int  nav_msgs_odometry_builder_set_frame_id(nav_msgs_odometry_builder_t* b, const char* s);
int  nav_msgs_odometry_builder_set_child_frame_id(nav_msgs_odometry_builder_t* b, const char* s);
void nav_msgs_odometry_builder_set_pose(nav_msgs_odometry_builder_t* b,
                                   double px, double py, double pz,
                                   double ox, double oy, double oz, double ow);
int  nav_msgs_odometry_builder_set_pose_covariance(nav_msgs_odometry_builder_t* b, const double* cov);
void nav_msgs_odometry_builder_set_twist(nav_msgs_odometry_builder_t* b,
                                    double lx, double ly, double lz,
                                    double ax, double ay, double az);
int  nav_msgs_odometry_builder_set_twist_covariance(nav_msgs_odometry_builder_t* b, const double* cov);
int  nav_msgs_odometry_builder_build(nav_msgs_odometry_builder_t* b, uint8_t** out_bytes, size_t* out_len);
int  nav_msgs_odometry_builder_encode_into(nav_msgs_odometry_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);


/* =========================================================================
 * nav_msgs/MapMetaData  (CdrFixed — encode/decode)
 * =========================================================================
 */

/**
 * @brief Encode a MapMetaData into a caller-supplied buffer.
 *
 * Pass buf=NULL to query the required size via written.
 * Returns 0 on success, -1 on error (errno: EINVAL for NULL written,
 * ENOBUFS for buffer too small, EBADMSG for encoding error).
 */
int  nav_msgs_map_meta_data_encode(
    uint8_t* buf, size_t cap, size_t* written,
    int32_t  map_load_time_sec, uint32_t map_load_time_nanosec,
    float    resolution, uint32_t width, uint32_t height,
    double   origin_px, double origin_py, double origin_pz,
    double   origin_ox, double origin_oy, double origin_oz, double origin_ow);

/**
 * @brief Decode a MapMetaData from a CDR-encoded buffer.
 *
 * All output pointers may be NULL to discard the corresponding field.
 * Returns 0 on success, -1 on error (errno: EINVAL for NULL data,
 * EBADMSG for invalid CDR).
 */
int  nav_msgs_map_meta_data_decode(
    const uint8_t* data, size_t len,
    int32_t*  map_load_time_sec, uint32_t* map_load_time_nanosec,
    float*    resolution, uint32_t* width, uint32_t* height,
    double*   origin_px, double* origin_py, double* origin_pz,
    double*   origin_ox, double* origin_oy, double* origin_oz, double* origin_ow);

/* =========================================================================
 * nav_msgs/GridCells  (buffer-backed)
 * =========================================================================
 */

/** @brief Opaque view handle for GridCells messages. */
typedef struct nav_msgs_grid_cells_t nav_msgs_grid_cells_t;

/** @brief Parse CDR bytes into a GridCells view handle.
 *
 *  Returns NULL on error (errno: EINVAL for NULL data, EBADMSG for invalid CDR).
 *  The caller must keep the CDR buffer alive for the lifetime of the handle.
 */
nav_msgs_grid_cells_t* nav_msgs_grid_cells_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a GridCells view handle. */
void nav_msgs_grid_cells_free(nav_msgs_grid_cells_t* view);

int32_t         nav_msgs_grid_cells_get_stamp_sec(const nav_msgs_grid_cells_t* view);
uint32_t        nav_msgs_grid_cells_get_stamp_nanosec(const nav_msgs_grid_cells_t* view);
const char*     nav_msgs_grid_cells_get_frame_id(const nav_msgs_grid_cells_t* view);
float           nav_msgs_grid_cells_get_cell_width(const nav_msgs_grid_cells_t* view);
float           nav_msgs_grid_cells_get_cell_height(const nav_msgs_grid_cells_t* view);

/** @brief Get the number of cells in the sequence. */
size_t          nav_msgs_grid_cells_get_len(const nav_msgs_grid_cells_t* view);

/**
 * @brief Get a cell centre point by index.
 *
 * Returns 0 on success, -1 if index out of range (errno: EINVAL).
 * Output pointers may be NULL to discard the corresponding component.
 */
int             nav_msgs_grid_cells_get_cell(const nav_msgs_grid_cells_t* view,
                                        size_t index,
                                        double* x, double* y, double* z);

/** @brief Borrow the raw CDR bytes of the GridCells message. */
const uint8_t*  nav_msgs_grid_cells_as_cdr(const nav_msgs_grid_cells_t* view, size_t* out_len);

/** @brief Opaque builder handle for nav_msgs_grid_cells_t messages. */
typedef struct nav_msgs_grid_cells_builder_s nav_msgs_grid_cells_builder_t;

/**
 * @brief Allocate a new GridCells builder with zero-valued defaults.
 *
 *  Must be freed with nav_msgs_grid_cells_builder_free.
 */
nav_msgs_grid_cells_builder_t* nav_msgs_grid_cells_builder_new(void);

/** @brief Free a GridCells builder. */
void nav_msgs_grid_cells_builder_free(nav_msgs_grid_cells_builder_t* b);

/** @brief Set the header stamp (sec, nanosec). */
void nav_msgs_grid_cells_builder_set_stamp(nav_msgs_grid_cells_builder_t* b,
                                      int32_t sec, uint32_t nanosec);

/**
 * @brief Set the frame_id string.
 *
 *  Returns 0 on success, -1 on error (errno: EINVAL for NULL builder or bad UTF-8).
 */
int  nav_msgs_grid_cells_builder_set_frame_id(nav_msgs_grid_cells_builder_t* b, const char* s);

/** @brief Set the cell_width field (metres). */
void nav_msgs_grid_cells_builder_set_cell_width(nav_msgs_grid_cells_builder_t* b, float v);

/** @brief Set the cell_height field (metres). */
void nav_msgs_grid_cells_builder_set_cell_height(nav_msgs_grid_cells_builder_t* b, float v);

/**
 * @brief Set the cell centre points.
 *
 *  @p xyz points at @p count * 3 contiguous doubles (x, y, z per cell). The
 *  pointer is borrowed and must stay valid until build/encode_into. Passing
 *  NULL with count == 0 clears the cells; NULL with count > 0 returns -1
 *  (errno: EINVAL). Returns 0 on success.
 */
int  nav_msgs_grid_cells_builder_set_cells(nav_msgs_grid_cells_builder_t* b,
                                      const double* xyz, size_t count);

/**
 * @brief Build a GridCells CDR message into a heap allocation.
 *
 *  Returns 0 on success, -1 on error.
 *  Call edgefirst_schemas_bytes_free(*out_bytes) to release.
 */
int  nav_msgs_grid_cells_builder_build(nav_msgs_grid_cells_builder_t* b,
                                  uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode a GridCells CDR message into a caller-supplied buffer.
 *
 *  Returns 0 on success, -1 on error (errno: EINVAL for NULL args,
 *  ENOBUFS for buffer too small, EBADMSG for encoding error).
 */
int  nav_msgs_grid_cells_builder_encode_into(nav_msgs_grid_cells_builder_t* b,
                                        uint8_t* buf, size_t cap, size_t* out_len);

/* =========================================================================
 * nav_msgs/OccupancyGrid  (buffer-backed)
 * =========================================================================
 */

/** @brief Opaque view handle for OccupancyGrid messages. */
typedef struct nav_msgs_occupancy_grid_t nav_msgs_occupancy_grid_t;

/** @brief Parse CDR bytes into an OccupancyGrid view handle.
 *
 *  Returns NULL on error (errno: EINVAL for NULL data, EBADMSG for invalid CDR).
 *  The caller must keep the CDR buffer alive for the lifetime of the handle.
 */
nav_msgs_occupancy_grid_t* nav_msgs_occupancy_grid_from_cdr(const uint8_t* data, size_t len);

/** @brief Free an OccupancyGrid view handle. */
void nav_msgs_occupancy_grid_free(nav_msgs_occupancy_grid_t* view);

int32_t         nav_msgs_occupancy_grid_get_stamp_sec(const nav_msgs_occupancy_grid_t* view);
uint32_t        nav_msgs_occupancy_grid_get_stamp_nanosec(const nav_msgs_occupancy_grid_t* view);
const char*     nav_msgs_occupancy_grid_get_frame_id(const nav_msgs_occupancy_grid_t* view);

/**
 * @brief Get map metadata info fields (resolution, width, height, origin).
 *
 * Any of the output pointers may be NULL to discard that field.
 */
void nav_msgs_occupancy_grid_get_info(
    const nav_msgs_occupancy_grid_t* view,
    int32_t*  map_load_time_sec, uint32_t* map_load_time_nanosec,
    float*    resolution, uint32_t* width, uint32_t* height,
    double*   origin_px, double* origin_py, double* origin_pz,
    double*   origin_ox, double* origin_oy, double* origin_oz, double* origin_ow);

/** @brief Get the number of data cells in the occupancy grid. */
size_t          nav_msgs_occupancy_grid_get_data_len(const nav_msgs_occupancy_grid_t* view);

/**
 * @brief Get a zero-copy pointer to the occupancy data (one int8_t per cell).
 *
 * The pointer is valid while the view handle lives.
 * Returns NULL if view is NULL.
 */
const int8_t*   nav_msgs_occupancy_grid_get_data(const nav_msgs_occupancy_grid_t* view);

/** @brief Borrow the raw CDR bytes of the OccupancyGrid message. */
const uint8_t*  nav_msgs_occupancy_grid_as_cdr(const nav_msgs_occupancy_grid_t* view, size_t* out_len);

/** @brief Opaque builder handle for nav_msgs_occupancy_grid_t messages. */
typedef struct nav_msgs_occupancy_grid_builder_s nav_msgs_occupancy_grid_builder_t;

/**
 * @brief Allocate a new OccupancyGrid builder with zero-valued defaults.
 *
 *  Must be freed with nav_msgs_occupancy_grid_builder_free.
 */
nav_msgs_occupancy_grid_builder_t* nav_msgs_occupancy_grid_builder_new(void);

/** @brief Free an OccupancyGrid builder. */
void nav_msgs_occupancy_grid_builder_free(nav_msgs_occupancy_grid_builder_t* b);

/** @brief Set the header stamp (sec, nanosec). */
void nav_msgs_occupancy_grid_builder_set_stamp(nav_msgs_occupancy_grid_builder_t* b,
                                          int32_t sec, uint32_t nanosec);

/**
 * @brief Set the frame_id string.
 *
 *  Returns 0 on success, -1 on error (errno: EINVAL for NULL builder or bad UTF-8).
 */
int  nav_msgs_occupancy_grid_builder_set_frame_id(nav_msgs_occupancy_grid_builder_t* b, const char* s);

/**
 * @brief Set the MapMetaData info block.
 *
 *  Field list mirrors nav_msgs_map_meta_data_encode: map_load_time (sec, nanosec),
 *  resolution, width, height, and the origin pose (position x/y/z + orientation
 *  x/y/z/w).
 */
void nav_msgs_occupancy_grid_builder_set_info(
    nav_msgs_occupancy_grid_builder_t* b,
    int32_t  map_load_time_sec, uint32_t map_load_time_nanosec,
    float    resolution, uint32_t width, uint32_t height,
    double   origin_px, double origin_py, double origin_pz,
    double   origin_ox, double origin_oy, double origin_oz, double origin_ow);

/**
 * @brief Set the occupancy data (one int8_t per cell).
 *
 *  @p data is borrowed and must stay valid until build/encode_into. Passing
 *  NULL with len == 0 clears the data; NULL with len > 0 returns -1
 *  (errno: EINVAL). Returns 0 on success.
 */
int  nav_msgs_occupancy_grid_builder_set_data(nav_msgs_occupancy_grid_builder_t* b,
                                         const int8_t* data, size_t len);

/**
 * @brief Build an OccupancyGrid CDR message into a heap allocation.
 *
 *  Returns 0 on success, -1 on error.
 *  Call edgefirst_schemas_bytes_free(*out_bytes) to release.
 */
int  nav_msgs_occupancy_grid_builder_build(nav_msgs_occupancy_grid_builder_t* b,
                                      uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode an OccupancyGrid CDR message into a caller-supplied buffer.
 *
 *  Returns 0 on success, -1 on error (errno: EINVAL for NULL args,
 *  ENOBUFS for buffer too small, EBADMSG for encoding error).
 */
int  nav_msgs_occupancy_grid_builder_encode_into(nav_msgs_occupancy_grid_builder_t* b,
                                            uint8_t* buf, size_t cap, size_t* out_len);

/* =========================================================================
 * nav_msgs/Path  (buffer-backed)
 * =========================================================================
 */

/** @brief Opaque view handle for Path messages. */
typedef struct nav_msgs_path_t nav_msgs_path_t;

/** @brief Parse CDR bytes into a Path view handle.
 *
 *  Returns NULL on error (errno: EINVAL for NULL data, EBADMSG for invalid CDR).
 *  The caller must keep the CDR buffer alive for the lifetime of the handle.
 */
nav_msgs_path_t* nav_msgs_path_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a Path view handle. */
void nav_msgs_path_free(nav_msgs_path_t* view);

int32_t         nav_msgs_path_get_stamp_sec(const nav_msgs_path_t* view);
uint32_t        nav_msgs_path_get_stamp_nanosec(const nav_msgs_path_t* view);
const char*     nav_msgs_path_get_frame_id(const nav_msgs_path_t* view);

/** @brief Get the number of poses in the path. */
size_t          nav_msgs_path_get_len(const nav_msgs_path_t* view);

/**
 * @brief Get a PoseStamped by index.
 *
 * Returns 0 on success, -1 if out of range (errno: EINVAL).
 * Output pointers may be NULL to discard the corresponding field.
 * When @p pose_frame_id is non-NULL, *pose_frame_id is set to the
 * per-element PoseStamped frame_id (zero-copy, valid for the view lifetime).
 *
 * Note: the PoseStamped sequence is variable-length, so each call scans from
 * the start to @p index — this is O(n) per call. Calling it across 0..len is
 * therefore O(n^2); for bulk traversal use the nav_msgs_path_iter_* cursor below
 * (a single O(n) pass).
 */
int             nav_msgs_path_get_pose(const nav_msgs_path_t* view,
                                  size_t index,
                                  int32_t*  stamp_sec, uint32_t* stamp_nanosec,
                                  const char** pose_frame_id,
                                  double* px, double* py, double* pz,
                                  double* ox, double* oy, double* oz, double* ow);

/** @brief Borrow the raw CDR bytes of the Path message. */
const uint8_t*  nav_msgs_path_as_cdr(const nav_msgs_path_t* view, size_t* out_len);

/** @brief Opaque forward cursor over a Path's PoseStamped sequence. */
typedef struct nav_msgs_path_iter_t nav_msgs_path_iter_t;

/** @brief Create a forward cursor over a Path's poses for O(n) bulk traversal.
 *
 *  Returns a heap-allocated iterator handle, or NULL (errno EINVAL) if
 *  @p view is NULL. Walking the whole path with nav_msgs_path_iter_next is a
 *  single O(n) pass, unlike nav_msgs_path_get_pose which is O(n) per call.
 *
 *  Lifetime: the iterator borrows the same CDR buffer as @p view and must not
 *  outlive it (nor the buffer it was parsed from). Free with nav_msgs_path_iter_free.
 */
nav_msgs_path_iter_t* nav_msgs_path_iter_new(const nav_msgs_path_t* view);

/** @brief Advance the cursor and yield the next pose.
 *
 *  Returns 1 and fills any non-NULL out-params for the next pose, or 0 when
 *  the sequence is exhausted. A NULL @p it also returns 0 and sets errno
 *  EINVAL. @p out_frame_id borrows the per-element frame_id from the CDR
 *  buffer (NUL-terminated in place), valid while the buffer lives. The
 *  out-param shape matches the pose fields of nav_msgs_path_get_pose.
 */
int nav_msgs_path_iter_next(nav_msgs_path_iter_t* it,
                       int32_t* out_sec, uint32_t* out_nanosec,
                       const char** out_frame_id,
                       double* out_px, double* out_py, double* out_pz,
                       double* out_ox, double* out_oy, double* out_oz, double* out_ow);

/** @brief Free a Path pose cursor created by nav_msgs_path_iter_new. NULL-safe. */
void nav_msgs_path_iter_free(nav_msgs_path_iter_t* it);

/** @brief Opaque builder handle for nav_msgs_path_t messages. */
typedef struct nav_msgs_path_builder_s nav_msgs_path_builder_t;

/**
 * @brief Allocate a new Path builder with zero-valued defaults and no poses.
 *
 *  Must be freed with nav_msgs_path_builder_free.
 */
nav_msgs_path_builder_t* nav_msgs_path_builder_new(void);

/** @brief Free a Path builder. */
void nav_msgs_path_builder_free(nav_msgs_path_builder_t* b);

/** @brief Set the header stamp (sec, nanosec). */
void nav_msgs_path_builder_set_stamp(nav_msgs_path_builder_t* b, int32_t sec, uint32_t nanosec);

/**
 * @brief Set the header frame_id string.
 *
 *  Returns 0 on success, -1 on error (errno: EINVAL for NULL builder or bad UTF-8).
 */
int  nav_msgs_path_builder_set_frame_id(nav_msgs_path_builder_t* b, const char* s);

/**
 * @brief Append one PoseStamped to the path.
 *
 *  @p frame_id is copied into the builder (the caller's pointer need not
 *  outlive this call). The pose is given as a position (px, py, pz) and an
 *  orientation quaternion (ox, oy, oz, ow). Returns 0 on success, or -1
 *  (errno: EINVAL) if @p b is NULL or @p frame_id is NULL / not valid UTF-8.
 */
int  nav_msgs_path_builder_add_pose(nav_msgs_path_builder_t* b,
                               int32_t sec, uint32_t nanosec, const char* frame_id,
                               double px, double py, double pz,
                               double ox, double oy, double oz, double ow);

/**
 * @brief Build a Path CDR message into a heap allocation.
 *
 *  Returns 0 on success, -1 on error.
 *  Call edgefirst_schemas_bytes_free(*out_bytes) to release.
 */
int  nav_msgs_path_builder_build(nav_msgs_path_builder_t* b, uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode a Path CDR message into a caller-supplied buffer.
 *
 *  Returns 0 on success, -1 on error (errno: EINVAL for NULL args,
 *  ENOBUFS for buffer too small, EBADMSG for encoding error).
 */
int  nav_msgs_path_builder_encode_into(nav_msgs_path_builder_t* b,
                                  uint8_t* buf, size_t cap, size_t* out_len);

/* =========================================================================
 * edgefirst_msgs/Vibration  (buffer-backed, decode-only)
 * =========================================================================
 */
/** measurement_type values. */
#define ROS_VIBRATION_MEASUREMENT_UNKNOWN      0
#define ROS_VIBRATION_MEASUREMENT_RMS          1
#define ROS_VIBRATION_MEASUREMENT_PEAK         2
#define ROS_VIBRATION_MEASUREMENT_PEAK_TO_PEAK 3

/** unit values. */
#define ROS_VIBRATION_UNIT_UNKNOWN           0
#define ROS_VIBRATION_UNIT_ACCEL_M_PER_S2    1
#define ROS_VIBRATION_UNIT_ACCEL_G           2
#define ROS_VIBRATION_UNIT_VELOCITY_MM_PER_S 3
#define ROS_VIBRATION_UNIT_DISPLACEMENT_UM   4
#define ROS_VIBRATION_UNIT_VELOCITY_IN_PER_S 5
#define ROS_VIBRATION_UNIT_DISPLACEMENT_MIL  6

typedef struct edgefirst_msgs_vibration_t edgefirst_msgs_vibration_t;

edgefirst_msgs_vibration_t* edgefirst_msgs_vibration_from_cdr(const uint8_t* data, size_t len);
void edgefirst_msgs_vibration_free(edgefirst_msgs_vibration_t* view);
int32_t edgefirst_msgs_vibration_get_stamp_sec(const edgefirst_msgs_vibration_t* view);
uint32_t edgefirst_msgs_vibration_get_stamp_nanosec(const edgefirst_msgs_vibration_t* view);
const char* edgefirst_msgs_vibration_get_frame_id(const edgefirst_msgs_vibration_t* view);
uint8_t edgefirst_msgs_vibration_get_measurement_type(const edgefirst_msgs_vibration_t* view);
uint8_t edgefirst_msgs_vibration_get_unit(const edgefirst_msgs_vibration_t* view);
float edgefirst_msgs_vibration_get_band_lower_hz(const edgefirst_msgs_vibration_t* view);
float edgefirst_msgs_vibration_get_band_upper_hz(const edgefirst_msgs_vibration_t* view);
void edgefirst_msgs_vibration_get_vibration(const edgefirst_msgs_vibration_t* view,
                                 double* x, double* y, double* z);
uint32_t edgefirst_msgs_vibration_get_clipping_len(const edgefirst_msgs_vibration_t* view);
/** Copy up to `cap` clipping counters into `out`; returns total element count. */
uint32_t edgefirst_msgs_vibration_get_clipping(const edgefirst_msgs_vibration_t* view,
                                    uint32_t* out, size_t cap);
const uint8_t* edgefirst_msgs_vibration_as_cdr(const edgefirst_msgs_vibration_t* view, size_t* out_len);

/* =========================================================================
 * edgefirst_msgs/Reason  (buffer-backed)
 * =========================================================================
 */
/**
 * @name Reason constants
 * @{
 */
/** code values. */
#define EDGEFIRST_MSGS_REASON_CODE_NONE                0
#define EDGEFIRST_MSGS_REASON_CODE_GOAL_NOT_FINITE     1
#define EDGEFIRST_MSGS_REASON_CODE_GOAL_OUTSIDE_GRID   2
#define EDGEFIRST_MSGS_REASON_CODE_GOAL_OUTSIDE_VIEW   3
#define EDGEFIRST_MSGS_REASON_CODE_GOAL_BLOCKED        4
#define EDGEFIRST_MSGS_REASON_CODE_GOAL_FRAME_UNKNOWN  5
#define EDGEFIRST_MSGS_REASON_CODE_GOAL_BEYOND_GRID    6
#define EDGEFIRST_MSGS_REASON_CODE_AT_STANDOFF         7
#define EDGEFIRST_MSGS_REASON_CODE_PATH_BLOCKED        20
#define EDGEFIRST_MSGS_REASON_CODE_NO_OPENING          21
#define EDGEFIRST_MSGS_REASON_CODE_START_BLOCKED       22
#define EDGEFIRST_MSGS_REASON_CODE_VIEW_OBSTRUCTED     23
#define EDGEFIRST_MSGS_REASON_CODE_UNSEEN_FLOOR        24
#define EDGEFIRST_MSGS_REASON_CODE_NO_GRID             25
#define EDGEFIRST_MSGS_REASON_CODE_GRID_REFUSED        26
#define EDGEFIRST_MSGS_REASON_CODE_COLLISION_PREDICTED 27
#define EDGEFIRST_MSGS_REASON_CODE_PASSAGE_CLOSED      28
#define EDGEFIRST_MSGS_REASON_CODE_NEW_GOAL            40
#define EDGEFIRST_MSGS_REASON_CODE_REROUTED            41
#define EDGEFIRST_MSGS_REASON_CODE_SHORTER_FOUND       42
#define EDGEFIRST_MSGS_REASON_CODE_OPENED              43
#define EDGEFIRST_MSGS_REASON_CODE_CUT_BACK            44
#define EDGEFIRST_MSGS_REASON_CODE_GOAL_CLEARED        45
#define EDGEFIRST_MSGS_REASON_CODE_FRAME_CHANGED       46
#define EDGEFIRST_MSGS_REASON_CODE_OFF_PATH            47
#define EDGEFIRST_MSGS_REASON_CODE_EXTENDED            48
#define EDGEFIRST_MSGS_REASON_CODE_TARGET_SET          49
#define EDGEFIRST_MSGS_REASON_CODE_TARGET_MOVED        50
#define EDGEFIRST_MSGS_REASON_CODE_PASSAGE_OPENED      51
#define EDGEFIRST_MSGS_REASON_CODE_WILL_ENTER          60
#define EDGEFIRST_MSGS_REASON_CODE_IN_CORRIDOR         61
#define EDGEFIRST_MSGS_REASON_CODE_WILL_CLEAR          62
#define EDGEFIRST_MSGS_REASON_CODE_HELD                63
#define EDGEFIRST_MSGS_REASON_CODE_SURFACE_COST        64
#define EDGEFIRST_MSGS_REASON_CODE_YIELD               65
#define EDGEFIRST_MSGS_REASON_CODE_TARGET_HIDDEN       66
#define EDGEFIRST_MSGS_REASON_CODE_TARGET_LOST         67
#define EDGEFIRST_MSGS_REASON_CODE_TARGET_SILENT       68
#define EDGEFIRST_MSGS_REASON_CODE_UNSEEN_AHEAD        69
#define EDGEFIRST_MSGS_REASON_CODE_KEEPING_VIEW        70
#define EDGEFIRST_MSGS_REASON_CODE_PASSAGE_AHEAD       71
#define EDGEFIRST_MSGS_REASON_CODE_OBSTACLE_AHEAD      80
#define EDGEFIRST_MSGS_REASON_CODE_TURN_BLOCKED        81
#define EDGEFIRST_MSGS_REASON_CODE_DYNAMIC_MARGIN      82
#define EDGEFIRST_MSGS_REASON_CODE_UNSEEN_DIRECTION    83
#define EDGEFIRST_MSGS_REASON_CODE_DATA_STALE          84
#define EDGEFIRST_MSGS_REASON_CODE_NO_POSE             85
#define EDGEFIRST_MSGS_REASON_CODE_BAD_COMMAND         86
#define EDGEFIRST_MSGS_REASON_CODE_OPERATOR_STOP       87
#define EDGEFIRST_MSGS_REASON_CODE_WAITING             88
#define EDGEFIRST_MSGS_REASON_CODE_NO_PROGRESS         89
#define EDGEFIRST_MSGS_REASON_CODE_ARRIVED             90
#define EDGEFIRST_MSGS_REASON_CODE_NOT_IN_AUTO         91
#define EDGEFIRST_MSGS_REASON_CODE_SPEED_CAPPED        92
#define EDGEFIRST_MSGS_REASON_CODE_YIELDING            93
#define EDGEFIRST_MSGS_REASON_CODE_TURN_LIMITED        94
#define EDGEFIRST_MSGS_REASON_CODE_HOLDING             95
#define EDGEFIRST_MSGS_REASON_CODE_AT_PASSAGE          96
#define EDGEFIRST_MSGS_REASON_CODE_MANUAL_OVERRIDE     97
#define EDGEFIRST_MSGS_REASON_CODE_PREVIEW             98
#define EDGEFIRST_MSGS_REASON_CODE_MAP_STARTED         100
#define EDGEFIRST_MSGS_REASON_CODE_POSES_STARTED       101
#define EDGEFIRST_MSGS_REASON_CODE_POSES_LOST          102
#define EDGEFIRST_MSGS_REASON_CODE_POSES_RESTARTED     103
/** subject values. */
#define EDGEFIRST_MSGS_REASON_SUBJECT_NONE      0
#define EDGEFIRST_MSGS_REASON_SUBJECT_OBSTACLE  1
#define EDGEFIRST_MSGS_REASON_SUBJECT_SURFACE   2
#define EDGEFIRST_MSGS_REASON_SUBJECT_VOID      3
#define EDGEFIRST_MSGS_REASON_SUBJECT_UNSEEN    4
#define EDGEFIRST_MSGS_REASON_SUBJECT_HIDDEN    5
#define EDGEFIRST_MSGS_REASON_SUBJECT_GRID_EDGE 6
#define EDGEFIRST_MSGS_REASON_SUBJECT_SENSOR    7
#define EDGEFIRST_MSGS_REASON_SUBJECT_TARGET    8
#define EDGEFIRST_MSGS_REASON_SUBJECT_PASSAGE   9
/** motion values. */
#define EDGEFIRST_MSGS_REASON_MOTION_UNKNOWN    0
#define EDGEFIRST_MSGS_REASON_MOTION_STATIONARY 1
#define EDGEFIRST_MSGS_REASON_MOTION_TOWARDS    2
#define EDGEFIRST_MSGS_REASON_MOTION_AWAY       3
#define EDGEFIRST_MSGS_REASON_MOTION_CROSSING   4
#define EDGEFIRST_MSGS_REASON_MOTION_ALONG      5
#define EDGEFIRST_MSGS_REASON_MOTION_AGAINST    6
/** side values. */
#define EDGEFIRST_MSGS_REASON_SIDE_UNKNOWN 0
#define EDGEFIRST_MSGS_REASON_SIDE_LEFT    1
#define EDGEFIRST_MSGS_REASON_SIDE_RIGHT   2
#define EDGEFIRST_MSGS_REASON_SIDE_AHEAD   3
/** @} */

/**
 * @brief Opaque view over an edgefirst_msgs/Reason CDR buffer.
 *
 * Why a navigation service is in a state or changed its output: a code and
 * the facts a consumer needs to describe it. Carried inside CostmapStatus,
 * PlannerStatus and ControllerStatus.
 *
 * Experimental: draft schema for testing the navigation prototype; fields,
 * constants and the CDR layout are likely to change, including breaking
 * changes, until the schema is finalized.
 *
 * Code 0 is no reason; every other field is then unset. Unset text is "",
 * unset float fields are NaN, unset enum fields and subject_id are 0. position
 * is in the frame of the header of the message that carries the reason.
 *
 * A handle is either standalone-owned (returned by
 * edgefirst_msgs_reason_from_cdr() and freed with edgefirst_msgs_reason_free())
 * or parent-borrowed (returned by
 * edgefirst_msgs_costmap_status_get_last_change(),
 * edgefirst_msgs_planner_status_get_cause(),
 * edgefirst_msgs_planner_status_get_last_change(),
 * edgefirst_msgs_planner_status_get_advisory() and
 * edgefirst_msgs_controller_status_get_reason()). A parent-borrowed handle is
 * valid while the parent handle lives and must NOT be passed to
 * edgefirst_msgs_reason_free(), which leaves it alone and sets errno=EINVAL.
 */
typedef struct edgefirst_msgs_reason_t edgefirst_msgs_reason_t;

/**
 * @brief Create a Reason view from a standalone CDR buffer.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error (errno: EINVAL for NULL data,
 *         EBADMSG for malformed CDR). Free with edgefirst_msgs_reason_free().
 */
edgefirst_msgs_reason_t* edgefirst_msgs_reason_from_cdr(const uint8_t* data, size_t len);

/**
 * @brief Free a Reason view returned by edgefirst_msgs_reason_from_cdr(). NULL-safe.
 *
 * A parent-borrowed handle is not freed; errno is set to EINVAL.
 */
void edgefirst_msgs_reason_free(edgefirst_msgs_reason_t* view);

/**
 * @name Reason getters
 * Each getter returns 0 (or NULL for label) when @p view is NULL.
 * @{
 */
/** @brief One of the EDGEFIRST_MSGS_REASON_CODE_* values. */
uint16_t edgefirst_msgs_reason_get_code(const edgefirst_msgs_reason_t* view);
/** @brief One of the EDGEFIRST_MSGS_REASON_SUBJECT_* values. */
uint8_t edgefirst_msgs_reason_get_subject(const edgefirst_msgs_reason_t* view);
/** @brief One of the EDGEFIRST_MSGS_REASON_MOTION_* values. */
uint8_t edgefirst_msgs_reason_get_motion(const edgefirst_msgs_reason_t* view);
/** @brief One of the EDGEFIRST_MSGS_REASON_SIDE_* values. */
uint8_t edgefirst_msgs_reason_get_side(const edgefirst_msgs_reason_t* view);
/** @brief Label of the subject's class; borrowed from the CDR buffer, valid while the view lives. */
const char* edgefirst_msgs_reason_get_label(const edgefirst_msgs_reason_t* view);
/**
 * @brief Identity of the subject; 0 when unset.
 *
 * ObstacleTrack.id for EDGEFIRST_MSGS_REASON_SUBJECT_OBSTACLE, Target.id for
 * EDGEFIRST_MSGS_REASON_SUBJECT_TARGET, and Passage.id among the costmap's
 * passages for EDGEFIRST_MSGS_REASON_SUBJECT_PASSAGE.
 */
uint32_t edgefirst_msgs_reason_get_subject_id(const edgefirst_msgs_reason_t* view);
/**
 * @brief Position of the subject; NaN components when unset.
 *
 * Writes through each of @p x, @p y, @p z that is not NULL. Writes nothing
 * when @p view is NULL.
 */
void edgefirst_msgs_reason_get_position(const edgefirst_msgs_reason_t* view, double* x, double* y, double* z);
/** @brief Distance in metres from the base to the subject along the floor; NaN when unset. */
float edgefirst_msgs_reason_get_distance(const edgefirst_msgs_reason_t* view);
/** @brief Distance in metres along the published path from its start; NaN when unset. */
float edgefirst_msgs_reason_get_along(const edgefirst_msgs_reason_t* view);
/** @brief Seconds until the subject reaches the path's corridor, 0 when in it now; NaN when unset. */
float edgefirst_msgs_reason_get_time_in(const edgefirst_msgs_reason_t* view);
/** @brief Seconds until the subject has left the path's corridor; NaN when unset. */
float edgefirst_msgs_reason_get_time_out(const edgefirst_msgs_reason_t* view);
/** @brief Seconds until the base reaches the point `along` the path; NaN when unset. */
float edgefirst_msgs_reason_get_eta(const edgefirst_msgs_reason_t* view);
/** @brief Magnitude of the code, in the unit the code names; NaN when unset. */
float edgefirst_msgs_reason_get_value(const edgefirst_msgs_reason_t* view);
/** @brief Threshold `value` was compared with; NaN when unset. */
float edgefirst_msgs_reason_get_limit(const edgefirst_msgs_reason_t* view);
/** @} */

/* =========================================================================
 * edgefirst_msgs/Target  (buffer-backed)
 * =========================================================================
 */
/**
 * @name Target constants
 * @{
 */
/** state values. */
#define EDGEFIRST_MSGS_TARGET_STATE_NONE      0
#define EDGEFIRST_MSGS_TARGET_STATE_OBSERVED  1
#define EDGEFIRST_MSGS_TARGET_STATE_PREDICTED 2
#define EDGEFIRST_MSGS_TARGET_STATE_LOST      3
/** sources bitmask values. */
#define EDGEFIRST_MSGS_TARGET_SOURCE_LIDAR    1
#define EDGEFIRST_MSGS_TARGET_SOURCE_CAMERA   2
#define EDGEFIRST_MSGS_TARGET_SOURCE_RADAR    4
#define EDGEFIRST_MSGS_TARGET_SOURCE_MARKER   8
#define EDGEFIRST_MSGS_TARGET_SOURCE_RADIO    16
#define EDGEFIRST_MSGS_TARGET_SOURCE_OPERATOR 32
/** @} */

/**
 * @brief Opaque view over an edgefirst_msgs/Target CDR buffer.
 *
 * Something for the robot to go to and stay near: a person, a marker, a
 * radio tag or any other object whose position a service estimates. Published
 * on its own and carried inside PlannerStatus.
 *
 * Experimental: draft schema for testing the navigation prototype; fields,
 * constants and the CDR layout are likely to change, including breaking
 * changes, until the schema is finalized.
 *
 * The header stamp is the time the position is for. The header frame_id is
 * the frame of position and velocity. The z of the position is the height
 * of the floor there. A
 * state of EDGEFIRST_MSGS_TARGET_STATE_NONE is no target. Unknown float
 * fields are NaN; an unknown label is ""; an unknown track_id is 0.
 *
 * A handle is either standalone-owned (returned by
 * edgefirst_msgs_target_from_cdr() and freed with edgefirst_msgs_target_free())
 * or parent-borrowed (returned by edgefirst_msgs_planner_status_get_target()).
 * A parent-borrowed handle is valid while the parent handle lives and must
 * NOT be passed to edgefirst_msgs_target_free(), which leaves it alone and
 * sets errno=EINVAL.
 */
typedef struct edgefirst_msgs_target_t edgefirst_msgs_target_t;

/**
 * @brief Create a Target view from a standalone CDR buffer.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error (errno: EINVAL for NULL data,
 *         EBADMSG for malformed CDR). Free with edgefirst_msgs_target_free().
 */
edgefirst_msgs_target_t* edgefirst_msgs_target_from_cdr(const uint8_t* data, size_t len);

/**
 * @brief Free a Target view returned by edgefirst_msgs_target_from_cdr(). NULL-safe.
 *
 * A parent-borrowed handle is not freed; errno is set to EINVAL.
 */
void edgefirst_msgs_target_free(edgefirst_msgs_target_t* view);

/**
 * @name Target getters
 * Each getter returns 0 (or NULL for frame_id and label) when @p view is
 * NULL.
 * @{
 */
int32_t edgefirst_msgs_target_get_stamp_sec(const edgefirst_msgs_target_t* view);
uint32_t edgefirst_msgs_target_get_stamp_nanosec(const edgefirst_msgs_target_t* view);
/** @brief Header frame_id; borrowed from the CDR buffer, valid while the view lives. */
const char* edgefirst_msgs_target_get_frame_id(const edgefirst_msgs_target_t* view);
/** @brief Identity of the target, chosen by its publisher. */
uint32_t edgefirst_msgs_target_get_id(const edgefirst_msgs_target_t* view);
/** @brief One of the EDGEFIRST_MSGS_TARGET_STATE_* values. */
uint8_t edgefirst_msgs_target_get_state(const edgefirst_msgs_target_t* view);
/** @brief Bitmask of EDGEFIRST_MSGS_TARGET_SOURCE_* values. */
uint8_t edgefirst_msgs_target_get_sources(const edgefirst_msgs_target_t* view);
/** @brief Label of the target's class; borrowed from the CDR buffer, valid while the view lives. */
const char* edgefirst_msgs_target_get_label(const edgefirst_msgs_target_t* view);
/** @brief Confidence from 0 to 1 that the estimate is of the intended target; NaN when unknown. */
float edgefirst_msgs_target_get_confidence(const edgefirst_msgs_target_t* view);
/** @brief ObstacleTrack.id of the target among the costmap's tracks; 0 when unknown. */
uint32_t edgefirst_msgs_target_get_track_id(const edgefirst_msgs_target_t* view);
/**
 * @brief Position of the centre of the target; NaN components when unknown.
 *
 * Writes through each of @p x, @p y, @p z that is not NULL. Writes nothing
 * when @p view is NULL.
 */
void edgefirst_msgs_target_get_position(const edgefirst_msgs_target_t* view, double* x, double* y, double* z);
/**
 * @brief Velocity in m/s; NaN components when unknown.
 *
 * Writes through each of @p x, @p y, @p z that is not NULL. Writes nothing
 * when @p view is NULL.
 */
void edgefirst_msgs_target_get_velocity(const edgefirst_msgs_target_t* view, double* x, double* y, double* z);
/**
 * @brief Covariance of position in x and y, 2 by 2, row-major, in m².
 * @param out Pointer to float[4] to receive the values. Nothing is written
 *        when @p view or @p out is NULL.
 */
void edgefirst_msgs_target_get_position_covariance(const edgefirst_msgs_target_t* view, float* out);
/** @brief Radius in metres of the target on the floor; NaN when unknown. */
float edgefirst_msgs_target_get_radius(const edgefirst_msgs_target_t* view);
/** @brief Distance in metres to keep from position; 0 to go to it, NaN for the receiver's setting. */
float edgefirst_msgs_target_get_standoff(const edgefirst_msgs_target_t* view);
/** @brief Seconds since the target was last observed, 0 while observed; NaN when unknown. */
float edgefirst_msgs_target_get_unseen(const edgefirst_msgs_target_t* view);
/** @} */

/**
 * @brief Borrow raw CDR bytes from a standalone-owned handle.
 * @param view Target handle
 * @param out_len Receives the length in bytes when not NULL; 0 when NULL is
 *        returned.
 * @return Pointer borrowed from the CDR buffer, valid while the view lives.
 *         NULL when @p view is NULL, and NULL with errno=EINVAL when
 *         @p view is parent-borrowed.
 */
const uint8_t* edgefirst_msgs_target_as_cdr(const edgefirst_msgs_target_t* view, size_t* out_len);

/* =========================================================================
 * edgefirst_msgs/CostmapStatus  (buffer-backed)
 * =========================================================================
 */
/**
 * @name CostmapStatus constants
 * @{
 */
/** flags values. */
#define EDGEFIRST_MSGS_COSTMAP_STATUS_FLAG_POSE_EXTRAPOLATED 1u
#define EDGEFIRST_MSGS_COSTMAP_STATUS_FLAG_SINGLE_SCAN       2u
#define EDGEFIRST_MSGS_COSTMAP_STATUS_FLAG_CLASS_MISS        4u
#define EDGEFIRST_MSGS_COSTMAP_STATUS_FLAG_OBSTRUCTED        8u
/** pose_source values. */
#define EDGEFIRST_MSGS_COSTMAP_STATUS_POSE_SOURCE_UNKNOWN  0
#define EDGEFIRST_MSGS_COSTMAP_STATUS_POSE_SOURCE_ODOMETRY 1
#define EDGEFIRST_MSGS_COSTMAP_STATUS_POSE_SOURCE_EXTERNAL 2
#define EDGEFIRST_MSGS_COSTMAP_STATUS_POSE_SOURCE_STATIC   3
#define EDGEFIRST_MSGS_COSTMAP_STATUS_POSE_SOURCE_NONE     4
/** source_mode values. */
#define EDGEFIRST_MSGS_COSTMAP_STATUS_SOURCE_UNKNOWN      0
#define EDGEFIRST_MSGS_COSTMAP_STATUS_SOURCE_LIDAR_CAMERA 1
#define EDGEFIRST_MSGS_COSTMAP_STATUS_SOURCE_LIDAR        2
#define EDGEFIRST_MSGS_COSTMAP_STATUS_SOURCE_CAMERA       3
#define EDGEFIRST_MSGS_COSTMAP_STATUS_SOURCE_NONE         4
/** lidar_health / camera_health / imu_health values. */
#define EDGEFIRST_MSGS_COSTMAP_STATUS_HEALTH_UNKNOWN 0
#define EDGEFIRST_MSGS_COSTMAP_STATUS_HEALTH_OK      1
#define EDGEFIRST_MSGS_COSTMAP_STATUS_HEALTH_STALE   2
#define EDGEFIRST_MSGS_COSTMAP_STATUS_HEALTH_MISSING 3
/** @} */

/**
 * @brief Opaque view over an edgefirst_msgs/CostmapStatus CDR buffer.
 *
 * Counters and state published by the costmap service with each grid.
 *
 * Experimental: draft schema for testing the navigation prototype; fields,
 * constants and the CDR layout are likely to change, including breaking
 * changes, until the schema is finalized.
 *
 * The header stamp is the stamp of the source scan. Counters count from
 * reset_stamp. Unknown float fields are NaN; unknown enum fields are 0. A
 * Reason with code 0 is no reason.
 */
typedef struct edgefirst_msgs_costmap_status_t edgefirst_msgs_costmap_status_t;

/**
 * @brief Create a CostmapStatus view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error (errno: EINVAL for NULL data,
 *         EBADMSG for malformed CDR). Free with edgefirst_msgs_costmap_status_free().
 */
edgefirst_msgs_costmap_status_t* edgefirst_msgs_costmap_status_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a CostmapStatus view. NULL-safe. */
void edgefirst_msgs_costmap_status_free(edgefirst_msgs_costmap_status_t* view);

/**
 * @name CostmapStatus getters
 * Each getter returns 0 (or NULL for frame_id) when @p view is NULL.
 * @{
 */
int32_t edgefirst_msgs_costmap_status_get_stamp_sec(const edgefirst_msgs_costmap_status_t* view);
uint32_t edgefirst_msgs_costmap_status_get_stamp_nanosec(const edgefirst_msgs_costmap_status_t* view);
/** @brief Header frame_id; borrowed from the CDR buffer, valid while the view lives. */
const char* edgefirst_msgs_costmap_status_get_frame_id(const edgefirst_msgs_costmap_status_t* view);
int32_t edgefirst_msgs_costmap_status_get_reset_stamp_sec(const edgefirst_msgs_costmap_status_t* view);
uint32_t edgefirst_msgs_costmap_status_get_reset_stamp_nanosec(const edgefirst_msgs_costmap_status_t* view);
/** @brief Scans turned into a grid. */
uint32_t edgefirst_msgs_costmap_status_get_scans_processed(const edgefirst_msgs_costmap_status_t* view);
/** @brief Scans passed over because a newer scan was waiting. */
uint32_t edgefirst_msgs_costmap_status_get_scans_skipped(const edgefirst_msgs_costmap_status_t* view);
/** @brief Scans missing from the input, counted from gaps in the scan stamps. */
uint32_t edgefirst_msgs_costmap_status_get_scans_dropped(const edgefirst_msgs_costmap_status_t* view);
/** @brief Scans whose class results missed the deadline and were used with class unknown. */
uint32_t edgefirst_msgs_costmap_status_get_class_misses(const edgefirst_msgs_costmap_status_t* view);
/** @brief Cells where the LiDAR saw free space and the camera saw an obstacle class. */
uint32_t edgefirst_msgs_costmap_status_get_conflicts(const edgefirst_msgs_costmap_status_t* view);
/** @brief Bitmask of EDGEFIRST_MSGS_COSTMAP_STATUS_FLAG_* values. */
uint32_t edgefirst_msgs_costmap_status_get_flags(const edgefirst_msgs_costmap_status_t* view);
/** @brief Range in metres inside which the grid is trusted; NaN when unknown. */
float edgefirst_msgs_costmap_status_get_trusted_range(const edgefirst_msgs_costmap_status_t* view);
/** @brief One of the EDGEFIRST_MSGS_COSTMAP_STATUS_POSE_SOURCE_* values. */
uint8_t edgefirst_msgs_costmap_status_get_pose_source(const edgefirst_msgs_costmap_status_t* view);
/** @brief One of the EDGEFIRST_MSGS_COSTMAP_STATUS_SOURCE_* values. */
uint8_t edgefirst_msgs_costmap_status_get_source_mode(const edgefirst_msgs_costmap_status_t* view);
/** @brief One of the EDGEFIRST_MSGS_COSTMAP_STATUS_HEALTH_* values. */
uint8_t edgefirst_msgs_costmap_status_get_lidar_health(const edgefirst_msgs_costmap_status_t* view);
/** @brief One of the EDGEFIRST_MSGS_COSTMAP_STATUS_HEALTH_* values. */
uint8_t edgefirst_msgs_costmap_status_get_camera_health(const edgefirst_msgs_costmap_status_t* view);
/** @brief One of the EDGEFIRST_MSGS_COSTMAP_STATUS_HEALTH_* values. */
uint8_t edgefirst_msgs_costmap_status_get_imu_health(const edgefirst_msgs_costmap_status_t* view);
int32_t edgefirst_msgs_costmap_status_get_map_stamp_sec(const edgefirst_msgs_costmap_status_t* view);
uint32_t edgefirst_msgs_costmap_status_get_map_stamp_nanosec(const edgefirst_msgs_costmap_status_t* view);
/**
 * @brief Why the map last began again.
 * @return Borrowed edgefirst_msgs_reason_t* whose lifetime is tied to the
 *         CostmapStatus handle, or NULL when @p view is NULL (errno=EINVAL).
 *
 * @warning Do NOT pass the returned pointer to edgefirst_msgs_reason_free().
 */
const edgefirst_msgs_reason_t* edgefirst_msgs_costmap_status_get_last_change(const edgefirst_msgs_costmap_status_t* view);
int32_t edgefirst_msgs_costmap_status_get_last_change_stamp_sec(const edgefirst_msgs_costmap_status_t* view);
uint32_t edgefirst_msgs_costmap_status_get_last_change_stamp_nanosec(const edgefirst_msgs_costmap_status_t* view);
/** @brief Distance in metres from the base inside which the floor is below the LiDAR's view; NaN when unknown. */
float edgefirst_msgs_costmap_status_get_blind_range(const edgefirst_msgs_costmap_status_t* view);
/** @brief Tracks published for this scan. */
uint32_t edgefirst_msgs_costmap_status_get_tracks(const edgefirst_msgs_costmap_status_t* view);
/** @} */

/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* edgefirst_msgs_costmap_status_as_cdr(const edgefirst_msgs_costmap_status_t* view, size_t* out_len);

/* =========================================================================
 * edgefirst_msgs/PlannerStatus  (buffer-backed)
 * =========================================================================
 */
/**
 * @name PlannerStatus constants
 * @{
 */
/** state values. */
#define EDGEFIRST_MSGS_PLANNER_STATUS_STATE_UNKNOWN      0
#define EDGEFIRST_MSGS_PLANNER_STATUS_STATE_NO_GOAL      1
#define EDGEFIRST_MSGS_PLANNER_STATUS_STATE_PLANNING     2
#define EDGEFIRST_MSGS_PLANNER_STATUS_STATE_FOLLOWING    3
#define EDGEFIRST_MSGS_PLANNER_STATUS_STATE_REPLANNING   4
#define EDGEFIRST_MSGS_PLANNER_STATUS_STATE_NO_PATH      5
#define EDGEFIRST_MSGS_PLANNER_STATUS_STATE_GOAL_BLOCKED 6
#define EDGEFIRST_MSGS_PLANNER_STATUS_STATE_GOAL_REFUSED 7
#define EDGEFIRST_MSGS_PLANNER_STATUS_STATE_AT_TARGET    8
/** speed_limit_term values. */
#define EDGEFIRST_MSGS_PLANNER_STATUS_TERM_NONE              0
#define EDGEFIRST_MSGS_PLANNER_STATUS_TERM_STOPPING_DISTANCE 1
#define EDGEFIRST_MSGS_PLANNER_STATUS_TERM_TIME_TO_COLLISION 2
#define EDGEFIRST_MSGS_PLANNER_STATUS_TERM_CLEARANCE         3
#define EDGEFIRST_MSGS_PLANNER_STATUS_TERM_CURVATURE         4
#define EDGEFIRST_MSGS_PLANNER_STATUS_TERM_YIELD             5
#define EDGEFIRST_MSGS_PLANNER_STATUS_TERM_SEEN_FLOOR        6
#define EDGEFIRST_MSGS_PLANNER_STATUS_TERM_TARGET            7
#define EDGEFIRST_MSGS_PLANNER_STATUS_TERM_PASSAGE           8
/** @} */

/**
 * @brief Opaque view over an edgefirst_msgs/PlannerStatus CDR buffer.
 *
 * Counters and state published by the planner service each planning cycle.
 *
 * Experimental: draft schema for testing the navigation prototype; fields,
 * constants and the CDR layout are likely to change, including breaking
 * changes, until the schema is finalized.
 *
 * The header stamp is the stamp of the scan behind the grid the plan was last
 * checked against. Counters count from reset_stamp. Unknown float fields are
 * NaN; unknown enum fields are 0. A Reason with code 0 is no reason. A
 * Target with state EDGEFIRST_MSGS_TARGET_STATE_NONE is no target.
 * Positions are in the header frame.
 */
typedef struct edgefirst_msgs_planner_status_t edgefirst_msgs_planner_status_t;

/**
 * @brief Create a PlannerStatus view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error (errno: EINVAL for NULL data,
 *         EBADMSG for malformed CDR). Free with edgefirst_msgs_planner_status_free().
 */
edgefirst_msgs_planner_status_t* edgefirst_msgs_planner_status_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a PlannerStatus view. NULL-safe. */
void edgefirst_msgs_planner_status_free(edgefirst_msgs_planner_status_t* view);

/**
 * @name PlannerStatus getters
 * Each getter returns 0 (or NULL for frame_id) when @p view is NULL.
 * @{
 */
int32_t edgefirst_msgs_planner_status_get_stamp_sec(const edgefirst_msgs_planner_status_t* view);
uint32_t edgefirst_msgs_planner_status_get_stamp_nanosec(const edgefirst_msgs_planner_status_t* view);
/** @brief Header frame_id; borrowed from the CDR buffer, valid while the view lives. */
const char* edgefirst_msgs_planner_status_get_frame_id(const edgefirst_msgs_planner_status_t* view);
int32_t edgefirst_msgs_planner_status_get_reset_stamp_sec(const edgefirst_msgs_planner_status_t* view);
uint32_t edgefirst_msgs_planner_status_get_reset_stamp_nanosec(const edgefirst_msgs_planner_status_t* view);
/** @brief Planning fields completed. */
uint32_t edgefirst_msgs_planner_status_get_plans(const edgefirst_msgs_planner_status_t* view);
/** @brief Checks of the current plan against a new grid that failed and caused a replan. */
uint32_t edgefirst_msgs_planner_status_get_failed_checks(const edgefirst_msgs_planner_status_t* view);
/** @brief Inputs passed over because a newer input was waiting. */
uint32_t edgefirst_msgs_planner_status_get_inputs_skipped(const edgefirst_msgs_planner_status_t* view);
/** @brief Length in metres of the plan that lies on cells known to be free; NaN when unknown. */
float edgefirst_msgs_planner_status_get_known_free_length(const edgefirst_msgs_planner_status_t* view);
/** @brief Advisory speed limit in m/s; NaN when none was computed. */
float edgefirst_msgs_planner_status_get_speed_limit(const edgefirst_msgs_planner_status_t* view);
/** @brief Time to collision with a tracked obstacle in seconds; NaN when none was computed. */
float edgefirst_msgs_planner_status_get_time_to_collision(const edgefirst_msgs_planner_status_t* view);
/** @brief One of the EDGEFIRST_MSGS_PLANNER_STATUS_STATE_* values. */
uint8_t edgefirst_msgs_planner_status_get_state(const edgefirst_msgs_planner_status_t* view);
/** @brief One of the EDGEFIRST_MSGS_PLANNER_STATUS_TERM_* values. */
uint8_t edgefirst_msgs_planner_status_get_speed_limit_term(const edgefirst_msgs_planner_status_t* view);
/** @brief Changes of the published path. */
uint32_t edgefirst_msgs_planner_status_get_changes(const edgefirst_msgs_planner_status_t* view);
/** @brief Changes of the published path with the code EDGEFIRST_MSGS_REASON_CODE_REROUTED. */
uint32_t edgefirst_msgs_planner_status_get_reroutes(const edgefirst_msgs_planner_status_t* view);
/** @brief Paths found and not taken because the current one was kept. */
uint32_t edgefirst_msgs_planner_status_get_holds(const edgefirst_msgs_planner_status_t* view);
/** @brief Length in metres of the published path; NaN when there is no path. */
float edgefirst_msgs_planner_status_get_length(const edgefirst_msgs_planner_status_t* view);
/** @brief Cost of the published path, in metres of free floor; NaN when there is no path. */
float edgefirst_msgs_planner_status_get_cost(const edgefirst_msgs_planner_status_t* view);
/**
 * @brief Why the state is not EDGEFIRST_MSGS_PLANNER_STATUS_STATE_FOLLOWING; code 0 when it is.
 * @return Borrowed edgefirst_msgs_reason_t* whose lifetime is tied to the
 *         PlannerStatus handle, or NULL when @p view is NULL (errno=EINVAL).
 *
 * @warning Do NOT pass the returned pointer to edgefirst_msgs_reason_free().
 */
const edgefirst_msgs_reason_t* edgefirst_msgs_planner_status_get_cause(const edgefirst_msgs_planner_status_t* view);
/**
 * @brief Why the published path last changed.
 * @return Borrowed edgefirst_msgs_reason_t* whose lifetime is tied to the
 *         PlannerStatus handle, or NULL when @p view is NULL (errno=EINVAL).
 *
 * @warning Do NOT pass the returned pointer to edgefirst_msgs_reason_free().
 */
const edgefirst_msgs_reason_t* edgefirst_msgs_planner_status_get_last_change(const edgefirst_msgs_planner_status_t* view);
int32_t edgefirst_msgs_planner_status_get_last_change_stamp_sec(const edgefirst_msgs_planner_status_t* view);
uint32_t edgefirst_msgs_planner_status_get_last_change_stamp_nanosec(const edgefirst_msgs_planner_status_t* view);
/** @brief Number of advisories. */
uint32_t edgefirst_msgs_planner_status_get_advisories_len(const edgefirst_msgs_planner_status_t* view);
/**
 * @brief Get a borrowed view of the i-th advisory, soonest first.
 * @param view PlannerStatus handle
 * @param index Zero-based index (must be < edgefirst_msgs_planner_status_get_advisories_len(view))
 * @return Borrowed edgefirst_msgs_reason_t* whose lifetime is tied to the
 *         PlannerStatus handle, or NULL on error (errno=EINVAL for NULL
 *         @p view or @p index out of range).
 *
 * @warning Do NOT pass the returned pointer to edgefirst_msgs_reason_free().
 */
const edgefirst_msgs_reason_t* edgefirst_msgs_planner_status_get_advisory(const edgefirst_msgs_planner_status_t* view, uint32_t index);
/**
 * @brief Nearest position a blocked or refused goal could be moved to; NaN components when there is none.
 *
 * Writes through each of @p x, @p y, @p z that is not NULL. Writes nothing
 * when @p view is NULL.
 */
void edgefirst_msgs_planner_status_get_suggested_goal(const edgefirst_msgs_planner_status_t* view, double* x, double* y, double* z);
/**
 * @brief The target the planner holds, placed in the header frame; state EDGEFIRST_MSGS_TARGET_STATE_NONE when there is none.
 * @return Borrowed edgefirst_msgs_target_t* whose lifetime is tied to the
 *         PlannerStatus handle, or NULL when @p view is NULL (errno=EINVAL).
 *
 * @warning Do NOT pass the returned pointer to edgefirst_msgs_target_free().
 */
const edgefirst_msgs_target_t* edgefirst_msgs_planner_status_get_target(const edgefirst_msgs_planner_status_t* view);
/** @} */

/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* edgefirst_msgs_planner_status_as_cdr(const edgefirst_msgs_planner_status_t* view, size_t* out_len);

/* =========================================================================
 * edgefirst_msgs/ObstacleTrack  (buffer-backed)
 * =========================================================================
 */
/**
 * @name ObstacleTrack constants
 * @{
 */
/** state values. */
#define EDGEFIRST_MSGS_OBSTACLE_TRACK_STATE_UNKNOWN   0
#define EDGEFIRST_MSGS_OBSTACLE_TRACK_STATE_TENTATIVE 1
#define EDGEFIRST_MSGS_OBSTACLE_TRACK_STATE_CONFIRMED 2
#define EDGEFIRST_MSGS_OBSTACLE_TRACK_STATE_COASTING  3
/** sources bitmask values. */
#define EDGEFIRST_MSGS_OBSTACLE_TRACK_SOURCE_LIDAR  1
#define EDGEFIRST_MSGS_OBSTACLE_TRACK_SOURCE_CAMERA 2
#define EDGEFIRST_MSGS_OBSTACLE_TRACK_SOURCE_RADAR  4
/** @} */

/**
 * @brief Opaque view over an edgefirst_msgs/ObstacleTrack CDR buffer.
 *
 * One object on the floor followed from scan to scan. Positions and
 * velocities are in the frame of the header of the ObstacleTrackArray that
 * carries the track. The z of a position is the height of the floor there.
 *
 * Experimental: draft schema for testing the navigation prototype; fields,
 * constants and the CDR layout are likely to change, including breaking
 * changes, until the schema is finalized.
 *
 * Unknown float fields are NaN; unknown enum fields are 0; an unknown label
 * is "".
 *
 * A handle is either standalone-owned (returned by
 * edgefirst_msgs_obstacle_track_from_cdr() and freed with
 * edgefirst_msgs_obstacle_track_free()) or parent-borrowed (returned by
 * edgefirst_msgs_obstacle_track_array_get_track()). A parent-borrowed handle is
 * valid while the parent handle lives and must NOT be passed to
 * edgefirst_msgs_obstacle_track_free(), which leaves it alone and sets
 * errno=EINVAL.
 */
typedef struct edgefirst_msgs_obstacle_track_t edgefirst_msgs_obstacle_track_t;

/**
 * @brief Create an ObstacleTrack view from a standalone CDR buffer.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error (errno: EINVAL for NULL data,
 *         EBADMSG for malformed CDR). Free with edgefirst_msgs_obstacle_track_free().
 */
edgefirst_msgs_obstacle_track_t* edgefirst_msgs_obstacle_track_from_cdr(const uint8_t* data, size_t len);

/**
 * @brief Free an ObstacleTrack view returned by edgefirst_msgs_obstacle_track_from_cdr(). NULL-safe.
 *
 * A parent-borrowed handle is not freed; errno is set to EINVAL.
 */
void edgefirst_msgs_obstacle_track_free(edgefirst_msgs_obstacle_track_t* view);

/**
 * @name ObstacleTrack getters
 * Each getter returns 0 (false for dynamic, NULL for label and
 * prediction_sigma) when @p view is NULL.
 * @{
 */
/** @brief Identity of the track. */
uint32_t edgefirst_msgs_obstacle_track_get_id(const edgefirst_msgs_obstacle_track_t* view);
/** @brief The vision model's track of the same object; 0 when there is none. */
uint32_t edgefirst_msgs_obstacle_track_get_camera_track_id(const edgefirst_msgs_obstacle_track_t* view);
/** @brief One of the EDGEFIRST_MSGS_OBSTACLE_TRACK_STATE_* values. */
uint8_t edgefirst_msgs_obstacle_track_get_state(const edgefirst_msgs_obstacle_track_t* view);
/** @brief Bitmask of EDGEFIRST_MSGS_OBSTACLE_TRACK_SOURCE_* values. */
uint8_t edgefirst_msgs_obstacle_track_get_sources(const edgefirst_msgs_obstacle_track_t* view);
/** @brief True when the object is expected to move. */
bool edgefirst_msgs_obstacle_track_get_dynamic(const edgefirst_msgs_obstacle_track_t* view);
/** @brief Label of the object's class; borrowed from the CDR buffer, valid while the view lives. */
const char* edgefirst_msgs_obstacle_track_get_label(const edgefirst_msgs_obstacle_track_t* view);
/** @brief Share of the track's points that carried the label, 0 to 1; NaN when unknown. */
float edgefirst_msgs_obstacle_track_get_confidence(const edgefirst_msgs_obstacle_track_t* view);
/**
 * @brief Position of the centre of the track.
 *
 * Writes through each of @p x, @p y, @p z that is not NULL. Writes nothing
 * when @p view is NULL.
 */
void edgefirst_msgs_obstacle_track_get_position(const edgefirst_msgs_obstacle_track_t* view, double* x, double* y, double* z);
/**
 * @brief Velocity in m/s; NaN components until known.
 *
 * Writes through each of @p x, @p y, @p z that is not NULL. Writes nothing
 * when @p view is NULL.
 */
void edgefirst_msgs_obstacle_track_get_velocity(const edgefirst_msgs_obstacle_track_t* view, double* x, double* y, double* z);
/**
 * @brief Covariance of position in x and y, 2 by 2, row-major, in m².
 * @param out Pointer to float[4] to receive the values. Nothing is written
 *        when @p view or @p out is NULL.
 */
void edgefirst_msgs_obstacle_track_get_position_covariance(const edgefirst_msgs_obstacle_track_t* view, float* out);
/**
 * @brief Covariance of velocity in x and y, 2 by 2, row-major, in (m/s)².
 * @param out Pointer to float[4] to receive the values. Nothing is written
 *        when @p view or @p out is NULL.
 */
void edgefirst_msgs_obstacle_track_get_velocity_covariance(const edgefirst_msgs_obstacle_track_t* view, float* out);
/** @brief Radius in metres of the circle on the floor that holds the object; NaN when unknown. */
float edgefirst_msgs_obstacle_track_get_radius(const edgefirst_msgs_obstacle_track_t* view);
/** @brief Radius in metres the object's class is expected to have; NaN when unknown. */
float edgefirst_msgs_obstacle_track_get_expected_radius(const edgefirst_msgs_obstacle_track_t* view);
/** @brief Length in metres, along heading, of the box on the floor that holds the object; NaN when unknown. */
float edgefirst_msgs_obstacle_track_get_length(const edgefirst_msgs_obstacle_track_t* view);
/** @brief Width in metres, across heading, of the box on the floor that holds the object; NaN when unknown. */
float edgefirst_msgs_obstacle_track_get_width(const edgefirst_msgs_obstacle_track_t* view);
/** @brief Direction of the box's length, in radians about z from the frame's x axis towards its y axis; NaN when unknown. */
float edgefirst_msgs_obstacle_track_get_heading(const edgefirst_msgs_obstacle_track_t* view);
/** @brief Height in metres of the top of the object above the floor; NaN when unknown. */
float edgefirst_msgs_obstacle_track_get_height(const edgefirst_msgs_obstacle_track_t* view);
/** @brief Obstacle points of this scan within the radius. */
uint32_t edgefirst_msgs_obstacle_track_get_points(const edgefirst_msgs_obstacle_track_t* view);
/** @brief Seconds since the track began; NaN when unknown. */
float edgefirst_msgs_obstacle_track_get_age(const edgefirst_msgs_obstacle_track_t* view);
/** @brief Seconds since the track was last matched to a measurement; NaN when unknown. */
float edgefirst_msgs_obstacle_track_get_unseen(const edgefirst_msgs_obstacle_track_t* view);
/** @brief Seconds between the entries of prediction; 0 when there is no prediction. */
float edgefirst_msgs_obstacle_track_get_prediction_step(const edgefirst_msgs_obstacle_track_t* view);
/** @brief Number of predicted positions. */
uint32_t edgefirst_msgs_obstacle_track_get_prediction_len(const edgefirst_msgs_obstacle_track_t* view);
/**
 * @brief Get the predicted position after @p index + 1 steps.
 *
 * Writes through each of @p x, @p y, @p z that is not NULL.
 * @return 0 on success, -1 on error (errno=EINVAL for NULL @p view or
 *         @p index out of range).
 */
int edgefirst_msgs_obstacle_track_get_prediction(const edgefirst_msgs_obstacle_track_t* view, uint32_t index, double* x, double* y, double* z);
/**
 * @brief Standard deviation in metres of each predicted position.
 * @param out_len Receives the element count (may be NULL).
 * @return Pointer borrowed from the CDR buffer, valid while the view lives.
 */
const float* edgefirst_msgs_obstacle_track_get_prediction_sigma(const edgefirst_msgs_obstacle_track_t* view, size_t* out_len);
/** @} */

/* =========================================================================
 * edgefirst_msgs/ObstacleTrackArray  (buffer-backed)
 * =========================================================================
 */
/**
 * @brief Opaque view over an edgefirst_msgs/ObstacleTrackArray CDR buffer.
 *
 * The tracks of one scan.
 *
 * Experimental: draft schema for testing the navigation prototype; fields,
 * constants and the CDR layout are likely to change, including breaking
 * changes, until the schema is finalized.
 *
 * The header stamp is the stamp of the source scan. The header frame_id is
 * the frame the tracks are expressed in.
 */
typedef struct edgefirst_msgs_obstacle_track_array_t edgefirst_msgs_obstacle_track_array_t;

/**
 * @brief Create an ObstacleTrackArray view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error (errno: EINVAL for NULL data,
 *         EBADMSG for malformed CDR). Free with edgefirst_msgs_obstacle_track_array_free().
 */
edgefirst_msgs_obstacle_track_array_t* edgefirst_msgs_obstacle_track_array_from_cdr(const uint8_t* data, size_t len);

/** @brief Free an ObstacleTrackArray view. NULL-safe. */
void edgefirst_msgs_obstacle_track_array_free(edgefirst_msgs_obstacle_track_array_t* view);

/**
 * @name ObstacleTrackArray getters
 * Each getter returns 0 (or NULL for frame_id) when @p view is NULL.
 * @{
 */
int32_t edgefirst_msgs_obstacle_track_array_get_stamp_sec(const edgefirst_msgs_obstacle_track_array_t* view);
uint32_t edgefirst_msgs_obstacle_track_array_get_stamp_nanosec(const edgefirst_msgs_obstacle_track_array_t* view);
/** @brief Header frame_id; borrowed from the CDR buffer, valid while the view lives. */
const char* edgefirst_msgs_obstacle_track_array_get_frame_id(const edgefirst_msgs_obstacle_track_array_t* view);
/** @brief Number of tracks. */
uint32_t edgefirst_msgs_obstacle_track_array_get_tracks_len(const edgefirst_msgs_obstacle_track_array_t* view);
/**
 * @brief Get a borrowed view of the i-th track.
 * @param view ObstacleTrackArray handle
 * @param index Zero-based index (must be < edgefirst_msgs_obstacle_track_array_get_tracks_len(view))
 * @return Borrowed edgefirst_msgs_obstacle_track_t* whose lifetime is tied to the
 *         ObstacleTrackArray handle, or NULL on error (errno=EINVAL for NULL
 *         @p view or @p index out of range).
 *
 * @warning Do NOT pass the returned pointer to edgefirst_msgs_obstacle_track_free().
 */
const edgefirst_msgs_obstacle_track_t* edgefirst_msgs_obstacle_track_array_get_track(const edgefirst_msgs_obstacle_track_array_t* view, uint32_t index);
/** @} */

/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* edgefirst_msgs_obstacle_track_array_as_cdr(const edgefirst_msgs_obstacle_track_array_t* view, size_t* out_len);

/* =========================================================================
 * edgefirst_msgs/Passage  (buffer-backed)
 * =========================================================================
 */
/**
 * @name Passage constants
 * @{
 */
/** kind values. */
#define EDGEFIRST_MSGS_PASSAGE_KIND_UNKNOWN        0
#define EDGEFIRST_MSGS_PASSAGE_KIND_OPENING        1
#define EDGEFIRST_MSGS_PASSAGE_KIND_SWING          2
#define EDGEFIRST_MSGS_PASSAGE_KIND_DOUBLE_SWING   3
#define EDGEFIRST_MSGS_PASSAGE_KIND_SLIDING        4
#define EDGEFIRST_MSGS_PASSAGE_KIND_DOUBLE_SLIDING 5
#define EDGEFIRST_MSGS_PASSAGE_KIND_RISING         6
#define EDGEFIRST_MSGS_PASSAGE_KIND_REVOLVING      7
/** state values. */
#define EDGEFIRST_MSGS_PASSAGE_STATE_UNKNOWN     0
#define EDGEFIRST_MSGS_PASSAGE_STATE_CLOSED      1
#define EDGEFIRST_MSGS_PASSAGE_STATE_OPENING     2
#define EDGEFIRST_MSGS_PASSAGE_STATE_OPEN        3
#define EDGEFIRST_MSGS_PASSAGE_STATE_CLOSING     4
#define EDGEFIRST_MSGS_PASSAGE_STATE_PARTLY_OPEN 5
/** sources bitmask values. */
#define EDGEFIRST_MSGS_PASSAGE_SOURCE_LIDAR      1
#define EDGEFIRST_MSGS_PASSAGE_SOURCE_CAMERA     2
#define EDGEFIRST_MSGS_PASSAGE_SOURCE_RADAR      4
#define EDGEFIRST_MSGS_PASSAGE_SOURCE_MARKER     8
#define EDGEFIRST_MSGS_PASSAGE_SOURCE_RADIO      16
#define EDGEFIRST_MSGS_PASSAGE_SOURCE_OPERATOR   32
#define EDGEFIRST_MSGS_PASSAGE_SOURCE_MAP        64
#define EDGEFIRST_MSGS_PASSAGE_SOURCE_CONTROLLER 128
/** opens values. */
#define EDGEFIRST_MSGS_PASSAGE_OPENS_UNKNOWN     0
#define EDGEFIRST_MSGS_PASSAGE_OPENS_ON_APPROACH 1
#define EDGEFIRST_MSGS_PASSAGE_OPENS_ON_REQUEST  2
#define EDGEFIRST_MSGS_PASSAGE_OPENS_BY_PUSH     3
#define EDGEFIRST_MSGS_PASSAGE_OPENS_BY_PERSON   4
#define EDGEFIRST_MSGS_PASSAGE_OPENS_NEVER       5
/** @} */

/**
 * @brief Opaque view over an edgefirst_msgs/Passage CDR buffer.
 *
 * A way through that can be open or closed: a door, a gate, a lift door or a
 * barrier. start and end are on the floor, in the frame of the header of the
 * PassageArray that carries the passage.
 *
 * Experimental: draft schema for testing the navigation prototype; fields,
 * constants and the CDR layout are likely to change, including breaking
 * changes, until the schema is finalized.
 *
 * Unknown float fields are NaN; unknown enum fields are 0; an unknown label
 * is "".
 *
 * A handle is either standalone-owned (returned by
 * edgefirst_msgs_passage_from_cdr() and freed with
 * edgefirst_msgs_passage_free()) or parent-borrowed (returned by
 * edgefirst_msgs_passage_array_get_passage()). A parent-borrowed handle is
 * valid while the parent handle lives and must NOT be passed to
 * edgefirst_msgs_passage_free(), which leaves it alone and sets
 * errno=EINVAL.
 */
typedef struct edgefirst_msgs_passage_t edgefirst_msgs_passage_t;

/**
 * @brief Create a Passage view from a standalone CDR buffer.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error (errno: EINVAL for NULL data,
 *         EBADMSG for malformed CDR). Free with edgefirst_msgs_passage_free().
 */
edgefirst_msgs_passage_t* edgefirst_msgs_passage_from_cdr(const uint8_t* data, size_t len);

/**
 * @brief Free a Passage view returned by edgefirst_msgs_passage_from_cdr(). NULL-safe.
 *
 * A parent-borrowed handle is not freed; errno is set to EINVAL.
 */
void edgefirst_msgs_passage_free(edgefirst_msgs_passage_t* view);

/**
 * @name Passage getters
 * Each getter returns 0 (NULL for label) when @p view is NULL.
 * @{
 */
/** @brief Identity of the passage, chosen by its publisher. */
uint32_t edgefirst_msgs_passage_get_id(const edgefirst_msgs_passage_t* view);
/** @brief One of the EDGEFIRST_MSGS_PASSAGE_KIND_* values. */
uint8_t edgefirst_msgs_passage_get_kind(const edgefirst_msgs_passage_t* view);
/** @brief One of the EDGEFIRST_MSGS_PASSAGE_STATE_* values. */
uint8_t edgefirst_msgs_passage_get_state(const edgefirst_msgs_passage_t* view);
/** @brief Bitmask of EDGEFIRST_MSGS_PASSAGE_SOURCE_* values. */
uint8_t edgefirst_msgs_passage_get_sources(const edgefirst_msgs_passage_t* view);
/** @brief One of the EDGEFIRST_MSGS_PASSAGE_OPENS_* values. */
uint8_t edgefirst_msgs_passage_get_opens(const edgefirst_msgs_passage_t* view);
/** @brief Label of the passage's class; borrowed from the CDR buffer, valid while the view lives. */
const char* edgefirst_msgs_passage_get_label(const edgefirst_msgs_passage_t* view);
/** @brief Confidence from 0 to 1 that there is a passage here; NaN when unknown. */
float edgefirst_msgs_passage_get_confidence(const edgefirst_msgs_passage_t* view);
/**
 * @brief First end of the opening; NaN components when unknown.
 *
 * Writes through each of @p x, @p y, @p z that is not NULL. Writes nothing
 * when @p view is NULL.
 */
void edgefirst_msgs_passage_get_start(const edgefirst_msgs_passage_t* view, double* x, double* y, double* z);
/**
 * @brief Second end of the opening; NaN components when unknown.
 *
 * Writes through each of @p x, @p y, @p z that is not NULL. Writes nothing
 * when @p view is NULL.
 */
void edgefirst_msgs_passage_get_end(const edgefirst_msgs_passage_t* view, double* x, double* y, double* z);
/** @brief Width in metres open now; NaN when unknown. */
float edgefirst_msgs_passage_get_clear_width(const edgefirst_msgs_passage_t* view);
/**
 * @brief Angle in radians a leaf turns about its hinge from closed to fully open; NaN when unknown.
 *
 * Positive when the leaf at start opens to the left of the line from start
 * to end. 0 when no leaf swings.
 */
float edgefirst_msgs_passage_get_swing(const edgefirst_msgs_passage_t* view);
/** @brief Angle in radians a leaf is turned from closed now, signed as swing; NaN when unknown. */
float edgefirst_msgs_passage_get_angle(const edgefirst_msgs_passage_t* view);
/** @brief Seconds since the passage was last observed; NaN when unknown. */
float edgefirst_msgs_passage_get_unseen(const edgefirst_msgs_passage_t* view);
/** @brief Seconds since state last changed; NaN when unknown. */
float edgefirst_msgs_passage_get_since_change(const edgefirst_msgs_passage_t* view);
/** @} */

/* =========================================================================
 * edgefirst_msgs/PassageArray  (buffer-backed)
 * =========================================================================
 */
/**
 * @brief Opaque view over an edgefirst_msgs/PassageArray CDR buffer.
 *
 * Every passage one source knows.
 *
 * Experimental: draft schema for testing the navigation prototype; fields,
 * constants and the CDR layout are likely to change, including breaking
 * changes, until the schema is finalized.
 *
 * The header stamp is the time the states are for. The header frame_id is
 * the frame the passages are expressed in. A passage absent from a later
 * array of the same source is no longer known to it.
 */
typedef struct edgefirst_msgs_passage_array_t edgefirst_msgs_passage_array_t;

/**
 * @brief Create a PassageArray view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error (errno: EINVAL for NULL data,
 *         EBADMSG for malformed CDR). Free with edgefirst_msgs_passage_array_free().
 */
edgefirst_msgs_passage_array_t* edgefirst_msgs_passage_array_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a PassageArray view. NULL-safe. */
void edgefirst_msgs_passage_array_free(edgefirst_msgs_passage_array_t* view);

/**
 * @name PassageArray getters
 * Each getter returns 0 (or NULL for frame_id and source) when @p view is NULL.
 * @{
 */
int32_t edgefirst_msgs_passage_array_get_stamp_sec(const edgefirst_msgs_passage_array_t* view);
uint32_t edgefirst_msgs_passage_array_get_stamp_nanosec(const edgefirst_msgs_passage_array_t* view);
/** @brief Header frame_id; borrowed from the CDR buffer, valid while the view lives. */
const char* edgefirst_msgs_passage_array_get_frame_id(const edgefirst_msgs_passage_array_t* view);
/** @brief Name of the publisher; borrowed from the CDR buffer, valid while the view lives. */
const char* edgefirst_msgs_passage_array_get_source(const edgefirst_msgs_passage_array_t* view);
/** @brief Number of passages. */
uint32_t edgefirst_msgs_passage_array_get_passages_len(const edgefirst_msgs_passage_array_t* view);
/**
 * @brief Get a borrowed view of the i-th passage.
 * @param view PassageArray handle
 * @param index Zero-based index (must be < edgefirst_msgs_passage_array_get_passages_len(view))
 * @return Borrowed edgefirst_msgs_passage_t* whose lifetime is tied to the
 *         PassageArray handle, or NULL on error (errno=EINVAL for NULL
 *         @p view or @p index out of range).
 *
 * @warning Do NOT pass the returned pointer to edgefirst_msgs_passage_free().
 */
const edgefirst_msgs_passage_t* edgefirst_msgs_passage_array_get_passage(const edgefirst_msgs_passage_array_t* view, uint32_t index);
/** @} */

/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* edgefirst_msgs_passage_array_as_cdr(const edgefirst_msgs_passage_array_t* view, size_t* out_len);

/* =========================================================================
 * edgefirst_msgs/SurfaceGrid  (buffer-backed)
 * =========================================================================
 */
/**
 * @name SurfaceGrid constants
 * @{
 */
/** cost values. */
#define EDGEFIRST_MSGS_SURFACE_GRID_COST_FREE       0
#define EDGEFIRST_MSGS_SURFACE_GRID_COST_IMPASSABLE 100
/** data values. */
#define EDGEFIRST_MSGS_SURFACE_GRID_CLASS_UNKNOWN 255
/** @} */

/**
 * @brief Opaque view over an edgefirst_msgs/SurfaceGrid CDR buffer.
 *
 * The class of floor surface in each cell of a costmap grid.
 *
 * Experimental: draft schema for testing the navigation prototype; fields,
 * constants and the CDR layout are likely to change, including breaking
 * changes, until the schema is finalized.
 *
 * The header stamp is the stamp of the source scan. The header frame_id is
 * the frame the grid is expressed in. info describes the same cells as the
 * costmap grid of the same stamp. labels and cost have the same length.
 */
typedef struct edgefirst_msgs_surface_grid_t edgefirst_msgs_surface_grid_t;

/**
 * @brief Create a SurfaceGrid view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error (errno: EINVAL for NULL data,
 *         EBADMSG for malformed CDR). Free with edgefirst_msgs_surface_grid_free().
 */
edgefirst_msgs_surface_grid_t* edgefirst_msgs_surface_grid_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a SurfaceGrid view. NULL-safe. */
void edgefirst_msgs_surface_grid_free(edgefirst_msgs_surface_grid_t* view);

/**
 * @name SurfaceGrid getters
 * Each getter returns 0 (or NULL for pointers) when @p view is NULL.
 * @{
 */
int32_t edgefirst_msgs_surface_grid_get_stamp_sec(const edgefirst_msgs_surface_grid_t* view);
uint32_t edgefirst_msgs_surface_grid_get_stamp_nanosec(const edgefirst_msgs_surface_grid_t* view);
/** @brief Header frame_id; borrowed from the CDR buffer, valid while the view lives. */
const char* edgefirst_msgs_surface_grid_get_frame_id(const edgefirst_msgs_surface_grid_t* view);
/**
 * @brief Get the MapMetaData info block of the grid.
 *
 * Writes through each output pointer that is not NULL. Writes nothing when
 * @p view is NULL.
 */
void edgefirst_msgs_surface_grid_get_info(
    const edgefirst_msgs_surface_grid_t* view,
    int32_t* map_load_time_sec, uint32_t* map_load_time_nanosec,
    float* resolution, uint32_t* width, uint32_t* height,
    double* origin_px, double* origin_py, double* origin_pz,
    double* origin_ox, double* origin_oy, double* origin_oz, double* origin_ow);
/** @brief Number of surface class labels. */
uint32_t edgefirst_msgs_surface_grid_get_labels_len(const edgefirst_msgs_surface_grid_t* view);
/**
 * @brief Get the label of the surface class at @p index.
 * @return String borrowed from the CDR buffer, valid while the view lives,
 *         or NULL when @p view is NULL or @p index is out of range
 *         (errno=EINVAL for an index out of range).
 */
const char* edgefirst_msgs_surface_grid_get_label(const edgefirst_msgs_surface_grid_t* view, uint32_t index);
/**
 * @brief Cost of crossing each class, indexed as the labels.
 * @param out_len Receives the element count (may be NULL).
 * @return Pointer borrowed from the CDR buffer, valid while the view lives.
 */
const uint8_t* edgefirst_msgs_surface_grid_get_cost(const edgefirst_msgs_surface_grid_t* view, size_t* out_len);
/**
 * @brief Index into the labels of each cell's class, row-major from the grid's origin.
 * @param out_len Receives the element count (may be NULL).
 * @return Pointer borrowed from the CDR buffer, valid while the view lives.
 */
const uint8_t* edgefirst_msgs_surface_grid_get_data(const edgefirst_msgs_surface_grid_t* view, size_t* out_len);
/** @} */

/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* edgefirst_msgs_surface_grid_as_cdr(const edgefirst_msgs_surface_grid_t* view, size_t* out_len);

/* =========================================================================
 * edgefirst_msgs/LidarInfo  (buffer-backed)
 * =========================================================================
 */
/**
 * @name LidarInfo constants
 * @{
 */
/** time_sync values. */
#define EDGEFIRST_MSGS_LIDAR_INFO_TIME_SYNC_UNKNOWN 0
#define EDGEFIRST_MSGS_LIDAR_INFO_TIME_SYNC_NONE    1
#define EDGEFIRST_MSGS_LIDAR_INFO_TIME_SYNC_PTP     2
#define EDGEFIRST_MSGS_LIDAR_INFO_TIME_SYNC_GPTP    3
/** @} */

/**
 * @brief Opaque view over an edgefirst_msgs/LidarInfo CDR buffer.
 *
 * What a LiDAR is, how it is configured and what it is known to do.
 *
 * Experimental: draft schema for testing the navigation prototype; fields,
 * constants and the CDR layout are likely to change, including breaking
 * changes, until the schema is finalized.
 *
 * The header frame_id is the frame of the sensor's points. Angles are in
 * radians in that frame: azimuth about z from x towards y, elevation up from
 * the x-y plane. Unknown text is "", unknown float fields are NaN, unknown
 * counts and enum fields are 0.
 */
typedef struct edgefirst_msgs_lidar_info_t edgefirst_msgs_lidar_info_t;

/**
 * @brief Create a LidarInfo view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error (errno: EINVAL for NULL data,
 *         EBADMSG for malformed CDR). Free with edgefirst_msgs_lidar_info_free().
 */
edgefirst_msgs_lidar_info_t* edgefirst_msgs_lidar_info_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a LidarInfo view. NULL-safe. */
void edgefirst_msgs_lidar_info_free(edgefirst_msgs_lidar_info_t* view);

/**
 * @name LidarInfo getters
 * Each getter returns 0 (or NULL for pointers) when @p view is NULL. Strings
 * and arrays are borrowed from the CDR buffer and valid while the view lives.
 * @{
 */
int32_t edgefirst_msgs_lidar_info_get_stamp_sec(const edgefirst_msgs_lidar_info_t* view);
uint32_t edgefirst_msgs_lidar_info_get_stamp_nanosec(const edgefirst_msgs_lidar_info_t* view);
/** @brief Header frame_id. */
const char* edgefirst_msgs_lidar_info_get_frame_id(const edgefirst_msgs_lidar_info_t* view);
/** @brief Family of the device. */
const char* edgefirst_msgs_lidar_info_get_family(const edgefirst_msgs_lidar_info_t* view);
/** @brief Model of the device. */
const char* edgefirst_msgs_lidar_info_get_model(const edgefirst_msgs_lidar_info_t* view);
/** @brief Serial number of the device. */
const char* edgefirst_msgs_lidar_info_get_serial(const edgefirst_msgs_lidar_info_t* view);
/** @brief Firmware version of the device. */
const char* edgefirst_msgs_lidar_info_get_firmware(const edgefirst_msgs_lidar_info_t* view);
/** @brief Number of parameter names. */
uint32_t edgefirst_msgs_lidar_info_get_parameter_names_len(const edgefirst_msgs_lidar_info_t* view);
/**
 * @brief Get the parameter name at @p index.
 * @return Borrowed string, or NULL when @p view is NULL or @p index is out
 *         of range (errno=EINVAL for an index out of range).
 */
const char* edgefirst_msgs_lidar_info_get_parameter_name(const edgefirst_msgs_lidar_info_t* view, uint32_t index);
/** @brief Number of parameter values. */
uint32_t edgefirst_msgs_lidar_info_get_parameter_values_len(const edgefirst_msgs_lidar_info_t* view);
/**
 * @brief Get the value, as text, of the parameter at @p index.
 * @return Borrowed string, or NULL when @p view is NULL or @p index is out
 *         of range (errno=EINVAL for an index out of range).
 */
const char* edgefirst_msgs_lidar_info_get_parameter_value(const edgefirst_msgs_lidar_info_t* view, uint32_t index);
/** @brief One of the EDGEFIRST_MSGS_LIDAR_INFO_TIME_SYNC_* values. */
uint8_t edgefirst_msgs_lidar_info_get_time_sync(const edgefirst_msgs_lidar_info_t* view);
/** @brief Scans per second; NaN when unknown. */
float edgefirst_msgs_lidar_info_get_scan_rate(const edgefirst_msgs_lidar_info_t* view);
/** @brief Seconds from the first point of a scan to its last; NaN when unknown. */
float edgefirst_msgs_lidar_info_get_scan_duration(const edgefirst_msgs_lidar_info_t* view);
/** @brief Most points a scan holds. */
uint32_t edgefirst_msgs_lidar_info_get_points(const edgefirst_msgs_lidar_info_t* view);
/** @brief Points in a row of an organized scan; 0 when the scan is not organized. */
uint32_t edgefirst_msgs_lidar_info_get_columns(const edgefirst_msgs_lidar_info_t* view);
/** @brief Rows of an organized scan; 0 when the scan is not organized. */
uint32_t edgefirst_msgs_lidar_info_get_rows(const edgefirst_msgs_lidar_info_t* view);
/** @brief Returns kept for each ray. */
uint8_t edgefirst_msgs_lidar_info_get_returns(const edgefirst_msgs_lidar_info_t* view);
/** @brief Nearest range measured, in metres; NaN when unknown. */
float edgefirst_msgs_lidar_info_get_range_min(const edgefirst_msgs_lidar_info_t* view);
/** @brief Farthest range measured, in metres; NaN when unknown. */
float edgefirst_msgs_lidar_info_get_range_max(const edgefirst_msgs_lidar_info_t* view);
/** @brief Lower bound of the horizontal field of view, in radians; NaN when unknown. */
float edgefirst_msgs_lidar_info_get_azimuth_min(const edgefirst_msgs_lidar_info_t* view);
/** @brief Upper bound of the horizontal field of view, in radians; NaN when unknown. */
float edgefirst_msgs_lidar_info_get_azimuth_max(const edgefirst_msgs_lidar_info_t* view);
/** @brief Lower bound of the vertical field of view where it is widest, in radians; NaN when unknown. */
float edgefirst_msgs_lidar_info_get_elevation_min(const edgefirst_msgs_lidar_info_t* view);
/** @brief Upper bound of the vertical field of view where it is widest, in radians; NaN when unknown. */
float edgefirst_msgs_lidar_info_get_elevation_max(const edgefirst_msgs_lidar_info_t* view);
/** @brief Angle in radians between the entries of elevation_low and elevation_high; 0 when the field of view is a rectangle. */
float edgefirst_msgs_lidar_info_get_azimuth_step(const edgefirst_msgs_lidar_info_t* view);
/**
 * @brief Lowest ray at azimuth_min, azimuth_min + azimuth_step, and so on, in radians.
 * @param out_len Receives the element count (may be NULL).
 */
const float* edgefirst_msgs_lidar_info_get_elevation_low(const edgefirst_msgs_lidar_info_t* view, size_t* out_len);
/**
 * @brief Highest ray at the same azimuths as elevation_low, in radians.
 * @param out_len Receives the element count (may be NULL).
 */
const float* edgefirst_msgs_lidar_info_get_elevation_high(const edgefirst_msgs_lidar_info_t* view, size_t* out_len);
/** @} */

/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* edgefirst_msgs_lidar_info_as_cdr(const edgefirst_msgs_lidar_info_t* view, size_t* out_len);

/* =========================================================================
 * edgefirst_msgs/ControllerStatus  (buffer-backed)
 * =========================================================================
 */
/**
 * @name ControllerStatus constants
 * @{
 */
/** mode values. */
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_MODE_UNKNOWN 0
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_MODE_WATCH   1
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_MODE_DRIVE   2
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_MODE_PREVIEW 3
/** state values. */
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_STATE_UNKNOWN    0
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_STATE_IDLE       1
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_STATE_FOLLOWING  2
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_STATE_YIELDING   3
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_STATE_BLOCKED    4
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_STATE_ARRIVED    5
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_STATE_PAUSED     6
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_STATE_HOLDING    7
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_STATE_AT_PASSAGE 8
/** owner values. */
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_OWNER_NONE          0
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_OWNER_NAVIGATION    1
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_OWNER_FOLLOW        2
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_OWNER_TELEOP        3
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_OWNER_OPERATOR_STOP 4
/** robot_mode values. */
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_ROBOT_MODE_UNKNOWN 0
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_ROBOT_MODE_MANUAL  1
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_ROBOT_MODE_AUTO    2
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_ROBOT_MODE_HOLD    3
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_ROBOT_MODE_ESTOP   4
/** verdict values. */
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_VERDICT_UNKNOWN 0
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_VERDICT_ADMIT   1
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_VERDICT_SLOWED  2
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_VERDICT_STOPPED 3
/** speed_cap_term values. */
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_TERM_NONE        0
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_TERM_ROBOT_LIMIT 1
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_TERM_PLANNER     2
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_TERM_CURVATURE   3
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_TERM_CLEARANCE   4
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_TERM_APPROACH    5
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_TERM_GUARD       6
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_TERM_TARGET      7
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_TERM_SEEN_FLOOR  8
#define EDGEFIRST_MSGS_CONTROLLER_STATUS_TERM_PASSAGE     9
/** @} */

/**
 * @brief Opaque view over an edgefirst_msgs/ControllerStatus CDR buffer.
 *
 * Counters and state published by the controller service each control cycle.
 *
 * Experimental: draft schema for testing the navigation prototype; fields,
 * constants and the CDR layout are likely to change, including breaking
 * changes, until the schema is finalized.
 *
 * The header stamp is the time of the control cycle. The header frame_id is
 * the frame of the robot's base; the twists are expressed in it. Counters
 * count from reset_stamp. Unknown float fields are NaN; unknown enum fields
 * are 0. A Reason with code 0 is no reason.
 */
typedef struct edgefirst_msgs_controller_status_t edgefirst_msgs_controller_status_t;

/**
 * @brief Create a ControllerStatus view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the returned handle)
 * @param len Length of data
 * @return Opaque handle or NULL on error (errno: EINVAL for NULL data,
 *         EBADMSG for malformed CDR). Free with edgefirst_msgs_controller_status_free().
 */
edgefirst_msgs_controller_status_t* edgefirst_msgs_controller_status_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a ControllerStatus view. NULL-safe. */
void edgefirst_msgs_controller_status_free(edgefirst_msgs_controller_status_t* view);

/**
 * @name ControllerStatus getters
 * Each getter returns 0 (or NULL for frame_id) when @p view is NULL.
 * @{
 */
int32_t edgefirst_msgs_controller_status_get_stamp_sec(const edgefirst_msgs_controller_status_t* view);
uint32_t edgefirst_msgs_controller_status_get_stamp_nanosec(const edgefirst_msgs_controller_status_t* view);
/** @brief Header frame_id; borrowed from the CDR buffer, valid while the view lives. */
const char* edgefirst_msgs_controller_status_get_frame_id(const edgefirst_msgs_controller_status_t* view);
int32_t edgefirst_msgs_controller_status_get_reset_stamp_sec(const edgefirst_msgs_controller_status_t* view);
uint32_t edgefirst_msgs_controller_status_get_reset_stamp_nanosec(const edgefirst_msgs_controller_status_t* view);
/** @brief Commands stopped by the guard. */
uint32_t edgefirst_msgs_controller_status_get_stops(const edgefirst_msgs_controller_status_t* view);
/** @brief Commands slowed by the guard. */
uint32_t edgefirst_msgs_controller_status_get_slowdowns(const edgefirst_msgs_controller_status_t* view);
/** @brief Times the robot stopped short to let a tracked obstacle pass. */
uint32_t edgefirst_msgs_controller_status_get_waits(const edgefirst_msgs_controller_status_t* view);
/** @brief Times the supervisor entered EDGEFIRST_MSGS_CONTROLLER_STATUS_STATE_BLOCKED. */
uint32_t edgefirst_msgs_controller_status_get_blocks(const edgefirst_msgs_controller_status_t* view);
/** @brief One of the EDGEFIRST_MSGS_CONTROLLER_STATUS_MODE_* values. */
uint8_t edgefirst_msgs_controller_status_get_mode(const edgefirst_msgs_controller_status_t* view);
/** @brief One of the EDGEFIRST_MSGS_CONTROLLER_STATUS_STATE_* values. */
uint8_t edgefirst_msgs_controller_status_get_state(const edgefirst_msgs_controller_status_t* view);
/** @brief One of the EDGEFIRST_MSGS_CONTROLLER_STATUS_OWNER_* values. */
uint8_t edgefirst_msgs_controller_status_get_owner(const edgefirst_msgs_controller_status_t* view);
/** @brief One of the EDGEFIRST_MSGS_CONTROLLER_STATUS_ROBOT_MODE_* values. */
uint8_t edgefirst_msgs_controller_status_get_robot_mode(const edgefirst_msgs_controller_status_t* view);
/** @brief One of the EDGEFIRST_MSGS_CONTROLLER_STATUS_VERDICT_* values. */
uint8_t edgefirst_msgs_controller_status_get_verdict(const edgefirst_msgs_controller_status_t* view);
/** @brief One of the EDGEFIRST_MSGS_CONTROLLER_STATUS_TERM_* values. */
uint8_t edgefirst_msgs_controller_status_get_speed_cap_term(const edgefirst_msgs_controller_status_t* view);
/** @brief Speed in m/s the follower is held to; NaN when there is none. */
float edgefirst_msgs_controller_status_get_speed_cap(const edgefirst_msgs_controller_status_t* view);
/** @brief Distance in metres the swept footprint is clear for; NaN when unknown. */
float edgefirst_msgs_controller_status_get_free_distance(const edgefirst_msgs_controller_status_t* view);
/** @brief Distance in metres of the base from the path; NaN when there is no path. */
float edgefirst_msgs_controller_status_get_cross_track_error(const edgefirst_msgs_controller_status_t* view);
/** @brief Distance in metres from the base to the goal; NaN when there is no goal. */
float edgefirst_msgs_controller_status_get_goal_distance(const edgefirst_msgs_controller_status_t* view);
/** @brief Bearing in radians of the target's position from the way the base faces, positive to the left; NaN when there is no target. */
float edgefirst_msgs_controller_status_get_target_bearing(const edgefirst_msgs_controller_status_t* view);
/**
 * @brief Command asked for by the owner; NaN components when there is none.
 *
 * Linear components are in m/s and angular components in rad/s. Writes
 * through each output pointer that is not NULL. Writes nothing when
 * @p view is NULL.
 */
void edgefirst_msgs_controller_status_get_requested(const edgefirst_msgs_controller_status_t* view,
    double* lx, double* ly, double* lz,
    double* ax, double* ay, double* az);
/**
 * @brief Command sent to the robot; NaN components when there is none.
 *
 * Linear components are in m/s and angular components in rad/s. Writes
 * through each output pointer that is not NULL. Writes nothing when
 * @p view is NULL.
 */
void edgefirst_msgs_controller_status_get_sent(const edgefirst_msgs_controller_status_t* view,
    double* lx, double* ly, double* lz,
    double* ax, double* ay, double* az);
/**
 * @brief Motion the robot reports; NaN components when unknown.
 *
 * Linear components are in m/s and angular components in rad/s. Writes
 * through each output pointer that is not NULL. Writes nothing when
 * @p view is NULL.
 */
void edgefirst_msgs_controller_status_get_measured(const edgefirst_msgs_controller_status_t* view,
    double* lx, double* ly, double* lz,
    double* ax, double* ay, double* az);
/**
 * @brief Why the latest command was stopped or slowed, or why the state is not EDGEFIRST_MSGS_CONTROLLER_STATUS_STATE_FOLLOWING; code 0 when neither.
 * @return Borrowed edgefirst_msgs_reason_t* whose lifetime is tied to the
 *         ControllerStatus handle, or NULL when @p view is NULL (errno=EINVAL).
 *
 * @warning Do NOT pass the returned pointer to edgefirst_msgs_reason_free().
 */
const edgefirst_msgs_reason_t* edgefirst_msgs_controller_status_get_reason(const edgefirst_msgs_controller_status_t* view);
/** @} */

/** @brief Borrow raw CDR bytes from the handle. */
const uint8_t* edgefirst_msgs_controller_status_as_cdr(const edgefirst_msgs_controller_status_t* view, size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - Mask (builder, 3.2.0+)
 * ========================================================================= */
typedef struct edgefirst_msgs_mask_builder_s edgefirst_msgs_mask_builder_t;
edgefirst_msgs_mask_builder_t* edgefirst_msgs_mask_builder_new(void);
void edgefirst_msgs_mask_builder_free(edgefirst_msgs_mask_builder_t* b);
void edgefirst_msgs_mask_builder_set_height(edgefirst_msgs_mask_builder_t* b, uint32_t v);
void edgefirst_msgs_mask_builder_set_width(edgefirst_msgs_mask_builder_t* b, uint32_t v);
void edgefirst_msgs_mask_builder_set_length(edgefirst_msgs_mask_builder_t* b, uint32_t v);
int  edgefirst_msgs_mask_builder_set_encoding(edgefirst_msgs_mask_builder_t* b, const char* s);
/** BORROWED — caller keeps `data` valid until next setter / build / free.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  edgefirst_msgs_mask_builder_set_mask(edgefirst_msgs_mask_builder_t* b,
                               const uint8_t* data, size_t len);
void edgefirst_msgs_mask_builder_set_boxed(edgefirst_msgs_mask_builder_t* b, bool v);
int  edgefirst_msgs_mask_builder_build(edgefirst_msgs_mask_builder_t* b,
                            uint8_t** out_bytes, size_t* out_len);
int  edgefirst_msgs_mask_builder_encode_into(edgefirst_msgs_mask_builder_t* b,
                                  uint8_t* buf, size_t cap, size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - LocalTime (builder, 3.2.0+)
 * ========================================================================= */
typedef struct edgefirst_msgs_local_time_builder_s edgefirst_msgs_local_time_builder_t;
edgefirst_msgs_local_time_builder_t* edgefirst_msgs_local_time_builder_new(void);
void edgefirst_msgs_local_time_builder_free(edgefirst_msgs_local_time_builder_t* b);
void edgefirst_msgs_local_time_builder_set_stamp(edgefirst_msgs_local_time_builder_t* b,
                                      int32_t sec, uint32_t nsec);
int  edgefirst_msgs_local_time_builder_set_frame_id(edgefirst_msgs_local_time_builder_t* b,
                                         const char* s);
void edgefirst_msgs_local_time_builder_set_date(edgefirst_msgs_local_time_builder_t* b,
                                     uint16_t year, uint8_t month, uint8_t day);
void edgefirst_msgs_local_time_builder_set_time(edgefirst_msgs_local_time_builder_t* b,
                                     int32_t sec, uint32_t nsec);
void edgefirst_msgs_local_time_builder_set_timezone(edgefirst_msgs_local_time_builder_t* b, int16_t v);
int  edgefirst_msgs_local_time_builder_build(edgefirst_msgs_local_time_builder_t* b,
                                  uint8_t** out_bytes, size_t* out_len);
int  edgefirst_msgs_local_time_builder_encode_into(edgefirst_msgs_local_time_builder_t* b,
                                        uint8_t* buf, size_t cap,
                                        size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - RadarCube (builder, 3.2.0+)
 * ========================================================================= */
typedef struct edgefirst_msgs_radar_cube_builder_s edgefirst_msgs_radar_cube_builder_t;
edgefirst_msgs_radar_cube_builder_t* edgefirst_msgs_radar_cube_builder_new(void);
void edgefirst_msgs_radar_cube_builder_free(edgefirst_msgs_radar_cube_builder_t* b);
void edgefirst_msgs_radar_cube_builder_set_stamp(edgefirst_msgs_radar_cube_builder_t* b,
                                      int32_t sec, uint32_t nsec);
int  edgefirst_msgs_radar_cube_builder_set_frame_id(edgefirst_msgs_radar_cube_builder_t* b,
                                         const char* s);
void edgefirst_msgs_radar_cube_builder_set_timestamp(edgefirst_msgs_radar_cube_builder_t* b, uint64_t v);
/** BORROWED — caller keeps pointer valid until next setter / build / free.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  edgefirst_msgs_radar_cube_builder_set_layout(edgefirst_msgs_radar_cube_builder_t* b,
                                       const uint8_t* data, size_t len);
/** BORROWED.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  edgefirst_msgs_radar_cube_builder_set_shape(edgefirst_msgs_radar_cube_builder_t* b,
                                      const uint16_t* data, size_t len);
/** BORROWED.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  edgefirst_msgs_radar_cube_builder_set_scales(edgefirst_msgs_radar_cube_builder_t* b,
                                       const float* data, size_t len);
/** BORROWED.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  edgefirst_msgs_radar_cube_builder_set_cube(edgefirst_msgs_radar_cube_builder_t* b,
                                     const int16_t* data, size_t len);
void edgefirst_msgs_radar_cube_builder_set_is_complex(edgefirst_msgs_radar_cube_builder_t* b, bool v);
int  edgefirst_msgs_radar_cube_builder_build(edgefirst_msgs_radar_cube_builder_t* b,
                                  uint8_t** out_bytes, size_t* out_len);
int  edgefirst_msgs_radar_cube_builder_encode_into(edgefirst_msgs_radar_cube_builder_t* b,
                                        uint8_t* buf, size_t cap,
                                        size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - RadarInfo (builder, 3.2.0+)
 * ========================================================================= */
typedef struct edgefirst_msgs_radar_info_builder_s edgefirst_msgs_radar_info_builder_t;
edgefirst_msgs_radar_info_builder_t* edgefirst_msgs_radar_info_builder_new(void);
void edgefirst_msgs_radar_info_builder_free(edgefirst_msgs_radar_info_builder_t* b);
void edgefirst_msgs_radar_info_builder_set_stamp(edgefirst_msgs_radar_info_builder_t* b,
                                      int32_t sec, uint32_t nsec);
int  edgefirst_msgs_radar_info_builder_set_frame_id(edgefirst_msgs_radar_info_builder_t* b,
                                         const char* s);
int  edgefirst_msgs_radar_info_builder_set_center_frequency(edgefirst_msgs_radar_info_builder_t* b,
                                                 const char* s);
int  edgefirst_msgs_radar_info_builder_set_frequency_sweep(edgefirst_msgs_radar_info_builder_t* b,
                                                const char* s);
int  edgefirst_msgs_radar_info_builder_set_range_toggle(edgefirst_msgs_radar_info_builder_t* b,
                                             const char* s);
int  edgefirst_msgs_radar_info_builder_set_detection_sensitivity(edgefirst_msgs_radar_info_builder_t* b,
                                                      const char* s);
void edgefirst_msgs_radar_info_builder_set_cube(edgefirst_msgs_radar_info_builder_t* b, bool v);
int  edgefirst_msgs_radar_info_builder_build(edgefirst_msgs_radar_info_builder_t* b,
                                  uint8_t** out_bytes, size_t* out_len);
int  edgefirst_msgs_radar_info_builder_encode_into(edgefirst_msgs_radar_info_builder_t* b,
                                        uint8_t* buf, size_t cap,
                                        size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - Track (builder, 3.2.0+)
 * ========================================================================= */
typedef struct edgefirst_msgs_track_builder_s edgefirst_msgs_track_builder_t;
edgefirst_msgs_track_builder_t* edgefirst_msgs_track_builder_new(void);
void edgefirst_msgs_track_builder_free(edgefirst_msgs_track_builder_t* b);
int  edgefirst_msgs_track_builder_set_id(edgefirst_msgs_track_builder_t* b, const char* s);
void edgefirst_msgs_track_builder_set_lifetime(edgefirst_msgs_track_builder_t* b, int32_t v);
void edgefirst_msgs_track_builder_set_created(edgefirst_msgs_track_builder_t* b,
                                   int32_t sec, uint32_t nsec);
int  edgefirst_msgs_track_builder_build(edgefirst_msgs_track_builder_t* b,
                             uint8_t** out_bytes, size_t* out_len);
int  edgefirst_msgs_track_builder_encode_into(edgefirst_msgs_track_builder_t* b,
                                   uint8_t* buf, size_t cap, size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - DetectBox / shared descriptors (builder, 3.2.0+)
 * ========================================================================= */
/**
 * C-POD descriptor for a DetectBox element. Used both for the standalone
 * DetectBox builder and for the `boxes` sequence on Detect and Model.
 *
 * `label` and `track_id` are BORROWED NUL-terminated C strings: the backing
 * storage must remain valid until the consuming builder is finalised
 * (build / encode_into) or freed.
 *
 * Both `label` and `track_id` must be valid non-NULL NUL-terminated UTF-8
 * strings; NULL or invalid UTF-8 causes the subsequent `build` /
 * `encode_into` call to fail with `-1` and `errno = EINVAL`.
 */
typedef struct edgefirst_msgs_detect_box_elem_s {
    float    center_x;
    float    center_y;
    float    width;
    float    height;
    const char* label;
    float    score;
    float    distance;
    float    speed;
    const char* track_id;
    int32_t  track_lifetime;
    int32_t  track_created_sec;
    uint32_t track_created_nanosec;
} edgefirst_msgs_detect_box_elem_t;

typedef struct edgefirst_msgs_detect_box_builder_s edgefirst_msgs_detect_box_builder_t;
edgefirst_msgs_detect_box_builder_t* edgefirst_msgs_detect_box_builder_new(void);
void edgefirst_msgs_detect_box_builder_free(edgefirst_msgs_detect_box_builder_t* b);
void edgefirst_msgs_detect_box_builder_set_center_x(edgefirst_msgs_detect_box_builder_t* b, float v);
void edgefirst_msgs_detect_box_builder_set_center_y(edgefirst_msgs_detect_box_builder_t* b, float v);
void edgefirst_msgs_detect_box_builder_set_width(edgefirst_msgs_detect_box_builder_t* b, float v);
void edgefirst_msgs_detect_box_builder_set_height(edgefirst_msgs_detect_box_builder_t* b, float v);
int  edgefirst_msgs_detect_box_builder_set_label(edgefirst_msgs_detect_box_builder_t* b, const char* s);
void edgefirst_msgs_detect_box_builder_set_score(edgefirst_msgs_detect_box_builder_t* b, float v);
void edgefirst_msgs_detect_box_builder_set_distance(edgefirst_msgs_detect_box_builder_t* b, float v);
void edgefirst_msgs_detect_box_builder_set_speed(edgefirst_msgs_detect_box_builder_t* b, float v);
int  edgefirst_msgs_detect_box_builder_set_track_id(edgefirst_msgs_detect_box_builder_t* b,
                                         const char* s);
void edgefirst_msgs_detect_box_builder_set_track_lifetime(edgefirst_msgs_detect_box_builder_t* b,
                                               int32_t v);
void edgefirst_msgs_detect_box_builder_set_track_created(edgefirst_msgs_detect_box_builder_t* b,
                                              int32_t sec, uint32_t nsec);
int  edgefirst_msgs_detect_box_builder_build(edgefirst_msgs_detect_box_builder_t* b,
                                  uint8_t** out_bytes, size_t* out_len);
int  edgefirst_msgs_detect_box_builder_encode_into(edgefirst_msgs_detect_box_builder_t* b,
                                        uint8_t* buf, size_t cap,
                                        size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - Detect (builder, 3.2.0+)
 * ========================================================================= */
typedef struct edgefirst_msgs_detect_builder_s edgefirst_msgs_detect_builder_t;
edgefirst_msgs_detect_builder_t* edgefirst_msgs_detect_builder_new(void);
void edgefirst_msgs_detect_builder_free(edgefirst_msgs_detect_builder_t* b);
void edgefirst_msgs_detect_builder_set_stamp(edgefirst_msgs_detect_builder_t* b,
                                  int32_t sec, uint32_t nsec);
int  edgefirst_msgs_detect_builder_set_frame_id(edgefirst_msgs_detect_builder_t* b, const char* s);
void edgefirst_msgs_detect_builder_set_input_timestamp(edgefirst_msgs_detect_builder_t* b,
                                            int32_t sec, uint32_t nsec);
void edgefirst_msgs_detect_builder_set_model_time(edgefirst_msgs_detect_builder_t* b,
                                       int32_t sec, uint32_t nsec);
void edgefirst_msgs_detect_builder_set_output_time(edgefirst_msgs_detect_builder_t* b,
                                        int32_t sec, uint32_t nsec);
/** BORROWED — each element's label/track_id must remain valid until next
 *  setter, build, encode_into, or free.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  edgefirst_msgs_detect_builder_set_boxes(edgefirst_msgs_detect_builder_t* b,
                                  const edgefirst_msgs_detect_box_elem_t* boxes,
                                  size_t count);
int  edgefirst_msgs_detect_builder_build(edgefirst_msgs_detect_builder_t* b,
                              uint8_t** out_bytes, size_t* out_len);
int  edgefirst_msgs_detect_builder_encode_into(edgefirst_msgs_detect_builder_t* b,
                                    uint8_t* buf, size_t cap, size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - Model (builder, 3.2.0+)
 * ========================================================================= */
/**
 * C-POD descriptor for a Mask element used by the `masks` sequence on
 * Model. `encoding` and `mask` are BORROWED; both must remain valid until
 * the consuming builder is finalised or freed.
 *
 * `encoding` must be a valid non-NULL NUL-terminated UTF-8 string; NULL
 * or invalid UTF-8 causes the subsequent `build` / `encode_into` call
 * to fail with `-1` and `errno = EINVAL`. `mask == NULL` with
 * `mask_len > 0` is likewise rejected.
 */
typedef struct edgefirst_msgs_mask_elem_s {
    uint32_t height;
    uint32_t width;
    uint32_t length;
    const char* encoding;
    const uint8_t* mask;
    size_t   mask_len;
    bool     boxed;
} edgefirst_msgs_mask_elem_t;

typedef struct edgefirst_msgs_model_builder_s edgefirst_msgs_model_builder_t;
edgefirst_msgs_model_builder_t* edgefirst_msgs_model_builder_new(void);
void edgefirst_msgs_model_builder_free(edgefirst_msgs_model_builder_t* b);
void edgefirst_msgs_model_builder_set_stamp(edgefirst_msgs_model_builder_t* b,
                                 int32_t sec, uint32_t nsec);
int  edgefirst_msgs_model_builder_set_frame_id(edgefirst_msgs_model_builder_t* b, const char* s);
void edgefirst_msgs_model_builder_set_input_time(edgefirst_msgs_model_builder_t* b,
                                      int32_t sec, uint32_t nsec);
void edgefirst_msgs_model_builder_set_model_time(edgefirst_msgs_model_builder_t* b,
                                      int32_t sec, uint32_t nsec);
void edgefirst_msgs_model_builder_set_output_time(edgefirst_msgs_model_builder_t* b,
                                       int32_t sec, uint32_t nsec);
void edgefirst_msgs_model_builder_set_decode_time(edgefirst_msgs_model_builder_t* b,
                                       int32_t sec, uint32_t nsec);
/** BORROWED — see edgefirst_msgs_detect_builder_set_boxes.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  edgefirst_msgs_model_builder_set_boxes(edgefirst_msgs_model_builder_t* b,
                                 const edgefirst_msgs_detect_box_elem_t* boxes,
                                 size_t count);
/** BORROWED — each element's encoding/mask must remain valid.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  edgefirst_msgs_model_builder_set_masks(edgefirst_msgs_model_builder_t* b,
                                 const edgefirst_msgs_mask_elem_t* masks,
                                 size_t count);
int  edgefirst_msgs_model_builder_build(edgefirst_msgs_model_builder_t* b,
                             uint8_t** out_bytes, size_t* out_len);
int  edgefirst_msgs_model_builder_encode_into(edgefirst_msgs_model_builder_t* b,
                                   uint8_t* buf, size_t cap, size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - ModelInfo (builder, 3.2.0+)
 * ========================================================================= */
typedef struct edgefirst_msgs_model_info_builder_s edgefirst_msgs_model_info_builder_t;
edgefirst_msgs_model_info_builder_t* edgefirst_msgs_model_info_builder_new(void);
void edgefirst_msgs_model_info_builder_free(edgefirst_msgs_model_info_builder_t* b);
void edgefirst_msgs_model_info_builder_set_stamp(edgefirst_msgs_model_info_builder_t* b,
                                      int32_t sec, uint32_t nsec);
int  edgefirst_msgs_model_info_builder_set_frame_id(edgefirst_msgs_model_info_builder_t* b,
                                         const char* s);
/** BORROWED until next setter / build / free.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  edgefirst_msgs_model_info_builder_set_input_shape(edgefirst_msgs_model_info_builder_t* b,
                                            const uint32_t* data, size_t len);
/** @deprecated Legacy ModelInfo numbering; use edgefirst_msgs_model_info_builder_set_input_dtype(). */
void edgefirst_msgs_model_info_builder_set_input_type(edgefirst_msgs_model_info_builder_t* b, uint8_t v);
/**
 * Set the input HAL dtype code (EDGEFIRST_MSGS_MODEL_INFO_DTYPE_*). The
 * builder also writes the matching legacy input_type. Takes precedence over
 * edgefirst_msgs_model_info_builder_set_input_type().
 */
void edgefirst_msgs_model_info_builder_set_input_dtype(edgefirst_msgs_model_info_builder_t* b, uint8_t v);
/** BORROWED until next setter / build / free.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  edgefirst_msgs_model_info_builder_set_output_shape(edgefirst_msgs_model_info_builder_t* b,
                                             const uint32_t* data, size_t len);
/** @deprecated Legacy ModelInfo numbering; use edgefirst_msgs_model_info_builder_set_output_dtype(). */
void edgefirst_msgs_model_info_builder_set_output_type(edgefirst_msgs_model_info_builder_t* b, uint8_t v);
/**
 * Set the output HAL dtype code (EDGEFIRST_MSGS_MODEL_INFO_DTYPE_*). The
 * builder also writes the matching legacy output_type. Takes precedence over
 * edgefirst_msgs_model_info_builder_set_output_type().
 */
void edgefirst_msgs_model_info_builder_set_output_dtype(edgefirst_msgs_model_info_builder_t* b, uint8_t v);
/**
 * Set the labels sequence. Each C string is copied into builder-owned
 * storage, so the caller's array and strings need only remain valid for the
 * duration of this call.
 * @return 0 on success, -1 on error (errno EINVAL for NULL handle or
 *         NULL element when count > 0).
 */
int  edgefirst_msgs_model_info_builder_set_labels(edgefirst_msgs_model_info_builder_t* b,
                                       const char* const* labels,
                                       size_t count);
int  edgefirst_msgs_model_info_builder_set_model_type(edgefirst_msgs_model_info_builder_t* b,
                                           const char* s);
int  edgefirst_msgs_model_info_builder_set_model_format(edgefirst_msgs_model_info_builder_t* b,
                                             const char* s);
int  edgefirst_msgs_model_info_builder_set_model_name(edgefirst_msgs_model_info_builder_t* b,
                                           const char* s);
int  edgefirst_msgs_model_info_builder_build(edgefirst_msgs_model_info_builder_t* b,
                                  uint8_t** out_bytes, size_t* out_len);
int  edgefirst_msgs_model_info_builder_encode_into(edgefirst_msgs_model_info_builder_t* b,
                                        uint8_t* buf, size_t cap,
                                        size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - Vibration (builder, 3.2.0+)
 * ========================================================================= */
typedef struct edgefirst_msgs_vibration_builder_s edgefirst_msgs_vibration_builder_t;
edgefirst_msgs_vibration_builder_t* edgefirst_msgs_vibration_builder_new(void);
void edgefirst_msgs_vibration_builder_free(edgefirst_msgs_vibration_builder_t* b);
void edgefirst_msgs_vibration_builder_set_stamp(edgefirst_msgs_vibration_builder_t* b,
                                     int32_t sec, uint32_t nsec);
int  edgefirst_msgs_vibration_builder_set_frame_id(edgefirst_msgs_vibration_builder_t* b,
                                        const char* s);
void edgefirst_msgs_vibration_builder_set_vibration(edgefirst_msgs_vibration_builder_t* b,
                                         double x, double y, double z);
void edgefirst_msgs_vibration_builder_set_band_lower_hz(edgefirst_msgs_vibration_builder_t* b, float v);
void edgefirst_msgs_vibration_builder_set_band_upper_hz(edgefirst_msgs_vibration_builder_t* b, float v);
void edgefirst_msgs_vibration_builder_set_measurement_type(edgefirst_msgs_vibration_builder_t* b, uint8_t v);
void edgefirst_msgs_vibration_builder_set_unit(edgefirst_msgs_vibration_builder_t* b, uint8_t v);
/** BORROWED until next setter / build / free.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  edgefirst_msgs_vibration_builder_set_clipping(edgefirst_msgs_vibration_builder_t* b,
                                        const uint32_t* data, size_t len);
int  edgefirst_msgs_vibration_builder_build(edgefirst_msgs_vibration_builder_t* b,
                                 uint8_t** out_bytes, size_t* out_len);
int  edgefirst_msgs_vibration_builder_encode_into(edgefirst_msgs_vibration_builder_t* b,
                                       uint8_t* buf, size_t cap,
                                       size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - Reason (builder)
 * ========================================================================= */
/**
 * C-POD descriptor for a Reason. Used for the cause, last_change and
 * advisories fields of the CostmapStatus and PlannerStatus builders and the
 * reason field of the ControllerStatus builder.
 *
 * `label` is a BORROWED NUL-terminated C string: the backing storage must
 * remain valid until the consuming builder is finalised (build /
 * encode_into) or freed. It must be valid non-NULL UTF-8; NULL or invalid
 * UTF-8 causes the subsequent `build` / `encode_into` call to fail with `-1`
 * and `errno = EINVAL`.
 *
 * Initialise with edgefirst_msgs_reason_elem_init() to start from the unset reason.
 */
typedef struct edgefirst_msgs_reason_elem_s {
    uint16_t code;
    uint8_t  subject;
    uint8_t  motion;
    uint8_t  side;
    const char* label;
    uint32_t subject_id;
    double   position_x;
    double   position_y;
    double   position_z;
    float    distance;
    float    along;
    float    time_in;
    float    time_out;
    float    eta;
    float    value;
    float    limit;
} edgefirst_msgs_reason_elem_t;

/**
 * @brief Fill @p elem with the unset reason.
 *
 * Code, enums and subject_id are 0, label is "", and position and the float
 * fields are NaN. No-op when @p elem is NULL.
 */
void edgefirst_msgs_reason_elem_init(edgefirst_msgs_reason_elem_t* elem);

/** @brief Opaque builder handle for edgefirst_msgs/Reason messages. */
typedef struct edgefirst_msgs_reason_builder_s edgefirst_msgs_reason_builder_t;

/**
 * @brief Allocate a new Reason builder.
 *
 * Code, enums and subject_id default to 0; label defaults to ""; position and
 * the float fields default to NaN.
 * Must be freed with edgefirst_msgs_reason_builder_free.
 */
edgefirst_msgs_reason_builder_t* edgefirst_msgs_reason_builder_new(void);

/** @brief Free a Reason builder. NULL-safe. */
void edgefirst_msgs_reason_builder_free(edgefirst_msgs_reason_builder_t* b);

void edgefirst_msgs_reason_builder_set_code(edgefirst_msgs_reason_builder_t* b, uint16_t v);
void edgefirst_msgs_reason_builder_set_subject(edgefirst_msgs_reason_builder_t* b, uint8_t v);
void edgefirst_msgs_reason_builder_set_motion(edgefirst_msgs_reason_builder_t* b, uint8_t v);
void edgefirst_msgs_reason_builder_set_side(edgefirst_msgs_reason_builder_t* b, uint8_t v);
/**
 * @brief Set the label string (copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL builder, NULL
 *         string or invalid UTF-8).
 */
int  edgefirst_msgs_reason_builder_set_label(edgefirst_msgs_reason_builder_t* b, const char* s);
void edgefirst_msgs_reason_builder_set_subject_id(edgefirst_msgs_reason_builder_t* b, uint32_t v);
/** @brief Set position (x, y, z). */
void edgefirst_msgs_reason_builder_set_position(edgefirst_msgs_reason_builder_t* b, double x, double y, double z);
void edgefirst_msgs_reason_builder_set_distance(edgefirst_msgs_reason_builder_t* b, float v);
void edgefirst_msgs_reason_builder_set_along(edgefirst_msgs_reason_builder_t* b, float v);
void edgefirst_msgs_reason_builder_set_time_in(edgefirst_msgs_reason_builder_t* b, float v);
void edgefirst_msgs_reason_builder_set_time_out(edgefirst_msgs_reason_builder_t* b, float v);
void edgefirst_msgs_reason_builder_set_eta(edgefirst_msgs_reason_builder_t* b, float v);
void edgefirst_msgs_reason_builder_set_value(edgefirst_msgs_reason_builder_t* b, float v);
void edgefirst_msgs_reason_builder_set_limit(edgefirst_msgs_reason_builder_t* b, float v);

/**
 * @brief Build a Reason CDR message into a heap allocation.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL args, EBADMSG for
 *         encoding error). Release with edgefirst_schemas_bytes_free().
 */
int  edgefirst_msgs_reason_builder_build(edgefirst_msgs_reason_builder_t* b, uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode a Reason CDR message into a caller-supplied buffer.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL args, ENOBUFS for
 *         buffer too small, EBADMSG for encoding error).
 */
int  edgefirst_msgs_reason_builder_encode_into(edgefirst_msgs_reason_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - Target (builder)
 * ========================================================================= */
/**
 * C-POD descriptor for a Target. Used for the target field of the
 * PlannerStatus builder.
 *
 * `frame_id` and `label` are BORROWED NUL-terminated C strings: the backing
 * storage must remain valid until the consuming builder is finalised (build /
 * encode_into) or freed. Each must be valid non-NULL UTF-8; NULL or invalid
 * UTF-8 causes the subsequent `build` / `encode_into` call to fail with `-1`
 * and `errno = EINVAL`.
 *
 * Initialise with edgefirst_msgs_target_elem_init() to start from no target.
 */
typedef struct edgefirst_msgs_target_elem_s {
    int32_t  stamp_sec;
    uint32_t stamp_nanosec;
    const char* frame_id;
    uint32_t id;
    uint8_t  state;
    uint8_t  sources;
    const char* label;
    float    confidence;
    uint32_t track_id;
    double   position_x;
    double   position_y;
    double   position_z;
    double   velocity_x;
    double   velocity_y;
    double   velocity_z;
    float    position_covariance[4];
    float    radius;
    float    standoff;
    float    unseen;
} edgefirst_msgs_target_elem_t;

/**
 * @brief Fill @p elem with no target.
 *
 * The stamp, id, state, sources and track_id are 0, frame_id and label are
 * "", and every float field is NaN. No-op when @p elem is NULL.
 */
void edgefirst_msgs_target_elem_init(edgefirst_msgs_target_elem_t* elem);

/** @brief Opaque builder handle for edgefirst_msgs/Target messages. */
typedef struct edgefirst_msgs_target_builder_s edgefirst_msgs_target_builder_t;

/**
 * @brief Allocate a new Target builder.
 *
 * The stamp, id, state, sources and track_id default to 0; frame_id and
 * label default to ""; every float field defaults to NaN.
 * Must be freed with edgefirst_msgs_target_builder_free.
 */
edgefirst_msgs_target_builder_t* edgefirst_msgs_target_builder_new(void);

/** @brief Free a Target builder. NULL-safe. */
void edgefirst_msgs_target_builder_free(edgefirst_msgs_target_builder_t* b);

/** @brief Set the header stamp (sec, nanosec). */
void edgefirst_msgs_target_builder_set_stamp(edgefirst_msgs_target_builder_t* b, int32_t sec, uint32_t nanosec);

/**
 * @brief Set the header frame_id string (copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL builder, NULL
 *         string or invalid UTF-8).
 */
int  edgefirst_msgs_target_builder_set_frame_id(edgefirst_msgs_target_builder_t* b, const char* s);

void edgefirst_msgs_target_builder_set_id(edgefirst_msgs_target_builder_t* b, uint32_t v);
void edgefirst_msgs_target_builder_set_state(edgefirst_msgs_target_builder_t* b, uint8_t v);
void edgefirst_msgs_target_builder_set_sources(edgefirst_msgs_target_builder_t* b, uint8_t v);
/**
 * @brief Set the label string (copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL builder, NULL
 *         string or invalid UTF-8).
 */
int  edgefirst_msgs_target_builder_set_label(edgefirst_msgs_target_builder_t* b, const char* s);
void edgefirst_msgs_target_builder_set_confidence(edgefirst_msgs_target_builder_t* b, float v);
void edgefirst_msgs_target_builder_set_track_id(edgefirst_msgs_target_builder_t* b, uint32_t v);
/** @brief Set position (x, y, z). */
void edgefirst_msgs_target_builder_set_position(edgefirst_msgs_target_builder_t* b, double x, double y, double z);
/** @brief Set velocity (x, y, z) in m/s. */
void edgefirst_msgs_target_builder_set_velocity(edgefirst_msgs_target_builder_t* b, double x, double y, double z);
/**
 * @brief Copy 4 float position covariance values (row-major 2x2).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL builder or
 *         NULL @p cov).
 */
int  edgefirst_msgs_target_builder_set_position_covariance(edgefirst_msgs_target_builder_t* b, const float* cov);
void edgefirst_msgs_target_builder_set_radius(edgefirst_msgs_target_builder_t* b, float v);
void edgefirst_msgs_target_builder_set_standoff(edgefirst_msgs_target_builder_t* b, float v);
void edgefirst_msgs_target_builder_set_unseen(edgefirst_msgs_target_builder_t* b, float v);

/**
 * @brief Build a Target CDR message into a heap allocation.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL args, EBADMSG for
 *         encoding error). Release with edgefirst_schemas_bytes_free().
 */
int  edgefirst_msgs_target_builder_build(edgefirst_msgs_target_builder_t* b, uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode a Target CDR message into a caller-supplied buffer.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL args, ENOBUFS for
 *         buffer too small, EBADMSG for encoding error).
 */
int  edgefirst_msgs_target_builder_encode_into(edgefirst_msgs_target_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - CostmapStatus (builder)
 * ========================================================================= */

/** @brief Opaque builder handle for edgefirst_msgs/CostmapStatus messages. */
typedef struct edgefirst_msgs_costmap_status_builder_s edgefirst_msgs_costmap_status_builder_t;

/**
 * @brief Allocate a new CostmapStatus builder.
 *
 * Counters, flags, enums and stamps default to 0; trusted_range and
 * blind_range default to NaN; last_change defaults to the unset reason.
 * Must be freed with edgefirst_msgs_costmap_status_builder_free.
 */
edgefirst_msgs_costmap_status_builder_t* edgefirst_msgs_costmap_status_builder_new(void);

/** @brief Free a CostmapStatus builder. NULL-safe. */
void edgefirst_msgs_costmap_status_builder_free(edgefirst_msgs_costmap_status_builder_t* b);

/** @brief Set the header stamp (sec, nanosec). */
void edgefirst_msgs_costmap_status_builder_set_stamp(edgefirst_msgs_costmap_status_builder_t* b, int32_t sec, uint32_t nanosec);

/**
 * @brief Set the header frame_id string (copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL builder, NULL
 *         string or invalid UTF-8).
 */
int  edgefirst_msgs_costmap_status_builder_set_frame_id(edgefirst_msgs_costmap_status_builder_t* b, const char* s);

/** @brief Set reset_stamp (sec, nanosec). */
void edgefirst_msgs_costmap_status_builder_set_reset_stamp(edgefirst_msgs_costmap_status_builder_t* b, int32_t sec, uint32_t nanosec);

void edgefirst_msgs_costmap_status_builder_set_scans_processed(edgefirst_msgs_costmap_status_builder_t* b, uint32_t v);
void edgefirst_msgs_costmap_status_builder_set_scans_skipped(edgefirst_msgs_costmap_status_builder_t* b, uint32_t v);
void edgefirst_msgs_costmap_status_builder_set_scans_dropped(edgefirst_msgs_costmap_status_builder_t* b, uint32_t v);
void edgefirst_msgs_costmap_status_builder_set_class_misses(edgefirst_msgs_costmap_status_builder_t* b, uint32_t v);
void edgefirst_msgs_costmap_status_builder_set_conflicts(edgefirst_msgs_costmap_status_builder_t* b, uint32_t v);
void edgefirst_msgs_costmap_status_builder_set_flags(edgefirst_msgs_costmap_status_builder_t* b, uint32_t v);
void edgefirst_msgs_costmap_status_builder_set_trusted_range(edgefirst_msgs_costmap_status_builder_t* b, float v);
void edgefirst_msgs_costmap_status_builder_set_pose_source(edgefirst_msgs_costmap_status_builder_t* b, uint8_t v);
void edgefirst_msgs_costmap_status_builder_set_source_mode(edgefirst_msgs_costmap_status_builder_t* b, uint8_t v);
void edgefirst_msgs_costmap_status_builder_set_lidar_health(edgefirst_msgs_costmap_status_builder_t* b, uint8_t v);
void edgefirst_msgs_costmap_status_builder_set_camera_health(edgefirst_msgs_costmap_status_builder_t* b, uint8_t v);
void edgefirst_msgs_costmap_status_builder_set_imu_health(edgefirst_msgs_costmap_status_builder_t* b, uint8_t v);

/** @brief Set map_stamp (sec, nanosec). */
void edgefirst_msgs_costmap_status_builder_set_map_stamp(edgefirst_msgs_costmap_status_builder_t* b, int32_t sec, uint32_t nanosec);

/**
 * @brief Set the last_change reason.
 *
 * BORROWED — @p reason and its label must remain valid until the next call
 * of this setter, build, encode_into, or free. NULL selects the unset
 * reason.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL builder).
 */
int  edgefirst_msgs_costmap_status_builder_set_last_change(edgefirst_msgs_costmap_status_builder_t* b, const edgefirst_msgs_reason_elem_t* reason);

/** @brief Set last_change_stamp (sec, nanosec). */
void edgefirst_msgs_costmap_status_builder_set_last_change_stamp(edgefirst_msgs_costmap_status_builder_t* b, int32_t sec, uint32_t nanosec);

void edgefirst_msgs_costmap_status_builder_set_blind_range(edgefirst_msgs_costmap_status_builder_t* b, float v);
void edgefirst_msgs_costmap_status_builder_set_tracks(edgefirst_msgs_costmap_status_builder_t* b, uint32_t v);

/**
 * @brief Build a CostmapStatus CDR message into a heap allocation.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL args or an
 *         invalid last_change label, EBADMSG for encoding error). Release
 *         with edgefirst_schemas_bytes_free().
 */
int  edgefirst_msgs_costmap_status_builder_build(edgefirst_msgs_costmap_status_builder_t* b, uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode a CostmapStatus CDR message into a caller-supplied buffer.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL args or an
 *         invalid last_change label, ENOBUFS for buffer too small, EBADMSG
 *         for encoding error).
 */
int  edgefirst_msgs_costmap_status_builder_encode_into(edgefirst_msgs_costmap_status_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - PlannerStatus (builder)
 * ========================================================================= */

/** @brief Opaque builder handle for edgefirst_msgs/PlannerStatus messages. */
typedef struct edgefirst_msgs_planner_status_builder_s edgefirst_msgs_planner_status_builder_t;

/**
 * @brief Allocate a new PlannerStatus builder.
 *
 * Counters, flags, enums and stamps default to 0; length, cost, known_free_length, speed_limit, time_to_collision and suggested_goal default to NaN; cause and last_change default to the unset reason; advisories defaults to empty; target defaults to no target.
 * Must be freed with edgefirst_msgs_planner_status_builder_free.
 */
edgefirst_msgs_planner_status_builder_t* edgefirst_msgs_planner_status_builder_new(void);

/** @brief Free a PlannerStatus builder. NULL-safe. */
void edgefirst_msgs_planner_status_builder_free(edgefirst_msgs_planner_status_builder_t* b);

/** @brief Set the header stamp (sec, nanosec). */
void edgefirst_msgs_planner_status_builder_set_stamp(edgefirst_msgs_planner_status_builder_t* b, int32_t sec, uint32_t nanosec);

/**
 * @brief Set the header frame_id string (copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL builder, NULL
 *         string or invalid UTF-8).
 */
int  edgefirst_msgs_planner_status_builder_set_frame_id(edgefirst_msgs_planner_status_builder_t* b, const char* s);

/** @brief Set reset_stamp (sec, nanosec). */
void edgefirst_msgs_planner_status_builder_set_reset_stamp(edgefirst_msgs_planner_status_builder_t* b, int32_t sec, uint32_t nanosec);

void edgefirst_msgs_planner_status_builder_set_plans(edgefirst_msgs_planner_status_builder_t* b, uint32_t v);
void edgefirst_msgs_planner_status_builder_set_failed_checks(edgefirst_msgs_planner_status_builder_t* b, uint32_t v);
void edgefirst_msgs_planner_status_builder_set_inputs_skipped(edgefirst_msgs_planner_status_builder_t* b, uint32_t v);
void edgefirst_msgs_planner_status_builder_set_known_free_length(edgefirst_msgs_planner_status_builder_t* b, float v);
void edgefirst_msgs_planner_status_builder_set_speed_limit(edgefirst_msgs_planner_status_builder_t* b, float v);
void edgefirst_msgs_planner_status_builder_set_time_to_collision(edgefirst_msgs_planner_status_builder_t* b, float v);
void edgefirst_msgs_planner_status_builder_set_state(edgefirst_msgs_planner_status_builder_t* b, uint8_t v);
void edgefirst_msgs_planner_status_builder_set_speed_limit_term(edgefirst_msgs_planner_status_builder_t* b, uint8_t v);
void edgefirst_msgs_planner_status_builder_set_changes(edgefirst_msgs_planner_status_builder_t* b, uint32_t v);
void edgefirst_msgs_planner_status_builder_set_reroutes(edgefirst_msgs_planner_status_builder_t* b, uint32_t v);
void edgefirst_msgs_planner_status_builder_set_holds(edgefirst_msgs_planner_status_builder_t* b, uint32_t v);
void edgefirst_msgs_planner_status_builder_set_length(edgefirst_msgs_planner_status_builder_t* b, float v);
void edgefirst_msgs_planner_status_builder_set_cost(edgefirst_msgs_planner_status_builder_t* b, float v);

/**
 * @brief Set the cause reason.
 *
 * BORROWED — @p reason and its label must remain valid until the next call
 * of this setter, build, encode_into, or free. NULL selects the unset
 * reason.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL builder).
 */
int  edgefirst_msgs_planner_status_builder_set_cause(edgefirst_msgs_planner_status_builder_t* b, const edgefirst_msgs_reason_elem_t* reason);

/**
 * @brief Set the last_change reason.
 *
 * BORROWED — @p reason and its label must remain valid until the next call
 * of this setter, build, encode_into, or free. NULL selects the unset
 * reason.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL builder).
 */
int  edgefirst_msgs_planner_status_builder_set_last_change(edgefirst_msgs_planner_status_builder_t* b, const edgefirst_msgs_reason_elem_t* reason);

/** @brief Set last_change_stamp (sec, nanosec). */
void edgefirst_msgs_planner_status_builder_set_last_change_stamp(edgefirst_msgs_planner_status_builder_t* b, int32_t sec, uint32_t nanosec);

/**
 * @brief Set the advisories sequence.
 *
 * BORROWED — @p advisories and each element's label must remain valid until
 * the next call of this setter, build, encode_into, or free.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count).
 */
int  edgefirst_msgs_planner_status_builder_set_advisories(edgefirst_msgs_planner_status_builder_t* b, const edgefirst_msgs_reason_elem_t* advisories, size_t count);

/** @brief Set suggested_goal (x, y, z). */
void edgefirst_msgs_planner_status_builder_set_suggested_goal(edgefirst_msgs_planner_status_builder_t* b, double x, double y, double z);

/**
 * @brief Set the target.
 *
 * BORROWED — @p target, its frame_id and its label must remain valid until
 * the next call of this setter, build, encode_into, or free. NULL selects no
 * target.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL builder).
 */
int  edgefirst_msgs_planner_status_builder_set_target(edgefirst_msgs_planner_status_builder_t* b, const edgefirst_msgs_target_elem_t* target);

/**
 * @brief Build a PlannerStatus CDR message into a heap allocation.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL args, an
 *         invalid reason label or an invalid target frame_id or label,
 *         EBADMSG for encoding error). Release with
 *         edgefirst_schemas_bytes_free().
 */
int  edgefirst_msgs_planner_status_builder_build(edgefirst_msgs_planner_status_builder_t* b, uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode a PlannerStatus CDR message into a caller-supplied buffer.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL args, an
 *         invalid reason label or an invalid target frame_id or label,
 *         ENOBUFS for buffer too small, EBADMSG for encoding error).
 */
int  edgefirst_msgs_planner_status_builder_encode_into(edgefirst_msgs_planner_status_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - ObstacleTrack (builder)
 * ========================================================================= */
/**
 * C-POD descriptor for an ObstacleTrack. Used for the `tracks` sequence of
 * the ObstacleTrackArray builder.
 *
 * `label` is a BORROWED NUL-terminated C string, `prediction` points at
 * `prediction_count` * 3 contiguous doubles (x, y, z per position) and
 * `prediction_sigma` at `prediction_sigma_count` floats, both BORROWED: the
 * backing storage must remain valid until the consuming builder is
 * finalised (build / encode_into) or freed.
 *
 * `label` must be valid non-NULL UTF-8, and `prediction` /
 * `prediction_sigma` must be non-NULL when their count is not 0; otherwise
 * the subsequent `build` / `encode_into` call fails with `-1` and
 * `errno = EINVAL`.
 *
 * Initialise with edgefirst_msgs_obstacle_track_elem_init() to start from the unknown track.
 */
typedef struct edgefirst_msgs_obstacle_track_elem_s {
    uint32_t id;
    uint32_t camera_track_id;
    uint8_t  state;
    uint8_t  sources;
    bool     dynamic;
    const char* label;
    float    confidence;
    double   position_x;
    double   position_y;
    double   position_z;
    double   velocity_x;
    double   velocity_y;
    double   velocity_z;
    float    position_covariance[4];
    float    velocity_covariance[4];
    float    radius;
    float    expected_radius;
    float    length;
    float    width;
    float    heading;
    float    height;
    uint32_t points;
    float    age;
    float    unseen;
    float    prediction_step;
    const double* prediction;
    size_t   prediction_count;
    const float* prediction_sigma;
    size_t   prediction_sigma_count;
} edgefirst_msgs_obstacle_track_elem_t;

/**
 * @brief Fill @p elem with the unknown track.
 *
 * Counters, enums, dynamic and prediction_step are 0, label is "", the
 * sequences are empty, and every other float field is NaN. No-op when
 * @p elem is NULL.
 */
void edgefirst_msgs_obstacle_track_elem_init(edgefirst_msgs_obstacle_track_elem_t* elem);

/** @brief Opaque builder handle for edgefirst_msgs/ObstacleTrack messages. */
typedef struct edgefirst_msgs_obstacle_track_builder_s edgefirst_msgs_obstacle_track_builder_t;

/**
 * @brief Allocate a new ObstacleTrack builder.
 *
 * Counters, enums, dynamic and prediction_step default to 0; label defaults
 * to ""; the sequences default to empty; every other float field defaults to
 * NaN.
 * Must be freed with edgefirst_msgs_obstacle_track_builder_free.
 */
edgefirst_msgs_obstacle_track_builder_t* edgefirst_msgs_obstacle_track_builder_new(void);

/** @brief Free an ObstacleTrack builder. NULL-safe. */
void edgefirst_msgs_obstacle_track_builder_free(edgefirst_msgs_obstacle_track_builder_t* b);

void edgefirst_msgs_obstacle_track_builder_set_id(edgefirst_msgs_obstacle_track_builder_t* b, uint32_t v);
void edgefirst_msgs_obstacle_track_builder_set_camera_track_id(edgefirst_msgs_obstacle_track_builder_t* b, uint32_t v);
void edgefirst_msgs_obstacle_track_builder_set_state(edgefirst_msgs_obstacle_track_builder_t* b, uint8_t v);
void edgefirst_msgs_obstacle_track_builder_set_sources(edgefirst_msgs_obstacle_track_builder_t* b, uint8_t v);
void edgefirst_msgs_obstacle_track_builder_set_dynamic(edgefirst_msgs_obstacle_track_builder_t* b, bool v);
/**
 * @brief Set the label string (copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL builder, NULL
 *         string or invalid UTF-8).
 */
int  edgefirst_msgs_obstacle_track_builder_set_label(edgefirst_msgs_obstacle_track_builder_t* b, const char* s);
void edgefirst_msgs_obstacle_track_builder_set_confidence(edgefirst_msgs_obstacle_track_builder_t* b, float v);
/** @brief Set position (x, y, z). */
void edgefirst_msgs_obstacle_track_builder_set_position(edgefirst_msgs_obstacle_track_builder_t* b, double x, double y, double z);
/** @brief Set velocity (x, y, z) in m/s. */
void edgefirst_msgs_obstacle_track_builder_set_velocity(edgefirst_msgs_obstacle_track_builder_t* b, double x, double y, double z);
/**
 * @brief Copy 4 float position covariance values (row-major 2x2).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL builder or
 *         NULL @p cov).
 */
int  edgefirst_msgs_obstacle_track_builder_set_position_covariance(edgefirst_msgs_obstacle_track_builder_t* b, const float* cov);
/**
 * @brief Copy 4 float velocity covariance values (row-major 2x2).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL builder or
 *         NULL @p cov).
 */
int  edgefirst_msgs_obstacle_track_builder_set_velocity_covariance(edgefirst_msgs_obstacle_track_builder_t* b, const float* cov);
void edgefirst_msgs_obstacle_track_builder_set_radius(edgefirst_msgs_obstacle_track_builder_t* b, float v);
void edgefirst_msgs_obstacle_track_builder_set_expected_radius(edgefirst_msgs_obstacle_track_builder_t* b, float v);
void edgefirst_msgs_obstacle_track_builder_set_length(edgefirst_msgs_obstacle_track_builder_t* b, float v);
void edgefirst_msgs_obstacle_track_builder_set_width(edgefirst_msgs_obstacle_track_builder_t* b, float v);
void edgefirst_msgs_obstacle_track_builder_set_heading(edgefirst_msgs_obstacle_track_builder_t* b, float v);
void edgefirst_msgs_obstacle_track_builder_set_height(edgefirst_msgs_obstacle_track_builder_t* b, float v);
void edgefirst_msgs_obstacle_track_builder_set_points(edgefirst_msgs_obstacle_track_builder_t* b, uint32_t v);
void edgefirst_msgs_obstacle_track_builder_set_age(edgefirst_msgs_obstacle_track_builder_t* b, float v);
void edgefirst_msgs_obstacle_track_builder_set_unseen(edgefirst_msgs_obstacle_track_builder_t* b, float v);
void edgefirst_msgs_obstacle_track_builder_set_prediction_step(edgefirst_msgs_obstacle_track_builder_t* b, float v);
/**
 * @brief Set the predicted positions.
 *
 * @p xyz points at @p count * 3 contiguous doubles (x, y, z per position).
 * BORROWED until the next call of this setter, build, encode_into, or free.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count).
 */
int  edgefirst_msgs_obstacle_track_builder_set_prediction(edgefirst_msgs_obstacle_track_builder_t* b, const double* xyz, size_t count);
/**
 * @brief Set the standard deviation of each predicted position.
 *
 * BORROWED until the next call of this setter, build, encode_into, or free.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero len).
 */
int  edgefirst_msgs_obstacle_track_builder_set_prediction_sigma(edgefirst_msgs_obstacle_track_builder_t* b, const float* data, size_t len);

/**
 * @brief Build an ObstacleTrack CDR message into a heap allocation.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL args, EBADMSG for
 *         encoding error). Release with edgefirst_schemas_bytes_free().
 */
int  edgefirst_msgs_obstacle_track_builder_build(edgefirst_msgs_obstacle_track_builder_t* b, uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode an ObstacleTrack CDR message into a caller-supplied buffer.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL args, ENOBUFS for
 *         buffer too small, EBADMSG for encoding error).
 */
int  edgefirst_msgs_obstacle_track_builder_encode_into(edgefirst_msgs_obstacle_track_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - ObstacleTrackArray (builder)
 * ========================================================================= */

/** @brief Opaque builder handle for edgefirst_msgs/ObstacleTrackArray messages. */
typedef struct edgefirst_msgs_obstacle_track_array_builder_s edgefirst_msgs_obstacle_track_array_builder_t;

/**
 * @brief Allocate a new ObstacleTrackArray builder.
 *
 * The stamp defaults to 0, frame_id to "" and tracks to empty.
 * Must be freed with edgefirst_msgs_obstacle_track_array_builder_free.
 */
edgefirst_msgs_obstacle_track_array_builder_t* edgefirst_msgs_obstacle_track_array_builder_new(void);

/** @brief Free an ObstacleTrackArray builder. NULL-safe. */
void edgefirst_msgs_obstacle_track_array_builder_free(edgefirst_msgs_obstacle_track_array_builder_t* b);

/** @brief Set the header stamp (sec, nanosec). */
void edgefirst_msgs_obstacle_track_array_builder_set_stamp(edgefirst_msgs_obstacle_track_array_builder_t* b, int32_t sec, uint32_t nanosec);

/**
 * @brief Set the header frame_id string (copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL builder, NULL
 *         string or invalid UTF-8).
 */
int  edgefirst_msgs_obstacle_track_array_builder_set_frame_id(edgefirst_msgs_obstacle_track_array_builder_t* b, const char* s);

/**
 * @brief Set the tracks sequence.
 *
 * BORROWED — @p tracks and each element's label, prediction and
 * prediction_sigma must remain valid until the next call of this setter,
 * build, encode_into, or free.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count).
 */
int  edgefirst_msgs_obstacle_track_array_builder_set_tracks(edgefirst_msgs_obstacle_track_array_builder_t* b, const edgefirst_msgs_obstacle_track_elem_t* tracks, size_t count);

/**
 * @brief Build an ObstacleTrackArray CDR message into a heap allocation.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL args or an
 *         invalid track descriptor, EBADMSG for encoding error). Release
 *         with edgefirst_schemas_bytes_free().
 */
int  edgefirst_msgs_obstacle_track_array_builder_build(edgefirst_msgs_obstacle_track_array_builder_t* b, uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode an ObstacleTrackArray CDR message into a caller-supplied buffer.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL args or an
 *         invalid track descriptor, ENOBUFS for buffer too small, EBADMSG
 *         for encoding error).
 */
int  edgefirst_msgs_obstacle_track_array_builder_encode_into(edgefirst_msgs_obstacle_track_array_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - Passage (builder)
 * ========================================================================= */
/**
 * C-POD descriptor for a Passage. Used for the `passages` sequence of the
 * PassageArray builder.
 *
 * `label` is a BORROWED NUL-terminated C string: the backing storage must
 * remain valid until the consuming builder is finalised (build /
 * encode_into) or freed. It must be valid non-NULL UTF-8; NULL or invalid
 * UTF-8 causes the subsequent `build` / `encode_into` call to fail with `-1`
 * and `errno = EINVAL`.
 *
 * Initialise with edgefirst_msgs_passage_elem_init() to start from the unknown passage.
 */
typedef struct edgefirst_msgs_passage_elem_s {
    uint32_t id;
    uint8_t  kind;
    uint8_t  state;
    uint8_t  sources;
    uint8_t  opens;
    const char* label;
    float    confidence;
    double   start_x;
    double   start_y;
    double   start_z;
    double   end_x;
    double   end_y;
    double   end_z;
    float    clear_width;
    float    swing;
    float    angle;
    float    unseen;
    float    since_change;
} edgefirst_msgs_passage_elem_t;

/**
 * @brief Fill @p elem with the unknown passage.
 *
 * The id and enums are 0, label is "", and start, end and the float fields
 * are NaN. No-op when @p elem is NULL.
 */
void edgefirst_msgs_passage_elem_init(edgefirst_msgs_passage_elem_t* elem);

/** @brief Opaque builder handle for edgefirst_msgs/Passage messages. */
typedef struct edgefirst_msgs_passage_builder_s edgefirst_msgs_passage_builder_t;

/**
 * @brief Allocate a new Passage builder.
 *
 * The id and enums default to 0; label defaults to ""; start, end and the
 * float fields default to NaN.
 * Must be freed with edgefirst_msgs_passage_builder_free.
 */
edgefirst_msgs_passage_builder_t* edgefirst_msgs_passage_builder_new(void);

/** @brief Free a Passage builder. NULL-safe. */
void edgefirst_msgs_passage_builder_free(edgefirst_msgs_passage_builder_t* b);

void edgefirst_msgs_passage_builder_set_id(edgefirst_msgs_passage_builder_t* b, uint32_t v);
void edgefirst_msgs_passage_builder_set_kind(edgefirst_msgs_passage_builder_t* b, uint8_t v);
void edgefirst_msgs_passage_builder_set_state(edgefirst_msgs_passage_builder_t* b, uint8_t v);
void edgefirst_msgs_passage_builder_set_sources(edgefirst_msgs_passage_builder_t* b, uint8_t v);
void edgefirst_msgs_passage_builder_set_opens(edgefirst_msgs_passage_builder_t* b, uint8_t v);
/**
 * @brief Set the label string (copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL builder, NULL
 *         string or invalid UTF-8).
 */
int  edgefirst_msgs_passage_builder_set_label(edgefirst_msgs_passage_builder_t* b, const char* s);
void edgefirst_msgs_passage_builder_set_confidence(edgefirst_msgs_passage_builder_t* b, float v);
/** @brief Set start (x, y, z). */
void edgefirst_msgs_passage_builder_set_start(edgefirst_msgs_passage_builder_t* b, double x, double y, double z);
/** @brief Set end (x, y, z). */
void edgefirst_msgs_passage_builder_set_end(edgefirst_msgs_passage_builder_t* b, double x, double y, double z);
void edgefirst_msgs_passage_builder_set_clear_width(edgefirst_msgs_passage_builder_t* b, float v);
void edgefirst_msgs_passage_builder_set_swing(edgefirst_msgs_passage_builder_t* b, float v);
void edgefirst_msgs_passage_builder_set_angle(edgefirst_msgs_passage_builder_t* b, float v);
void edgefirst_msgs_passage_builder_set_unseen(edgefirst_msgs_passage_builder_t* b, float v);
void edgefirst_msgs_passage_builder_set_since_change(edgefirst_msgs_passage_builder_t* b, float v);

/**
 * @brief Build a Passage CDR message into a heap allocation.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL args, EBADMSG for
 *         encoding error). Release with edgefirst_schemas_bytes_free().
 */
int  edgefirst_msgs_passage_builder_build(edgefirst_msgs_passage_builder_t* b, uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode a Passage CDR message into a caller-supplied buffer.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL args, ENOBUFS for
 *         buffer too small, EBADMSG for encoding error).
 */
int  edgefirst_msgs_passage_builder_encode_into(edgefirst_msgs_passage_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - PassageArray (builder)
 * ========================================================================= */

/** @brief Opaque builder handle for edgefirst_msgs/PassageArray messages. */
typedef struct edgefirst_msgs_passage_array_builder_s edgefirst_msgs_passage_array_builder_t;

/**
 * @brief Allocate a new PassageArray builder.
 *
 * The stamp defaults to 0, frame_id and source to "" and passages to empty.
 * Must be freed with edgefirst_msgs_passage_array_builder_free.
 */
edgefirst_msgs_passage_array_builder_t* edgefirst_msgs_passage_array_builder_new(void);

/** @brief Free a PassageArray builder. NULL-safe. */
void edgefirst_msgs_passage_array_builder_free(edgefirst_msgs_passage_array_builder_t* b);

/** @brief Set the header stamp (sec, nanosec). */
void edgefirst_msgs_passage_array_builder_set_stamp(edgefirst_msgs_passage_array_builder_t* b, int32_t sec, uint32_t nanosec);

/**
 * @brief Set the header frame_id string (copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL builder, NULL
 *         string or invalid UTF-8).
 */
int  edgefirst_msgs_passage_array_builder_set_frame_id(edgefirst_msgs_passage_array_builder_t* b, const char* s);

/**
 * @brief Set the source string (copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL builder, NULL
 *         string or invalid UTF-8).
 */
int  edgefirst_msgs_passage_array_builder_set_source(edgefirst_msgs_passage_array_builder_t* b, const char* s);

/**
 * @brief Set the passages sequence, of at most 256 passages.
 *
 * BORROWED — @p passages and each element's label must remain valid until
 * the next call of this setter, build, encode_into, or free.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count).
 */
int  edgefirst_msgs_passage_array_builder_set_passages(edgefirst_msgs_passage_array_builder_t* b, const edgefirst_msgs_passage_elem_t* passages, size_t count);

/**
 * @brief Build a PassageArray CDR message into a heap allocation.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL args or an
 *         invalid passage descriptor, EBADMSG for encoding error). Release
 *         with edgefirst_schemas_bytes_free().
 */
int  edgefirst_msgs_passage_array_builder_build(edgefirst_msgs_passage_array_builder_t* b, uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode a PassageArray CDR message into a caller-supplied buffer.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL args or an
 *         invalid passage descriptor, ENOBUFS for buffer too small, EBADMSG
 *         for encoding error).
 */
int  edgefirst_msgs_passage_array_builder_encode_into(edgefirst_msgs_passage_array_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - SurfaceGrid (builder)
 * ========================================================================= */

/** @brief Opaque builder handle for edgefirst_msgs/SurfaceGrid messages. */
typedef struct edgefirst_msgs_surface_grid_builder_s edgefirst_msgs_surface_grid_builder_t;

/**
 * @brief Allocate a new SurfaceGrid builder.
 *
 * The stamp and every info field default to 0, frame_id to "" and the
 * sequences to empty.
 * Must be freed with edgefirst_msgs_surface_grid_builder_free.
 */
edgefirst_msgs_surface_grid_builder_t* edgefirst_msgs_surface_grid_builder_new(void);

/** @brief Free a SurfaceGrid builder. NULL-safe. */
void edgefirst_msgs_surface_grid_builder_free(edgefirst_msgs_surface_grid_builder_t* b);

/** @brief Set the header stamp (sec, nanosec). */
void edgefirst_msgs_surface_grid_builder_set_stamp(edgefirst_msgs_surface_grid_builder_t* b, int32_t sec, uint32_t nanosec);

/**
 * @brief Set the header frame_id string (copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL builder, NULL
 *         string or invalid UTF-8).
 */
int  edgefirst_msgs_surface_grid_builder_set_frame_id(edgefirst_msgs_surface_grid_builder_t* b, const char* s);

/**
 * @brief Set the MapMetaData info block.
 *
 *  Takes map_load_time (sec, nanosec), resolution in metres per cell, width
 *  and height in cells, and the origin pose (position x/y/z + orientation
 *  x/y/z/w).
 */
void edgefirst_msgs_surface_grid_builder_set_info(
    edgefirst_msgs_surface_grid_builder_t* b,
    int32_t  map_load_time_sec, uint32_t map_load_time_nanosec,
    float    resolution, uint32_t width, uint32_t height,
    double   origin_px, double origin_py, double origin_pz,
    double   origin_ox, double origin_oy, double origin_oz, double origin_ow);

/**
 * @brief Set the labels of the surface classes.
 *
 * Each C string is copied into builder-owned storage, so the caller's array
 * and strings need only remain valid for the duration of this call. A count
 * of 0 clears the sequence.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle, NULL
 *         array with non-zero count, NULL element or invalid UTF-8).
 */
int  edgefirst_msgs_surface_grid_builder_set_labels(edgefirst_msgs_surface_grid_builder_t* b, const char* const* strings, size_t count);

/**
 * @brief Set the cost of crossing each class, indexed as the labels.
 *
 * BORROWED until the next call of this setter, build, encode_into, or free.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero len).
 */
int  edgefirst_msgs_surface_grid_builder_set_cost(edgefirst_msgs_surface_grid_builder_t* b, const uint8_t* data, size_t len);

/**
 * @brief Set the class index of each cell, row-major from the grid's origin.
 *
 * BORROWED until the next call of this setter, build, encode_into, or free.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero len).
 */
int  edgefirst_msgs_surface_grid_builder_set_data(edgefirst_msgs_surface_grid_builder_t* b, const uint8_t* data, size_t len);

/**
 * @brief Build a SurfaceGrid CDR message into a heap allocation.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL args, EBADMSG for
 *         encoding error). Release with edgefirst_schemas_bytes_free().
 */
int  edgefirst_msgs_surface_grid_builder_build(edgefirst_msgs_surface_grid_builder_t* b, uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode a SurfaceGrid CDR message into a caller-supplied buffer.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL args, ENOBUFS for
 *         buffer too small, EBADMSG for encoding error).
 */
int  edgefirst_msgs_surface_grid_builder_encode_into(edgefirst_msgs_surface_grid_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - LidarInfo (builder)
 * ========================================================================= */

/** @brief Opaque builder handle for edgefirst_msgs/LidarInfo messages. */
typedef struct edgefirst_msgs_lidar_info_builder_s edgefirst_msgs_lidar_info_builder_t;

/**
 * @brief Allocate a new LidarInfo builder.
 *
 * Counts, time_sync and the stamp default to 0; strings default to ""; the
 * sequences default to empty; every float field defaults to NaN.
 * Must be freed with edgefirst_msgs_lidar_info_builder_free.
 */
edgefirst_msgs_lidar_info_builder_t* edgefirst_msgs_lidar_info_builder_new(void);

/** @brief Free a LidarInfo builder. NULL-safe. */
void edgefirst_msgs_lidar_info_builder_free(edgefirst_msgs_lidar_info_builder_t* b);

/** @brief Set the header stamp (sec, nanosec). */
void edgefirst_msgs_lidar_info_builder_set_stamp(edgefirst_msgs_lidar_info_builder_t* b, int32_t sec, uint32_t nanosec);

/**
 * @brief Set the header frame_id string (copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL builder, NULL
 *         string or invalid UTF-8).
 */
int  edgefirst_msgs_lidar_info_builder_set_frame_id(edgefirst_msgs_lidar_info_builder_t* b, const char* s);

/**
 * @brief Set the family string (copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL builder, NULL
 *         string or invalid UTF-8).
 */
int  edgefirst_msgs_lidar_info_builder_set_family(edgefirst_msgs_lidar_info_builder_t* b, const char* s);

/**
 * @brief Set the model string (copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL builder, NULL
 *         string or invalid UTF-8).
 */
int  edgefirst_msgs_lidar_info_builder_set_model(edgefirst_msgs_lidar_info_builder_t* b, const char* s);

/**
 * @brief Set the serial string (copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL builder, NULL
 *         string or invalid UTF-8).
 */
int  edgefirst_msgs_lidar_info_builder_set_serial(edgefirst_msgs_lidar_info_builder_t* b, const char* s);

/**
 * @brief Set the firmware string (copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL builder, NULL
 *         string or invalid UTF-8).
 */
int  edgefirst_msgs_lidar_info_builder_set_firmware(edgefirst_msgs_lidar_info_builder_t* b, const char* s);

/**
 * @brief Set the parameter names.
 *
 * Each C string is copied into builder-owned storage, so the caller's array
 * and strings need only remain valid for the duration of this call. A count
 * of 0 clears the sequence.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle, NULL
 *         array with non-zero count, NULL element or invalid UTF-8).
 */
int  edgefirst_msgs_lidar_info_builder_set_parameter_names(edgefirst_msgs_lidar_info_builder_t* b, const char* const* strings, size_t count);

/**
 * @brief Set the parameter values, in the order of the names.
 *
 * Each C string is copied into builder-owned storage, so the caller's array
 * and strings need only remain valid for the duration of this call. A count
 * of 0 clears the sequence.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle, NULL
 *         array with non-zero count, NULL element or invalid UTF-8).
 */
int  edgefirst_msgs_lidar_info_builder_set_parameter_values(edgefirst_msgs_lidar_info_builder_t* b, const char* const* strings, size_t count);

void edgefirst_msgs_lidar_info_builder_set_time_sync(edgefirst_msgs_lidar_info_builder_t* b, uint8_t v);
void edgefirst_msgs_lidar_info_builder_set_scan_rate(edgefirst_msgs_lidar_info_builder_t* b, float v);
void edgefirst_msgs_lidar_info_builder_set_scan_duration(edgefirst_msgs_lidar_info_builder_t* b, float v);
void edgefirst_msgs_lidar_info_builder_set_points(edgefirst_msgs_lidar_info_builder_t* b, uint32_t v);
void edgefirst_msgs_lidar_info_builder_set_columns(edgefirst_msgs_lidar_info_builder_t* b, uint32_t v);
void edgefirst_msgs_lidar_info_builder_set_rows(edgefirst_msgs_lidar_info_builder_t* b, uint32_t v);
void edgefirst_msgs_lidar_info_builder_set_returns(edgefirst_msgs_lidar_info_builder_t* b, uint8_t v);
void edgefirst_msgs_lidar_info_builder_set_range_min(edgefirst_msgs_lidar_info_builder_t* b, float v);
void edgefirst_msgs_lidar_info_builder_set_range_max(edgefirst_msgs_lidar_info_builder_t* b, float v);
void edgefirst_msgs_lidar_info_builder_set_azimuth_min(edgefirst_msgs_lidar_info_builder_t* b, float v);
void edgefirst_msgs_lidar_info_builder_set_azimuth_max(edgefirst_msgs_lidar_info_builder_t* b, float v);
void edgefirst_msgs_lidar_info_builder_set_elevation_min(edgefirst_msgs_lidar_info_builder_t* b, float v);
void edgefirst_msgs_lidar_info_builder_set_elevation_max(edgefirst_msgs_lidar_info_builder_t* b, float v);
void edgefirst_msgs_lidar_info_builder_set_azimuth_step(edgefirst_msgs_lidar_info_builder_t* b, float v);

/**
 * @brief Set the lowest ray at each azimuth.
 *
 * BORROWED until the next call of this setter, build, encode_into, or free.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero len).
 */
int  edgefirst_msgs_lidar_info_builder_set_elevation_low(edgefirst_msgs_lidar_info_builder_t* b, const float* data, size_t len);

/**
 * @brief Set the highest ray at each azimuth.
 *
 * BORROWED until the next call of this setter, build, encode_into, or free.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero len).
 */
int  edgefirst_msgs_lidar_info_builder_set_elevation_high(edgefirst_msgs_lidar_info_builder_t* b, const float* data, size_t len);

/**
 * @brief Build a LidarInfo CDR message into a heap allocation.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL args, EBADMSG for
 *         encoding error). Release with edgefirst_schemas_bytes_free().
 */
int  edgefirst_msgs_lidar_info_builder_build(edgefirst_msgs_lidar_info_builder_t* b, uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode a LidarInfo CDR message into a caller-supplied buffer.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL args, ENOBUFS for
 *         buffer too small, EBADMSG for encoding error).
 */
int  edgefirst_msgs_lidar_info_builder_encode_into(edgefirst_msgs_lidar_info_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);

/* ============================================================================
 * edgefirst_msgs - ControllerStatus (builder)
 * ========================================================================= */

/** @brief Opaque builder handle for edgefirst_msgs/ControllerStatus messages. */
typedef struct edgefirst_msgs_controller_status_builder_s edgefirst_msgs_controller_status_builder_t;

/**
 * @brief Allocate a new ControllerStatus builder.
 *
 * Counters, enums and stamps default to 0; speed_cap, free_distance, cross_track_error, goal_distance, target_bearing and every component of requested, sent and measured default to NaN; reason defaults to the unset reason.
 * Must be freed with edgefirst_msgs_controller_status_builder_free.
 */
edgefirst_msgs_controller_status_builder_t* edgefirst_msgs_controller_status_builder_new(void);

/** @brief Free a ControllerStatus builder. NULL-safe. */
void edgefirst_msgs_controller_status_builder_free(edgefirst_msgs_controller_status_builder_t* b);

/** @brief Set the header stamp (sec, nanosec). */
void edgefirst_msgs_controller_status_builder_set_stamp(edgefirst_msgs_controller_status_builder_t* b, int32_t sec, uint32_t nanosec);

/**
 * @brief Set the header frame_id string (copied into the builder).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL builder, NULL
 *         string or invalid UTF-8).
 */
int  edgefirst_msgs_controller_status_builder_set_frame_id(edgefirst_msgs_controller_status_builder_t* b, const char* s);

/** @brief Set reset_stamp (sec, nanosec). */
void edgefirst_msgs_controller_status_builder_set_reset_stamp(edgefirst_msgs_controller_status_builder_t* b, int32_t sec, uint32_t nanosec);

void edgefirst_msgs_controller_status_builder_set_stops(edgefirst_msgs_controller_status_builder_t* b, uint32_t v);
void edgefirst_msgs_controller_status_builder_set_slowdowns(edgefirst_msgs_controller_status_builder_t* b, uint32_t v);
void edgefirst_msgs_controller_status_builder_set_waits(edgefirst_msgs_controller_status_builder_t* b, uint32_t v);
void edgefirst_msgs_controller_status_builder_set_blocks(edgefirst_msgs_controller_status_builder_t* b, uint32_t v);
void edgefirst_msgs_controller_status_builder_set_mode(edgefirst_msgs_controller_status_builder_t* b, uint8_t v);
void edgefirst_msgs_controller_status_builder_set_state(edgefirst_msgs_controller_status_builder_t* b, uint8_t v);
void edgefirst_msgs_controller_status_builder_set_owner(edgefirst_msgs_controller_status_builder_t* b, uint8_t v);
void edgefirst_msgs_controller_status_builder_set_robot_mode(edgefirst_msgs_controller_status_builder_t* b, uint8_t v);
void edgefirst_msgs_controller_status_builder_set_verdict(edgefirst_msgs_controller_status_builder_t* b, uint8_t v);
void edgefirst_msgs_controller_status_builder_set_speed_cap_term(edgefirst_msgs_controller_status_builder_t* b, uint8_t v);
void edgefirst_msgs_controller_status_builder_set_speed_cap(edgefirst_msgs_controller_status_builder_t* b, float v);
void edgefirst_msgs_controller_status_builder_set_free_distance(edgefirst_msgs_controller_status_builder_t* b, float v);
void edgefirst_msgs_controller_status_builder_set_cross_track_error(edgefirst_msgs_controller_status_builder_t* b, float v);
void edgefirst_msgs_controller_status_builder_set_goal_distance(edgefirst_msgs_controller_status_builder_t* b, float v);
void edgefirst_msgs_controller_status_builder_set_target_bearing(edgefirst_msgs_controller_status_builder_t* b, float v);

/** @brief Set requested (linear x, y, z in m/s; angular x, y, z in rad/s). */
void edgefirst_msgs_controller_status_builder_set_requested(edgefirst_msgs_controller_status_builder_t* b,
    double lx, double ly, double lz,
    double ax, double ay, double az);
/** @brief Set sent (linear x, y, z in m/s; angular x, y, z in rad/s). */
void edgefirst_msgs_controller_status_builder_set_sent(edgefirst_msgs_controller_status_builder_t* b,
    double lx, double ly, double lz,
    double ax, double ay, double az);
/** @brief Set measured (linear x, y, z in m/s; angular x, y, z in rad/s). */
void edgefirst_msgs_controller_status_builder_set_measured(edgefirst_msgs_controller_status_builder_t* b,
    double lx, double ly, double lz,
    double ax, double ay, double az);

/**
 * @brief Set the reason.
 *
 * BORROWED — @p reason and its label must remain valid until the next call
 * of this setter, build, encode_into, or free. NULL selects the unset
 * reason.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL builder).
 */
int  edgefirst_msgs_controller_status_builder_set_reason(edgefirst_msgs_controller_status_builder_t* b, const edgefirst_msgs_reason_elem_t* reason);

/**
 * @brief Build a ControllerStatus CDR message into a heap allocation.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL args or an
 *         invalid reason label, EBADMSG for encoding error). Release with
 *         edgefirst_schemas_bytes_free().
 */
int  edgefirst_msgs_controller_status_builder_build(edgefirst_msgs_controller_status_builder_t* b, uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode a ControllerStatus CDR message into a caller-supplied buffer.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL args or an
 *         invalid reason label, ENOBUFS for buffer too small, EBADMSG for
 *         encoding error).
 */
int  edgefirst_msgs_controller_status_builder_encode_into(edgefirst_msgs_controller_status_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);

/* ============================================================================
 * foxglove_msgs - CompressedVideo (builder, 3.2.0+)
 * ========================================================================= */
typedef struct foxglove_msgs_compressed_video_builder_s
    foxglove_msgs_compressed_video_builder_t;
foxglove_msgs_compressed_video_builder_t*
foxglove_msgs_compressed_video_builder_new(void);
void foxglove_msgs_compressed_video_builder_free(
    foxglove_msgs_compressed_video_builder_t* b);
void foxglove_msgs_compressed_video_builder_set_stamp(
    foxglove_msgs_compressed_video_builder_t* b, int32_t sec, uint32_t nsec);
/** @brief Alias for foxglove_msgs_compressed_video_builder_set_stamp; matches Foxglove schema naming. */
void foxglove_msgs_compressed_video_builder_set_timestamp(
    foxglove_msgs_compressed_video_builder_t* b, int32_t sec, uint32_t nsec);
int  foxglove_msgs_compressed_video_builder_set_frame_id(
    foxglove_msgs_compressed_video_builder_t* b, const char* s);
/** BORROWED until next setter / build / free.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  foxglove_msgs_compressed_video_builder_set_data(
    foxglove_msgs_compressed_video_builder_t* b,
    const uint8_t* data, size_t len);
int  foxglove_msgs_compressed_video_builder_set_format(
    foxglove_msgs_compressed_video_builder_t* b, const char* s);
int  foxglove_msgs_compressed_video_builder_build(
    foxglove_msgs_compressed_video_builder_t* b,
    uint8_t** out_bytes, size_t* out_len);
int  foxglove_msgs_compressed_video_builder_encode_into(
    foxglove_msgs_compressed_video_builder_t* b,
    uint8_t* buf, size_t cap, size_t* out_len);

/* ============================================================================
 * foxglove_msgs - CompressedImage (builder, 3.4.2+)
 * ========================================================================= */
typedef struct foxglove_msgs_compressed_image_builder_s
    foxglove_msgs_compressed_image_builder_t;
foxglove_msgs_compressed_image_builder_t*
foxglove_msgs_compressed_image_builder_new(void);
void foxglove_msgs_compressed_image_builder_free(
    foxglove_msgs_compressed_image_builder_t* b);
void foxglove_msgs_compressed_image_builder_set_stamp(
    foxglove_msgs_compressed_image_builder_t* b, int32_t sec, uint32_t nsec);
/** @brief Alias for foxglove_msgs_compressed_image_builder_set_stamp; matches Foxglove schema naming. */
void foxglove_msgs_compressed_image_builder_set_timestamp(
    foxglove_msgs_compressed_image_builder_t* b, int32_t sec, uint32_t nsec);
int  foxglove_msgs_compressed_image_builder_set_frame_id(
    foxglove_msgs_compressed_image_builder_t* b, const char* s);
/** BORROWED until next setter / build / free.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  foxglove_msgs_compressed_image_builder_set_data(
    foxglove_msgs_compressed_image_builder_t* b,
    const uint8_t* data, size_t len);
int  foxglove_msgs_compressed_image_builder_set_format(
    foxglove_msgs_compressed_image_builder_t* b, const char* s);
int  foxglove_msgs_compressed_image_builder_build(
    foxglove_msgs_compressed_image_builder_t* b,
    uint8_t** out_bytes, size_t* out_len);
int  foxglove_msgs_compressed_image_builder_encode_into(
    foxglove_msgs_compressed_image_builder_t* b,
    uint8_t* buf, size_t cap, size_t* out_len);

/* ============================================================================
 * foxglove_msgs - FoxgloveTextAnnotation (builder, 3.2.0+)
 * ========================================================================= */
typedef struct foxglove_msgs_text_annotation_builder_s
    foxglove_msgs_text_annotation_builder_t;
foxglove_msgs_text_annotation_builder_t*
foxglove_msgs_text_annotation_builder_new(void);
void foxglove_msgs_text_annotation_builder_free(
    foxglove_msgs_text_annotation_builder_t* b);
void foxglove_msgs_text_annotation_builder_set_timestamp(
    foxglove_msgs_text_annotation_builder_t* b, int32_t sec, uint32_t nsec);
void foxglove_msgs_text_annotation_builder_set_position(
    foxglove_msgs_text_annotation_builder_t* b, double x, double y);
int  foxglove_msgs_text_annotation_builder_set_text(
    foxglove_msgs_text_annotation_builder_t* b, const char* s);
void foxglove_msgs_text_annotation_builder_set_font_size(
    foxglove_msgs_text_annotation_builder_t* b, double v);
void foxglove_msgs_text_annotation_builder_set_text_color(
    foxglove_msgs_text_annotation_builder_t* b,
    double r, double g, double b_, double a);
void foxglove_msgs_text_annotation_builder_set_background_color(
    foxglove_msgs_text_annotation_builder_t* b,
    double r, double g, double b_, double a);
int  foxglove_msgs_text_annotation_builder_build(
    foxglove_msgs_text_annotation_builder_t* b,
    uint8_t** out_bytes, size_t* out_len);
int  foxglove_msgs_text_annotation_builder_encode_into(
    foxglove_msgs_text_annotation_builder_t* b,
    uint8_t* buf, size_t cap, size_t* out_len);

/* ============================================================================
 * foxglove_msgs - FoxglovePointAnnotation (builder, 3.2.0+)
 * ========================================================================= */
/** C-POD descriptor for a FoxglovePoint2 element (no borrowed fields). */
typedef struct foxglove_msgs_point2_elem_s {
    double x;
    double y;
} foxglove_msgs_point2_elem_t;

/** C-POD descriptor for a FoxgloveColor element (no borrowed fields). */
typedef struct foxglove_msgs_color_elem_s {
    double r;
    double g;
    double b;
    double a;
} foxglove_msgs_color_elem_t;

typedef struct foxglove_msgs_point_annotation_builder_s
    foxglove_msgs_point_annotation_builder_t;
foxglove_msgs_point_annotation_builder_t*
foxglove_msgs_point_annotation_builder_new(void);
void foxglove_msgs_point_annotation_builder_free(
    foxglove_msgs_point_annotation_builder_t* b);
void foxglove_msgs_point_annotation_builder_set_timestamp(
    foxglove_msgs_point_annotation_builder_t* b, int32_t sec, uint32_t nsec);
void foxglove_msgs_point_annotation_builder_set_type(
    foxglove_msgs_point_annotation_builder_t* b, uint8_t v);
/** BORROWED until next setter / build / free.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  foxglove_msgs_point_annotation_builder_set_points(
    foxglove_msgs_point_annotation_builder_t* b,
    const foxglove_msgs_point2_elem_t* points, size_t count);
void foxglove_msgs_point_annotation_builder_set_outline_color(
    foxglove_msgs_point_annotation_builder_t* b,
    double r, double g, double b_, double a);
/** BORROWED until next setter / build / free.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  foxglove_msgs_point_annotation_builder_set_outline_colors(
    foxglove_msgs_point_annotation_builder_t* b,
    const foxglove_msgs_color_elem_t* colors, size_t count);
void foxglove_msgs_point_annotation_builder_set_fill_color(
    foxglove_msgs_point_annotation_builder_t* b,
    double r, double g, double b_, double a);
void foxglove_msgs_point_annotation_builder_set_thickness(
    foxglove_msgs_point_annotation_builder_t* b, double v);
int  foxglove_msgs_point_annotation_builder_build(
    foxglove_msgs_point_annotation_builder_t* b,
    uint8_t** out_bytes, size_t* out_len);
int  foxglove_msgs_point_annotation_builder_encode_into(
    foxglove_msgs_point_annotation_builder_t* b,
    uint8_t* buf, size_t cap, size_t* out_len);

/* ============================================================================
 * foxglove_msgs - FoxgloveImageAnnotation (builder, 3.2.0+)
 * ========================================================================= */
/** C-POD descriptor for a FoxgloveCircleAnnotations element (no borrows). */
typedef struct foxglove_msgs_circle_annotation_elem_s {
    int32_t  timestamp_sec;
    uint32_t timestamp_nanosec;
    double   position_x;
    double   position_y;
    double   diameter;
    double   thickness;
    double   fill_color_r;
    double   fill_color_g;
    double   fill_color_b;
    double   fill_color_a;
    double   outline_color_r;
    double   outline_color_g;
    double   outline_color_b;
    double   outline_color_a;
} foxglove_msgs_circle_annotation_elem_t;

/**
 * C-POD descriptor for a FoxglovePointAnnotation element. Inner `points`
 * and `outline_colors` arrays are BORROWED: they must remain valid until
 * the consuming builder is finalised or freed.
 */
typedef struct foxglove_msgs_point_annotation_elem_s {
    int32_t  timestamp_sec;
    uint32_t timestamp_nanosec;
    uint8_t  type_;
    const foxglove_msgs_point2_elem_t* points;
    size_t   points_count;
    double   outline_color_r;
    double   outline_color_g;
    double   outline_color_b;
    double   outline_color_a;
    const foxglove_msgs_color_elem_t* outline_colors;
    size_t   outline_colors_count;
    double   fill_color_r;
    double   fill_color_g;
    double   fill_color_b;
    double   fill_color_a;
    double   thickness;
} foxglove_msgs_point_annotation_elem_t;

/**
 * C-POD descriptor for a FoxgloveTextAnnotation element. `text` is a
 * BORROWED NUL-terminated C string.
 *
 * `text` must be a valid non-NULL NUL-terminated UTF-8 string; NULL or
 * invalid UTF-8 causes the subsequent `build` / `encode_into` call to
 * fail with `-1` and `errno = EINVAL`.
 */
typedef struct foxglove_msgs_text_annotation_elem_s {
    int32_t  timestamp_sec;
    uint32_t timestamp_nanosec;
    double   position_x;
    double   position_y;
    const char* text;
    double   font_size;
    double   text_color_r;
    double   text_color_g;
    double   text_color_b;
    double   text_color_a;
    double   background_color_r;
    double   background_color_g;
    double   background_color_b;
    double   background_color_a;
} foxglove_msgs_text_annotation_elem_t;

typedef struct foxglove_msgs_image_annotation_builder_s
    foxglove_msgs_image_annotation_builder_t;
foxglove_msgs_image_annotation_builder_t*
foxglove_msgs_image_annotation_builder_new(void);
void foxglove_msgs_image_annotation_builder_free(
    foxglove_msgs_image_annotation_builder_t* b);
/** BORROWED — caller keeps `circles` valid until next setter / build / free.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  foxglove_msgs_image_annotation_builder_set_circles(
    foxglove_msgs_image_annotation_builder_t* b,
    const foxglove_msgs_circle_annotation_elem_t* circles, size_t count);
/** BORROWED — each element's inner `points`/`outline_colors` arrays must
 *  remain valid until next setter / build / free.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  foxglove_msgs_image_annotation_builder_set_points(
    foxglove_msgs_image_annotation_builder_t* b,
    const foxglove_msgs_point_annotation_elem_t* points, size_t count);
/** BORROWED — each element's `text` C string must remain valid until next
 *  setter / build / free.
 * @return 0 on success, -1 on error (errno: EINVAL for NULL handle
 *         or NULL pointer with non-zero count/len).
 */
int  foxglove_msgs_image_annotation_builder_set_texts(
    foxglove_msgs_image_annotation_builder_t* b,
    const foxglove_msgs_text_annotation_elem_t* texts, size_t count);
int  foxglove_msgs_image_annotation_builder_build(
    foxglove_msgs_image_annotation_builder_t* b,
    uint8_t** out_bytes, size_t* out_len);
int  foxglove_msgs_image_annotation_builder_encode_into(
    foxglove_msgs_image_annotation_builder_t* b,
    uint8_t* buf, size_t cap, size_t* out_len);

/* ============================================================================
 * In-place scalar setters (3.2.0+)
 *
 * Stateless mutators over a caller-owned CDR buffer. Each call re-parses the
 * buffer via from_cdr to locate the field, then writes the new value in
 * place. Only fixed-size fields are exposed — variable-length fields
 * (strings, bulk data, nested sequences) require the builder API.
 *
 * Signature: <package>_<type>_set_<field>(buf, len, value...) -> int32_t
 *   buf:  uint8_t* — CDR buffer to mutate
 *   len:  size_t   — buffer length (must match the encoded CDR length)
 *   ...:  primitive field args
 * Returns:
 *   0           — success
 *   -1, EINVAL  — NULL buf
 *   -1, EBADMSG — buffer not a valid encoded message of this type
 * ========================================================================= */

/* ---- std_msgs - Header ---- */

/**
 * @brief Set the stamp field in place on an existing CDR-encoded Header buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t std_msgs_header_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/* ---- sensor_msgs - Image ---- */

/**
 * @brief Set the stamp field in place on an existing CDR-encoded Image buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_image_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/**
 * @brief Set the height field in place on an Image buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_image_set_height(uint8_t* buf, size_t len, uint32_t v);

/**
 * @brief Set the width field in place on an Image buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_image_set_width(uint8_t* buf, size_t len, uint32_t v);

/**
 * @brief Set the is_bigendian field in place on an Image buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_image_set_is_bigendian(uint8_t* buf, size_t len, uint8_t v);

/**
 * @brief Set the step (row stride) field in place on an Image buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_image_set_step(uint8_t* buf, size_t len, uint32_t v);

/* ---- sensor_msgs - CompressedImage ---- */

/**
 * @brief Set the stamp field in place on a CompressedImage buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_compressed_image_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/* ---- sensor_msgs - Imu ---- */

/**
 * @brief Set the stamp field in place on an Imu buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_imu_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/**
 * @brief Set the orientation (Quaternion) field in place on an Imu buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_imu_set_orientation(uint8_t* buf, size_t len, double x, double y, double z, double w);

/**
 * @brief Set the 3x3 orientation covariance (row-major, 9 f64 elements) in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_imu_set_orientation_covariance(uint8_t* buf, size_t len, const double* c);

/**
 * @brief Set the angular_velocity (Vector3) field in place on an Imu buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_imu_set_angular_velocity(uint8_t* buf, size_t len, double x, double y, double z);

/**
 * @brief Set the 3x3 angular velocity covariance (row-major, 9 f64 elements) in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_imu_set_angular_velocity_covariance(uint8_t* buf, size_t len, const double* c);

/**
 * @brief Set the linear_acceleration (Vector3) field in place on an Imu buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_imu_set_linear_acceleration(uint8_t* buf, size_t len, double x, double y, double z);

/**
 * @brief Set the 3x3 linear acceleration covariance (row-major, 9 f64 elements) in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_imu_set_linear_acceleration_covariance(uint8_t* buf, size_t len, const double* c);

/* ---- sensor_msgs - NavSatFix ---- */

/**
 * @brief Set the stamp field in place on a NavSatFix buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_nav_sat_fix_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/**
 * @brief Set the NavSatStatus in place on a NavSatFix buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_nav_sat_fix_set_status(uint8_t* buf, size_t len, int8_t status, uint16_t service);

/**
 * @brief Set the latitude field in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_nav_sat_fix_set_latitude(uint8_t* buf, size_t len, double v);

/**
 * @brief Set the longitude field in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_nav_sat_fix_set_longitude(uint8_t* buf, size_t len, double v);

/**
 * @brief Set the altitude field in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_nav_sat_fix_set_altitude(uint8_t* buf, size_t len, double v);

/**
 * @brief Set the 3x3 position covariance (row-major, 9 f64 elements) in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_nav_sat_fix_set_position_covariance(uint8_t* buf, size_t len, const double* c);

/**
 * @brief Set the position_covariance_type in place on a NavSatFix buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_nav_sat_fix_set_position_covariance_type(uint8_t* buf, size_t len, uint8_t v);

/* ---- sensor_msgs - PointField ---- */

/**
 * @brief Set the offset field in place on a PointField buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_point_field_set_offset(uint8_t* buf, size_t len, uint32_t v);

/**
 * @brief Set the datatype field in place on a PointField buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_point_field_set_datatype(uint8_t* buf, size_t len, uint8_t v);

/**
 * @brief Set the count field in place on a PointField buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_point_field_set_count(uint8_t* buf, size_t len, uint32_t v);

/* ---- sensor_msgs - PointCloud2 ---- */

/**
 * @brief Set the stamp field in place on a PointCloud2 buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_point_cloud2_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/**
 * @brief Set the height field in place on a PointCloud2 buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_point_cloud2_set_height(uint8_t* buf, size_t len, uint32_t v);

/**
 * @brief Set the width field in place on a PointCloud2 buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_point_cloud2_set_width(uint8_t* buf, size_t len, uint32_t v);

/**
 * @brief Set the is_bigendian field in place on a PointCloud2 buffer (0=false, nonzero=true).
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_point_cloud2_set_is_bigendian(uint8_t* buf, size_t len, uint8_t v);

/**
 * @brief Set the point_step field in place on a PointCloud2 buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_point_cloud2_set_point_step(uint8_t* buf, size_t len, uint32_t v);

/**
 * @brief Set the row_step field in place on a PointCloud2 buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_point_cloud2_set_row_step(uint8_t* buf, size_t len, uint32_t v);

/**
 * @brief Set the is_dense field in place on a PointCloud2 buffer (0=false, nonzero=true).
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_point_cloud2_set_is_dense(uint8_t* buf, size_t len, uint8_t v);

/* ---- sensor_msgs - CameraInfo ---- */

/**
 * @brief Set the stamp field in place on a CameraInfo buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_camera_info_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/**
 * @brief Set the height field in place on a CameraInfo buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_camera_info_set_height(uint8_t* buf, size_t len, uint32_t v);

/**
 * @brief Set the width field in place on a CameraInfo buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_camera_info_set_width(uint8_t* buf, size_t len, uint32_t v);

/**
 * @brief Set the 3x3 intrinsic matrix K (row-major, 9 f64 elements) in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_camera_info_set_k(uint8_t* buf, size_t len, const double* k);

/**
 * @brief Set the 3x3 rectification matrix R (row-major, 9 f64 elements) in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_camera_info_set_r(uint8_t* buf, size_t len, const double* r);

/**
 * @brief Set the 3x4 projection matrix P (row-major, 12 f64 elements) in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_camera_info_set_p(uint8_t* buf, size_t len, const double* p);

/**
 * @brief Set the binning_x field in place on a CameraInfo buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_camera_info_set_binning_x(uint8_t* buf, size_t len, uint32_t v);

/**
 * @brief Set the binning_y field in place on a CameraInfo buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_camera_info_set_binning_y(uint8_t* buf, size_t len, uint32_t v);

/**
 * @brief Set the RegionOfInterest (roi) field in place on a CameraInfo buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_camera_info_set_roi(uint8_t* buf, size_t len, uint32_t x_offset, uint32_t y_offset, uint32_t height, uint32_t width, uint8_t do_rectify);

/* ---- sensor_msgs - MagneticField ---- */

/**
 * @brief Set the stamp field in place on a MagneticField buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_magnetic_field_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/**
 * @brief Set the magnetic_field (Vector3) in place on a MagneticField buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_magnetic_field_set_magnetic_field(uint8_t* buf, size_t len, double x, double y, double z);

/**
 * @brief Set the 3x3 magnetic field covariance (row-major, 9 f64 elements) in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_magnetic_field_set_magnetic_field_covariance(uint8_t* buf, size_t len, const double* c);

/* ---- sensor_msgs - FluidPressure ---- */

/**
 * @brief Set the stamp field in place on a FluidPressure buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_fluid_pressure_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/**
 * @brief Set the fluid_pressure field in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_fluid_pressure_set_fluid_pressure(uint8_t* buf, size_t len, double v);

/**
 * @brief Set the variance field in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_fluid_pressure_set_variance(uint8_t* buf, size_t len, double v);

/* ---- sensor_msgs - Temperature ---- */

/**
 * @brief Set the stamp field in place on a Temperature buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_temperature_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/**
 * @brief Set the temperature field in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_temperature_set_temperature(uint8_t* buf, size_t len, double v);

/**
 * @brief Set the variance field in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_temperature_set_variance(uint8_t* buf, size_t len, double v);

/* ---- sensor_msgs - BatteryState ---- */

/**
 * @brief Set the stamp field in place on a BatteryState buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_battery_state_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/**
 * @brief Set the voltage field in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_battery_state_set_voltage(uint8_t* buf, size_t len, float v);

/**
 * @brief Set the temperature field in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_battery_state_set_temperature(uint8_t* buf, size_t len, float v);

/**
 * @brief Set the current field in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_battery_state_set_current(uint8_t* buf, size_t len, float v);

/**
 * @brief Set the charge field in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_battery_state_set_charge(uint8_t* buf, size_t len, float v);

/**
 * @brief Set the capacity field in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_battery_state_set_capacity(uint8_t* buf, size_t len, float v);

/**
 * @brief Set the design_capacity field in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_battery_state_set_design_capacity(uint8_t* buf, size_t len, float v);

/**
 * @brief Set the percentage field in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_battery_state_set_percentage(uint8_t* buf, size_t len, float v);

/**
 * @brief Set the power_supply_status field in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_battery_state_set_power_supply_status(uint8_t* buf, size_t len, uint8_t v);

/**
 * @brief Set the power_supply_health field in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_battery_state_set_power_supply_health(uint8_t* buf, size_t len, uint8_t v);

/**
 * @brief Set the power_supply_technology field in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_battery_state_set_power_supply_technology(uint8_t* buf, size_t len, uint8_t v);

/**
 * @brief Set the present field in place (0=false, nonzero=true).
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t sensor_msgs_battery_state_set_present(uint8_t* buf, size_t len, uint8_t v);

/* ---- edgefirst_msgs - Mask ---- */

/**
 * @brief Set the height field in place on a Mask buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_mask_set_height(uint8_t* buf, size_t len, uint32_t v);

/**
 * @brief Set the width field in place on a Mask buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_mask_set_width(uint8_t* buf, size_t len, uint32_t v);

/**
 * @brief Set the length field in place on a Mask buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_mask_set_length(uint8_t* buf, size_t len, uint32_t v);

/**
 * @brief Set the boxed field in place (0=false, nonzero=true).
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_mask_set_boxed(uint8_t* buf, size_t len, uint8_t v);

/* ---- edgefirst_msgs - LocalTime ---- */

/**
 * @brief Set the stamp field in place on a LocalTime buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_local_time_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/**
 * @brief Set the Date field in place on a LocalTime buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_local_time_set_date(uint8_t* buf, size_t len, uint16_t year, uint8_t month, uint8_t day);

/**
 * @brief Set the time (Time) field in place on a LocalTime buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_local_time_set_time(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/**
 * @brief Set the timezone field in place on a LocalTime buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_local_time_set_timezone(uint8_t* buf, size_t len, int16_t v);

/* ---- edgefirst_msgs - RadarCube ---- */

/**
 * @brief Set the stamp field in place on a RadarCube buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_radar_cube_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/**
 * @brief Set the timestamp (u64 ns) field in place on a RadarCube buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_radar_cube_set_timestamp(uint8_t* buf, size_t len, uint64_t v);

/**
 * @brief Set the is_complex field in place (0=false, nonzero=true).
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_radar_cube_set_is_complex(uint8_t* buf, size_t len, uint8_t v);

/* ---- edgefirst_msgs - RadarInfo ---- */

/**
 * @brief Set the stamp field in place on a RadarInfo buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_radar_info_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/**
 * @brief Set the cube field in place on a RadarInfo buffer (0=false, nonzero=true).
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_radar_info_set_cube(uint8_t* buf, size_t len, uint8_t v);

/* ---- edgefirst_msgs - Track ---- */

/**
 * @brief Set the lifetime field in place on a Track buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_track_set_lifetime(uint8_t* buf, size_t len, int32_t v);

/**
 * @brief Set the created (Time) field in place on a Track buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_track_set_created(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/* ---- edgefirst_msgs - DetectBox ---- */

/**
 * @brief Set the center_x field in place on a DetectBox buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_detect_box_set_center_x(uint8_t* buf, size_t len, float v);

/**
 * @brief Set the center_y field in place on a DetectBox buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_detect_box_set_center_y(uint8_t* buf, size_t len, float v);

/**
 * @brief Set the width field in place on a DetectBox buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_detect_box_set_width(uint8_t* buf, size_t len, float v);

/**
 * @brief Set the height field in place on a DetectBox buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_detect_box_set_height(uint8_t* buf, size_t len, float v);

/**
 * @brief Set the score field in place on a DetectBox buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_detect_box_set_score(uint8_t* buf, size_t len, float v);

/**
 * @brief Set the distance field in place on a DetectBox buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_detect_box_set_distance(uint8_t* buf, size_t len, float v);

/**
 * @brief Set the speed field in place on a DetectBox buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_detect_box_set_speed(uint8_t* buf, size_t len, float v);

/**
 * @brief Set the track_lifetime field in place on a DetectBox buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_detect_box_set_track_lifetime(uint8_t* buf, size_t len, int32_t v);

/**
 * @brief Set the track_created (Time) field in place on a DetectBox buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_detect_box_set_track_created(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/* ---- edgefirst_msgs - Detect ---- */

/**
 * @brief Set the stamp (Time) field in place on a Detect buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_detect_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/**
 * @brief Set the input_timestamp (Time) field in place on a Detect buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_detect_set_input_timestamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/**
 * @brief Set the model_time (Time) field in place on a Detect buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_detect_set_model_time(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/**
 * @brief Set the output_time (Time) field in place on a Detect buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_detect_set_output_time(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/* ---- edgefirst_msgs - Model ---- */

/**
 * @brief Set the stamp (Time) field in place on a Model buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_model_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/**
 * @brief Set the input_time (Duration) field in place on a Model buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_model_set_input_time(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/**
 * @brief Set the model_time (Duration) field in place on a Model buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_model_set_model_time(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/**
 * @brief Set the output_time (Duration) field in place on a Model buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_model_set_output_time(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/**
 * @brief Set the decode_time (Duration) field in place on a Model buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_model_set_decode_time(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/* ---- edgefirst_msgs - ModelInfo ---- */

/**
 * @brief Set the stamp field in place on a ModelInfo buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_model_info_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/**
 * @brief Set the legacy input_type field in place on a ModelInfo buffer.
 *
 * Also updates input_dtype when the buffer carries it.
 * @deprecated Use edgefirst_msgs_model_info_set_input_dtype().
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_model_info_set_input_type(uint8_t* buf, size_t len, uint8_t v);

/**
 * @brief Set the legacy output_type field in place on a ModelInfo buffer.
 *
 * Also updates output_dtype when the buffer carries it.
 * @deprecated Use edgefirst_msgs_model_info_set_output_dtype().
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_model_info_set_output_type(uint8_t* buf, size_t len, uint8_t v);

/**
 * @brief Set the input HAL dtype code (EDGEFIRST_MSGS_MODEL_INFO_DTYPE_*) in
 *        place on a ModelInfo buffer.
 *
 * Also rewrites the legacy input_type, so a buffer encoded before the dtype
 * fields existed still carries the value.
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_model_info_set_input_dtype(uint8_t* buf, size_t len, uint8_t v);

/**
 * @brief Set the output HAL dtype code (EDGEFIRST_MSGS_MODEL_INFO_DTYPE_*) in
 *        place on a ModelInfo buffer.
 *
 * Also rewrites the legacy output_type, so a buffer encoded before the dtype
 * fields existed still carries the value.
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_model_info_set_output_dtype(uint8_t* buf, size_t len, uint8_t v);

/* ---- edgefirst_msgs - Vibration ---- */

/**
 * @brief Set the stamp field in place on a Vibration buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_vibration_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/**
 * @brief Set the vibration (Vector3) field in place on a Vibration buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_vibration_set_vibration(uint8_t* buf, size_t len, double x, double y, double z);

/**
 * @brief Set the band_lower_hz field in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_vibration_set_band_lower_hz(uint8_t* buf, size_t len, float v);

/**
 * @brief Set the band_upper_hz field in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_vibration_set_band_upper_hz(uint8_t* buf, size_t len, float v);

/**
 * @brief Set the measurement_type field in place on a Vibration buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_vibration_set_measurement_type(uint8_t* buf, size_t len, uint8_t v);

/**
 * @brief Set the unit field in place on a Vibration buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t edgefirst_msgs_vibration_set_unit(uint8_t* buf, size_t len, uint8_t v);

/* ---- edgefirst_msgs - CostmapStatus ---- */

/**
 * @name CostmapStatus in-place setters
 *
 * Each setter re-parses the buffer to locate the field offset, then writes
 * the value directly.
 *
 * @p buf is the CDR buffer to mutate; @p len is its length in bytes (must
 * match the encoded CDR length). Each returns 0 on success, -1 on error
 * (errno: EINVAL for NULL buf, EBADMSG if buf is not a valid encoded
 * CostmapStatus).
 * @{
 */
int32_t edgefirst_msgs_costmap_status_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);
int32_t edgefirst_msgs_costmap_status_set_reset_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);
int32_t edgefirst_msgs_costmap_status_set_scans_processed(uint8_t* buf, size_t len, uint32_t v);
int32_t edgefirst_msgs_costmap_status_set_scans_skipped(uint8_t* buf, size_t len, uint32_t v);
int32_t edgefirst_msgs_costmap_status_set_scans_dropped(uint8_t* buf, size_t len, uint32_t v);
int32_t edgefirst_msgs_costmap_status_set_class_misses(uint8_t* buf, size_t len, uint32_t v);
int32_t edgefirst_msgs_costmap_status_set_conflicts(uint8_t* buf, size_t len, uint32_t v);
int32_t edgefirst_msgs_costmap_status_set_flags(uint8_t* buf, size_t len, uint32_t v);
int32_t edgefirst_msgs_costmap_status_set_trusted_range(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_costmap_status_set_pose_source(uint8_t* buf, size_t len, uint8_t v);
int32_t edgefirst_msgs_costmap_status_set_source_mode(uint8_t* buf, size_t len, uint8_t v);
int32_t edgefirst_msgs_costmap_status_set_lidar_health(uint8_t* buf, size_t len, uint8_t v);
int32_t edgefirst_msgs_costmap_status_set_camera_health(uint8_t* buf, size_t len, uint8_t v);
int32_t edgefirst_msgs_costmap_status_set_imu_health(uint8_t* buf, size_t len, uint8_t v);
int32_t edgefirst_msgs_costmap_status_set_map_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);
int32_t edgefirst_msgs_costmap_status_set_last_change_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);
int32_t edgefirst_msgs_costmap_status_set_blind_range(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_costmap_status_set_tracks(uint8_t* buf, size_t len, uint32_t v);
/** @} */

/* ---- edgefirst_msgs - PlannerStatus ---- */

/**
 * @name PlannerStatus in-place setters
 *
 * Each setter re-parses the buffer to locate the field offset, then writes
 * the value directly.
 *
 * @p buf is the CDR buffer to mutate; @p len is its length in bytes (must
 * match the encoded CDR length). Each returns 0 on success, -1 on error
 * (errno: EINVAL for NULL buf, EBADMSG if buf is not a valid encoded
 * PlannerStatus).
 * @{
 */
int32_t edgefirst_msgs_planner_status_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);
int32_t edgefirst_msgs_planner_status_set_reset_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);
int32_t edgefirst_msgs_planner_status_set_plans(uint8_t* buf, size_t len, uint32_t v);
int32_t edgefirst_msgs_planner_status_set_failed_checks(uint8_t* buf, size_t len, uint32_t v);
int32_t edgefirst_msgs_planner_status_set_inputs_skipped(uint8_t* buf, size_t len, uint32_t v);
int32_t edgefirst_msgs_planner_status_set_known_free_length(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_planner_status_set_speed_limit(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_planner_status_set_time_to_collision(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_planner_status_set_state(uint8_t* buf, size_t len, uint8_t v);
int32_t edgefirst_msgs_planner_status_set_speed_limit_term(uint8_t* buf, size_t len, uint8_t v);
int32_t edgefirst_msgs_planner_status_set_changes(uint8_t* buf, size_t len, uint32_t v);
int32_t edgefirst_msgs_planner_status_set_reroutes(uint8_t* buf, size_t len, uint32_t v);
int32_t edgefirst_msgs_planner_status_set_holds(uint8_t* buf, size_t len, uint32_t v);
int32_t edgefirst_msgs_planner_status_set_length(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_planner_status_set_cost(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_planner_status_set_last_change_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);
int32_t edgefirst_msgs_planner_status_set_suggested_goal(uint8_t* buf, size_t len, double x, double y, double z);
/** @} */

/* ---- edgefirst_msgs - Reason ---- */

/**
 * @name Reason in-place setters
 *
 * Each setter re-parses the buffer to locate the field offset, then writes
 * the value directly.
 *
 * @p buf is the CDR buffer to mutate; @p len is its length in bytes (must
 * match the encoded CDR length). Each returns 0 on success, -1 on error
 * (errno: EINVAL for NULL buf, EBADMSG if buf is not a valid encoded
 * Reason). @p buf holds a standalone Reason message.
 * @{
 */
int32_t edgefirst_msgs_reason_set_code(uint8_t* buf, size_t len, uint16_t v);
int32_t edgefirst_msgs_reason_set_subject(uint8_t* buf, size_t len, uint8_t v);
int32_t edgefirst_msgs_reason_set_motion(uint8_t* buf, size_t len, uint8_t v);
int32_t edgefirst_msgs_reason_set_side(uint8_t* buf, size_t len, uint8_t v);
int32_t edgefirst_msgs_reason_set_subject_id(uint8_t* buf, size_t len, uint32_t v);
int32_t edgefirst_msgs_reason_set_position(uint8_t* buf, size_t len, double x, double y, double z);
int32_t edgefirst_msgs_reason_set_distance(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_reason_set_along(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_reason_set_time_in(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_reason_set_time_out(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_reason_set_eta(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_reason_set_value(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_reason_set_limit(uint8_t* buf, size_t len, float v);
/** @} */

/* ---- edgefirst_msgs - Target ---- */

/**
 * @name Target in-place setters
 *
 * Each setter re-parses the buffer to locate the field offset, then writes
 * the value directly.
 *
 * @p buf is the CDR buffer to mutate; @p len is its length in bytes (must
 * match the encoded CDR length). Each returns 0 on success, -1 on error
 * (errno: EINVAL for NULL buf, EBADMSG if buf is not a valid encoded
 * Target). @p buf holds a standalone Target message. The covariance setter
 * reads 4 floats from @p cov and also fails with EINVAL when it is NULL.
 * @{
 */
int32_t edgefirst_msgs_target_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);
int32_t edgefirst_msgs_target_set_id(uint8_t* buf, size_t len, uint32_t v);
int32_t edgefirst_msgs_target_set_state(uint8_t* buf, size_t len, uint8_t v);
int32_t edgefirst_msgs_target_set_sources(uint8_t* buf, size_t len, uint8_t v);
int32_t edgefirst_msgs_target_set_confidence(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_target_set_track_id(uint8_t* buf, size_t len, uint32_t v);
int32_t edgefirst_msgs_target_set_position(uint8_t* buf, size_t len, double x, double y, double z);
int32_t edgefirst_msgs_target_set_velocity(uint8_t* buf, size_t len, double x, double y, double z);
int32_t edgefirst_msgs_target_set_position_covariance(uint8_t* buf, size_t len, const float* cov);
int32_t edgefirst_msgs_target_set_radius(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_target_set_standoff(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_target_set_unseen(uint8_t* buf, size_t len, float v);
/** @} */

/* ---- edgefirst_msgs - ObstacleTrack ---- */

/**
 * @name ObstacleTrack in-place setters
 *
 * Each setter re-parses the buffer to locate the field offset, then writes
 * the value directly.
 *
 * @p buf is the CDR buffer to mutate; @p len is its length in bytes (must
 * match the encoded CDR length). Each returns 0 on success, -1 on error
 * (errno: EINVAL for NULL buf, EBADMSG if buf is not a valid encoded
 * ObstacleTrack). @p buf holds a standalone ObstacleTrack message. The covariance setters
 * read 4 floats from @p cov and also fail with EINVAL when it is NULL.
 * @{
 */
int32_t edgefirst_msgs_obstacle_track_set_id(uint8_t* buf, size_t len, uint32_t v);
int32_t edgefirst_msgs_obstacle_track_set_camera_track_id(uint8_t* buf, size_t len, uint32_t v);
int32_t edgefirst_msgs_obstacle_track_set_state(uint8_t* buf, size_t len, uint8_t v);
int32_t edgefirst_msgs_obstacle_track_set_sources(uint8_t* buf, size_t len, uint8_t v);
int32_t edgefirst_msgs_obstacle_track_set_dynamic(uint8_t* buf, size_t len, bool v);
int32_t edgefirst_msgs_obstacle_track_set_confidence(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_obstacle_track_set_position(uint8_t* buf, size_t len, double x, double y, double z);
int32_t edgefirst_msgs_obstacle_track_set_velocity(uint8_t* buf, size_t len, double x, double y, double z);
int32_t edgefirst_msgs_obstacle_track_set_position_covariance(uint8_t* buf, size_t len, const float* cov);
int32_t edgefirst_msgs_obstacle_track_set_velocity_covariance(uint8_t* buf, size_t len, const float* cov);
int32_t edgefirst_msgs_obstacle_track_set_radius(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_obstacle_track_set_expected_radius(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_obstacle_track_set_length(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_obstacle_track_set_width(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_obstacle_track_set_heading(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_obstacle_track_set_height(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_obstacle_track_set_points(uint8_t* buf, size_t len, uint32_t v);
int32_t edgefirst_msgs_obstacle_track_set_age(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_obstacle_track_set_unseen(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_obstacle_track_set_prediction_step(uint8_t* buf, size_t len, float v);
/** @} */

/* ---- edgefirst_msgs - ObstacleTrackArray ---- */

/**
 * @name ObstacleTrackArray in-place setters
 *
 * Each setter re-parses the buffer to locate the field offset, then writes
 * the value directly.
 *
 * @p buf is the CDR buffer to mutate; @p len is its length in bytes (must
 * match the encoded CDR length). Each returns 0 on success, -1 on error
 * (errno: EINVAL for NULL buf, EBADMSG if buf is not a valid encoded
 * ObstacleTrackArray).
 * @{
 */
int32_t edgefirst_msgs_obstacle_track_array_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);
/** @} */

/* ---- edgefirst_msgs - Passage ---- */

/**
 * @name Passage in-place setters
 *
 * Each setter re-parses the buffer to locate the field offset, then writes
 * the value directly.
 *
 * @p buf is the CDR buffer to mutate; @p len is its length in bytes (must
 * match the encoded CDR length). Each returns 0 on success, -1 on error
 * (errno: EINVAL for NULL buf, EBADMSG if buf is not a valid encoded
 * Passage). @p buf holds a standalone Passage message.
 * @{
 */
int32_t edgefirst_msgs_passage_set_id(uint8_t* buf, size_t len, uint32_t v);
int32_t edgefirst_msgs_passage_set_kind(uint8_t* buf, size_t len, uint8_t v);
int32_t edgefirst_msgs_passage_set_state(uint8_t* buf, size_t len, uint8_t v);
int32_t edgefirst_msgs_passage_set_sources(uint8_t* buf, size_t len, uint8_t v);
int32_t edgefirst_msgs_passage_set_opens(uint8_t* buf, size_t len, uint8_t v);
int32_t edgefirst_msgs_passage_set_confidence(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_passage_set_start(uint8_t* buf, size_t len, double x, double y, double z);
int32_t edgefirst_msgs_passage_set_end(uint8_t* buf, size_t len, double x, double y, double z);
int32_t edgefirst_msgs_passage_set_clear_width(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_passage_set_swing(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_passage_set_angle(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_passage_set_unseen(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_passage_set_since_change(uint8_t* buf, size_t len, float v);
/** @} */

/* ---- edgefirst_msgs - PassageArray ---- */

/**
 * @name PassageArray in-place setters
 *
 * Each setter re-parses the buffer to locate the field offset, then writes
 * the value directly.
 *
 * @p buf is the CDR buffer to mutate; @p len is its length in bytes (must
 * match the encoded CDR length). Each returns 0 on success, -1 on error
 * (errno: EINVAL for NULL buf, EBADMSG if buf is not a valid encoded
 * PassageArray).
 * @{
 */
int32_t edgefirst_msgs_passage_array_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);
/** @} */

/* ---- edgefirst_msgs - SurfaceGrid ---- */

/**
 * @name SurfaceGrid in-place setters
 *
 * Each setter re-parses the buffer to locate the field offset, then writes
 * the value directly.
 *
 * @p buf is the CDR buffer to mutate; @p len is its length in bytes (must
 * match the encoded CDR length). Each returns 0 on success, -1 on error
 * (errno: EINVAL for NULL buf, EBADMSG if buf is not a valid encoded
 * SurfaceGrid).
 * @{
 */
int32_t edgefirst_msgs_surface_grid_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);
/** @} */

/* ---- edgefirst_msgs - LidarInfo ---- */

/**
 * @name LidarInfo in-place setters
 *
 * Each setter re-parses the buffer to locate the field offset, then writes
 * the value directly.
 *
 * @p buf is the CDR buffer to mutate; @p len is its length in bytes (must
 * match the encoded CDR length). Each returns 0 on success, -1 on error
 * (errno: EINVAL for NULL buf, EBADMSG if buf is not a valid encoded
 * LidarInfo).
 * @{
 */
int32_t edgefirst_msgs_lidar_info_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);
int32_t edgefirst_msgs_lidar_info_set_time_sync(uint8_t* buf, size_t len, uint8_t v);
int32_t edgefirst_msgs_lidar_info_set_scan_rate(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_lidar_info_set_scan_duration(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_lidar_info_set_points(uint8_t* buf, size_t len, uint32_t v);
int32_t edgefirst_msgs_lidar_info_set_columns(uint8_t* buf, size_t len, uint32_t v);
int32_t edgefirst_msgs_lidar_info_set_rows(uint8_t* buf, size_t len, uint32_t v);
int32_t edgefirst_msgs_lidar_info_set_returns(uint8_t* buf, size_t len, uint8_t v);
int32_t edgefirst_msgs_lidar_info_set_range_min(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_lidar_info_set_range_max(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_lidar_info_set_azimuth_min(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_lidar_info_set_azimuth_max(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_lidar_info_set_elevation_min(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_lidar_info_set_elevation_max(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_lidar_info_set_azimuth_step(uint8_t* buf, size_t len, float v);
/** @} */

/* ---- edgefirst_msgs - ControllerStatus ---- */

/**
 * @name ControllerStatus in-place setters
 *
 * Each setter re-parses the buffer to locate the field offset, then writes
 * the value directly.
 *
 * @p buf is the CDR buffer to mutate; @p len is its length in bytes (must
 * match the encoded CDR length). Each returns 0 on success, -1 on error
 * (errno: EINVAL for NULL buf, EBADMSG if buf is not a valid encoded
 * ControllerStatus).
 * @{
 */
int32_t edgefirst_msgs_controller_status_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);
int32_t edgefirst_msgs_controller_status_set_reset_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);
int32_t edgefirst_msgs_controller_status_set_stops(uint8_t* buf, size_t len, uint32_t v);
int32_t edgefirst_msgs_controller_status_set_slowdowns(uint8_t* buf, size_t len, uint32_t v);
int32_t edgefirst_msgs_controller_status_set_waits(uint8_t* buf, size_t len, uint32_t v);
int32_t edgefirst_msgs_controller_status_set_blocks(uint8_t* buf, size_t len, uint32_t v);
int32_t edgefirst_msgs_controller_status_set_mode(uint8_t* buf, size_t len, uint8_t v);
int32_t edgefirst_msgs_controller_status_set_state(uint8_t* buf, size_t len, uint8_t v);
int32_t edgefirst_msgs_controller_status_set_owner(uint8_t* buf, size_t len, uint8_t v);
int32_t edgefirst_msgs_controller_status_set_robot_mode(uint8_t* buf, size_t len, uint8_t v);
int32_t edgefirst_msgs_controller_status_set_verdict(uint8_t* buf, size_t len, uint8_t v);
int32_t edgefirst_msgs_controller_status_set_speed_cap_term(uint8_t* buf, size_t len, uint8_t v);
int32_t edgefirst_msgs_controller_status_set_speed_cap(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_controller_status_set_free_distance(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_controller_status_set_cross_track_error(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_controller_status_set_goal_distance(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_controller_status_set_target_bearing(uint8_t* buf, size_t len, float v);
int32_t edgefirst_msgs_controller_status_set_requested(uint8_t* buf, size_t len, double lx, double ly, double lz, double ax, double ay, double az);
int32_t edgefirst_msgs_controller_status_set_sent(uint8_t* buf, size_t len, double lx, double ly, double lz, double ax, double ay, double az);
int32_t edgefirst_msgs_controller_status_set_measured(uint8_t* buf, size_t len, double lx, double ly, double lz, double ax, double ay, double az);
/** @} */

/* ---- foxglove_msgs - FoxgloveCompressedVideo ---- */

/**
 * @brief Set the stamp field in place on a FoxgloveCompressedVideo buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t foxglove_msgs_compressed_video_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/** @brief Alias for foxglove_msgs_compressed_video_set_stamp; matches Foxglove schema naming. */
int32_t foxglove_msgs_compressed_video_set_timestamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/* ---- foxglove_msgs - FoxgloveCompressedImage ---- */

/**
 * @brief Set the stamp field in place on a FoxgloveCompressedImage buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t foxglove_msgs_compressed_image_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/** @brief Alias for foxglove_msgs_compressed_image_set_stamp; matches Foxglove schema naming. */
int32_t foxglove_msgs_compressed_image_set_timestamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/* ---- foxglove_msgs - FoxgloveTextAnnotation ---- */

/**
 * @brief Set the timestamp field in place on a FoxgloveTextAnnotation buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t foxglove_msgs_text_annotation_set_timestamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/**
 * @brief Set the position (FoxglovePoint2) field in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t foxglove_msgs_text_annotation_set_position(uint8_t* buf, size_t len, double x, double y);

/**
 * @brief Set the font_size field in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t foxglove_msgs_text_annotation_set_font_size(uint8_t* buf, size_t len, double v);

/**
 * @brief Set the text_color (FoxgloveColor) field in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t foxglove_msgs_text_annotation_set_text_color(uint8_t* buf, size_t len, double r, double g, double b, double a);

/**
 * @brief Set the background_color (FoxgloveColor) field in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t foxglove_msgs_text_annotation_set_background_color(uint8_t* buf, size_t len, double r, double g, double b, double a);

/* ---- foxglove_msgs - FoxglovePointAnnotation ---- */

/**
 * @brief Set the timestamp field in place on a FoxglovePointAnnotation buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t foxglove_msgs_point_annotation_set_timestamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/**
 * @brief Set the type_ field in place on a FoxglovePointAnnotation buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t foxglove_msgs_point_annotation_set_type(uint8_t* buf, size_t len, uint8_t v);

/**
 * @brief Set the outline_color (FoxgloveColor) field in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t foxglove_msgs_point_annotation_set_outline_color(uint8_t* buf, size_t len, double r, double g, double b, double a);

/**
 * @brief Set the fill_color (FoxgloveColor) field in place.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t foxglove_msgs_point_annotation_set_fill_color(uint8_t* buf, size_t len, double r, double g, double b, double a);

/**
 * @brief Set the thickness field in place on a FoxglovePointAnnotation buffer.
 *
 * Re-parses the buffer to locate the field offset, then writes the value
 * directly. Fixed-size fields only — use the builder API for variable-length
 * fields (strings, bulk data, nested sequences).
 *
 * @param buf CDR buffer to mutate.
 * @param len Length of buf in bytes (must match the encoded CDR length).
 * @return 0 on success, -1 on error (errno: EINVAL for NULL buf, EBADMSG
 *         if buf is not a valid encoded message of this type).
 */
int32_t foxglove_msgs_point_annotation_set_thickness(uint8_t* buf, size_t len, double v);

/* ═══════════════════════════════════════════════════════════════════════════
 * mavros_msgs — MAVLink/MAVROS Message Types
 * ═══════════════════════════════════════════════════════════════════════════ */

/**
 * @defgroup mavros_msgs mavros_msgs
 * @brief MAVLink/MAVROS message types for UAV telemetry and status.
 * @{
 */

/* ── Altitude ─────────────────────────────────────────────────────────── */

/** @brief Opaque handle to a mavros_msgs/Altitude view. */
typedef struct mavros_msgs_altitude_t mavros_msgs_altitude_t;

mavros_msgs_altitude_t* mavros_msgs_altitude_from_cdr(const uint8_t* data, size_t len);
void mavros_msgs_altitude_free(mavros_msgs_altitude_t* view);
const uint8_t* mavros_msgs_altitude_as_cdr(const mavros_msgs_altitude_t* view, size_t* out_len);
int32_t mavros_msgs_altitude_get_stamp_sec(const mavros_msgs_altitude_t* view);
uint32_t mavros_msgs_altitude_get_stamp_nanosec(const mavros_msgs_altitude_t* view);
const char* mavros_msgs_altitude_get_frame_id(const mavros_msgs_altitude_t* view);
float mavros_msgs_altitude_get_monotonic(const mavros_msgs_altitude_t* view);
float mavros_msgs_altitude_get_amsl(const mavros_msgs_altitude_t* view);
float mavros_msgs_altitude_get_local(const mavros_msgs_altitude_t* view);
float mavros_msgs_altitude_get_relative(const mavros_msgs_altitude_t* view);
float mavros_msgs_altitude_get_terrain(const mavros_msgs_altitude_t* view);
float mavros_msgs_altitude_get_bottom_clearance(const mavros_msgs_altitude_t* view);
/** @brief Opaque builder handle for mavros_msgs_altitude_t messages. */
typedef struct mavros_msgs_altitude_builder_s mavros_msgs_altitude_builder_t;
mavros_msgs_altitude_builder_t* mavros_msgs_altitude_builder_new(void);
void mavros_msgs_altitude_builder_free(mavros_msgs_altitude_builder_t* b);
void mavros_msgs_altitude_builder_set_stamp(mavros_msgs_altitude_builder_t* b, int32_t sec, uint32_t nanosec);
int  mavros_msgs_altitude_builder_set_frame_id(mavros_msgs_altitude_builder_t* b, const char* s);
void mavros_msgs_altitude_builder_set_monotonic(mavros_msgs_altitude_builder_t* b, float v);
void mavros_msgs_altitude_builder_set_amsl(mavros_msgs_altitude_builder_t* b, float v);
void mavros_msgs_altitude_builder_set_local(mavros_msgs_altitude_builder_t* b, float v);
void mavros_msgs_altitude_builder_set_relative(mavros_msgs_altitude_builder_t* b, float v);
void mavros_msgs_altitude_builder_set_terrain(mavros_msgs_altitude_builder_t* b, float v);
void mavros_msgs_altitude_builder_set_bottom_clearance(mavros_msgs_altitude_builder_t* b, float v);
int  mavros_msgs_altitude_builder_build(mavros_msgs_altitude_builder_t* b, uint8_t** out_bytes, size_t* out_len);
int  mavros_msgs_altitude_builder_encode_into(mavros_msgs_altitude_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);


/* ── VfrHud ───────────────────────────────────────────────────────────── */

/** @brief Opaque handle to a mavros_msgs/VfrHud view. */
typedef struct mavros_msgs_vfrhud_t mavros_msgs_vfrhud_t;

mavros_msgs_vfrhud_t* mavros_msgs_vfrhud_from_cdr(const uint8_t* data, size_t len);
void mavros_msgs_vfrhud_free(mavros_msgs_vfrhud_t* view);
const uint8_t* mavros_msgs_vfrhud_as_cdr(const mavros_msgs_vfrhud_t* view, size_t* out_len);
int32_t mavros_msgs_vfrhud_get_stamp_sec(const mavros_msgs_vfrhud_t* view);
uint32_t mavros_msgs_vfrhud_get_stamp_nanosec(const mavros_msgs_vfrhud_t* view);
const char* mavros_msgs_vfrhud_get_frame_id(const mavros_msgs_vfrhud_t* view);
float mavros_msgs_vfrhud_get_airspeed(const mavros_msgs_vfrhud_t* view);
float mavros_msgs_vfrhud_get_groundspeed(const mavros_msgs_vfrhud_t* view);
int16_t mavros_msgs_vfrhud_get_heading(const mavros_msgs_vfrhud_t* view);
float mavros_msgs_vfrhud_get_throttle(const mavros_msgs_vfrhud_t* view);
float mavros_msgs_vfrhud_get_altitude(const mavros_msgs_vfrhud_t* view);
float mavros_msgs_vfrhud_get_climb(const mavros_msgs_vfrhud_t* view);
/** @brief Opaque builder handle for mavros_msgs_vfrhud_t messages. */
typedef struct mavros_msgs_vfrhud_builder_s mavros_msgs_vfrhud_builder_t;
mavros_msgs_vfrhud_builder_t* mavros_msgs_vfrhud_builder_new(void);
void mavros_msgs_vfrhud_builder_free(mavros_msgs_vfrhud_builder_t* b);
void mavros_msgs_vfrhud_builder_set_stamp(mavros_msgs_vfrhud_builder_t* b, int32_t sec, uint32_t nanosec);
int  mavros_msgs_vfrhud_builder_set_frame_id(mavros_msgs_vfrhud_builder_t* b, const char* s);
void mavros_msgs_vfrhud_builder_set_airspeed(mavros_msgs_vfrhud_builder_t* b, float v);
void mavros_msgs_vfrhud_builder_set_groundspeed(mavros_msgs_vfrhud_builder_t* b, float v);
void mavros_msgs_vfrhud_builder_set_heading(mavros_msgs_vfrhud_builder_t* b, int16_t v);
void mavros_msgs_vfrhud_builder_set_throttle(mavros_msgs_vfrhud_builder_t* b, float v);
void mavros_msgs_vfrhud_builder_set_altitude(mavros_msgs_vfrhud_builder_t* b, float v);
void mavros_msgs_vfrhud_builder_set_climb(mavros_msgs_vfrhud_builder_t* b, float v);
int  mavros_msgs_vfrhud_builder_build(mavros_msgs_vfrhud_builder_t* b, uint8_t** out_bytes, size_t* out_len);
int  mavros_msgs_vfrhud_builder_encode_into(mavros_msgs_vfrhud_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);


/* ── EstimatorStatus ──────────────────────────────────────────────────── */

/** @brief Opaque handle to a mavros_msgs/EstimatorStatus view. */
typedef struct mavros_msgs_estimator_status_t mavros_msgs_estimator_status_t;

mavros_msgs_estimator_status_t* mavros_msgs_estimator_status_from_cdr(const uint8_t* data, size_t len);
void mavros_msgs_estimator_status_free(mavros_msgs_estimator_status_t* view);
const uint8_t* mavros_msgs_estimator_status_as_cdr(const mavros_msgs_estimator_status_t* view, size_t* out_len);
int32_t mavros_msgs_estimator_status_get_stamp_sec(const mavros_msgs_estimator_status_t* view);
uint32_t mavros_msgs_estimator_status_get_stamp_nanosec(const mavros_msgs_estimator_status_t* view);
const char* mavros_msgs_estimator_status_get_frame_id(const mavros_msgs_estimator_status_t* view);
bool mavros_msgs_estimator_status_get_attitude_status_flag(const mavros_msgs_estimator_status_t* view);
bool mavros_msgs_estimator_status_get_velocity_horiz_status_flag(const mavros_msgs_estimator_status_t* view);
bool mavros_msgs_estimator_status_get_velocity_vert_status_flag(const mavros_msgs_estimator_status_t* view);
bool mavros_msgs_estimator_status_get_pos_horiz_rel_status_flag(const mavros_msgs_estimator_status_t* view);
bool mavros_msgs_estimator_status_get_pos_horiz_abs_status_flag(const mavros_msgs_estimator_status_t* view);
bool mavros_msgs_estimator_status_get_pos_vert_abs_status_flag(const mavros_msgs_estimator_status_t* view);
bool mavros_msgs_estimator_status_get_pos_vert_agl_status_flag(const mavros_msgs_estimator_status_t* view);
bool mavros_msgs_estimator_status_get_const_pos_mode_status_flag(const mavros_msgs_estimator_status_t* view);
bool mavros_msgs_estimator_status_get_pred_pos_horiz_rel_status_flag(const mavros_msgs_estimator_status_t* view);
bool mavros_msgs_estimator_status_get_pred_pos_horiz_abs_status_flag(const mavros_msgs_estimator_status_t* view);
bool mavros_msgs_estimator_status_get_gps_glitch_status_flag(const mavros_msgs_estimator_status_t* view);
bool mavros_msgs_estimator_status_get_accel_error_status_flag(const mavros_msgs_estimator_status_t* view);
/** @brief Opaque builder handle for mavros_msgs_estimator_status_t messages. */
typedef struct mavros_msgs_estimator_status_builder_s mavros_msgs_estimator_status_builder_t;
mavros_msgs_estimator_status_builder_t* mavros_msgs_estimator_status_builder_new(void);
void mavros_msgs_estimator_status_builder_free(mavros_msgs_estimator_status_builder_t* b);
void mavros_msgs_estimator_status_builder_set_stamp(mavros_msgs_estimator_status_builder_t* b, int32_t sec, uint32_t nanosec);
int  mavros_msgs_estimator_status_builder_set_frame_id(mavros_msgs_estimator_status_builder_t* b, const char* s);
void mavros_msgs_estimator_status_builder_set_attitude_status_flag(mavros_msgs_estimator_status_builder_t* b, bool v);
void mavros_msgs_estimator_status_builder_set_velocity_horiz_status_flag(mavros_msgs_estimator_status_builder_t* b, bool v);
void mavros_msgs_estimator_status_builder_set_velocity_vert_status_flag(mavros_msgs_estimator_status_builder_t* b, bool v);
void mavros_msgs_estimator_status_builder_set_pos_horiz_rel_status_flag(mavros_msgs_estimator_status_builder_t* b, bool v);
void mavros_msgs_estimator_status_builder_set_pos_horiz_abs_status_flag(mavros_msgs_estimator_status_builder_t* b, bool v);
void mavros_msgs_estimator_status_builder_set_pos_vert_abs_status_flag(mavros_msgs_estimator_status_builder_t* b, bool v);
void mavros_msgs_estimator_status_builder_set_pos_vert_agl_status_flag(mavros_msgs_estimator_status_builder_t* b, bool v);
void mavros_msgs_estimator_status_builder_set_const_pos_mode_status_flag(mavros_msgs_estimator_status_builder_t* b, bool v);
void mavros_msgs_estimator_status_builder_set_pred_pos_horiz_rel_status_flag(mavros_msgs_estimator_status_builder_t* b, bool v);
void mavros_msgs_estimator_status_builder_set_pred_pos_horiz_abs_status_flag(mavros_msgs_estimator_status_builder_t* b, bool v);
void mavros_msgs_estimator_status_builder_set_gps_glitch_status_flag(mavros_msgs_estimator_status_builder_t* b, bool v);
void mavros_msgs_estimator_status_builder_set_accel_error_status_flag(mavros_msgs_estimator_status_builder_t* b, bool v);
int  mavros_msgs_estimator_status_builder_build(mavros_msgs_estimator_status_builder_t* b, uint8_t** out_bytes, size_t* out_len);
int  mavros_msgs_estimator_status_builder_encode_into(mavros_msgs_estimator_status_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);


/* ── ExtendedState ────────────────────────────────────────────────────── */

/** @brief Opaque handle to a mavros_msgs/ExtendedState view. */
typedef struct mavros_msgs_extended_state_t mavros_msgs_extended_state_t;

/** VTOL state constants. */
#define ROS_MAVROS_VTOL_STATE_UNDEFINED        0
#define ROS_MAVROS_VTOL_STATE_TRANSITION_TO_FW 1
#define ROS_MAVROS_VTOL_STATE_TRANSITION_TO_MC 2
#define ROS_MAVROS_VTOL_STATE_MC               3
#define ROS_MAVROS_VTOL_STATE_FW               4

/** Landed state constants. */
#define ROS_MAVROS_LANDED_STATE_UNDEFINED  0
#define ROS_MAVROS_LANDED_STATE_ON_GROUND  1
#define ROS_MAVROS_LANDED_STATE_IN_AIR     2
#define ROS_MAVROS_LANDED_STATE_TAKEOFF    3
#define ROS_MAVROS_LANDED_STATE_LANDING    4

mavros_msgs_extended_state_t* mavros_msgs_extended_state_from_cdr(const uint8_t* data, size_t len);
void mavros_msgs_extended_state_free(mavros_msgs_extended_state_t* view);
const uint8_t* mavros_msgs_extended_state_as_cdr(const mavros_msgs_extended_state_t* view, size_t* out_len);
int32_t mavros_msgs_extended_state_get_stamp_sec(const mavros_msgs_extended_state_t* view);
uint32_t mavros_msgs_extended_state_get_stamp_nanosec(const mavros_msgs_extended_state_t* view);
const char* mavros_msgs_extended_state_get_frame_id(const mavros_msgs_extended_state_t* view);
uint8_t mavros_msgs_extended_state_get_vtol_state(const mavros_msgs_extended_state_t* view);
uint8_t mavros_msgs_extended_state_get_landed_state(const mavros_msgs_extended_state_t* view);
/** @brief Opaque builder handle for mavros_msgs_extended_state_t messages. */
typedef struct mavros_msgs_extended_state_builder_s mavros_msgs_extended_state_builder_t;
mavros_msgs_extended_state_builder_t* mavros_msgs_extended_state_builder_new(void);
void mavros_msgs_extended_state_builder_free(mavros_msgs_extended_state_builder_t* b);
void mavros_msgs_extended_state_builder_set_stamp(mavros_msgs_extended_state_builder_t* b, int32_t sec, uint32_t nanosec);
int  mavros_msgs_extended_state_builder_set_frame_id(mavros_msgs_extended_state_builder_t* b, const char* s);
void mavros_msgs_extended_state_builder_set_vtol_state(mavros_msgs_extended_state_builder_t* b, uint8_t v);
void mavros_msgs_extended_state_builder_set_landed_state(mavros_msgs_extended_state_builder_t* b, uint8_t v);
int  mavros_msgs_extended_state_builder_build(mavros_msgs_extended_state_builder_t* b, uint8_t** out_bytes, size_t* out_len);
int  mavros_msgs_extended_state_builder_encode_into(mavros_msgs_extended_state_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);


/* ── SysStatus ────────────────────────────────────────────────────────── */

/**
 * @brief Opaque handle to a mavros_msgs/SysStatus view.
 *
 * Field units follow the raw MAVLink SYS_STATUS message definition —
 * no conversions are applied.
 * @see https://mavlink.io/en/messages/common.html#SYS_STATUS
 */
typedef struct mavros_msgs_sys_status_t mavros_msgs_sys_status_t;

mavros_msgs_sys_status_t* mavros_msgs_sys_status_from_cdr(const uint8_t* data, size_t len);
void mavros_msgs_sys_status_free(mavros_msgs_sys_status_t* view);
const uint8_t* mavros_msgs_sys_status_as_cdr(const mavros_msgs_sys_status_t* view, size_t* out_len);
int32_t mavros_msgs_sys_status_get_stamp_sec(const mavros_msgs_sys_status_t* view);
uint32_t mavros_msgs_sys_status_get_stamp_nanosec(const mavros_msgs_sys_status_t* view);
const char* mavros_msgs_sys_status_get_frame_id(const mavros_msgs_sys_status_t* view);
/** @brief Bitmask of onboard sensors present. */
uint32_t mavros_msgs_sys_status_get_sensors_present(const mavros_msgs_sys_status_t* view);
/** @brief Bitmask of onboard sensors enabled. */
uint32_t mavros_msgs_sys_status_get_sensors_enabled(const mavros_msgs_sys_status_t* view);
/** @brief Bitmask of onboard sensors reporting healthy. */
uint32_t mavros_msgs_sys_status_get_sensors_health(const mavros_msgs_sys_status_t* view);
/** @brief Maximum CPU/MCU usage in per-mille (0–1000). */
uint16_t mavros_msgs_sys_status_get_load(const mavros_msgs_sys_status_t* view);
/** @brief Battery voltage in millivolts (mV). UINT16_MAX if unknown. */
uint16_t mavros_msgs_sys_status_get_voltage_battery(const mavros_msgs_sys_status_t* view);
/** @brief Battery current in centi-amperes (cA, 10 mA steps). -1 if unknown. */
int16_t mavros_msgs_sys_status_get_current_battery(const mavros_msgs_sys_status_t* view);
/** @brief Battery remaining, 0–100 (%). -1 if not estimated. */
int8_t mavros_msgs_sys_status_get_battery_remaining(const mavros_msgs_sys_status_t* view);
/** @brief Communication drop rate in per-mille. */
uint16_t mavros_msgs_sys_status_get_drop_rate_comm(const mavros_msgs_sys_status_t* view);
/** @brief Communication error count. */
uint16_t mavros_msgs_sys_status_get_errors_comm(const mavros_msgs_sys_status_t* view);
/** @brief Autopilot-specific error count 1. */
uint16_t mavros_msgs_sys_status_get_errors_count1(const mavros_msgs_sys_status_t* view);
/** @brief Autopilot-specific error count 2. */
uint16_t mavros_msgs_sys_status_get_errors_count2(const mavros_msgs_sys_status_t* view);
/** @brief Autopilot-specific error count 3. */
uint16_t mavros_msgs_sys_status_get_errors_count3(const mavros_msgs_sys_status_t* view);
/** @brief Autopilot-specific error count 4. */
uint16_t mavros_msgs_sys_status_get_errors_count4(const mavros_msgs_sys_status_t* view);
/** @brief Opaque builder handle for mavros_msgs_sys_status_t messages. */
typedef struct mavros_msgs_sys_status_builder_s mavros_msgs_sys_status_builder_t;
mavros_msgs_sys_status_builder_t* mavros_msgs_sys_status_builder_new(void);
void mavros_msgs_sys_status_builder_free(mavros_msgs_sys_status_builder_t* b);
void mavros_msgs_sys_status_builder_set_stamp(mavros_msgs_sys_status_builder_t* b, int32_t sec, uint32_t nanosec);
int  mavros_msgs_sys_status_builder_set_frame_id(mavros_msgs_sys_status_builder_t* b, const char* s);
void mavros_msgs_sys_status_builder_set_sensors_present(mavros_msgs_sys_status_builder_t* b, uint32_t v);
void mavros_msgs_sys_status_builder_set_sensors_enabled(mavros_msgs_sys_status_builder_t* b, uint32_t v);
void mavros_msgs_sys_status_builder_set_sensors_health(mavros_msgs_sys_status_builder_t* b, uint32_t v);
void mavros_msgs_sys_status_builder_set_load(mavros_msgs_sys_status_builder_t* b, uint16_t v);
void mavros_msgs_sys_status_builder_set_voltage_battery(mavros_msgs_sys_status_builder_t* b, uint16_t v);
void mavros_msgs_sys_status_builder_set_current_battery(mavros_msgs_sys_status_builder_t* b, int16_t v);
void mavros_msgs_sys_status_builder_set_battery_remaining(mavros_msgs_sys_status_builder_t* b, int8_t v);
void mavros_msgs_sys_status_builder_set_drop_rate_comm(mavros_msgs_sys_status_builder_t* b, uint16_t v);
void mavros_msgs_sys_status_builder_set_errors_comm(mavros_msgs_sys_status_builder_t* b, uint16_t v);
void mavros_msgs_sys_status_builder_set_errors_count1(mavros_msgs_sys_status_builder_t* b, uint16_t v);
void mavros_msgs_sys_status_builder_set_errors_count2(mavros_msgs_sys_status_builder_t* b, uint16_t v);
void mavros_msgs_sys_status_builder_set_errors_count3(mavros_msgs_sys_status_builder_t* b, uint16_t v);
void mavros_msgs_sys_status_builder_set_errors_count4(mavros_msgs_sys_status_builder_t* b, uint16_t v);
int  mavros_msgs_sys_status_builder_build(mavros_msgs_sys_status_builder_t* b, uint8_t** out_bytes, size_t* out_len);
int  mavros_msgs_sys_status_builder_encode_into(mavros_msgs_sys_status_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);


/* ── State ────────────────────────────────────────────────────────────── */

/** @brief Opaque handle to a mavros_msgs/State view. */
typedef struct mavros_msgs_state_t mavros_msgs_state_t;

/** MAV_STATE constants for system_status field. */
#define ROS_MAVROS_MAV_STATE_UNINIT             0
#define ROS_MAVROS_MAV_STATE_BOOT               1
#define ROS_MAVROS_MAV_STATE_CALIBRATING        2
#define ROS_MAVROS_MAV_STATE_STANDBY            3
#define ROS_MAVROS_MAV_STATE_ACTIVE             4
#define ROS_MAVROS_MAV_STATE_CRITICAL           5
#define ROS_MAVROS_MAV_STATE_EMERGENCY          6
#define ROS_MAVROS_MAV_STATE_POWEROFF           7
#define ROS_MAVROS_MAV_STATE_FLIGHT_TERMINATION 8

mavros_msgs_state_t* mavros_msgs_state_from_cdr(const uint8_t* data, size_t len);
void mavros_msgs_state_free(mavros_msgs_state_t* view);
const uint8_t* mavros_msgs_state_as_cdr(const mavros_msgs_state_t* view, size_t* out_len);
int32_t mavros_msgs_state_get_stamp_sec(const mavros_msgs_state_t* view);
uint32_t mavros_msgs_state_get_stamp_nanosec(const mavros_msgs_state_t* view);
const char* mavros_msgs_state_get_frame_id(const mavros_msgs_state_t* view);
bool mavros_msgs_state_get_connected(const mavros_msgs_state_t* view);
bool mavros_msgs_state_get_armed(const mavros_msgs_state_t* view);
bool mavros_msgs_state_get_guided(const mavros_msgs_state_t* view);
bool mavros_msgs_state_get_manual_input(const mavros_msgs_state_t* view);
const char* mavros_msgs_state_get_mode(const mavros_msgs_state_t* view);
uint8_t mavros_msgs_state_get_system_status(const mavros_msgs_state_t* view);
/** @brief Opaque builder handle for mavros_msgs_state_t messages. */
typedef struct mavros_msgs_state_builder_s mavros_msgs_state_builder_t;
mavros_msgs_state_builder_t* mavros_msgs_state_builder_new(void);
void mavros_msgs_state_builder_free(mavros_msgs_state_builder_t* b);
void mavros_msgs_state_builder_set_stamp(mavros_msgs_state_builder_t* b, int32_t sec, uint32_t nanosec);
int  mavros_msgs_state_builder_set_frame_id(mavros_msgs_state_builder_t* b, const char* s);
void mavros_msgs_state_builder_set_connected(mavros_msgs_state_builder_t* b, bool v);
void mavros_msgs_state_builder_set_armed(mavros_msgs_state_builder_t* b, bool v);
void mavros_msgs_state_builder_set_guided(mavros_msgs_state_builder_t* b, bool v);
void mavros_msgs_state_builder_set_manual_input(mavros_msgs_state_builder_t* b, bool v);
int  mavros_msgs_state_builder_set_mode(mavros_msgs_state_builder_t* b, const char* s);
void mavros_msgs_state_builder_set_system_status(mavros_msgs_state_builder_t* b, uint8_t v);
int  mavros_msgs_state_builder_build(mavros_msgs_state_builder_t* b, uint8_t** out_bytes, size_t* out_len);
int  mavros_msgs_state_builder_encode_into(mavros_msgs_state_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);


/* ── StatusText ───────────────────────────────────────────────────────── */

/** @brief Opaque handle to a mavros_msgs/StatusText view. */
typedef struct mavros_msgs_status_text_t mavros_msgs_status_text_t;

/** Severity constants matching MAVLink MAV_SEVERITY. */
#define ROS_MAVROS_SEVERITY_EMERGENCY 0
#define ROS_MAVROS_SEVERITY_ALERT     1
#define ROS_MAVROS_SEVERITY_CRITICAL  2
#define ROS_MAVROS_SEVERITY_ERROR     3
#define ROS_MAVROS_SEVERITY_WARNING   4
#define ROS_MAVROS_SEVERITY_NOTICE    5
#define ROS_MAVROS_SEVERITY_INFO      6
#define ROS_MAVROS_SEVERITY_DEBUG     7

mavros_msgs_status_text_t* mavros_msgs_status_text_from_cdr(const uint8_t* data, size_t len);
void mavros_msgs_status_text_free(mavros_msgs_status_text_t* view);
const uint8_t* mavros_msgs_status_text_as_cdr(const mavros_msgs_status_text_t* view, size_t* out_len);
int32_t mavros_msgs_status_text_get_stamp_sec(const mavros_msgs_status_text_t* view);
uint32_t mavros_msgs_status_text_get_stamp_nanosec(const mavros_msgs_status_text_t* view);
const char* mavros_msgs_status_text_get_frame_id(const mavros_msgs_status_text_t* view);
uint8_t mavros_msgs_status_text_get_severity(const mavros_msgs_status_text_t* view);
const char* mavros_msgs_status_text_get_text(const mavros_msgs_status_text_t* view);
/** @brief Opaque builder handle for mavros_msgs_status_text_t messages. */
typedef struct mavros_msgs_status_text_builder_s mavros_msgs_status_text_builder_t;
mavros_msgs_status_text_builder_t* mavros_msgs_status_text_builder_new(void);
void mavros_msgs_status_text_builder_free(mavros_msgs_status_text_builder_t* b);
void mavros_msgs_status_text_builder_set_stamp(mavros_msgs_status_text_builder_t* b, int32_t sec, uint32_t nanosec);
int  mavros_msgs_status_text_builder_set_frame_id(mavros_msgs_status_text_builder_t* b, const char* s);
void mavros_msgs_status_text_builder_set_severity(mavros_msgs_status_text_builder_t* b, uint8_t v);
int  mavros_msgs_status_text_builder_set_text(mavros_msgs_status_text_builder_t* b, const char* s);
int  mavros_msgs_status_text_builder_build(mavros_msgs_status_text_builder_t* b, uint8_t** out_bytes, size_t* out_len);
int  mavros_msgs_status_text_builder_encode_into(mavros_msgs_status_text_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);


/* ── GpsRaw ───────────────────────────────────────────────────────────── */

/**
 * @brief Opaque handle to a mavros_msgs/GPSRAW view.
 *
 * Field units follow the raw MAVLink GPS_RAW_INT message definition —
 * no conversions are applied.
 * @see https://mavlink.io/en/messages/common.html#GPS_RAW_INT
 */
typedef struct mavros_msgs_gps_raw_t mavros_msgs_gps_raw_t;

/** GPS fix type constants. */
#define ROS_MAVROS_GPS_FIX_TYPE_NO_GPS    0
#define ROS_MAVROS_GPS_FIX_TYPE_NO_FIX    1
#define ROS_MAVROS_GPS_FIX_TYPE_2D_FIX    2
#define ROS_MAVROS_GPS_FIX_TYPE_3D_FIX    3
#define ROS_MAVROS_GPS_FIX_TYPE_DGPS      4
#define ROS_MAVROS_GPS_FIX_TYPE_RTK_FLOAT 5
#define ROS_MAVROS_GPS_FIX_TYPE_RTK_FIXED 6
#define ROS_MAVROS_GPS_FIX_TYPE_STATIC    7
#define ROS_MAVROS_GPS_FIX_TYPE_PPP       8

mavros_msgs_gps_raw_t* mavros_msgs_gps_raw_from_cdr(const uint8_t* data, size_t len);
void mavros_msgs_gps_raw_free(mavros_msgs_gps_raw_t* view);
const uint8_t* mavros_msgs_gps_raw_as_cdr(const mavros_msgs_gps_raw_t* view, size_t* out_len);
int32_t mavros_msgs_gps_raw_get_stamp_sec(const mavros_msgs_gps_raw_t* view);
uint32_t mavros_msgs_gps_raw_get_stamp_nanosec(const mavros_msgs_gps_raw_t* view);
const char* mavros_msgs_gps_raw_get_frame_id(const mavros_msgs_gps_raw_t* view);
/** @brief GPS fix type (see ROS_MAVROS_GPS_FIX_TYPE_* constants). */
uint8_t mavros_msgs_gps_raw_get_fix_type(const mavros_msgs_gps_raw_t* view);
/** @brief Latitude in degrees * 1e7 (degE7). */
int32_t mavros_msgs_gps_raw_get_lat(const mavros_msgs_gps_raw_t* view);
/** @brief Longitude in degrees * 1e7 (degE7). */
int32_t mavros_msgs_gps_raw_get_lon(const mavros_msgs_gps_raw_t* view);
/** @brief Altitude above MSL in millimetres (mm). */
int32_t mavros_msgs_gps_raw_get_alt(const mavros_msgs_gps_raw_t* view);
/** @brief GPS HDOP in cm. UINT16_MAX if unknown. */
uint16_t mavros_msgs_gps_raw_get_eph(const mavros_msgs_gps_raw_t* view);
/** @brief GPS VDOP in cm. UINT16_MAX if unknown. */
uint16_t mavros_msgs_gps_raw_get_epv(const mavros_msgs_gps_raw_t* view);
/** @brief GPS ground speed in cm/s. UINT16_MAX if unknown. */
uint16_t mavros_msgs_gps_raw_get_vel(const mavros_msgs_gps_raw_t* view);
/** @brief Course over ground in centidegrees (0-35999). UINT16_MAX if unknown. */
uint16_t mavros_msgs_gps_raw_get_cog(const mavros_msgs_gps_raw_t* view);
/** @brief Number of satellites visible. UINT8_MAX if unknown. */
uint8_t mavros_msgs_gps_raw_get_satellites_visible(const mavros_msgs_gps_raw_t* view);
/** @brief Altitude above WGS84 ellipsoid in millimetres (mm). */
int32_t mavros_msgs_gps_raw_get_alt_ellipsoid(const mavros_msgs_gps_raw_t* view);
/** @brief Horizontal position uncertainty in millimetres (mm). */
uint32_t mavros_msgs_gps_raw_get_h_acc(const mavros_msgs_gps_raw_t* view);
/** @brief Vertical position uncertainty in millimetres (mm). */
uint32_t mavros_msgs_gps_raw_get_v_acc(const mavros_msgs_gps_raw_t* view);
/** @brief Speed uncertainty in mm/s. */
uint32_t mavros_msgs_gps_raw_get_vel_acc(const mavros_msgs_gps_raw_t* view);
/** @brief Heading uncertainty in centidegrees. */
int32_t mavros_msgs_gps_raw_get_hdg_acc(const mavros_msgs_gps_raw_t* view);
/** @brief Yaw in centidegrees. 0 if unknown. */
uint16_t mavros_msgs_gps_raw_get_yaw(const mavros_msgs_gps_raw_t* view);
/** @brief Number of DGPS satellites. */
uint8_t mavros_msgs_gps_raw_get_dgps_numch(const mavros_msgs_gps_raw_t* view);
/** @brief Age of DGPS correction in milliseconds (ms). */
uint32_t mavros_msgs_gps_raw_get_dgps_age(const mavros_msgs_gps_raw_t* view);
/** @brief Opaque builder handle for mavros_msgs_gps_raw_t messages. */
typedef struct mavros_msgs_gps_raw_builder_s mavros_msgs_gps_raw_builder_t;
mavros_msgs_gps_raw_builder_t* mavros_msgs_gps_raw_builder_new(void);
void mavros_msgs_gps_raw_builder_free(mavros_msgs_gps_raw_builder_t* b);
void mavros_msgs_gps_raw_builder_set_stamp(mavros_msgs_gps_raw_builder_t* b, int32_t sec, uint32_t nanosec);
int  mavros_msgs_gps_raw_builder_set_frame_id(mavros_msgs_gps_raw_builder_t* b, const char* s);
void mavros_msgs_gps_raw_builder_set_fix_type(mavros_msgs_gps_raw_builder_t* b, uint8_t v);
void mavros_msgs_gps_raw_builder_set_lat(mavros_msgs_gps_raw_builder_t* b, int32_t v);
void mavros_msgs_gps_raw_builder_set_lon(mavros_msgs_gps_raw_builder_t* b, int32_t v);
void mavros_msgs_gps_raw_builder_set_alt(mavros_msgs_gps_raw_builder_t* b, int32_t v);
void mavros_msgs_gps_raw_builder_set_eph(mavros_msgs_gps_raw_builder_t* b, uint16_t v);
void mavros_msgs_gps_raw_builder_set_epv(mavros_msgs_gps_raw_builder_t* b, uint16_t v);
void mavros_msgs_gps_raw_builder_set_vel(mavros_msgs_gps_raw_builder_t* b, uint16_t v);
void mavros_msgs_gps_raw_builder_set_cog(mavros_msgs_gps_raw_builder_t* b, uint16_t v);
void mavros_msgs_gps_raw_builder_set_satellites_visible(mavros_msgs_gps_raw_builder_t* b, uint8_t v);
void mavros_msgs_gps_raw_builder_set_alt_ellipsoid(mavros_msgs_gps_raw_builder_t* b, int32_t v);
void mavros_msgs_gps_raw_builder_set_h_acc(mavros_msgs_gps_raw_builder_t* b, uint32_t v);
void mavros_msgs_gps_raw_builder_set_v_acc(mavros_msgs_gps_raw_builder_t* b, uint32_t v);
void mavros_msgs_gps_raw_builder_set_vel_acc(mavros_msgs_gps_raw_builder_t* b, uint32_t v);
void mavros_msgs_gps_raw_builder_set_hdg_acc(mavros_msgs_gps_raw_builder_t* b, int32_t v);
void mavros_msgs_gps_raw_builder_set_yaw(mavros_msgs_gps_raw_builder_t* b, uint16_t v);
void mavros_msgs_gps_raw_builder_set_dgps_numch(mavros_msgs_gps_raw_builder_t* b, uint8_t v);
void mavros_msgs_gps_raw_builder_set_dgps_age(mavros_msgs_gps_raw_builder_t* b, uint32_t v);
int  mavros_msgs_gps_raw_builder_build(mavros_msgs_gps_raw_builder_t* b, uint8_t** out_bytes, size_t* out_len);
int  mavros_msgs_gps_raw_builder_encode_into(mavros_msgs_gps_raw_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);


/* ── TimesyncStatus ───────────────────────────────────────────────────── */

/** @brief Opaque handle to a mavros_msgs/TimesyncStatus view. */
typedef struct mavros_msgs_timesync_status_t mavros_msgs_timesync_status_t;

mavros_msgs_timesync_status_t* mavros_msgs_timesync_status_from_cdr(const uint8_t* data, size_t len);
void mavros_msgs_timesync_status_free(mavros_msgs_timesync_status_t* view);
const uint8_t* mavros_msgs_timesync_status_as_cdr(const mavros_msgs_timesync_status_t* view, size_t* out_len);
int32_t mavros_msgs_timesync_status_get_stamp_sec(const mavros_msgs_timesync_status_t* view);
uint32_t mavros_msgs_timesync_status_get_stamp_nanosec(const mavros_msgs_timesync_status_t* view);
const char* mavros_msgs_timesync_status_get_frame_id(const mavros_msgs_timesync_status_t* view);
uint64_t mavros_msgs_timesync_status_get_remote_timestamp_ns(const mavros_msgs_timesync_status_t* view);
int64_t mavros_msgs_timesync_status_get_observed_offset_ns(const mavros_msgs_timesync_status_t* view);
int64_t mavros_msgs_timesync_status_get_estimated_offset_ns(const mavros_msgs_timesync_status_t* view);
float mavros_msgs_timesync_status_get_round_trip_time_ms(const mavros_msgs_timesync_status_t* view);
/** @brief Opaque builder handle for mavros_msgs_timesync_status_t messages. */
typedef struct mavros_msgs_timesync_status_builder_s mavros_msgs_timesync_status_builder_t;
mavros_msgs_timesync_status_builder_t* mavros_msgs_timesync_status_builder_new(void);
void mavros_msgs_timesync_status_builder_free(mavros_msgs_timesync_status_builder_t* b);
void mavros_msgs_timesync_status_builder_set_stamp(mavros_msgs_timesync_status_builder_t* b, int32_t sec, uint32_t nanosec);
int  mavros_msgs_timesync_status_builder_set_frame_id(mavros_msgs_timesync_status_builder_t* b, const char* s);
void mavros_msgs_timesync_status_builder_set_remote_timestamp_ns(mavros_msgs_timesync_status_builder_t* b, uint64_t v);
void mavros_msgs_timesync_status_builder_set_observed_offset_ns(mavros_msgs_timesync_status_builder_t* b, int64_t v);
void mavros_msgs_timesync_status_builder_set_estimated_offset_ns(mavros_msgs_timesync_status_builder_t* b, int64_t v);
void mavros_msgs_timesync_status_builder_set_round_trip_time_ms(mavros_msgs_timesync_status_builder_t* b, float v);
int  mavros_msgs_timesync_status_builder_build(mavros_msgs_timesync_status_builder_t* b, uint8_t** out_bytes, size_t* out_len);
int  mavros_msgs_timesync_status_builder_encode_into(mavros_msgs_timesync_status_builder_t* b, uint8_t* buf, size_t cap, size_t* out_len);


/** @} */ /* end defgroup mavros_msgs */

/* ============================================================================
 * edgefirst_msgs :: Tensor family
 *
 * `Tensor` is the payload; `TensorStamped` and `CameraFrame` are
 * byte-identical wrappers around it (header + seq + Tensor). The C API
 * mirrors that composition rather than flattening it: a wrapper hands out a
 * borrowed `const edgefirst_msgs_tensor_t*` and every tensor accessor is shared.
 *
 *     edgefirst_msgs_camera_frame_t*   f = edgefirst_msgs_camera_frame_from_cdr(buf, len);
 *     const edgefirst_msgs_tensor_t*   t = edgefirst_msgs_camera_frame_get_tensor(f);
 *     uint32_t              d = edgefirst_msgs_tensor_get_dtype(t);
 *     const edgefirst_msgs_tensor_plane_t* p = edgefirst_msgs_tensor_get_plane(t, 0);
 *     int64_t               h = edgefirst_msgs_tensor_plane_get_handle(p);
 *     edgefirst_msgs_camera_frame_free(f);   // frees the borrowed tensor and planes too
 *
 * Memory: `<package>_*_get_tensor()` and `edgefirst_msgs_tensor_get_plane()` return BORROWED
 * pointers. Do not free them; they die with the parent handle. Every handle
 * also borrows the CDR bytes given to `from_cdr`, which must outlive it.
 * ========================================================================= */

/** @defgroup tensor edgefirst_msgs Tensor family
 *  @{
 */

/* ── Tensor (payload) ─────────────────────────────────────────────────── */

/**
 * @brief Create a standalone Tensor view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the handle).
 * @param len Length of data.
 * @return Opaque handle, or NULL on error (errno EINVAL or EBADMSG).
 */
edgefirst_msgs_tensor_t* edgefirst_msgs_tensor_from_cdr(const uint8_t* data, size_t len);

/**
 * @brief Free a Tensor handle.
 *
 * NULL-safe. A parent-borrowed handle (from edgefirst_msgs_tensor_stamped_get_tensor()
 * or edgefirst_msgs_camera_frame_get_tensor()) is not owned here: this no-ops and sets
 * errno=EINVAL rather than double-freeing.
 */
void edgefirst_msgs_tensor_free(edgefirst_msgs_tensor_t* view);

/** @brief Storage class of every plane (see the HAL storage_kind codes). */
uint32_t edgefirst_msgs_tensor_get_storage_kind(const edgefirst_msgs_tensor_t* view);
/** @brief Producer PID, for handle resolution. 0 when not applicable. */
uint32_t edgefirst_msgs_tensor_get_pid(const edgefirst_msgs_tensor_t* view);
/** @brief ACQUIRE fence fd; -1 when there is no fence. */
int32_t edgefirst_msgs_tensor_get_fence_fd(const edgefirst_msgs_tensor_t* view);
/** @brief Element type (see the HAL dtype codes). */
uint32_t edgefirst_msgs_tensor_get_dtype(const edgefirst_msgs_tensor_t* view);
/** @brief Quantization axis; -2 when unquantized. */
int32_t edgefirst_msgs_tensor_get_quant_axis(const edgefirst_msgs_tensor_t* view);
/** @brief Number of planes. */
uint32_t edgefirst_msgs_tensor_get_num_planes(const edgefirst_msgs_tensor_t* view);

/** @brief Pixel/element format string (borrowed, NUL-terminated). */
const char* edgefirst_msgs_tensor_get_format(const edgefirst_msgs_tensor_t* view);
/** @brief Colour primaries (borrowed, NUL-terminated; "" when unset). */
const char* edgefirst_msgs_tensor_get_color_space(const edgefirst_msgs_tensor_t* view);
/** @brief Transfer characteristics (borrowed; "" when unset). */
const char* edgefirst_msgs_tensor_get_color_transfer(const edgefirst_msgs_tensor_t* view);
/** @brief Matrix coefficients (borrowed; "" when unset). */
const char* edgefirst_msgs_tensor_get_color_encoding(const edgefirst_msgs_tensor_t* view);
/** @brief Full/limited range (borrowed; "" when unset). */
const char* edgefirst_msgs_tensor_get_color_range(const edgefirst_msgs_tensor_t* view);

/** @brief Number of dimensions in `shape`. */
uint32_t edgefirst_msgs_tensor_get_shape_len(const edgefirst_msgs_tensor_t* view);
/** @brief Number of entries in `strides` (0, or equal to shape_len). */
uint32_t edgefirst_msgs_tensor_get_strides_len(const edgefirst_msgs_tensor_t* view);

/*
 * shape/strides are 64-bit CDR sequences. They are NOT exposed as
 * `const uint64_t*` into the buffer: CDR 8-byte alignment is relative to the
 * data start at absolute offset 4, so their elements land at absolute offset
 * ≡ 4 (mod 8) and never satisfy alignof(uint64_t). A borrowed pointer there
 * would invite misaligned loads — undefined behaviour on strict-alignment
 * targets. Element reads below go through byte-wise little-endian decoding
 * and are alignment-safe by construction.
 */

/**
 * @brief Read one `shape` element.
 * @param view Tensor handle.
 * @param index Zero-based dimension index.
 * @param out Receives the dimension.
 * @return 0 on success, -1 on NULL/out-of-range (errno=EINVAL).
 */
int32_t edgefirst_msgs_tensor_get_shape_at(const edgefirst_msgs_tensor_t* view, uint32_t index, uint64_t* out);

/**
 * @brief Read one `strides` element, in BYTES.
 * @param view Tensor handle.
 * @param index Zero-based dimension index.
 * @param out Receives the stride.
 * @return 0 on success, -1 on NULL/out-of-range (errno=EINVAL).
 */
int32_t edgefirst_msgs_tensor_get_strides_at(const edgefirst_msgs_tensor_t* view, uint32_t index, int64_t* out);

/**
 * @brief Copy the whole `shape` sequence into a caller buffer.
 * @param view Tensor handle.
 * @param out Destination array of at least `cap` elements.
 * @param cap Capacity of `out`, in elements.
 * @return Elements written, or -1 on error (EINVAL for NULL, ENOBUFS when
 *         `cap` < shape_len).
 *
 * O(n) for the whole sequence. Prefer this to calling
 * edgefirst_msgs_tensor_get_shape_at() in a loop, which rescans and is O(n^2).
 */
ptrdiff_t edgefirst_msgs_tensor_copy_shape(const edgefirst_msgs_tensor_t* view, uint64_t* out, size_t cap);

/**
 * @brief Copy the whole `strides` sequence into a caller buffer.
 * @param view Tensor handle.
 * @param out Destination array of at least `cap` elements.
 * @param cap Capacity of `out`, in elements.
 * @return Elements written, or -1 on error (EINVAL for NULL, ENOBUFS when
 *         `cap` < strides_len).
 */
ptrdiff_t edgefirst_msgs_tensor_copy_strides(const edgefirst_msgs_tensor_t* view, int64_t* out, size_t cap);

/**
 * @brief Borrow the `quant_scales` sequence.
 * @param view Tensor handle.
 * @param out_len Receives the element count (may be NULL).
 * @return Pointer into the CDR buffer, or NULL when empty.
 *
 * Unlike shape/strides these are 4-byte elements whose CDR alignment does
 * coincide with their natural alignment, so they can be borrowed directly.
 */
const float* edgefirst_msgs_tensor_get_quant_scales(const edgefirst_msgs_tensor_t* view, size_t* out_len);

/**
 * @brief Borrow the `quant_zero_points` sequence.
 * @param view Tensor handle.
 * @param out_len Receives the element count (may be NULL).
 * @return Pointer into the CDR buffer, or NULL when empty.
 */
const int32_t* edgefirst_msgs_tensor_get_quant_zero_points(const edgefirst_msgs_tensor_t* view, size_t* out_len);

/**
 * @brief Borrowed view of the i-th plane.
 *
 * NOT a separately-owned handle: do not pass it to edgefirst_msgs_tensor_plane_free().
 * Invalid once the owning tensor (or its wrapper) is freed.
 * @return Borrowed handle, or NULL when out of range (errno=EINVAL).
 */
const edgefirst_msgs_tensor_plane_t* edgefirst_msgs_tensor_get_plane(const edgefirst_msgs_tensor_t* view, uint32_t index);

/**
 * @brief This tensor's own bytes, from its base to the end of the buffer.
 * @param view Tensor handle.
 * @param out_len Receives the byte length (may be NULL).
 */
const uint8_t* edgefirst_msgs_tensor_get_tensor_bytes(const edgefirst_msgs_tensor_t* view, size_t* out_len);

/**
 * @brief Re-head an embedded tensor as a standalone Tensor CDR message.
 *
 * The republish path — forwarding a camera frame's tensor onto a tensor
 * topic. Copies metadata only; plane payloads stay behind their handles.
 * Because the layout is position-independent the result is byte-identical
 * to encoding the same tensor standalone from scratch.
 *
 * Allocates; free with edgefirst_schemas_bytes_free().
 * @return 0 on success, -1 on error (errno=EINVAL).
 */
int32_t edgefirst_msgs_tensor_to_standalone_cdr(const edgefirst_msgs_tensor_t* view, uint8_t** out_bytes, size_t* out_len);

/* ── TensorPlane ──────────────────────────────────────────────────────── */

/**
 * @brief Free a TensorPlane handle.
 *
 * NULL-safe. Handles from edgefirst_msgs_tensor_get_plane() are parent-borrowed, so
 * this no-ops with errno=EINVAL.
 */
void edgefirst_msgs_tensor_plane_free(edgefirst_msgs_tensor_plane_t* view);

/** @brief Platform handle; -1 means the bytes are inline in `data`. */
int64_t edgefirst_msgs_tensor_plane_get_handle(const edgefirst_msgs_tensor_plane_t* view);
/** @brief Byte offset of this plane within its allocation. */
uint64_t edgefirst_msgs_tensor_plane_get_offset(const edgefirst_msgs_tensor_plane_t* view);
/** @brief Row stride in bytes. */
uint64_t edgefirst_msgs_tensor_plane_get_stride(const edgefirst_msgs_tensor_plane_t* view);
/** @brief Allocated size of the plane, in bytes. */
uint64_t edgefirst_msgs_tensor_plane_get_size(const edgefirst_msgs_tensor_plane_t* view);
/** @brief Bytes actually populated; always <= size. */
uint64_t edgefirst_msgs_tensor_plane_get_used(const edgefirst_msgs_tensor_plane_t* view);
/** @brief Format modifier (tiling/compression); 0 for linear. */
uint64_t edgefirst_msgs_tensor_plane_get_modifier(const edgefirst_msgs_tensor_plane_t* view);
/** @brief True when the plane's bytes travel inline rather than by handle. */
bool edgefirst_msgs_tensor_plane_is_inline(const edgefirst_msgs_tensor_plane_t* view);

/**
 * @brief Opaque platform handle bytes (empty for an inline plane).
 * @param view Plane handle.
 * @param out_len Receives the byte length (may be NULL).
 * @return Pointer into the CDR buffer, or NULL when empty.
 */
const uint8_t* edgefirst_msgs_tensor_plane_get_handle_bytes(const edgefirst_msgs_tensor_plane_t* view, size_t* out_len);

/**
 * @brief Inlined plane bytes (populated only when handle == -1).
 * @param view Plane handle.
 * @param out_len Receives the byte length (may be NULL).
 * @return Pointer into the CDR buffer, or NULL when empty.
 */
const uint8_t* edgefirst_msgs_tensor_plane_get_data(const edgefirst_msgs_tensor_plane_t* view, size_t* out_len);

/* ── TensorStamped ─────────────────────────────────────────────── */

/**
 * @brief Create a TensorStamped view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the handle).
 * @param len Length of data.
 * @return Opaque handle, or NULL on error (errno EINVAL or EBADMSG).
 */
edgefirst_msgs_tensor_stamped_t* edgefirst_msgs_tensor_stamped_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a TensorStamped handle (also releases its borrowed tensor and planes). */
void edgefirst_msgs_tensor_stamped_free(edgefirst_msgs_tensor_stamped_t* view);

/** @brief Timestamp seconds. */
int32_t edgefirst_msgs_tensor_stamped_get_stamp_sec(const edgefirst_msgs_tensor_stamped_t* view);
/** @brief Timestamp nanoseconds. */
uint32_t edgefirst_msgs_tensor_stamped_get_stamp_nanosec(const edgefirst_msgs_tensor_stamped_t* view);
/** @brief Coordinate frame id (borrowed, NUL-terminated). */
const char* edgefirst_msgs_tensor_stamped_get_frame_id(const edgefirst_msgs_tensor_stamped_t* view);
/**
 * @brief Monotonic sequence number, for drop detection.
 *
 * Also load-bearing for the wire layout: `seq` is a uint64 that forces the
 * embedded Tensor to an 8-aligned offset regardless of frame_id length,
 * which is what makes the nested layout byte-identical across wrappers.
 */
uint64_t edgefirst_msgs_tensor_stamped_get_seq(const edgefirst_msgs_tensor_stamped_t* view);

/**
 * @brief Borrowed view of the embedded tensor.
 *
 * Owned by the parent: do NOT pass it to edgefirst_msgs_tensor_free(). It dies with
 * this handle.
 * @return Borrowed handle, or NULL if `view` is NULL (errno=EINVAL).
 */
const edgefirst_msgs_tensor_t* edgefirst_msgs_tensor_stamped_get_tensor(const edgefirst_msgs_tensor_stamped_t* view);

/**
 * @brief Borrow the whole CDR buffer backing this TensorStamped.
 * @param view TensorStamped handle.
 * @param out_len Receives the byte length (may be NULL).
 */
const uint8_t* edgefirst_msgs_tensor_stamped_get_cdr(const edgefirst_msgs_tensor_stamped_t* view, size_t* out_len);

/**
 * @brief In-place stamp update on a mutable TensorStamped CDR buffer.
 * @return 0 on success, -1 on error (errno EINVAL or EBADMSG).
 */
int32_t edgefirst_msgs_tensor_stamped_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/**
 * @brief In-place seq update on a mutable TensorStamped CDR buffer.
 * @return 0 on success, -1 on error (errno EINVAL or EBADMSG).
 */
int32_t edgefirst_msgs_tensor_stamped_set_seq(uint8_t* buf, size_t len, uint64_t v);

/* ── CameraFrame ─────────────────────────────────────────────── */

/**
 * @brief Create a CameraFrame view from CDR bytes.
 * @param data CDR encoded bytes (borrowed; must outlive the handle).
 * @param len Length of data.
 * @return Opaque handle, or NULL on error (errno EINVAL or EBADMSG).
 */
edgefirst_msgs_camera_frame_t* edgefirst_msgs_camera_frame_from_cdr(const uint8_t* data, size_t len);

/** @brief Free a CameraFrame handle (also releases its borrowed tensor and planes). */
void edgefirst_msgs_camera_frame_free(edgefirst_msgs_camera_frame_t* view);

/** @brief Timestamp seconds. */
int32_t edgefirst_msgs_camera_frame_get_stamp_sec(const edgefirst_msgs_camera_frame_t* view);
/** @brief Timestamp nanoseconds. */
uint32_t edgefirst_msgs_camera_frame_get_stamp_nanosec(const edgefirst_msgs_camera_frame_t* view);
/** @brief Coordinate frame id (borrowed, NUL-terminated). */
const char* edgefirst_msgs_camera_frame_get_frame_id(const edgefirst_msgs_camera_frame_t* view);
/**
 * @brief Monotonic sequence number, for drop detection.
 *
 * Also load-bearing for the wire layout: `seq` is a uint64 that forces the
 * embedded Tensor to an 8-aligned offset regardless of frame_id length,
 * which is what makes the nested layout byte-identical across wrappers.
 */
uint64_t edgefirst_msgs_camera_frame_get_seq(const edgefirst_msgs_camera_frame_t* view);

/**
 * @brief Borrowed view of the embedded tensor.
 *
 * Owned by the parent: do NOT pass it to edgefirst_msgs_tensor_free(). It dies with
 * this handle.
 * @return Borrowed handle, or NULL if `view` is NULL (errno=EINVAL).
 */
const edgefirst_msgs_tensor_t* edgefirst_msgs_camera_frame_get_tensor(const edgefirst_msgs_camera_frame_t* view);

/**
 * @brief Borrow the whole CDR buffer backing this CameraFrame.
 * @param view CameraFrame handle.
 * @param out_len Receives the byte length (may be NULL).
 */
const uint8_t* edgefirst_msgs_camera_frame_get_cdr(const edgefirst_msgs_camera_frame_t* view, size_t* out_len);

/**
 * @brief In-place stamp update on a mutable CameraFrame CDR buffer.
 * @return 0 on success, -1 on error (errno EINVAL or EBADMSG).
 */
int32_t edgefirst_msgs_camera_frame_set_stamp(uint8_t* buf, size_t len, int32_t sec, uint32_t nsec);

/**
 * @brief In-place seq update on a mutable CameraFrame CDR buffer.
 * @return 0 on success, -1 on error (errno EINVAL or EBADMSG).
 */
int32_t edgefirst_msgs_camera_frame_set_seq(uint8_t* buf, size_t len, uint64_t v);

/* ── TensorBuilder ────────────────────────────────────────────────────── */

/**
 * @brief C-POD descriptor for a single TensorPlane element.
 *
 * `handle_bytes` and `data` are borrowed: both must stay valid until the
 * consuming builder is finalized (build/encode) or freed.
 *
 * The two transport modes are exclusive and checked at build time:
 *  - handle >= 0 : bytes live behind the handle; `data` must be empty.
 *  - handle == -1: bytes are inline in `data`; `size` must equal `data_len`,
 *                  `modifier` must be 0, and `handle_bytes` must be empty.
 *
 * A frame must not mix modes: all planes inline, or none.
 */
typedef struct {
    int64_t  handle;            /**< Platform handle (dma-buf fd, shm fd, IOSurface id); -1 when inline. */
    uint64_t offset;            /**< Byte offset of this plane within the handle's allocation. */
    uint64_t stride;            /**< Bytes per line of this plane. */
    uint64_t size;              /**< Plane capacity, in bytes. */
    uint64_t used;              /**< Valid payload bytes; must satisfy used <= size. */
    uint64_t modifier;          /**< DRM format modifier; 0 = DRM_FORMAT_MOD_LINEAR. */
    const uint8_t* handle_bytes;/**< Opaque handle for non-fd backends; borrowed, may be NULL. */
    size_t   handle_bytes_len;  /**< Length of `handle_bytes`, in bytes; 0 when unused. */
    const uint8_t* data;        /**< Inlined plane bytes; borrowed, non-NULL only when handle == -1. */
    size_t   data_len;          /**< Length of `data`, in bytes; 0 when the plane is referenced. */
} edgefirst_msgs_tensor_plane_elem_t;

/** @brief Opaque builder for Tensor. */
typedef struct edgefirst_msgs_tensor_builder_t edgefirst_msgs_tensor_builder_t;

/**
 * @brief Create a Tensor builder.
 *
 * Defaults mirror the Rust `TensorFields::default()` and are NOT all zero:
 * fence_fd = -1 (no fence) and quant_axis = -2 (unquantized).
 * Free with edgefirst_msgs_tensor_builder_free().
 */
edgefirst_msgs_tensor_builder_t* edgefirst_msgs_tensor_builder_new(void);
/** @brief Free a Tensor builder. NULL-safe. */
void edgefirst_msgs_tensor_builder_free(edgefirst_msgs_tensor_builder_t* b);

/** @brief Set the storage class shared by every plane. */
void edgefirst_msgs_tensor_builder_set_storage_kind(edgefirst_msgs_tensor_builder_t* b, uint32_t v);
/** @brief Set the producer PID. */
void edgefirst_msgs_tensor_builder_set_pid(edgefirst_msgs_tensor_builder_t* b, uint32_t v);
/** @brief Set the ACQUIRE fence fd (-1 for none). */
void edgefirst_msgs_tensor_builder_set_fence_fd(edgefirst_msgs_tensor_builder_t* b, int32_t v);
/** @brief Set the element dtype. */
void edgefirst_msgs_tensor_builder_set_dtype(edgefirst_msgs_tensor_builder_t* b, uint32_t v);
/** @brief Set the quantization axis (-2 when unquantized). */
void edgefirst_msgs_tensor_builder_set_quant_axis(edgefirst_msgs_tensor_builder_t* b, int32_t v);

/** @brief Set the format string (copied). @return 0, or -1 (errno=EINVAL). */
int32_t edgefirst_msgs_tensor_builder_set_format(edgefirst_msgs_tensor_builder_t* b, const char* s);
/** @brief Set colour primaries (copied). @return 0, or -1 (errno=EINVAL). */
int32_t edgefirst_msgs_tensor_builder_set_color_space(edgefirst_msgs_tensor_builder_t* b, const char* s);
/** @brief Set transfer characteristics (copied). @return 0, or -1 (errno=EINVAL). */
int32_t edgefirst_msgs_tensor_builder_set_color_transfer(edgefirst_msgs_tensor_builder_t* b, const char* s);
/** @brief Set matrix coefficients (copied). @return 0, or -1 (errno=EINVAL). */
int32_t edgefirst_msgs_tensor_builder_set_color_encoding(edgefirst_msgs_tensor_builder_t* b, const char* s);
/** @brief Set full/limited range (copied). @return 0, or -1 (errno=EINVAL). */
int32_t edgefirst_msgs_tensor_builder_set_color_range(edgefirst_msgs_tensor_builder_t* b, const char* s);

/**
 * @brief Set the addressing grid. BORROWED until build/free.
 *
 * @note `shape` is the addressing grid, NOT the byte layout. An NV12 frame
 * carries shape [h, w] with dtype U8 against an h*w*3/2 allocation. It is
 * deliberately never validated against any buffer size.
 * @return 0 on success, -1 on error (errno=EINVAL).
 */
int32_t edgefirst_msgs_tensor_builder_set_shape(edgefirst_msgs_tensor_builder_t* b, const uint64_t* v, size_t len);

/**
 * @brief Set strides, in BYTES (not elements). BORROWED until build/free.
 *
 * Either empty, or exactly as long as `shape`.
 * @return 0 on success, -1 on error (errno=EINVAL).
 */
int32_t edgefirst_msgs_tensor_builder_set_strides(edgefirst_msgs_tensor_builder_t* b, const int64_t* v, size_t len);

/** @brief Set quantization scales. BORROWED. @return 0, or -1 (errno=EINVAL). */
int32_t edgefirst_msgs_tensor_builder_set_quant_scales(edgefirst_msgs_tensor_builder_t* b, const float* v, size_t len);
/** @brief Set quantization zero points. BORROWED. @return 0, or -1 (errno=EINVAL). */
int32_t edgefirst_msgs_tensor_builder_set_quant_zero_points(edgefirst_msgs_tensor_builder_t* b, const int32_t* v, size_t len);
/** @brief Set the plane array. BORROWED. @return 0, or -1 (errno=EINVAL). */
int32_t edgefirst_msgs_tensor_builder_set_planes(edgefirst_msgs_tensor_builder_t* b, const edgefirst_msgs_tensor_plane_elem_t* planes, size_t count);

/**
 * @brief Encode a standalone Tensor message. Allocates; free with
 *        edgefirst_schemas_bytes_free().
 * @return 0 on success, -1 on error (errno=EINVAL for NULL, EBADMSG when the
 *         plane set fails validation).
 */
int32_t edgefirst_msgs_tensor_builder_build(edgefirst_msgs_tensor_builder_t* b, uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode a standalone Tensor into a caller-provided buffer.
 * @param b Builder handle.
 * @param buf Destination buffer.
 * @param cap Capacity of `buf`, in bytes.
 * @param out_written Receives the byte count (may be NULL).
 * @return 0 on success, -1 on error (errno EINVAL, ENOBUFS or EBADMSG).
 */
int32_t edgefirst_msgs_tensor_builder_encode_into(edgefirst_msgs_tensor_builder_t* b, uint8_t* buf, size_t cap, size_t* out_written);

/* ── TensorStampedBuilder ──────────────────────────────────────── */

/** @brief Opaque builder for TensorStamped. */
typedef struct edgefirst_msgs_tensor_stamped_builder_t edgefirst_msgs_tensor_stamped_builder_t;

/** @brief Create a TensorStamped builder. Free with edgefirst_msgs_tensor_stamped_builder_free(). */
edgefirst_msgs_tensor_stamped_builder_t* edgefirst_msgs_tensor_stamped_builder_new(void);
/** @brief Free a TensorStamped builder. NULL-safe. */
void edgefirst_msgs_tensor_stamped_builder_free(edgefirst_msgs_tensor_stamped_builder_t* b);

/** @brief Set the timestamp. */
void edgefirst_msgs_tensor_stamped_builder_set_stamp(edgefirst_msgs_tensor_stamped_builder_t* b, int32_t sec, uint32_t nsec);
/**
 * @brief Set the coordinate frame id (copied).
 * @return 0 on success, -1 on NULL/invalid UTF-8 (errno=EINVAL).
 */
int32_t edgefirst_msgs_tensor_stamped_builder_set_frame_id(edgefirst_msgs_tensor_stamped_builder_t* b, const char* s);
/** @brief Set the sequence number. */
void edgefirst_msgs_tensor_stamped_builder_set_seq(edgefirst_msgs_tensor_stamped_builder_t* b, uint64_t v);
/**
 * @brief Attach the tensor payload.
 *
 * The tensor builder is BORROWED: it must outlive this builder's build or
 * encode call, and must not be freed before then.
 * @return 0 on success, -1 on error (errno=EINVAL).
 */
int32_t edgefirst_msgs_tensor_stamped_builder_set_tensor(edgefirst_msgs_tensor_stamped_builder_t* b, const edgefirst_msgs_tensor_builder_t* t);

/**
 * @brief Encode a TensorStamped message. Allocates; free with edgefirst_schemas_bytes_free().
 * @return 0 on success, -1 on error (errno=EINVAL when no tensor payload was
 *         attached, EBADMSG on validation failure).
 */
int32_t edgefirst_msgs_tensor_stamped_builder_build(edgefirst_msgs_tensor_stamped_builder_t* b, uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode a TensorStamped into a caller-provided buffer.
 * @param b Builder handle.
 * @param buf Destination buffer.
 * @param cap Capacity of `buf`, in bytes.
 * @param out_written Receives the byte count (may be NULL).
 * @return 0 on success, -1 on error (errno EINVAL, ENOBUFS or EBADMSG).
 */
int32_t edgefirst_msgs_tensor_stamped_builder_encode_into(edgefirst_msgs_tensor_stamped_builder_t* b, uint8_t* buf, size_t cap, size_t* out_written);

/* ── CameraFrameBuilder ──────────────────────────────────────── */

/** @brief Opaque builder for CameraFrame. */
typedef struct edgefirst_msgs_camera_frame_builder_t edgefirst_msgs_camera_frame_builder_t;

/** @brief Create a CameraFrame builder. Free with edgefirst_msgs_camera_frame_builder_free(). */
edgefirst_msgs_camera_frame_builder_t* edgefirst_msgs_camera_frame_builder_new(void);
/** @brief Free a CameraFrame builder. NULL-safe. */
void edgefirst_msgs_camera_frame_builder_free(edgefirst_msgs_camera_frame_builder_t* b);

/** @brief Set the timestamp. */
void edgefirst_msgs_camera_frame_builder_set_stamp(edgefirst_msgs_camera_frame_builder_t* b, int32_t sec, uint32_t nsec);
/**
 * @brief Set the coordinate frame id (copied).
 * @return 0 on success, -1 on NULL/invalid UTF-8 (errno=EINVAL).
 */
int32_t edgefirst_msgs_camera_frame_builder_set_frame_id(edgefirst_msgs_camera_frame_builder_t* b, const char* s);
/** @brief Set the sequence number. */
void edgefirst_msgs_camera_frame_builder_set_seq(edgefirst_msgs_camera_frame_builder_t* b, uint64_t v);
/**
 * @brief Attach the tensor payload.
 *
 * The tensor builder is BORROWED: it must outlive this builder's build or
 * encode call, and must not be freed before then.
 * @return 0 on success, -1 on error (errno=EINVAL).
 */
int32_t edgefirst_msgs_camera_frame_builder_set_tensor(edgefirst_msgs_camera_frame_builder_t* b, const edgefirst_msgs_tensor_builder_t* t);

/**
 * @brief Encode a CameraFrame message. Allocates; free with edgefirst_schemas_bytes_free().
 * @return 0 on success, -1 on error (errno=EINVAL when no tensor payload was
 *         attached, EBADMSG on validation failure).
 */
int32_t edgefirst_msgs_camera_frame_builder_build(edgefirst_msgs_camera_frame_builder_t* b, uint8_t** out_bytes, size_t* out_len);

/**
 * @brief Encode a CameraFrame into a caller-provided buffer.
 * @param b Builder handle.
 * @param buf Destination buffer.
 * @param cap Capacity of `buf`, in bytes.
 * @param out_written Receives the byte count (may be NULL).
 * @return 0 on success, -1 on error (errno EINVAL, ENOBUFS or EBADMSG).
 */
int32_t edgefirst_msgs_camera_frame_builder_encode_into(edgefirst_msgs_camera_frame_builder_t* b, uint8_t* buf, size_t cap, size_t* out_written);

/** @} */ /* end defgroup tensor */

#ifdef __cplusplus
}
#endif

#endif /* EDGEFIRST_SCHEMAS_H */
