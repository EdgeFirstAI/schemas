// SPDX-License-Identifier: Apache-2.0
// Copyright © 2026 Au-Zone Technologies. All Rights Reserved.

//! Smoke tests for the `<package>_<type>_builder_*` C FFI surface.
//!
//! Each test drives the C FFI through unsafe extern declarations and verifies
//! the bytes written by `..._builder_encode_into` match those produced by the
//! native Rust builder for the same field assignment. This pins the FFI
//! contract: any divergence from the Rust builder is a regression.

#![allow(non_camel_case_types)]

// Compiled as an in-crate unit test module (see src/lib.rs), so the crate's
// `#[no_mangle]` FFI exports are defined in this same test binary and the
// `extern "C"` declarations below bind to them directly. No `extern crate`
// pull-in is needed — and none is possible, since the capi crate emits no rlib.

use edgefirst_schemas::builtin_interfaces::{Duration, Time};
use edgefirst_schemas::edgefirst_msgs::{
    self, reason, target, Date, DetectBoxView, MaskView, ReasonView, TargetView,
};
use edgefirst_schemas::foxglove_msgs::{
    self, FoxgloveCircleAnnotations, FoxgloveColor, FoxglovePoint2, FoxglovePointAnnotationView,
    FoxgloveTextAnnotationView,
};
use edgefirst_schemas::geometry_msgs::{Point, Pose, Quaternion, Twist, Vector3};
use edgefirst_schemas::nav_msgs::{self, MapMetaData};
use edgefirst_schemas::sensor_msgs::{
    self, point_field, NavSatStatus, PointFieldView, RegionOfInterest,
};
use edgefirst_schemas::std_msgs;
use std::ffi::{CStr, CString};
use std::os::raw::c_char;

// Opaque handle aliases — the real Rust types live in the (private) ffi
// module, but the C FFI signatures only ever expose `*mut <handle>`, so void
// is sufficient for binding.
enum std_msgs_header_builder_t {}
enum sensor_msgs_image_builder_t {}
enum sensor_msgs_fluid_pressure_builder_t {}
enum sensor_msgs_temperature_builder_t {}
enum sensor_msgs_compressed_image_builder_t {}
enum sensor_msgs_imu_builder_t {}
enum sensor_msgs_nav_sat_fix_builder_t {}
enum sensor_msgs_point_field_builder_t {}
enum sensor_msgs_point_cloud2_builder_t {}
enum sensor_msgs_camera_info_builder_t {}
enum sensor_msgs_magnetic_field_builder_t {}
enum sensor_msgs_battery_state_builder_t {}
enum edgefirst_msgs_mask_builder_t {}
enum edgefirst_msgs_local_time_builder_t {}
enum edgefirst_msgs_radar_cube_builder_t {}
enum edgefirst_msgs_radar_info_builder_t {}
enum edgefirst_msgs_track_builder_t {}
enum edgefirst_msgs_detect_box_builder_t {}
enum edgefirst_msgs_detect_builder_t {}
enum edgefirst_msgs_model_builder_t {}
enum edgefirst_msgs_model_info_builder_t {}
enum edgefirst_msgs_vibration_builder_t {}
enum edgefirst_msgs_costmap_status_builder_t {}
enum edgefirst_msgs_planner_status_builder_t {}
enum edgefirst_msgs_controller_status_builder_t {}
enum foxglove_msgs_compressed_video_builder_t {}
enum foxglove_msgs_compressed_image_builder_t {}
enum foxglove_msgs_text_annotation_builder_t {}
enum foxglove_msgs_point_annotation_builder_t {}
enum foxglove_msgs_image_annotation_builder_t {}

/// C-POD field descriptor for `sensor_msgs_point_cloud2_builder_set_fields`.
#[repr(C)]
struct sensor_msgs_point_field_elem_t {
    name: *const c_char,
    offset: u32,
    datatype: u8,
    count: u32,
}

/// C-POD descriptor for `edgefirst_msgs_detect_builder_set_boxes` and
/// `edgefirst_msgs_model_builder_set_boxes`.
#[repr(C)]
struct edgefirst_msgs_detect_box_elem_t {
    center_x: f32,
    center_y: f32,
    width: f32,
    height: f32,
    label: *const c_char,
    score: f32,
    distance: f32,
    speed: f32,
    track_id: *const c_char,
    track_lifetime: i32,
    track_created_sec: i32,
    track_created_nanosec: u32,
}

/// C-POD descriptor for the `Reason` fields of the
/// `edgefirst_msgs_costmap_status_builder_*` and
/// `edgefirst_msgs_planner_status_builder_*` setters.
#[repr(C)]
struct edgefirst_msgs_reason_elem_t {
    code: u16,
    subject: u8,
    motion: u8,
    side: u8,
    label: *const c_char,
    subject_id: u32,
    position_x: f64,
    position_y: f64,
    position_z: f64,
    distance: f32,
    along: f32,
    time_in: f32,
    time_out: f32,
    eta: f32,
    value: f32,
    limit: f32,
}

/// C-POD descriptor for the `Target` field of the
/// `edgefirst_msgs_planner_status_builder_*` setters.
#[repr(C)]
struct edgefirst_msgs_target_elem_t {
    stamp_sec: i32,
    stamp_nanosec: u32,
    frame_id: *const c_char,
    id: u32,
    state: u8,
    sources: u8,
    label: *const c_char,
    confidence: f32,
    track_id: u32,
    position_x: f64,
    position_y: f64,
    position_z: f64,
    velocity_x: f64,
    velocity_y: f64,
    velocity_z: f64,
    position_covariance: [f32; 4],
    radius: f32,
    standoff: f32,
    unseen: f32,
}

/// C-POD descriptor for `edgefirst_msgs_model_builder_set_masks`.
#[repr(C)]
struct edgefirst_msgs_mask_elem_t {
    height: u32,
    width: u32,
    length: u32,
    encoding: *const c_char,
    mask: *const u8,
    mask_len: usize,
    boxed: bool,
}

#[repr(C)]
#[derive(Copy, Clone)]
struct foxglove_msgs_point2_elem_t {
    x: f64,
    y: f64,
}

#[repr(C)]
#[derive(Copy, Clone)]
struct foxglove_msgs_color_elem_t {
    r: f64,
    g: f64,
    b: f64,
    a: f64,
}

#[repr(C)]
#[derive(Copy, Clone)]
struct foxglove_msgs_circle_annotation_elem_t {
    timestamp_sec: i32,
    timestamp_nanosec: u32,
    position_x: f64,
    position_y: f64,
    diameter: f64,
    thickness: f64,
    fill_color_r: f64,
    fill_color_g: f64,
    fill_color_b: f64,
    fill_color_a: f64,
    outline_color_r: f64,
    outline_color_g: f64,
    outline_color_b: f64,
    outline_color_a: f64,
}

#[repr(C)]
struct foxglove_msgs_point_annotation_elem_t {
    timestamp_sec: i32,
    timestamp_nanosec: u32,
    type_: u8,
    points: *const foxglove_msgs_point2_elem_t,
    points_count: usize,
    outline_color_r: f64,
    outline_color_g: f64,
    outline_color_b: f64,
    outline_color_a: f64,
    outline_colors: *const foxglove_msgs_color_elem_t,
    outline_colors_count: usize,
    fill_color_r: f64,
    fill_color_g: f64,
    fill_color_b: f64,
    fill_color_a: f64,
    thickness: f64,
}

#[repr(C)]
struct foxglove_msgs_text_annotation_elem_t {
    timestamp_sec: i32,
    timestamp_nanosec: u32,
    position_x: f64,
    position_y: f64,
    text: *const c_char,
    font_size: f64,
    text_color_r: f64,
    text_color_g: f64,
    text_color_b: f64,
    text_color_a: f64,
    background_color_r: f64,
    background_color_g: f64,
    background_color_b: f64,
    background_color_a: f64,
}

extern "C" {
    // Header
    fn std_msgs_header_builder_new() -> *mut std_msgs_header_builder_t;
    fn std_msgs_header_builder_free(b: *mut std_msgs_header_builder_t);
    fn std_msgs_header_builder_set_stamp(b: *mut std_msgs_header_builder_t, sec: i32, nsec: u32);
    fn std_msgs_header_builder_set_frame_id(
        b: *mut std_msgs_header_builder_t,
        s: *const c_char,
    ) -> i32;
    fn std_msgs_header_builder_encode_into(
        b: *mut std_msgs_header_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // Image
    fn sensor_msgs_image_builder_new() -> *mut sensor_msgs_image_builder_t;
    fn sensor_msgs_image_builder_free(b: *mut sensor_msgs_image_builder_t);
    fn sensor_msgs_image_builder_set_stamp(
        b: *mut sensor_msgs_image_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn sensor_msgs_image_builder_set_frame_id(
        b: *mut sensor_msgs_image_builder_t,
        s: *const c_char,
    ) -> i32;
    fn sensor_msgs_image_builder_set_height(b: *mut sensor_msgs_image_builder_t, v: u32);
    fn sensor_msgs_image_builder_set_width(b: *mut sensor_msgs_image_builder_t, v: u32);
    fn sensor_msgs_image_builder_set_encoding(
        b: *mut sensor_msgs_image_builder_t,
        s: *const c_char,
    ) -> i32;
    fn sensor_msgs_image_builder_set_is_bigendian(b: *mut sensor_msgs_image_builder_t, v: u8);
    fn sensor_msgs_image_builder_set_step(b: *mut sensor_msgs_image_builder_t, v: u32);
    fn sensor_msgs_image_builder_set_data(
        b: *mut sensor_msgs_image_builder_t,
        data: *const u8,
        len: usize,
    ) -> i32;
    fn sensor_msgs_image_builder_encode_into(
        b: *mut sensor_msgs_image_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // FluidPressure
    fn sensor_msgs_fluid_pressure_builder_new() -> *mut sensor_msgs_fluid_pressure_builder_t;
    fn sensor_msgs_fluid_pressure_builder_free(b: *mut sensor_msgs_fluid_pressure_builder_t);
    fn sensor_msgs_fluid_pressure_builder_set_stamp(
        b: *mut sensor_msgs_fluid_pressure_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn sensor_msgs_fluid_pressure_builder_set_frame_id(
        b: *mut sensor_msgs_fluid_pressure_builder_t,
        s: *const c_char,
    ) -> i32;
    fn sensor_msgs_fluid_pressure_builder_set_fluid_pressure(
        b: *mut sensor_msgs_fluid_pressure_builder_t,
        v: f64,
    );
    fn sensor_msgs_fluid_pressure_builder_set_variance(
        b: *mut sensor_msgs_fluid_pressure_builder_t,
        v: f64,
    );
    fn sensor_msgs_fluid_pressure_builder_encode_into(
        b: *mut sensor_msgs_fluid_pressure_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // Temperature
    fn sensor_msgs_temperature_builder_new() -> *mut sensor_msgs_temperature_builder_t;
    fn sensor_msgs_temperature_builder_free(b: *mut sensor_msgs_temperature_builder_t);
    fn sensor_msgs_temperature_builder_set_stamp(
        b: *mut sensor_msgs_temperature_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn sensor_msgs_temperature_builder_set_frame_id(
        b: *mut sensor_msgs_temperature_builder_t,
        s: *const c_char,
    ) -> i32;
    fn sensor_msgs_temperature_builder_set_temperature(
        b: *mut sensor_msgs_temperature_builder_t,
        v: f64,
    );
    fn sensor_msgs_temperature_builder_set_variance(
        b: *mut sensor_msgs_temperature_builder_t,
        v: f64,
    );
    fn sensor_msgs_temperature_builder_encode_into(
        b: *mut sensor_msgs_temperature_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // CompressedImage
    fn sensor_msgs_compressed_image_builder_new() -> *mut sensor_msgs_compressed_image_builder_t;
    fn sensor_msgs_compressed_image_builder_free(b: *mut sensor_msgs_compressed_image_builder_t);
    fn sensor_msgs_compressed_image_builder_set_stamp(
        b: *mut sensor_msgs_compressed_image_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn sensor_msgs_compressed_image_builder_set_frame_id(
        b: *mut sensor_msgs_compressed_image_builder_t,
        s: *const c_char,
    ) -> i32;
    fn sensor_msgs_compressed_image_builder_set_format(
        b: *mut sensor_msgs_compressed_image_builder_t,
        s: *const c_char,
    ) -> i32;
    fn sensor_msgs_compressed_image_builder_set_data(
        b: *mut sensor_msgs_compressed_image_builder_t,
        data: *const u8,
        len: usize,
    ) -> i32;
    fn sensor_msgs_compressed_image_builder_encode_into(
        b: *mut sensor_msgs_compressed_image_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // Imu
    fn sensor_msgs_imu_builder_new() -> *mut sensor_msgs_imu_builder_t;
    fn sensor_msgs_imu_builder_free(b: *mut sensor_msgs_imu_builder_t);
    fn sensor_msgs_imu_builder_set_stamp(b: *mut sensor_msgs_imu_builder_t, sec: i32, nsec: u32);
    fn sensor_msgs_imu_builder_set_frame_id(
        b: *mut sensor_msgs_imu_builder_t,
        s: *const c_char,
    ) -> i32;
    fn sensor_msgs_imu_builder_set_orientation(
        b: *mut sensor_msgs_imu_builder_t,
        x: f64,
        y: f64,
        z: f64,
        w: f64,
    );
    fn sensor_msgs_imu_builder_set_orientation_covariance(
        b: *mut sensor_msgs_imu_builder_t,
        cov: *const f64,
    ) -> i32;
    fn sensor_msgs_imu_builder_set_angular_velocity(
        b: *mut sensor_msgs_imu_builder_t,
        x: f64,
        y: f64,
        z: f64,
    );
    fn sensor_msgs_imu_builder_set_angular_velocity_covariance(
        b: *mut sensor_msgs_imu_builder_t,
        cov: *const f64,
    ) -> i32;
    fn sensor_msgs_imu_builder_set_linear_acceleration(
        b: *mut sensor_msgs_imu_builder_t,
        x: f64,
        y: f64,
        z: f64,
    );
    fn sensor_msgs_imu_builder_set_linear_acceleration_covariance(
        b: *mut sensor_msgs_imu_builder_t,
        cov: *const f64,
    ) -> i32;
    fn sensor_msgs_imu_builder_encode_into(
        b: *mut sensor_msgs_imu_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // NavSatFix
    fn sensor_msgs_nav_sat_fix_builder_new() -> *mut sensor_msgs_nav_sat_fix_builder_t;
    fn sensor_msgs_nav_sat_fix_builder_free(b: *mut sensor_msgs_nav_sat_fix_builder_t);
    fn sensor_msgs_nav_sat_fix_builder_set_stamp(
        b: *mut sensor_msgs_nav_sat_fix_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn sensor_msgs_nav_sat_fix_builder_set_frame_id(
        b: *mut sensor_msgs_nav_sat_fix_builder_t,
        s: *const c_char,
    ) -> i32;
    fn sensor_msgs_nav_sat_fix_builder_set_status(
        b: *mut sensor_msgs_nav_sat_fix_builder_t,
        status: i8,
        service: u16,
    );
    fn sensor_msgs_nav_sat_fix_builder_set_latitude(
        b: *mut sensor_msgs_nav_sat_fix_builder_t,
        v: f64,
    );
    fn sensor_msgs_nav_sat_fix_builder_set_longitude(
        b: *mut sensor_msgs_nav_sat_fix_builder_t,
        v: f64,
    );
    fn sensor_msgs_nav_sat_fix_builder_set_altitude(
        b: *mut sensor_msgs_nav_sat_fix_builder_t,
        v: f64,
    );
    fn sensor_msgs_nav_sat_fix_builder_set_position_covariance(
        b: *mut sensor_msgs_nav_sat_fix_builder_t,
        cov: *const f64,
    ) -> i32;
    fn sensor_msgs_nav_sat_fix_builder_set_position_covariance_type(
        b: *mut sensor_msgs_nav_sat_fix_builder_t,
        v: u8,
    );
    fn sensor_msgs_nav_sat_fix_builder_encode_into(
        b: *mut sensor_msgs_nav_sat_fix_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // PointField
    fn sensor_msgs_point_field_builder_new() -> *mut sensor_msgs_point_field_builder_t;
    fn sensor_msgs_point_field_builder_free(b: *mut sensor_msgs_point_field_builder_t);
    fn sensor_msgs_point_field_builder_set_name(
        b: *mut sensor_msgs_point_field_builder_t,
        s: *const c_char,
    ) -> i32;
    fn sensor_msgs_point_field_builder_set_offset(
        b: *mut sensor_msgs_point_field_builder_t,
        v: u32,
    );
    fn sensor_msgs_point_field_builder_set_datatype(
        b: *mut sensor_msgs_point_field_builder_t,
        v: u8,
    );
    fn sensor_msgs_point_field_builder_set_count(b: *mut sensor_msgs_point_field_builder_t, v: u32);
    fn sensor_msgs_point_field_builder_encode_into(
        b: *mut sensor_msgs_point_field_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // PointCloud2
    fn sensor_msgs_point_cloud2_builder_new() -> *mut sensor_msgs_point_cloud2_builder_t;
    fn sensor_msgs_point_cloud2_builder_free(b: *mut sensor_msgs_point_cloud2_builder_t);
    fn sensor_msgs_point_cloud2_builder_set_stamp(
        b: *mut sensor_msgs_point_cloud2_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn sensor_msgs_point_cloud2_builder_set_frame_id(
        b: *mut sensor_msgs_point_cloud2_builder_t,
        s: *const c_char,
    ) -> i32;
    fn sensor_msgs_point_cloud2_builder_set_height(
        b: *mut sensor_msgs_point_cloud2_builder_t,
        v: u32,
    );
    fn sensor_msgs_point_cloud2_builder_set_width(
        b: *mut sensor_msgs_point_cloud2_builder_t,
        v: u32,
    );
    fn sensor_msgs_point_cloud2_builder_set_fields(
        b: *mut sensor_msgs_point_cloud2_builder_t,
        fields: *const sensor_msgs_point_field_elem_t,
        count: usize,
    ) -> i32;
    fn sensor_msgs_point_cloud2_builder_set_is_bigendian(
        b: *mut sensor_msgs_point_cloud2_builder_t,
        v: bool,
    );
    fn sensor_msgs_point_cloud2_builder_set_point_step(
        b: *mut sensor_msgs_point_cloud2_builder_t,
        v: u32,
    );
    fn sensor_msgs_point_cloud2_builder_set_row_step(
        b: *mut sensor_msgs_point_cloud2_builder_t,
        v: u32,
    );
    fn sensor_msgs_point_cloud2_builder_set_data(
        b: *mut sensor_msgs_point_cloud2_builder_t,
        data: *const u8,
        len: usize,
    ) -> i32;
    fn sensor_msgs_point_cloud2_builder_set_is_dense(
        b: *mut sensor_msgs_point_cloud2_builder_t,
        v: bool,
    );
    fn sensor_msgs_point_cloud2_builder_encode_into(
        b: *mut sensor_msgs_point_cloud2_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // CameraInfo
    fn sensor_msgs_camera_info_builder_new() -> *mut sensor_msgs_camera_info_builder_t;
    fn sensor_msgs_camera_info_builder_free(b: *mut sensor_msgs_camera_info_builder_t);
    fn sensor_msgs_camera_info_builder_set_stamp(
        b: *mut sensor_msgs_camera_info_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn sensor_msgs_camera_info_builder_set_frame_id(
        b: *mut sensor_msgs_camera_info_builder_t,
        s: *const c_char,
    ) -> i32;
    fn sensor_msgs_camera_info_builder_set_height(
        b: *mut sensor_msgs_camera_info_builder_t,
        v: u32,
    );
    fn sensor_msgs_camera_info_builder_set_width(b: *mut sensor_msgs_camera_info_builder_t, v: u32);
    fn sensor_msgs_camera_info_builder_set_distortion_model(
        b: *mut sensor_msgs_camera_info_builder_t,
        s: *const c_char,
    ) -> i32;
    fn sensor_msgs_camera_info_builder_set_d(
        b: *mut sensor_msgs_camera_info_builder_t,
        data: *const f64,
        len: usize,
    ) -> i32;
    fn sensor_msgs_camera_info_builder_set_k(
        b: *mut sensor_msgs_camera_info_builder_t,
        k: *const f64,
    ) -> i32;
    fn sensor_msgs_camera_info_builder_set_r(
        b: *mut sensor_msgs_camera_info_builder_t,
        r: *const f64,
    ) -> i32;
    fn sensor_msgs_camera_info_builder_set_p(
        b: *mut sensor_msgs_camera_info_builder_t,
        p: *const f64,
    ) -> i32;
    fn sensor_msgs_camera_info_builder_set_binning_x(
        b: *mut sensor_msgs_camera_info_builder_t,
        v: u32,
    );
    fn sensor_msgs_camera_info_builder_set_binning_y(
        b: *mut sensor_msgs_camera_info_builder_t,
        v: u32,
    );
    fn sensor_msgs_camera_info_builder_set_roi(
        b: *mut sensor_msgs_camera_info_builder_t,
        x_offset: u32,
        y_offset: u32,
        height: u32,
        width: u32,
        do_rectify: u8,
    );
    fn sensor_msgs_camera_info_builder_encode_into(
        b: *mut sensor_msgs_camera_info_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // MagneticField
    fn sensor_msgs_magnetic_field_builder_new() -> *mut sensor_msgs_magnetic_field_builder_t;
    fn sensor_msgs_magnetic_field_builder_free(b: *mut sensor_msgs_magnetic_field_builder_t);
    fn sensor_msgs_magnetic_field_builder_set_stamp(
        b: *mut sensor_msgs_magnetic_field_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn sensor_msgs_magnetic_field_builder_set_frame_id(
        b: *mut sensor_msgs_magnetic_field_builder_t,
        s: *const c_char,
    ) -> i32;
    fn sensor_msgs_magnetic_field_builder_set_magnetic_field(
        b: *mut sensor_msgs_magnetic_field_builder_t,
        x: f64,
        y: f64,
        z: f64,
    );
    fn sensor_msgs_magnetic_field_builder_set_magnetic_field_covariance(
        b: *mut sensor_msgs_magnetic_field_builder_t,
        cov: *const f64,
    ) -> i32;
    fn sensor_msgs_magnetic_field_builder_encode_into(
        b: *mut sensor_msgs_magnetic_field_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // BatteryState
    fn sensor_msgs_battery_state_builder_new() -> *mut sensor_msgs_battery_state_builder_t;
    fn sensor_msgs_battery_state_builder_free(b: *mut sensor_msgs_battery_state_builder_t);
    fn sensor_msgs_battery_state_builder_set_stamp(
        b: *mut sensor_msgs_battery_state_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn sensor_msgs_battery_state_builder_set_frame_id(
        b: *mut sensor_msgs_battery_state_builder_t,
        s: *const c_char,
    ) -> i32;
    fn sensor_msgs_battery_state_builder_set_voltage(
        b: *mut sensor_msgs_battery_state_builder_t,
        v: f32,
    );
    fn sensor_msgs_battery_state_builder_set_temperature(
        b: *mut sensor_msgs_battery_state_builder_t,
        v: f32,
    );
    fn sensor_msgs_battery_state_builder_set_current(
        b: *mut sensor_msgs_battery_state_builder_t,
        v: f32,
    );
    fn sensor_msgs_battery_state_builder_set_charge(
        b: *mut sensor_msgs_battery_state_builder_t,
        v: f32,
    );
    fn sensor_msgs_battery_state_builder_set_capacity(
        b: *mut sensor_msgs_battery_state_builder_t,
        v: f32,
    );
    fn sensor_msgs_battery_state_builder_set_design_capacity(
        b: *mut sensor_msgs_battery_state_builder_t,
        v: f32,
    );
    fn sensor_msgs_battery_state_builder_set_percentage(
        b: *mut sensor_msgs_battery_state_builder_t,
        v: f32,
    );
    fn sensor_msgs_battery_state_builder_set_power_supply_status(
        b: *mut sensor_msgs_battery_state_builder_t,
        v: u8,
    );
    fn sensor_msgs_battery_state_builder_set_power_supply_health(
        b: *mut sensor_msgs_battery_state_builder_t,
        v: u8,
    );
    fn sensor_msgs_battery_state_builder_set_power_supply_technology(
        b: *mut sensor_msgs_battery_state_builder_t,
        v: u8,
    );
    fn sensor_msgs_battery_state_builder_set_present(
        b: *mut sensor_msgs_battery_state_builder_t,
        v: bool,
    );
    fn sensor_msgs_battery_state_builder_set_cell_voltage(
        b: *mut sensor_msgs_battery_state_builder_t,
        data: *const f32,
        len: usize,
    ) -> i32;
    fn sensor_msgs_battery_state_builder_set_cell_temperature(
        b: *mut sensor_msgs_battery_state_builder_t,
        data: *const f32,
        len: usize,
    ) -> i32;
    fn sensor_msgs_battery_state_builder_set_location(
        b: *mut sensor_msgs_battery_state_builder_t,
        s: *const c_char,
    ) -> i32;
    fn sensor_msgs_battery_state_builder_set_serial_number(
        b: *mut sensor_msgs_battery_state_builder_t,
        s: *const c_char,
    ) -> i32;
    fn sensor_msgs_battery_state_builder_encode_into(
        b: *mut sensor_msgs_battery_state_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;
}

extern "C" {
    // Mask
    fn edgefirst_msgs_mask_builder_new() -> *mut edgefirst_msgs_mask_builder_t;
    fn edgefirst_msgs_mask_builder_free(b: *mut edgefirst_msgs_mask_builder_t);
    fn edgefirst_msgs_mask_builder_set_height(b: *mut edgefirst_msgs_mask_builder_t, v: u32);
    fn edgefirst_msgs_mask_builder_set_width(b: *mut edgefirst_msgs_mask_builder_t, v: u32);
    fn edgefirst_msgs_mask_builder_set_length(b: *mut edgefirst_msgs_mask_builder_t, v: u32);
    fn edgefirst_msgs_mask_builder_set_encoding(
        b: *mut edgefirst_msgs_mask_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_mask_builder_set_mask(
        b: *mut edgefirst_msgs_mask_builder_t,
        data: *const u8,
        len: usize,
    ) -> i32;
    fn edgefirst_msgs_mask_builder_set_boxed(b: *mut edgefirst_msgs_mask_builder_t, v: bool);
    fn edgefirst_msgs_mask_builder_encode_into(
        b: *mut edgefirst_msgs_mask_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // LocalTime
    fn edgefirst_msgs_local_time_builder_new() -> *mut edgefirst_msgs_local_time_builder_t;
    fn edgefirst_msgs_local_time_builder_free(b: *mut edgefirst_msgs_local_time_builder_t);
    fn edgefirst_msgs_local_time_builder_set_stamp(
        b: *mut edgefirst_msgs_local_time_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn edgefirst_msgs_local_time_builder_set_frame_id(
        b: *mut edgefirst_msgs_local_time_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_local_time_builder_set_date(
        b: *mut edgefirst_msgs_local_time_builder_t,
        year: u16,
        month: u8,
        day: u8,
    );
    fn edgefirst_msgs_local_time_builder_set_time(
        b: *mut edgefirst_msgs_local_time_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn edgefirst_msgs_local_time_builder_set_timezone(
        b: *mut edgefirst_msgs_local_time_builder_t,
        v: i16,
    );
    fn edgefirst_msgs_local_time_builder_encode_into(
        b: *mut edgefirst_msgs_local_time_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // RadarCube
    fn edgefirst_msgs_radar_cube_builder_new() -> *mut edgefirst_msgs_radar_cube_builder_t;
    fn edgefirst_msgs_radar_cube_builder_free(b: *mut edgefirst_msgs_radar_cube_builder_t);
    fn edgefirst_msgs_radar_cube_builder_set_stamp(
        b: *mut edgefirst_msgs_radar_cube_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn edgefirst_msgs_radar_cube_builder_set_frame_id(
        b: *mut edgefirst_msgs_radar_cube_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_radar_cube_builder_set_timestamp(
        b: *mut edgefirst_msgs_radar_cube_builder_t,
        v: u64,
    );
    fn edgefirst_msgs_radar_cube_builder_set_layout(
        b: *mut edgefirst_msgs_radar_cube_builder_t,
        data: *const u8,
        len: usize,
    ) -> i32;
    fn edgefirst_msgs_radar_cube_builder_set_shape(
        b: *mut edgefirst_msgs_radar_cube_builder_t,
        data: *const u16,
        len: usize,
    ) -> i32;
    fn edgefirst_msgs_radar_cube_builder_set_scales(
        b: *mut edgefirst_msgs_radar_cube_builder_t,
        data: *const f32,
        len: usize,
    ) -> i32;
    fn edgefirst_msgs_radar_cube_builder_set_cube(
        b: *mut edgefirst_msgs_radar_cube_builder_t,
        data: *const i16,
        len: usize,
    ) -> i32;
    fn edgefirst_msgs_radar_cube_builder_set_is_complex(
        b: *mut edgefirst_msgs_radar_cube_builder_t,
        v: bool,
    );
    fn edgefirst_msgs_radar_cube_builder_encode_into(
        b: *mut edgefirst_msgs_radar_cube_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // RadarInfo
    fn edgefirst_msgs_radar_info_builder_new() -> *mut edgefirst_msgs_radar_info_builder_t;
    fn edgefirst_msgs_radar_info_builder_free(b: *mut edgefirst_msgs_radar_info_builder_t);
    fn edgefirst_msgs_radar_info_builder_set_stamp(
        b: *mut edgefirst_msgs_radar_info_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn edgefirst_msgs_radar_info_builder_set_frame_id(
        b: *mut edgefirst_msgs_radar_info_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_radar_info_builder_set_center_frequency(
        b: *mut edgefirst_msgs_radar_info_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_radar_info_builder_set_frequency_sweep(
        b: *mut edgefirst_msgs_radar_info_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_radar_info_builder_set_range_toggle(
        b: *mut edgefirst_msgs_radar_info_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_radar_info_builder_set_detection_sensitivity(
        b: *mut edgefirst_msgs_radar_info_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_radar_info_builder_set_cube(
        b: *mut edgefirst_msgs_radar_info_builder_t,
        v: bool,
    );
    fn edgefirst_msgs_radar_info_builder_encode_into(
        b: *mut edgefirst_msgs_radar_info_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // Track
    fn edgefirst_msgs_track_builder_new() -> *mut edgefirst_msgs_track_builder_t;
    fn edgefirst_msgs_track_builder_free(b: *mut edgefirst_msgs_track_builder_t);
    fn edgefirst_msgs_track_builder_set_id(
        b: *mut edgefirst_msgs_track_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_track_builder_set_lifetime(b: *mut edgefirst_msgs_track_builder_t, v: i32);
    fn edgefirst_msgs_track_builder_set_created(
        b: *mut edgefirst_msgs_track_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn edgefirst_msgs_track_builder_encode_into(
        b: *mut edgefirst_msgs_track_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // DetectBox
    fn edgefirst_msgs_detect_box_builder_new() -> *mut edgefirst_msgs_detect_box_builder_t;
    fn edgefirst_msgs_detect_box_builder_free(b: *mut edgefirst_msgs_detect_box_builder_t);
    fn edgefirst_msgs_detect_box_builder_set_center_x(
        b: *mut edgefirst_msgs_detect_box_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_detect_box_builder_set_center_y(
        b: *mut edgefirst_msgs_detect_box_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_detect_box_builder_set_width(
        b: *mut edgefirst_msgs_detect_box_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_detect_box_builder_set_height(
        b: *mut edgefirst_msgs_detect_box_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_detect_box_builder_set_label(
        b: *mut edgefirst_msgs_detect_box_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_detect_box_builder_set_score(
        b: *mut edgefirst_msgs_detect_box_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_detect_box_builder_set_distance(
        b: *mut edgefirst_msgs_detect_box_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_detect_box_builder_set_speed(
        b: *mut edgefirst_msgs_detect_box_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_detect_box_builder_set_track_id(
        b: *mut edgefirst_msgs_detect_box_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_detect_box_builder_set_track_lifetime(
        b: *mut edgefirst_msgs_detect_box_builder_t,
        v: i32,
    );
    fn edgefirst_msgs_detect_box_builder_set_track_created(
        b: *mut edgefirst_msgs_detect_box_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn edgefirst_msgs_detect_box_builder_encode_into(
        b: *mut edgefirst_msgs_detect_box_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // Detect
    fn edgefirst_msgs_detect_builder_new() -> *mut edgefirst_msgs_detect_builder_t;
    fn edgefirst_msgs_detect_builder_free(b: *mut edgefirst_msgs_detect_builder_t);
    fn edgefirst_msgs_detect_builder_set_stamp(
        b: *mut edgefirst_msgs_detect_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn edgefirst_msgs_detect_builder_set_frame_id(
        b: *mut edgefirst_msgs_detect_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_detect_builder_set_input_timestamp(
        b: *mut edgefirst_msgs_detect_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn edgefirst_msgs_detect_builder_set_model_time(
        b: *mut edgefirst_msgs_detect_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn edgefirst_msgs_detect_builder_set_output_time(
        b: *mut edgefirst_msgs_detect_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn edgefirst_msgs_detect_builder_set_boxes(
        b: *mut edgefirst_msgs_detect_builder_t,
        boxes: *const edgefirst_msgs_detect_box_elem_t,
        count: usize,
    ) -> i32;
    fn edgefirst_msgs_detect_builder_encode_into(
        b: *mut edgefirst_msgs_detect_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // Model
    fn edgefirst_msgs_model_builder_new() -> *mut edgefirst_msgs_model_builder_t;
    fn edgefirst_msgs_model_builder_free(b: *mut edgefirst_msgs_model_builder_t);
    fn edgefirst_msgs_model_builder_set_stamp(
        b: *mut edgefirst_msgs_model_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn edgefirst_msgs_model_builder_set_frame_id(
        b: *mut edgefirst_msgs_model_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_model_builder_set_input_time(
        b: *mut edgefirst_msgs_model_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn edgefirst_msgs_model_builder_set_model_time(
        b: *mut edgefirst_msgs_model_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn edgefirst_msgs_model_builder_set_output_time(
        b: *mut edgefirst_msgs_model_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn edgefirst_msgs_model_builder_set_decode_time(
        b: *mut edgefirst_msgs_model_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn edgefirst_msgs_model_builder_set_boxes(
        b: *mut edgefirst_msgs_model_builder_t,
        boxes: *const edgefirst_msgs_detect_box_elem_t,
        count: usize,
    ) -> i32;
    fn edgefirst_msgs_model_builder_set_masks(
        b: *mut edgefirst_msgs_model_builder_t,
        masks: *const edgefirst_msgs_mask_elem_t,
        count: usize,
    ) -> i32;
    fn edgefirst_msgs_model_builder_encode_into(
        b: *mut edgefirst_msgs_model_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // ModelInfo
    fn edgefirst_msgs_model_info_builder_new() -> *mut edgefirst_msgs_model_info_builder_t;
    fn edgefirst_msgs_model_info_builder_free(b: *mut edgefirst_msgs_model_info_builder_t);
    fn edgefirst_msgs_model_info_builder_set_stamp(
        b: *mut edgefirst_msgs_model_info_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn edgefirst_msgs_model_info_builder_set_frame_id(
        b: *mut edgefirst_msgs_model_info_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_model_info_builder_set_input_shape(
        b: *mut edgefirst_msgs_model_info_builder_t,
        data: *const u32,
        len: usize,
    ) -> i32;
    fn edgefirst_msgs_model_info_builder_set_input_type(
        b: *mut edgefirst_msgs_model_info_builder_t,
        v: u8,
    );
    fn edgefirst_msgs_model_info_builder_set_input_dtype(
        b: *mut edgefirst_msgs_model_info_builder_t,
        v: u8,
    );
    fn edgefirst_msgs_model_info_builder_set_output_shape(
        b: *mut edgefirst_msgs_model_info_builder_t,
        data: *const u32,
        len: usize,
    ) -> i32;
    fn edgefirst_msgs_model_info_builder_set_output_type(
        b: *mut edgefirst_msgs_model_info_builder_t,
        v: u8,
    );
    fn edgefirst_msgs_model_info_builder_set_output_dtype(
        b: *mut edgefirst_msgs_model_info_builder_t,
        v: u8,
    );
    fn edgefirst_msgs_model_info_builder_set_labels(
        b: *mut edgefirst_msgs_model_info_builder_t,
        labels: *const *const c_char,
        count: usize,
    ) -> i32;
    fn edgefirst_msgs_model_info_builder_set_model_type(
        b: *mut edgefirst_msgs_model_info_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_model_info_builder_set_model_format(
        b: *mut edgefirst_msgs_model_info_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_model_info_builder_set_model_name(
        b: *mut edgefirst_msgs_model_info_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_model_info_builder_encode_into(
        b: *mut edgefirst_msgs_model_info_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // Vibration
    fn edgefirst_msgs_vibration_builder_new() -> *mut edgefirst_msgs_vibration_builder_t;
    fn edgefirst_msgs_vibration_builder_free(b: *mut edgefirst_msgs_vibration_builder_t);
    fn edgefirst_msgs_vibration_builder_set_stamp(
        b: *mut edgefirst_msgs_vibration_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn edgefirst_msgs_vibration_builder_set_frame_id(
        b: *mut edgefirst_msgs_vibration_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_vibration_builder_set_vibration(
        b: *mut edgefirst_msgs_vibration_builder_t,
        x: f64,
        y: f64,
        z: f64,
    );
    fn edgefirst_msgs_vibration_builder_set_band_lower_hz(
        b: *mut edgefirst_msgs_vibration_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_vibration_builder_set_band_upper_hz(
        b: *mut edgefirst_msgs_vibration_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_vibration_builder_set_measurement_type(
        b: *mut edgefirst_msgs_vibration_builder_t,
        v: u8,
    );
    fn edgefirst_msgs_vibration_builder_set_unit(b: *mut edgefirst_msgs_vibration_builder_t, v: u8);
    fn edgefirst_msgs_vibration_builder_set_clipping(
        b: *mut edgefirst_msgs_vibration_builder_t,
        data: *const u32,
        len: usize,
    ) -> i32;
    fn edgefirst_msgs_vibration_builder_encode_into(
        b: *mut edgefirst_msgs_vibration_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // CostmapStatus
    fn edgefirst_msgs_costmap_status_builder_new() -> *mut edgefirst_msgs_costmap_status_builder_t;
    fn edgefirst_msgs_costmap_status_builder_free(b: *mut edgefirst_msgs_costmap_status_builder_t);
    fn edgefirst_msgs_costmap_status_builder_set_stamp(
        b: *mut edgefirst_msgs_costmap_status_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn edgefirst_msgs_costmap_status_builder_set_frame_id(
        b: *mut edgefirst_msgs_costmap_status_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_costmap_status_builder_set_reset_stamp(
        b: *mut edgefirst_msgs_costmap_status_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn edgefirst_msgs_costmap_status_builder_set_scans_processed(
        b: *mut edgefirst_msgs_costmap_status_builder_t,
        v: u32,
    );
    fn edgefirst_msgs_costmap_status_builder_set_scans_skipped(
        b: *mut edgefirst_msgs_costmap_status_builder_t,
        v: u32,
    );
    fn edgefirst_msgs_costmap_status_builder_set_scans_dropped(
        b: *mut edgefirst_msgs_costmap_status_builder_t,
        v: u32,
    );
    fn edgefirst_msgs_costmap_status_builder_set_class_misses(
        b: *mut edgefirst_msgs_costmap_status_builder_t,
        v: u32,
    );
    fn edgefirst_msgs_costmap_status_builder_set_conflicts(
        b: *mut edgefirst_msgs_costmap_status_builder_t,
        v: u32,
    );
    fn edgefirst_msgs_costmap_status_builder_set_flags(
        b: *mut edgefirst_msgs_costmap_status_builder_t,
        v: u32,
    );
    fn edgefirst_msgs_costmap_status_builder_set_trusted_range(
        b: *mut edgefirst_msgs_costmap_status_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_costmap_status_builder_set_pose_source(
        b: *mut edgefirst_msgs_costmap_status_builder_t,
        v: u8,
    );
    fn edgefirst_msgs_costmap_status_builder_set_source_mode(
        b: *mut edgefirst_msgs_costmap_status_builder_t,
        v: u8,
    );
    fn edgefirst_msgs_costmap_status_builder_set_lidar_health(
        b: *mut edgefirst_msgs_costmap_status_builder_t,
        v: u8,
    );
    fn edgefirst_msgs_costmap_status_builder_set_camera_health(
        b: *mut edgefirst_msgs_costmap_status_builder_t,
        v: u8,
    );
    fn edgefirst_msgs_costmap_status_builder_set_imu_health(
        b: *mut edgefirst_msgs_costmap_status_builder_t,
        v: u8,
    );
    fn edgefirst_msgs_costmap_status_builder_build(
        b: *mut edgefirst_msgs_costmap_status_builder_t,
        out_bytes: *mut *mut u8,
        out_len: *mut usize,
    ) -> i32;
    fn edgefirst_msgs_costmap_status_builder_encode_into(
        b: *mut edgefirst_msgs_costmap_status_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // PlannerStatus
    fn edgefirst_msgs_planner_status_builder_new() -> *mut edgefirst_msgs_planner_status_builder_t;
    fn edgefirst_msgs_planner_status_builder_free(b: *mut edgefirst_msgs_planner_status_builder_t);
    fn edgefirst_msgs_planner_status_builder_set_stamp(
        b: *mut edgefirst_msgs_planner_status_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn edgefirst_msgs_planner_status_builder_set_frame_id(
        b: *mut edgefirst_msgs_planner_status_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_planner_status_builder_set_reset_stamp(
        b: *mut edgefirst_msgs_planner_status_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn edgefirst_msgs_planner_status_builder_set_plans(
        b: *mut edgefirst_msgs_planner_status_builder_t,
        v: u32,
    );
    fn edgefirst_msgs_planner_status_builder_set_failed_checks(
        b: *mut edgefirst_msgs_planner_status_builder_t,
        v: u32,
    );
    fn edgefirst_msgs_planner_status_builder_set_inputs_skipped(
        b: *mut edgefirst_msgs_planner_status_builder_t,
        v: u32,
    );
    fn edgefirst_msgs_planner_status_builder_set_known_free_length(
        b: *mut edgefirst_msgs_planner_status_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_planner_status_builder_set_speed_limit(
        b: *mut edgefirst_msgs_planner_status_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_planner_status_builder_set_time_to_collision(
        b: *mut edgefirst_msgs_planner_status_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_planner_status_builder_set_state(
        b: *mut edgefirst_msgs_planner_status_builder_t,
        v: u8,
    );
    fn edgefirst_msgs_planner_status_builder_set_speed_limit_term(
        b: *mut edgefirst_msgs_planner_status_builder_t,
        v: u8,
    );
    fn edgefirst_msgs_planner_status_builder_build(
        b: *mut edgefirst_msgs_planner_status_builder_t,
        out_bytes: *mut *mut u8,
        out_len: *mut usize,
    ) -> i32;
    fn edgefirst_msgs_planner_status_builder_encode_into(
        b: *mut edgefirst_msgs_planner_status_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // Reason descriptors and the Reason fields of CostmapStatus / PlannerStatus
    fn edgefirst_msgs_reason_elem_init(elem: *mut edgefirst_msgs_reason_elem_t);
    fn edgefirst_msgs_costmap_status_builder_set_map_stamp(
        b: *mut edgefirst_msgs_costmap_status_builder_t,
        sec: i32,
        nanosec: u32,
    );
    fn edgefirst_msgs_costmap_status_builder_set_last_change(
        b: *mut edgefirst_msgs_costmap_status_builder_t,
        reason: *const edgefirst_msgs_reason_elem_t,
    ) -> i32;
    fn edgefirst_msgs_costmap_status_builder_set_last_change_stamp(
        b: *mut edgefirst_msgs_costmap_status_builder_t,
        sec: i32,
        nanosec: u32,
    );
    fn edgefirst_msgs_costmap_status_builder_set_blind_range(
        b: *mut edgefirst_msgs_costmap_status_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_costmap_status_builder_set_tracks(
        b: *mut edgefirst_msgs_costmap_status_builder_t,
        v: u32,
    );
    fn edgefirst_msgs_planner_status_builder_set_changes(
        b: *mut edgefirst_msgs_planner_status_builder_t,
        v: u32,
    );
    fn edgefirst_msgs_planner_status_builder_set_reroutes(
        b: *mut edgefirst_msgs_planner_status_builder_t,
        v: u32,
    );
    fn edgefirst_msgs_planner_status_builder_set_holds(
        b: *mut edgefirst_msgs_planner_status_builder_t,
        v: u32,
    );
    fn edgefirst_msgs_planner_status_builder_set_length(
        b: *mut edgefirst_msgs_planner_status_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_planner_status_builder_set_cost(
        b: *mut edgefirst_msgs_planner_status_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_planner_status_builder_set_cause(
        b: *mut edgefirst_msgs_planner_status_builder_t,
        reason: *const edgefirst_msgs_reason_elem_t,
    ) -> i32;
    fn edgefirst_msgs_planner_status_builder_set_last_change(
        b: *mut edgefirst_msgs_planner_status_builder_t,
        reason: *const edgefirst_msgs_reason_elem_t,
    ) -> i32;
    fn edgefirst_msgs_planner_status_builder_set_last_change_stamp(
        b: *mut edgefirst_msgs_planner_status_builder_t,
        sec: i32,
        nanosec: u32,
    );
    fn edgefirst_msgs_planner_status_builder_set_advisories(
        b: *mut edgefirst_msgs_planner_status_builder_t,
        advisories: *const edgefirst_msgs_reason_elem_t,
        count: usize,
    ) -> i32;
    fn edgefirst_msgs_planner_status_builder_set_suggested_goal(
        b: *mut edgefirst_msgs_planner_status_builder_t,
        x: f64,
        y: f64,
        z: f64,
    );
    fn edgefirst_msgs_target_elem_init(elem: *mut edgefirst_msgs_target_elem_t);
    fn edgefirst_msgs_planner_status_builder_set_target(
        b: *mut edgefirst_msgs_planner_status_builder_t,
        target: *const edgefirst_msgs_target_elem_t,
    ) -> i32;

    // ControllerStatus
    fn edgefirst_msgs_controller_status_builder_new(
    ) -> *mut edgefirst_msgs_controller_status_builder_t;
    fn edgefirst_msgs_controller_status_builder_free(
        b: *mut edgefirst_msgs_controller_status_builder_t,
    );
    fn edgefirst_msgs_controller_status_builder_set_stamp(
        b: *mut edgefirst_msgs_controller_status_builder_t,
        sec: i32,
        nanosec: u32,
    );
    fn edgefirst_msgs_controller_status_builder_set_frame_id(
        b: *mut edgefirst_msgs_controller_status_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_controller_status_builder_set_reset_stamp(
        b: *mut edgefirst_msgs_controller_status_builder_t,
        sec: i32,
        nanosec: u32,
    );
    fn edgefirst_msgs_controller_status_builder_set_stops(
        b: *mut edgefirst_msgs_controller_status_builder_t,
        v: u32,
    );
    fn edgefirst_msgs_controller_status_builder_set_slowdowns(
        b: *mut edgefirst_msgs_controller_status_builder_t,
        v: u32,
    );
    fn edgefirst_msgs_controller_status_builder_set_waits(
        b: *mut edgefirst_msgs_controller_status_builder_t,
        v: u32,
    );
    fn edgefirst_msgs_controller_status_builder_set_blocks(
        b: *mut edgefirst_msgs_controller_status_builder_t,
        v: u32,
    );
    fn edgefirst_msgs_controller_status_builder_set_mode(
        b: *mut edgefirst_msgs_controller_status_builder_t,
        v: u8,
    );
    fn edgefirst_msgs_controller_status_builder_set_state(
        b: *mut edgefirst_msgs_controller_status_builder_t,
        v: u8,
    );
    fn edgefirst_msgs_controller_status_builder_set_owner(
        b: *mut edgefirst_msgs_controller_status_builder_t,
        v: u8,
    );
    fn edgefirst_msgs_controller_status_builder_set_robot_mode(
        b: *mut edgefirst_msgs_controller_status_builder_t,
        v: u8,
    );
    fn edgefirst_msgs_controller_status_builder_set_verdict(
        b: *mut edgefirst_msgs_controller_status_builder_t,
        v: u8,
    );
    fn edgefirst_msgs_controller_status_builder_set_speed_cap_term(
        b: *mut edgefirst_msgs_controller_status_builder_t,
        v: u8,
    );
    fn edgefirst_msgs_controller_status_builder_set_speed_cap(
        b: *mut edgefirst_msgs_controller_status_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_controller_status_builder_set_free_distance(
        b: *mut edgefirst_msgs_controller_status_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_controller_status_builder_set_cross_track_error(
        b: *mut edgefirst_msgs_controller_status_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_controller_status_builder_set_goal_distance(
        b: *mut edgefirst_msgs_controller_status_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_controller_status_builder_set_target_bearing(
        b: *mut edgefirst_msgs_controller_status_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_controller_status_builder_set_requested(
        b: *mut edgefirst_msgs_controller_status_builder_t,
        lx: f64,
        ly: f64,
        lz: f64,
        ax: f64,
        ay: f64,
        az: f64,
    );
    fn edgefirst_msgs_controller_status_builder_set_sent(
        b: *mut edgefirst_msgs_controller_status_builder_t,
        lx: f64,
        ly: f64,
        lz: f64,
        ax: f64,
        ay: f64,
        az: f64,
    );
    fn edgefirst_msgs_controller_status_builder_set_measured(
        b: *mut edgefirst_msgs_controller_status_builder_t,
        lx: f64,
        ly: f64,
        lz: f64,
        ax: f64,
        ay: f64,
        az: f64,
    );
    fn edgefirst_msgs_controller_status_builder_set_reason(
        b: *mut edgefirst_msgs_controller_status_builder_t,
        reason: *const edgefirst_msgs_reason_elem_t,
    ) -> i32;
    fn edgefirst_msgs_controller_status_builder_build(
        b: *mut edgefirst_msgs_controller_status_builder_t,
        out_bytes: *mut *mut u8,
        out_len: *mut usize,
    ) -> i32;
    fn edgefirst_msgs_controller_status_builder_encode_into(
        b: *mut edgefirst_msgs_controller_status_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // std_msgs::Bool and std_msgs::UInt8
    fn std_msgs_bool_encode(buf: *mut u8, cap: usize, written: *mut usize, data: bool) -> i32;
    fn std_msgs_bool_decode(data: *const u8, len: usize, value: *mut bool) -> i32;
    fn std_msgs_uint8_encode(buf: *mut u8, cap: usize, written: *mut usize, data: u8) -> i32;
    fn std_msgs_uint8_decode(data: *const u8, len: usize, value: *mut u8) -> i32;

    // FoxgloveCompressedVideo
    fn foxglove_msgs_compressed_video_builder_new() -> *mut foxglove_msgs_compressed_video_builder_t;
    fn foxglove_msgs_compressed_video_builder_free(
        b: *mut foxglove_msgs_compressed_video_builder_t,
    );
    fn foxglove_msgs_compressed_video_builder_set_stamp(
        b: *mut foxglove_msgs_compressed_video_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn foxglove_msgs_compressed_video_builder_set_frame_id(
        b: *mut foxglove_msgs_compressed_video_builder_t,
        s: *const c_char,
    ) -> i32;
    fn foxglove_msgs_compressed_video_builder_set_data(
        b: *mut foxglove_msgs_compressed_video_builder_t,
        data: *const u8,
        len: usize,
    ) -> i32;
    fn foxglove_msgs_compressed_video_builder_set_format(
        b: *mut foxglove_msgs_compressed_video_builder_t,
        s: *const c_char,
    ) -> i32;
    fn foxglove_msgs_compressed_video_builder_encode_into(
        b: *mut foxglove_msgs_compressed_video_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // FoxgloveCompressedImage
    fn foxglove_msgs_compressed_image_builder_new() -> *mut foxglove_msgs_compressed_image_builder_t;
    fn foxglove_msgs_compressed_image_builder_free(
        b: *mut foxglove_msgs_compressed_image_builder_t,
    );
    fn foxglove_msgs_compressed_image_builder_set_stamp(
        b: *mut foxglove_msgs_compressed_image_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn foxglove_msgs_compressed_image_builder_set_frame_id(
        b: *mut foxglove_msgs_compressed_image_builder_t,
        s: *const c_char,
    ) -> i32;
    fn foxglove_msgs_compressed_image_builder_set_data(
        b: *mut foxglove_msgs_compressed_image_builder_t,
        data: *const u8,
        len: usize,
    ) -> i32;
    fn foxglove_msgs_compressed_image_builder_set_format(
        b: *mut foxglove_msgs_compressed_image_builder_t,
        s: *const c_char,
    ) -> i32;
    fn foxglove_msgs_compressed_image_builder_encode_into(
        b: *mut foxglove_msgs_compressed_image_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // FoxgloveTextAnnotation
    fn foxglove_msgs_text_annotation_builder_new() -> *mut foxglove_msgs_text_annotation_builder_t;
    fn foxglove_msgs_text_annotation_builder_free(b: *mut foxglove_msgs_text_annotation_builder_t);
    fn foxglove_msgs_text_annotation_builder_set_timestamp(
        b: *mut foxglove_msgs_text_annotation_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn foxglove_msgs_text_annotation_builder_set_position(
        b: *mut foxglove_msgs_text_annotation_builder_t,
        x: f64,
        y: f64,
    );
    fn foxglove_msgs_text_annotation_builder_set_text(
        b: *mut foxglove_msgs_text_annotation_builder_t,
        s: *const c_char,
    ) -> i32;
    fn foxglove_msgs_text_annotation_builder_set_font_size(
        b: *mut foxglove_msgs_text_annotation_builder_t,
        v: f64,
    );
    fn foxglove_msgs_text_annotation_builder_set_text_color(
        b: *mut foxglove_msgs_text_annotation_builder_t,
        r: f64,
        g: f64,
        bc: f64,
        a: f64,
    );
    fn foxglove_msgs_text_annotation_builder_set_background_color(
        b: *mut foxglove_msgs_text_annotation_builder_t,
        r: f64,
        g: f64,
        bc: f64,
        a: f64,
    );
    fn foxglove_msgs_text_annotation_builder_encode_into(
        b: *mut foxglove_msgs_text_annotation_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // FoxglovePointAnnotation
    fn foxglove_msgs_point_annotation_builder_new() -> *mut foxglove_msgs_point_annotation_builder_t;
    fn foxglove_msgs_point_annotation_builder_free(
        b: *mut foxglove_msgs_point_annotation_builder_t,
    );
    fn foxglove_msgs_point_annotation_builder_set_timestamp(
        b: *mut foxglove_msgs_point_annotation_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn foxglove_msgs_point_annotation_builder_set_type(
        b: *mut foxglove_msgs_point_annotation_builder_t,
        v: u8,
    );
    fn foxglove_msgs_point_annotation_builder_set_points(
        b: *mut foxglove_msgs_point_annotation_builder_t,
        points: *const foxglove_msgs_point2_elem_t,
        count: usize,
    ) -> i32;
    fn foxglove_msgs_point_annotation_builder_set_outline_color(
        b: *mut foxglove_msgs_point_annotation_builder_t,
        r: f64,
        g: f64,
        bc: f64,
        a: f64,
    );
    fn foxglove_msgs_point_annotation_builder_set_outline_colors(
        b: *mut foxglove_msgs_point_annotation_builder_t,
        colors: *const foxglove_msgs_color_elem_t,
        count: usize,
    ) -> i32;
    fn foxglove_msgs_point_annotation_builder_set_fill_color(
        b: *mut foxglove_msgs_point_annotation_builder_t,
        r: f64,
        g: f64,
        bc: f64,
        a: f64,
    );
    fn foxglove_msgs_point_annotation_builder_set_thickness(
        b: *mut foxglove_msgs_point_annotation_builder_t,
        v: f64,
    );
    fn foxglove_msgs_point_annotation_builder_encode_into(
        b: *mut foxglove_msgs_point_annotation_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // FoxgloveImageAnnotation
    fn foxglove_msgs_image_annotation_builder_new() -> *mut foxglove_msgs_image_annotation_builder_t;
    fn foxglove_msgs_image_annotation_builder_free(
        b: *mut foxglove_msgs_image_annotation_builder_t,
    );
    fn foxglove_msgs_image_annotation_builder_set_circles(
        b: *mut foxglove_msgs_image_annotation_builder_t,
        circles: *const foxglove_msgs_circle_annotation_elem_t,
        count: usize,
    ) -> i32;
    fn foxglove_msgs_image_annotation_builder_set_points(
        b: *mut foxglove_msgs_image_annotation_builder_t,
        points: *const foxglove_msgs_point_annotation_elem_t,
        count: usize,
    ) -> i32;
    fn foxglove_msgs_image_annotation_builder_set_texts(
        b: *mut foxglove_msgs_image_annotation_builder_t,
        texts: *const foxglove_msgs_text_annotation_elem_t,
        count: usize,
    ) -> i32;
    fn foxglove_msgs_image_annotation_builder_encode_into(
        b: *mut foxglove_msgs_image_annotation_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;
}

#[test]
fn std_msgs_header_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = std_msgs_header_builder_new();
        assert!(!b.is_null(), "std_msgs_header_builder_new returned NULL");
        std_msgs_header_builder_set_stamp(b, 42, 7);
        let frame = CString::new("base_link").unwrap();
        assert_eq!(std_msgs_header_builder_set_frame_id(b, frame.as_ptr()), 0);

        let mut buf = [0u8; 256];
        let mut out_len: usize = 0;
        let rc = std_msgs_header_builder_encode_into(b, buf.as_mut_ptr(), buf.len(), &mut out_len);
        assert_eq!(rc, 0, "encode_into returned non-zero");
        assert!(out_len > 0);

        let via_rust = std_msgs::Header::builder()
            .stamp(Time::new(42, 7))
            .frame_id("base_link")
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        std_msgs_header_builder_free(b);
        // free should be NULL-safe
        std_msgs_header_builder_free(std::ptr::null_mut());
    }
}

#[test]
fn sensor_msgs_image_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = sensor_msgs_image_builder_new();
        assert!(!b.is_null());
        sensor_msgs_image_builder_set_stamp(b, 1234, 567);
        let frame = CString::new("camera").unwrap();
        assert_eq!(sensor_msgs_image_builder_set_frame_id(b, frame.as_ptr()), 0);
        sensor_msgs_image_builder_set_height(b, 4);
        sensor_msgs_image_builder_set_width(b, 3);
        let enc = CString::new("rgb8").unwrap();
        assert_eq!(sensor_msgs_image_builder_set_encoding(b, enc.as_ptr()), 0);
        sensor_msgs_image_builder_set_is_bigendian(b, 0);
        sensor_msgs_image_builder_set_step(b, 9);
        let pixels: Vec<u8> = (0..36u8).collect();
        sensor_msgs_image_builder_set_data(b, pixels.as_ptr(), pixels.len());

        let mut buf = [0u8; 1024];
        let mut out_len: usize = 0;
        let rc =
            sensor_msgs_image_builder_encode_into(b, buf.as_mut_ptr(), buf.len(), &mut out_len);
        assert_eq!(rc, 0);

        let via_rust = sensor_msgs::Image::builder()
            .stamp(Time::new(1234, 567))
            .frame_id("camera")
            .height(4)
            .width(3)
            .encoding("rgb8")
            .is_bigendian(0)
            .step(9)
            .data(&pixels)
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        // Re-emit with empty data via NULL pointer + 0 len — the FFI must
        // treat it as an empty slice, matching `.data(&[])`.
        sensor_msgs_image_builder_set_data(b, std::ptr::null(), 0);
        let mut buf2 = [0u8; 256];
        let mut out_len2: usize = 0;
        let rc2 =
            sensor_msgs_image_builder_encode_into(b, buf2.as_mut_ptr(), buf2.len(), &mut out_len2);
        assert_eq!(rc2, 0);
        let via_rust_empty = sensor_msgs::Image::builder()
            .stamp(Time::new(1234, 567))
            .frame_id("camera")
            .height(4)
            .width(3)
            .encoding("rgb8")
            .is_bigendian(0)
            .step(9)
            .data(&[])
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf2[..out_len2], via_rust_empty.as_cdr());

        sensor_msgs_image_builder_free(b);
    }
}

#[test]
fn sensor_msgs_fluid_pressure_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = sensor_msgs_fluid_pressure_builder_new();
        assert!(!b.is_null());
        sensor_msgs_fluid_pressure_builder_set_stamp(b, 11, 22);
        let frame = CString::new("baro_link").unwrap();
        assert_eq!(
            sensor_msgs_fluid_pressure_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        sensor_msgs_fluid_pressure_builder_set_fluid_pressure(b, 101_325.5);
        sensor_msgs_fluid_pressure_builder_set_variance(b, 0.25);

        let mut buf = [0u8; 128];
        let mut out_len: usize = 0;
        let rc = sensor_msgs_fluid_pressure_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        );
        assert_eq!(rc, 0);

        let via_rust = sensor_msgs::FluidPressure::builder()
            .stamp(Time::new(11, 22))
            .frame_id("baro_link")
            .fluid_pressure(101_325.5)
            .variance(0.25)
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        sensor_msgs_fluid_pressure_builder_free(b);
    }
}

#[test]
fn sensor_msgs_temperature_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = sensor_msgs_temperature_builder_new();
        assert!(!b.is_null());
        sensor_msgs_temperature_builder_set_stamp(b, 99, 100);
        let frame = CString::new("thermo_link").unwrap();
        assert_eq!(
            sensor_msgs_temperature_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        sensor_msgs_temperature_builder_set_temperature(b, 23.5);
        sensor_msgs_temperature_builder_set_variance(b, 0.01);

        let mut buf = [0u8; 128];
        let mut out_len: usize = 0;
        let rc = sensor_msgs_temperature_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        );
        assert_eq!(rc, 0);

        let via_rust = sensor_msgs::Temperature::builder()
            .stamp(Time::new(99, 100))
            .frame_id("thermo_link")
            .temperature(23.5)
            .variance(0.01)
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        sensor_msgs_temperature_builder_free(b);
    }
}

#[test]
fn sensor_msgs_compressed_image_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = sensor_msgs_compressed_image_builder_new();
        assert!(!b.is_null());
        sensor_msgs_compressed_image_builder_set_stamp(b, 7, 8);
        let frame = CString::new("cam_color").unwrap();
        assert_eq!(
            sensor_msgs_compressed_image_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        let fmt = CString::new("jpeg").unwrap();
        assert_eq!(
            sensor_msgs_compressed_image_builder_set_format(b, fmt.as_ptr()),
            0
        );
        let jpeg: Vec<u8> = (0..64u8).collect();
        sensor_msgs_compressed_image_builder_set_data(b, jpeg.as_ptr(), jpeg.len());

        let mut buf = [0u8; 1024];
        let mut out_len: usize = 0;
        let rc = sensor_msgs_compressed_image_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        );
        assert_eq!(rc, 0);

        let via_rust = sensor_msgs::CompressedImage::builder()
            .stamp(Time::new(7, 8))
            .frame_id("cam_color")
            .format("jpeg")
            .data(&jpeg)
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        sensor_msgs_compressed_image_builder_free(b);
    }
}

#[test]
fn sensor_msgs_imu_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = sensor_msgs_imu_builder_new();
        assert!(!b.is_null());
        sensor_msgs_imu_builder_set_stamp(b, 100, 200);
        let frame = CString::new("imu_link").unwrap();
        assert_eq!(sensor_msgs_imu_builder_set_frame_id(b, frame.as_ptr()), 0);
        sensor_msgs_imu_builder_set_orientation(b, 0.1, 0.2, 0.3, 0.9);
        let ori_cov: [f64; 9] = [1e-3, 0.0, 0.0, 0.0, 1e-3, 0.0, 0.0, 0.0, 2e-3];
        sensor_msgs_imu_builder_set_orientation_covariance(b, ori_cov.as_ptr());
        sensor_msgs_imu_builder_set_angular_velocity(b, 0.01, -0.02, 0.03);
        let av_cov: [f64; 9] = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0];
        sensor_msgs_imu_builder_set_angular_velocity_covariance(b, av_cov.as_ptr());
        sensor_msgs_imu_builder_set_linear_acceleration(b, 0.0, 0.0, 9.81);
        let la_cov: [f64; 9] = [0.1, 0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.2];
        sensor_msgs_imu_builder_set_linear_acceleration_covariance(b, la_cov.as_ptr());

        let mut buf = [0u8; 512];
        let mut out_len: usize = 0;
        let rc = sensor_msgs_imu_builder_encode_into(b, buf.as_mut_ptr(), buf.len(), &mut out_len);
        assert_eq!(rc, 0);

        let via_rust = sensor_msgs::Imu::builder()
            .stamp(Time::new(100, 200))
            .frame_id("imu_link")
            .orientation(Quaternion {
                x: 0.1,
                y: 0.2,
                z: 0.3,
                w: 0.9,
            })
            .orientation_covariance(ori_cov)
            .angular_velocity(Vector3 {
                x: 0.01,
                y: -0.02,
                z: 0.03,
            })
            .angular_velocity_covariance(av_cov)
            .linear_acceleration(Vector3 {
                x: 0.0,
                y: 0.0,
                z: 9.81,
            })
            .linear_acceleration_covariance(la_cov)
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        sensor_msgs_imu_builder_free(b);
    }
}

#[test]
fn sensor_msgs_nav_sat_fix_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = sensor_msgs_nav_sat_fix_builder_new();
        assert!(!b.is_null());
        sensor_msgs_nav_sat_fix_builder_set_stamp(b, 10, 20);
        let frame = CString::new("gps").unwrap();
        assert_eq!(
            sensor_msgs_nav_sat_fix_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        // STATUS_FIX = 0, SERVICE_GPS = 1
        sensor_msgs_nav_sat_fix_builder_set_status(b, 0, 1);
        sensor_msgs_nav_sat_fix_builder_set_latitude(b, 45.4215);
        sensor_msgs_nav_sat_fix_builder_set_longitude(b, -75.6972);
        sensor_msgs_nav_sat_fix_builder_set_altitude(b, 70.0);
        let pos_cov: [f64; 9] = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 4.0];
        sensor_msgs_nav_sat_fix_builder_set_position_covariance(b, pos_cov.as_ptr());
        // COVARIANCE_TYPE_DIAGONAL_KNOWN = 2
        sensor_msgs_nav_sat_fix_builder_set_position_covariance_type(b, 2);

        let mut buf = [0u8; 512];
        let mut out_len: usize = 0;
        let rc = sensor_msgs_nav_sat_fix_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        );
        assert_eq!(rc, 0);

        let via_rust = sensor_msgs::NavSatFix::builder()
            .stamp(Time::new(10, 20))
            .frame_id("gps")
            .status(NavSatStatus {
                status: 0,
                service: 1,
            })
            .latitude(45.4215)
            .longitude(-75.6972)
            .altitude(70.0)
            .position_covariance(pos_cov)
            .position_covariance_type(2)
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        sensor_msgs_nav_sat_fix_builder_free(b);
    }
}

#[test]
fn sensor_msgs_point_field_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = sensor_msgs_point_field_builder_new();
        assert!(!b.is_null());
        let name = CString::new("intensity").unwrap();
        assert_eq!(
            sensor_msgs_point_field_builder_set_name(b, name.as_ptr()),
            0
        );
        sensor_msgs_point_field_builder_set_offset(b, 12);
        sensor_msgs_point_field_builder_set_datatype(b, point_field::FLOAT32);
        sensor_msgs_point_field_builder_set_count(b, 1);

        let mut buf = [0u8; 128];
        let mut out_len: usize = 0;
        let rc = sensor_msgs_point_field_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        );
        assert_eq!(rc, 0);

        let via_rust = sensor_msgs::PointField::builder()
            .name("intensity")
            .offset(12)
            .datatype(point_field::FLOAT32)
            .count(1)
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        sensor_msgs_point_field_builder_free(b);
    }
}

#[test]
fn sensor_msgs_point_cloud2_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = sensor_msgs_point_cloud2_builder_new();
        assert!(!b.is_null());
        sensor_msgs_point_cloud2_builder_set_stamp(b, 500, 0);
        let frame = CString::new("lidar").unwrap();
        assert_eq!(
            sensor_msgs_point_cloud2_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        sensor_msgs_point_cloud2_builder_set_height(b, 1);
        sensor_msgs_point_cloud2_builder_set_width(b, 2);

        // Construct 3 field descriptors: x (f32@0), y (f32@4), z (f32@8).
        let n_x = CString::new("x").unwrap();
        let n_y = CString::new("y").unwrap();
        let n_z = CString::new("z").unwrap();
        let descs = [
            sensor_msgs_point_field_elem_t {
                name: n_x.as_ptr(),
                offset: 0,
                datatype: point_field::FLOAT32,
                count: 1,
            },
            sensor_msgs_point_field_elem_t {
                name: n_y.as_ptr(),
                offset: 4,
                datatype: point_field::FLOAT32,
                count: 1,
            },
            sensor_msgs_point_field_elem_t {
                name: n_z.as_ptr(),
                offset: 8,
                datatype: point_field::FLOAT32,
                count: 1,
            },
        ];
        sensor_msgs_point_cloud2_builder_set_fields(b, descs.as_ptr(), descs.len());

        sensor_msgs_point_cloud2_builder_set_is_bigendian(b, false);
        sensor_msgs_point_cloud2_builder_set_point_step(b, 12);
        sensor_msgs_point_cloud2_builder_set_row_step(b, 24);
        let cloud: Vec<u8> = (0..24u8).collect();
        sensor_msgs_point_cloud2_builder_set_data(b, cloud.as_ptr(), cloud.len());
        sensor_msgs_point_cloud2_builder_set_is_dense(b, true);

        let mut buf = [0u8; 1024];
        let mut out_len: usize = 0;
        let rc = sensor_msgs_point_cloud2_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        );
        assert_eq!(rc, 0);

        let fields_rust = [
            PointFieldView {
                name: "x",
                offset: 0,
                datatype: point_field::FLOAT32,
                count: 1,
            },
            PointFieldView {
                name: "y",
                offset: 4,
                datatype: point_field::FLOAT32,
                count: 1,
            },
            PointFieldView {
                name: "z",
                offset: 8,
                datatype: point_field::FLOAT32,
                count: 1,
            },
        ];
        let via_rust = sensor_msgs::PointCloud2::builder()
            .stamp(Time::new(500, 0))
            .frame_id("lidar")
            .height(1)
            .width(2)
            .fields(&fields_rust)
            .is_bigendian(false)
            .point_step(12)
            .row_step(24)
            .data(&cloud)
            .is_dense(true)
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        sensor_msgs_point_cloud2_builder_free(b);
    }
}

#[test]
fn sensor_msgs_camera_info_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = sensor_msgs_camera_info_builder_new();
        assert!(!b.is_null());
        sensor_msgs_camera_info_builder_set_stamp(b, 1, 2);
        let frame = CString::new("cam_info").unwrap();
        assert_eq!(
            sensor_msgs_camera_info_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        sensor_msgs_camera_info_builder_set_height(b, 480);
        sensor_msgs_camera_info_builder_set_width(b, 640);
        let model = CString::new("plumb_bob").unwrap();
        assert_eq!(
            sensor_msgs_camera_info_builder_set_distortion_model(b, model.as_ptr()),
            0
        );
        let d: [f64; 5] = [-0.32, 0.09, 0.001, -0.0005, 0.0];
        sensor_msgs_camera_info_builder_set_d(b, d.as_ptr(), d.len());
        let k: [f64; 9] = [525.0, 0.0, 319.5, 0.0, 525.0, 239.5, 0.0, 0.0, 1.0];
        sensor_msgs_camera_info_builder_set_k(b, k.as_ptr());
        let r: [f64; 9] = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
        sensor_msgs_camera_info_builder_set_r(b, r.as_ptr());
        let p: [f64; 12] = [
            525.0, 0.0, 319.5, 0.0, 0.0, 525.0, 239.5, 0.0, 0.0, 0.0, 1.0, 0.0,
        ];
        sensor_msgs_camera_info_builder_set_p(b, p.as_ptr());
        sensor_msgs_camera_info_builder_set_binning_x(b, 1);
        sensor_msgs_camera_info_builder_set_binning_y(b, 1);
        sensor_msgs_camera_info_builder_set_roi(b, 10, 20, 100, 200, 1);

        let mut buf = [0u8; 1024];
        let mut out_len: usize = 0;
        let rc = sensor_msgs_camera_info_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        );
        assert_eq!(rc, 0);

        let via_rust = sensor_msgs::CameraInfo::builder()
            .stamp(Time::new(1, 2))
            .frame_id("cam_info")
            .height(480)
            .width(640)
            .distortion_model("plumb_bob")
            .d(&d)
            .k(k)
            .r(r)
            .p(p)
            .binning_x(1)
            .binning_y(1)
            .roi(RegionOfInterest {
                x_offset: 10,
                y_offset: 20,
                height: 100,
                width: 200,
                do_rectify: true,
            })
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        sensor_msgs_camera_info_builder_free(b);
    }
}

#[test]
fn sensor_msgs_magnetic_field_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = sensor_msgs_magnetic_field_builder_new();
        assert!(!b.is_null());
        sensor_msgs_magnetic_field_builder_set_stamp(b, 44, 55);
        let frame = CString::new("mag_link").unwrap();
        assert_eq!(
            sensor_msgs_magnetic_field_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        sensor_msgs_magnetic_field_builder_set_magnetic_field(b, 1e-5, 2e-5, -4e-5);
        let cov: [f64; 9] = [1e-9, 0.0, 0.0, 0.0, 1e-9, 0.0, 0.0, 0.0, 2e-9];
        sensor_msgs_magnetic_field_builder_set_magnetic_field_covariance(b, cov.as_ptr());

        let mut buf = [0u8; 256];
        let mut out_len: usize = 0;
        let rc = sensor_msgs_magnetic_field_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        );
        assert_eq!(rc, 0);

        let via_rust = sensor_msgs::MagneticField::builder()
            .stamp(Time::new(44, 55))
            .frame_id("mag_link")
            .magnetic_field(Vector3 {
                x: 1e-5,
                y: 2e-5,
                z: -4e-5,
            })
            .magnetic_field_covariance(cov)
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        sensor_msgs_magnetic_field_builder_free(b);
    }
}

#[test]
fn sensor_msgs_battery_state_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = sensor_msgs_battery_state_builder_new();
        assert!(!b.is_null());
        sensor_msgs_battery_state_builder_set_stamp(b, 1000, 250);
        let frame = CString::new("battery").unwrap();
        assert_eq!(
            sensor_msgs_battery_state_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        sensor_msgs_battery_state_builder_set_voltage(b, 12.5);
        sensor_msgs_battery_state_builder_set_temperature(b, 30.0);
        sensor_msgs_battery_state_builder_set_current(b, -1.2);
        sensor_msgs_battery_state_builder_set_charge(b, 2.1);
        sensor_msgs_battery_state_builder_set_capacity(b, 2.5);
        sensor_msgs_battery_state_builder_set_design_capacity(b, 3.0);
        sensor_msgs_battery_state_builder_set_percentage(b, 0.84);
        sensor_msgs_battery_state_builder_set_power_supply_status(b, 2); // DISCHARGING
        sensor_msgs_battery_state_builder_set_power_supply_health(b, 1); // GOOD
        sensor_msgs_battery_state_builder_set_power_supply_technology(b, 2); // LION
        sensor_msgs_battery_state_builder_set_present(b, true);
        let cv: [f32; 3] = [4.1, 4.15, 4.08];
        sensor_msgs_battery_state_builder_set_cell_voltage(b, cv.as_ptr(), cv.len());
        let ct: [f32; 3] = [29.5, 30.2, 30.0];
        sensor_msgs_battery_state_builder_set_cell_temperature(b, ct.as_ptr(), ct.len());
        let location = CString::new("slot_A").unwrap();
        assert_eq!(
            sensor_msgs_battery_state_builder_set_location(b, location.as_ptr()),
            0
        );
        let serial = CString::new("SN-42").unwrap();
        assert_eq!(
            sensor_msgs_battery_state_builder_set_serial_number(b, serial.as_ptr()),
            0
        );

        let mut buf = [0u8; 1024];
        let mut out_len: usize = 0;
        let rc = sensor_msgs_battery_state_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        );
        assert_eq!(rc, 0);

        let via_rust = sensor_msgs::BatteryState::builder()
            .stamp(Time::new(1000, 250))
            .frame_id("battery")
            .voltage(12.5)
            .temperature(30.0)
            .current(-1.2)
            .charge(2.1)
            .capacity(2.5)
            .design_capacity(3.0)
            .percentage(0.84)
            .power_supply_status(2)
            .power_supply_health(1)
            .power_supply_technology(2)
            .present(true)
            .cell_voltage(&cv)
            .cell_temperature(&ct)
            .location("slot_A")
            .serial_number("SN-42")
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        sensor_msgs_battery_state_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_mask_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = edgefirst_msgs_mask_builder_new();
        assert!(!b.is_null());
        edgefirst_msgs_mask_builder_set_height(b, 8);
        edgefirst_msgs_mask_builder_set_width(b, 4);
        edgefirst_msgs_mask_builder_set_length(b, 1);
        let enc = CString::new("rle").unwrap();
        assert_eq!(edgefirst_msgs_mask_builder_set_encoding(b, enc.as_ptr()), 0);
        let data: Vec<u8> = (0..32u8).collect();
        edgefirst_msgs_mask_builder_set_mask(b, data.as_ptr(), data.len());
        edgefirst_msgs_mask_builder_set_boxed(b, true);

        let mut buf = [0u8; 256];
        let mut out_len: usize = 0;
        let rc =
            edgefirst_msgs_mask_builder_encode_into(b, buf.as_mut_ptr(), buf.len(), &mut out_len);
        assert_eq!(rc, 0);

        let via_rust = edgefirst_msgs::Mask::builder()
            .height(8)
            .width(4)
            .length(1)
            .encoding("rle")
            .mask(&data)
            .boxed(true)
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        edgefirst_msgs_mask_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_local_time_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = edgefirst_msgs_local_time_builder_new();
        assert!(!b.is_null());
        edgefirst_msgs_local_time_builder_set_stamp(b, 1_700_000_000, 123);
        let frame = CString::new("clock").unwrap();
        assert_eq!(
            edgefirst_msgs_local_time_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        edgefirst_msgs_local_time_builder_set_date(b, 2025, 12, 31);
        edgefirst_msgs_local_time_builder_set_time(b, 86399, 999_000_000);
        edgefirst_msgs_local_time_builder_set_timezone(b, -300);

        let mut buf = [0u8; 256];
        let mut out_len: usize = 0;
        let rc = edgefirst_msgs_local_time_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        );
        assert_eq!(rc, 0);

        let via_rust = edgefirst_msgs::LocalTime::builder()
            .stamp(Time::new(1_700_000_000, 123))
            .frame_id("clock")
            .date(Date {
                year: 2025,
                month: 12,
                day: 31,
            })
            .time(Time::new(86399, 999_000_000))
            .timezone(-300)
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        edgefirst_msgs_local_time_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_radar_cube_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = edgefirst_msgs_radar_cube_builder_new();
        assert!(!b.is_null());
        edgefirst_msgs_radar_cube_builder_set_stamp(b, 10, 20);
        let frame = CString::new("radar").unwrap();
        assert_eq!(
            edgefirst_msgs_radar_cube_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        edgefirst_msgs_radar_cube_builder_set_timestamp(b, 0xdead_beef_cafe_u64);
        let layout: [u8; 3] = [1, 2, 3];
        edgefirst_msgs_radar_cube_builder_set_layout(b, layout.as_ptr(), layout.len());
        let shape: [u16; 3] = [4, 5, 6];
        edgefirst_msgs_radar_cube_builder_set_shape(b, shape.as_ptr(), shape.len());
        let scales: [f32; 2] = [0.5, 1.5];
        edgefirst_msgs_radar_cube_builder_set_scales(b, scales.as_ptr(), scales.len());
        let cube: [i16; 4] = [-1, 2, -3, 4];
        edgefirst_msgs_radar_cube_builder_set_cube(b, cube.as_ptr(), cube.len());
        edgefirst_msgs_radar_cube_builder_set_is_complex(b, true);

        let mut buf = [0u8; 512];
        let mut out_len: usize = 0;
        let rc = edgefirst_msgs_radar_cube_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        );
        assert_eq!(rc, 0);

        let via_rust = edgefirst_msgs::RadarCube::builder()
            .stamp(Time::new(10, 20))
            .frame_id("radar")
            .timestamp(0xdead_beef_cafe_u64)
            .layout(&layout)
            .shape(&shape)
            .scales(&scales)
            .cube(&cube)
            .is_complex(true)
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        edgefirst_msgs_radar_cube_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_radar_info_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = edgefirst_msgs_radar_info_builder_new();
        assert!(!b.is_null());
        edgefirst_msgs_radar_info_builder_set_stamp(b, 7, 8);
        let frame = CString::new("radar").unwrap();
        assert_eq!(
            edgefirst_msgs_radar_info_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        let cf = CString::new("79GHz").unwrap();
        assert_eq!(
            edgefirst_msgs_radar_info_builder_set_center_frequency(b, cf.as_ptr()),
            0
        );
        let fs = CString::new("UWB").unwrap();
        assert_eq!(
            edgefirst_msgs_radar_info_builder_set_frequency_sweep(b, fs.as_ptr()),
            0
        );
        let rt = CString::new("short").unwrap();
        assert_eq!(
            edgefirst_msgs_radar_info_builder_set_range_toggle(b, rt.as_ptr()),
            0
        );
        let ds = CString::new("high").unwrap();
        assert_eq!(
            edgefirst_msgs_radar_info_builder_set_detection_sensitivity(b, ds.as_ptr()),
            0
        );
        edgefirst_msgs_radar_info_builder_set_cube(b, true);

        let mut buf = [0u8; 256];
        let mut out_len: usize = 0;
        let rc = edgefirst_msgs_radar_info_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        );
        assert_eq!(rc, 0);

        let via_rust = edgefirst_msgs::RadarInfo::builder()
            .stamp(Time::new(7, 8))
            .frame_id("radar")
            .center_frequency("79GHz")
            .frequency_sweep("UWB")
            .range_toggle("short")
            .detection_sensitivity("high")
            .cube(true)
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        edgefirst_msgs_radar_info_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_track_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = edgefirst_msgs_track_builder_new();
        assert!(!b.is_null());
        let id = CString::new("track-42").unwrap();
        assert_eq!(edgefirst_msgs_track_builder_set_id(b, id.as_ptr()), 0);
        edgefirst_msgs_track_builder_set_lifetime(b, 7);
        edgefirst_msgs_track_builder_set_created(b, 1234, 5678);

        let mut buf = [0u8; 128];
        let mut out_len: usize = 0;
        let rc =
            edgefirst_msgs_track_builder_encode_into(b, buf.as_mut_ptr(), buf.len(), &mut out_len);
        assert_eq!(rc, 0);

        let via_rust = edgefirst_msgs::Track::builder()
            .id("track-42")
            .lifetime(7)
            .created(Time::new(1234, 5678))
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        edgefirst_msgs_track_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_detect_box_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = edgefirst_msgs_detect_box_builder_new();
        assert!(!b.is_null());
        edgefirst_msgs_detect_box_builder_set_center_x(b, 0.5);
        edgefirst_msgs_detect_box_builder_set_center_y(b, 0.25);
        edgefirst_msgs_detect_box_builder_set_width(b, 0.3);
        edgefirst_msgs_detect_box_builder_set_height(b, 0.4);
        let lab = CString::new("car").unwrap();
        assert_eq!(
            edgefirst_msgs_detect_box_builder_set_label(b, lab.as_ptr()),
            0
        );
        edgefirst_msgs_detect_box_builder_set_score(b, 0.9);
        edgefirst_msgs_detect_box_builder_set_distance(b, 12.0);
        edgefirst_msgs_detect_box_builder_set_speed(b, 3.5);
        let tid = CString::new("t-7").unwrap();
        assert_eq!(
            edgefirst_msgs_detect_box_builder_set_track_id(b, tid.as_ptr()),
            0
        );
        edgefirst_msgs_detect_box_builder_set_track_lifetime(b, 5);
        edgefirst_msgs_detect_box_builder_set_track_created(b, 100, 200);

        let mut buf = [0u8; 256];
        let mut out_len: usize = 0;
        let rc = edgefirst_msgs_detect_box_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        );
        assert_eq!(rc, 0);

        let via_rust = edgefirst_msgs::DetectBox::builder()
            .center_x(0.5)
            .center_y(0.25)
            .width(0.3)
            .height(0.4)
            .label("car")
            .score(0.9)
            .distance(12.0)
            .speed(3.5)
            .track_id("t-7")
            .track_lifetime(5)
            .track_created(Time::new(100, 200))
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        edgefirst_msgs_detect_box_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_detect_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = edgefirst_msgs_detect_builder_new();
        assert!(!b.is_null());
        edgefirst_msgs_detect_builder_set_stamp(b, 1, 2);
        let frame = CString::new("camera").unwrap();
        assert_eq!(
            edgefirst_msgs_detect_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        edgefirst_msgs_detect_builder_set_input_timestamp(b, 3, 4);
        edgefirst_msgs_detect_builder_set_model_time(b, 5, 6);
        edgefirst_msgs_detect_builder_set_output_time(b, 7, 8);

        let lab0 = CString::new("person").unwrap();
        let tid0 = CString::new("t-1").unwrap();
        let lab1 = CString::new("bike").unwrap();
        let tid1 = CString::new("t-2").unwrap();
        let boxes = [
            edgefirst_msgs_detect_box_elem_t {
                center_x: 0.1,
                center_y: 0.2,
                width: 0.3,
                height: 0.4,
                label: lab0.as_ptr(),
                score: 0.95,
                distance: 2.0,
                speed: 1.0,
                track_id: tid0.as_ptr(),
                track_lifetime: 10,
                track_created_sec: 11,
                track_created_nanosec: 12,
            },
            edgefirst_msgs_detect_box_elem_t {
                center_x: 0.5,
                center_y: 0.6,
                width: 0.7,
                height: 0.8,
                label: lab1.as_ptr(),
                score: 0.4,
                distance: 7.0,
                speed: 0.5,
                track_id: tid1.as_ptr(),
                track_lifetime: 20,
                track_created_sec: 13,
                track_created_nanosec: 14,
            },
        ];
        edgefirst_msgs_detect_builder_set_boxes(b, boxes.as_ptr(), boxes.len());

        let mut buf = [0u8; 1024];
        let mut out_len: usize = 0;
        let rc =
            edgefirst_msgs_detect_builder_encode_into(b, buf.as_mut_ptr(), buf.len(), &mut out_len);
        assert_eq!(rc, 0);

        let rust_boxes = [
            DetectBoxView {
                center_x: 0.1,
                center_y: 0.2,
                width: 0.3,
                height: 0.4,
                label: "person",
                score: 0.95,
                distance: 2.0,
                speed: 1.0,
                track_id: "t-1",
                track_lifetime: 10,
                track_created: Time::new(11, 12),
            },
            DetectBoxView {
                center_x: 0.5,
                center_y: 0.6,
                width: 0.7,
                height: 0.8,
                label: "bike",
                score: 0.4,
                distance: 7.0,
                speed: 0.5,
                track_id: "t-2",
                track_lifetime: 20,
                track_created: Time::new(13, 14),
            },
        ];
        let via_rust = edgefirst_msgs::Detect::builder()
            .stamp(Time::new(1, 2))
            .frame_id("camera")
            .input_timestamp(Time::new(3, 4))
            .model_time(Time::new(5, 6))
            .output_time(Time::new(7, 8))
            .boxes(&rust_boxes)
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        edgefirst_msgs_detect_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_model_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = edgefirst_msgs_model_builder_new();
        assert!(!b.is_null());
        edgefirst_msgs_model_builder_set_stamp(b, 1, 2);
        let frame = CString::new("model").unwrap();
        assert_eq!(
            edgefirst_msgs_model_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        edgefirst_msgs_model_builder_set_input_time(b, 0, 1_000_000);
        edgefirst_msgs_model_builder_set_model_time(b, 0, 2_000_000);
        edgefirst_msgs_model_builder_set_output_time(b, 0, 3_000_000);
        edgefirst_msgs_model_builder_set_decode_time(b, 0, 4_000_000);

        let lab = CString::new("car").unwrap();
        let tid = CString::new("t-1").unwrap();
        let boxes = [edgefirst_msgs_detect_box_elem_t {
            center_x: 0.5,
            center_y: 0.5,
            width: 0.2,
            height: 0.2,
            label: lab.as_ptr(),
            score: 0.8,
            distance: 5.0,
            speed: 1.0,
            track_id: tid.as_ptr(),
            track_lifetime: 3,
            track_created_sec: 10,
            track_created_nanosec: 20,
        }];
        edgefirst_msgs_model_builder_set_boxes(b, boxes.as_ptr(), boxes.len());

        let enc0 = CString::new("raw").unwrap();
        let mask0: Vec<u8> = vec![1, 0, 1, 0];
        let masks = [edgefirst_msgs_mask_elem_t {
            height: 2,
            width: 2,
            length: 1,
            encoding: enc0.as_ptr(),
            mask: mask0.as_ptr(),
            mask_len: mask0.len(),
            boxed: false,
        }];
        edgefirst_msgs_model_builder_set_masks(b, masks.as_ptr(), masks.len());

        let mut buf = [0u8; 1024];
        let mut out_len: usize = 0;
        let rc =
            edgefirst_msgs_model_builder_encode_into(b, buf.as_mut_ptr(), buf.len(), &mut out_len);
        assert_eq!(rc, 0);

        let rust_boxes = [DetectBoxView {
            center_x: 0.5,
            center_y: 0.5,
            width: 0.2,
            height: 0.2,
            label: "car",
            score: 0.8,
            distance: 5.0,
            speed: 1.0,
            track_id: "t-1",
            track_lifetime: 3,
            track_created: Time::new(10, 20),
        }];
        let rust_masks = [MaskView {
            height: 2,
            width: 2,
            length: 1,
            encoding: "raw",
            mask: &mask0,
            boxed: false,
        }];
        let via_rust = edgefirst_msgs::Model::builder()
            .stamp(Time::new(1, 2))
            .frame_id("model")
            .input_time(Duration {
                sec: 0,
                nanosec: 1_000_000,
            })
            .model_time(Duration {
                sec: 0,
                nanosec: 2_000_000,
            })
            .output_time(Duration {
                sec: 0,
                nanosec: 3_000_000,
            })
            .decode_time(Duration {
                sec: 0,
                nanosec: 4_000_000,
            })
            .boxes(&rust_boxes)
            .masks(&rust_masks)
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        edgefirst_msgs_model_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_model_info_builder_encode_into_matches_rust_builder() {
    model_info_encode_into_matches_rust_builder(false);
}

#[test]
fn edgefirst_msgs_model_info_builder_legacy_type_matches_rust_dtype() {
    model_info_encode_into_matches_rust_builder(true);
}

/// Encode the same ModelInfo through the C builder (with the dtype setters,
/// or with the deprecated legacy-type setters when `legacy`) and through the
/// Rust builder with HAL dtype codes; the bytes must match.
fn model_info_encode_into_matches_rust_builder(legacy: bool) {
    use edgefirst_msgs::model_info;
    unsafe {
        let b = edgefirst_msgs_model_info_builder_new();
        assert!(!b.is_null());
        edgefirst_msgs_model_info_builder_set_stamp(b, 10, 20);
        let frame = CString::new("model").unwrap();
        assert_eq!(
            edgefirst_msgs_model_info_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        let ishape: [u32; 4] = [1, 3, 224, 224];
        edgefirst_msgs_model_info_builder_set_input_shape(b, ishape.as_ptr(), ishape.len());
        if legacy {
            #[allow(deprecated)]
            edgefirst_msgs_model_info_builder_set_input_type(b, model_info::FLOAT32);
        } else {
            edgefirst_msgs_model_info_builder_set_input_dtype(b, model_info::DTYPE_F32);
        }
        let oshape: [u32; 2] = [1, 1000];
        edgefirst_msgs_model_info_builder_set_output_shape(b, oshape.as_ptr(), oshape.len());
        if legacy {
            #[allow(deprecated)]
            edgefirst_msgs_model_info_builder_set_output_type(b, model_info::FLOAT32);
        } else {
            edgefirst_msgs_model_info_builder_set_output_dtype(b, model_info::DTYPE_F32);
        }

        let l0 = CString::new("car").unwrap();
        let l1 = CString::new("bike").unwrap();
        let l2 = CString::new("person").unwrap();
        let label_ptrs: [*const c_char; 3] = [l0.as_ptr(), l1.as_ptr(), l2.as_ptr()];
        assert_eq!(
            edgefirst_msgs_model_info_builder_set_labels(b, label_ptrs.as_ptr(), label_ptrs.len()),
            0
        );
        let mt = CString::new("classifier").unwrap();
        assert_eq!(
            edgefirst_msgs_model_info_builder_set_model_type(b, mt.as_ptr()),
            0
        );
        let mf = CString::new("tflite").unwrap();
        assert_eq!(
            edgefirst_msgs_model_info_builder_set_model_format(b, mf.as_ptr()),
            0
        );
        let mn = CString::new("resnet50").unwrap();
        assert_eq!(
            edgefirst_msgs_model_info_builder_set_model_name(b, mn.as_ptr()),
            0
        );

        let mut buf = [0u8; 512];
        let mut out_len: usize = 0;
        let rc = edgefirst_msgs_model_info_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        );
        assert_eq!(rc, 0);

        let labels: [&str; 3] = ["car", "bike", "person"];
        let via_rust = edgefirst_msgs::ModelInfo::builder()
            .stamp(Time::new(10, 20))
            .frame_id("model")
            .input_shape(&ishape)
            .input_dtype(model_info::DTYPE_F32)
            .output_shape(&oshape)
            .output_dtype(model_info::DTYPE_F32)
            .labels(&labels)
            .model_type("classifier")
            .model_format("tflite")
            .model_name("resnet50")
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        edgefirst_msgs_model_info_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_vibration_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = edgefirst_msgs_vibration_builder_new();
        assert!(!b.is_null());
        edgefirst_msgs_vibration_builder_set_stamp(b, 5, 6);
        let frame = CString::new("vib_link").unwrap();
        assert_eq!(
            edgefirst_msgs_vibration_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        edgefirst_msgs_vibration_builder_set_vibration(b, 0.1, -0.2, 0.3);
        edgefirst_msgs_vibration_builder_set_band_lower_hz(b, 10.0);
        edgefirst_msgs_vibration_builder_set_band_upper_hz(b, 1000.0);
        edgefirst_msgs_vibration_builder_set_measurement_type(b, 1); // RMS
        edgefirst_msgs_vibration_builder_set_unit(b, 2); // ACCEL_G
        let clipping: [u32; 3] = [7, 13, 42];
        edgefirst_msgs_vibration_builder_set_clipping(b, clipping.as_ptr(), clipping.len());

        let mut buf = [0u8; 256];
        let mut out_len: usize = 0;
        let rc = edgefirst_msgs_vibration_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        );
        assert_eq!(rc, 0);

        let via_rust = edgefirst_msgs::Vibration::builder()
            .stamp(Time::new(5, 6))
            .frame_id("vib_link")
            .vibration(Vector3 {
                x: 0.1,
                y: -0.2,
                z: 0.3,
            })
            .band_lower_hz(10.0)
            .band_upper_hz(1000.0)
            .measurement_type(1)
            .unit(2)
            .clipping(&clipping)
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        edgefirst_msgs_vibration_builder_free(b);
    }
}

// ── CostmapStatus / PlannerStatus ───────────────────────────────────

fn golden_fixture(name: &str) -> Vec<u8> {
    let path = format!(
        "{}/../../testdata/cdr/edgefirst_msgs/{name}.cdr",
        env!("CARGO_MANIFEST_DIR")
    );
    std::fs::read(&path).unwrap_or_else(|e| panic!("{path}: {e}"))
}

unsafe fn reason_elem_init() -> edgefirst_msgs_reason_elem_t {
    let mut e = std::mem::MaybeUninit::<edgefirst_msgs_reason_elem_t>::uninit();
    edgefirst_msgs_reason_elem_init(e.as_mut_ptr());
    e.assume_init()
}

/// Descriptor carrying every field of `view`; `label` must be its label.
unsafe fn reason_elem(view: &ReasonView<'_>, label: &CStr) -> edgefirst_msgs_reason_elem_t {
    let mut e = reason_elem_init();
    e.code = view.code;
    e.subject = view.subject;
    e.motion = view.motion;
    e.side = view.side;
    e.label = label.as_ptr();
    e.subject_id = view.subject_id;
    e.position_x = view.position.x;
    e.position_y = view.position.y;
    e.position_z = view.position.z;
    e.distance = view.distance;
    e.along = view.along;
    e.time_in = view.time_in;
    e.time_out = view.time_out;
    e.eta = view.eta;
    e.value = view.value;
    e.limit = view.limit;
    e
}

unsafe fn target_elem_init() -> edgefirst_msgs_target_elem_t {
    let mut e = std::mem::MaybeUninit::<edgefirst_msgs_target_elem_t>::uninit();
    edgefirst_msgs_target_elem_init(e.as_mut_ptr());
    e.assume_init()
}

/// Descriptor carrying every field of `view`; `frame_id` and `label` must be
/// its frame id and label.
unsafe fn target_elem(
    view: &TargetView<'_>,
    frame_id: &CStr,
    label: &CStr,
) -> edgefirst_msgs_target_elem_t {
    let mut e = target_elem_init();
    e.stamp_sec = view.stamp.sec;
    e.stamp_nanosec = view.stamp.nanosec;
    e.frame_id = frame_id.as_ptr();
    e.id = view.id;
    e.state = view.state;
    e.sources = view.sources;
    e.label = label.as_ptr();
    e.confidence = view.confidence;
    e.track_id = view.track_id;
    e.position_x = view.position.x;
    e.position_y = view.position.y;
    e.position_z = view.position.z;
    e.velocity_x = view.velocity.x;
    e.velocity_y = view.velocity.y;
    e.velocity_z = view.velocity.z;
    e.position_covariance = view.position_covariance;
    e.radius = view.radius;
    e.standoff = view.standoff;
    e.unseen = view.unseen;
    e
}

fn golden_target() -> TargetView<'static> {
    TargetView {
        stamp: Time::new(1_234_567_880, 500_000_000),
        frame_id: "test_frame",
        id: 7,
        state: target::STATE_PREDICTED,
        sources: target::SOURCE_CAMERA | target::SOURCE_MARKER,
        label: "person",
        confidence: 0.875,
        track_id: 17,
        position: Point {
            x: 3.5,
            y: -0.75,
            z: 0.0,
        },
        velocity: Vector3 {
            x: 0.5,
            y: 0.125,
            z: 0.0,
        },
        position_covariance: [0.25, 0.0625, -0.0625, 0.5],
        radius: 0.375,
        standoff: 1.5,
        unseen: 0.75,
    }
}

fn golden_cause() -> ReasonView<'static> {
    ReasonView {
        code: reason::CODE_PATH_BLOCKED,
        subject: reason::SUBJECT_OBSTACLE,
        motion: reason::MOTION_CROSSING,
        side: reason::SIDE_LEFT,
        label: "person",
        subject_id: 17,
        position: Point {
            x: 1.25,
            y: -0.5,
            z: 0.0,
        },
        distance: 2.5,
        along: 1.75,
        time_in: 0.5,
        time_out: 3.25,
        eta: 2.0,
        value: 0.125,
        limit: 0.375,
    }
}

fn golden_costmap_last_change() -> ReasonView<'static> {
    ReasonView {
        code: reason::CODE_POSES_LOST,
        subject: reason::SUBJECT_SENSOR,
        label: "odometry",
        value: 1.5,
        limit: 1.0,
        ..ReasonView::default()
    }
}

fn golden_planner_last_change() -> ReasonView<'static> {
    ReasonView {
        code: reason::CODE_REROUTED,
        subject: reason::SUBJECT_OBSTACLE,
        motion: reason::MOTION_STATIONARY,
        side: reason::SIDE_RIGHT,
        label: "car",
        position: Point {
            x: 3.0,
            y: 1.5,
            z: 0.0,
        },
        distance: 3.5,
        along: 3.0,
        value: 0.625,
        ..ReasonView::default()
    }
}

fn golden_advisories() -> [ReasonView<'static>; 3] {
    [
        ReasonView {
            code: reason::CODE_WILL_ENTER,
            subject: reason::SUBJECT_OBSTACLE,
            motion: reason::MOTION_TOWARDS,
            side: reason::SIDE_RIGHT,
            label: "forklift",
            subject_id: 23,
            position: Point {
                x: 5.5,
                y: -2.0,
                z: 0.0,
            },
            distance: 5.75,
            along: 5.0,
            time_in: 4.5,
            time_out: 7.0,
            eta: 6.25,
            ..ReasonView::default()
        },
        ReasonView {
            code: reason::CODE_HELD,
            value: 2.5,
            limit: 10.0,
            ..ReasonView::default()
        },
        ReasonView {
            code: reason::CODE_SURFACE_COST,
            subject: reason::SUBJECT_SURFACE,
            side: reason::SIDE_AHEAD,
            label: "grass",
            along: 6.5,
            value: 40.0,
            limit: 1.0,
            ..ReasonView::default()
        },
    ]
}

unsafe fn costmap_status_encode(b: *mut edgefirst_msgs_costmap_status_builder_t) -> Vec<u8> {
    let mut buf = [0u8; 1024];
    let mut out_len: usize = 0;
    assert_eq!(
        edgefirst_msgs_costmap_status_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        ),
        0
    );
    buf[..out_len].to_vec()
}

unsafe fn planner_status_encode(b: *mut edgefirst_msgs_planner_status_builder_t) -> Vec<u8> {
    let mut buf = [0u8; 1024];
    let mut out_len: usize = 0;
    assert_eq!(
        edgefirst_msgs_planner_status_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        ),
        0
    );
    buf[..out_len].to_vec()
}

unsafe fn assert_costmap_status_fails(b: *mut edgefirst_msgs_costmap_status_builder_t) {
    let mut buf = [0u8; 1024];
    let mut out_len: usize = 0;
    let mut out_bytes: *mut u8 = std::ptr::null_mut();
    errno::set_errno(errno::Errno(0));
    assert_eq!(
        edgefirst_msgs_costmap_status_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        ),
        -1
    );
    assert_eq!(test_errno(), libc::EINVAL);
    errno::set_errno(errno::Errno(0));
    assert_eq!(
        edgefirst_msgs_costmap_status_builder_build(b, &mut out_bytes, &mut out_len),
        -1
    );
    assert_eq!(test_errno(), libc::EINVAL);
    assert!(out_bytes.is_null());
}

unsafe fn assert_planner_status_fails(b: *mut edgefirst_msgs_planner_status_builder_t) {
    let mut buf = [0u8; 1024];
    let mut out_len: usize = 0;
    let mut out_bytes: *mut u8 = std::ptr::null_mut();
    errno::set_errno(errno::Errno(0));
    assert_eq!(
        edgefirst_msgs_planner_status_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        ),
        -1
    );
    assert_eq!(test_errno(), libc::EINVAL);
    errno::set_errno(errno::Errno(0));
    assert_eq!(
        edgefirst_msgs_planner_status_builder_build(b, &mut out_bytes, &mut out_len),
        -1
    );
    assert_eq!(test_errno(), libc::EINVAL);
    assert!(out_bytes.is_null());
}

#[test]
fn edgefirst_msgs_reason_elem_init_gives_unset_reason() {
    unsafe {
        let e = reason_elem_init();
        assert_eq!((e.code, e.subject, e.motion, e.side), (0, 0, 0, 0));
        assert_eq!(CStr::from_ptr(e.label).to_bytes(), b"");
        assert_eq!(e.subject_id, 0);
        assert!(e.position_x.is_nan() && e.position_y.is_nan() && e.position_z.is_nan());
        for v in [
            e.distance, e.along, e.time_in, e.time_out, e.eta, e.value, e.limit,
        ] {
            assert!(v.is_nan());
        }
        edgefirst_msgs_reason_elem_init(std::ptr::null_mut());
    }
}

#[test]
fn edgefirst_msgs_target_elem_init_gives_no_target() {
    unsafe {
        let e = target_elem_init();
        assert_eq!((e.stamp_sec, e.stamp_nanosec), (0, 0));
        assert_eq!(CStr::from_ptr(e.frame_id).to_bytes(), b"");
        assert_eq!((e.id, e.state, e.sources, e.track_id), (0, 0, 0, 0));
        assert_eq!(CStr::from_ptr(e.label).to_bytes(), b"");
        for v in [
            e.position_x,
            e.position_y,
            e.position_z,
            e.velocity_x,
            e.velocity_y,
            e.velocity_z,
        ] {
            assert!(v.is_nan());
        }
        for v in [e.confidence, e.radius, e.standoff, e.unseen]
            .into_iter()
            .chain(e.position_covariance)
        {
            assert!(v.is_nan());
        }
        edgefirst_msgs_target_elem_init(std::ptr::null_mut());
    }
}

#[test]
fn edgefirst_msgs_costmap_status_builder_encode_into_matches_rust_builder() {
    use edgefirst_msgs::costmap_status as cs;
    let last_change = golden_costmap_last_change();
    let label = CString::new(last_change.label).unwrap();
    unsafe {
        let last_change_elem = reason_elem(&last_change, &label);
        let b = edgefirst_msgs_costmap_status_builder_new();
        assert!(!b.is_null());
        edgefirst_msgs_costmap_status_builder_set_stamp(b, 1_234_567_890, 123_456_789);
        let frame = CString::new("test_frame").unwrap();
        assert_eq!(
            edgefirst_msgs_costmap_status_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        edgefirst_msgs_costmap_status_builder_set_reset_stamp(b, 1_234_567_000, 500);
        edgefirst_msgs_costmap_status_builder_set_scans_processed(b, 1200);
        edgefirst_msgs_costmap_status_builder_set_scans_skipped(b, 7);
        edgefirst_msgs_costmap_status_builder_set_scans_dropped(b, 3);
        edgefirst_msgs_costmap_status_builder_set_class_misses(b, 11);
        edgefirst_msgs_costmap_status_builder_set_conflicts(b, 42);
        edgefirst_msgs_costmap_status_builder_set_flags(
            b,
            cs::FLAG_POSE_EXTRAPOLATED | cs::FLAG_CLASS_MISS,
        );
        edgefirst_msgs_costmap_status_builder_set_trusted_range(b, 5.5);
        edgefirst_msgs_costmap_status_builder_set_pose_source(b, cs::POSE_SOURCE_STATIC);
        edgefirst_msgs_costmap_status_builder_set_source_mode(b, cs::SOURCE_LIDAR_CAMERA);
        edgefirst_msgs_costmap_status_builder_set_lidar_health(b, cs::HEALTH_OK);
        edgefirst_msgs_costmap_status_builder_set_camera_health(b, cs::HEALTH_STALE);
        edgefirst_msgs_costmap_status_builder_set_imu_health(b, cs::HEALTH_MISSING);
        edgefirst_msgs_costmap_status_builder_set_map_stamp(b, 1_234_567_100, 750);
        assert_eq!(
            edgefirst_msgs_costmap_status_builder_set_last_change(b, &last_change_elem),
            0
        );
        edgefirst_msgs_costmap_status_builder_set_last_change_stamp(b, 1_234_567_800, 250);
        edgefirst_msgs_costmap_status_builder_set_blind_range(b, 0.875);
        edgefirst_msgs_costmap_status_builder_set_tracks(b, 5);

        let encoded = costmap_status_encode(b);

        let via_rust = edgefirst_msgs::CostmapStatus::builder()
            .stamp(Time::new(1_234_567_890, 123_456_789))
            .frame_id("test_frame")
            .reset_stamp(Time::new(1_234_567_000, 500))
            .scans_processed(1200)
            .scans_skipped(7)
            .scans_dropped(3)
            .class_misses(11)
            .conflicts(42)
            .flags(cs::FLAG_POSE_EXTRAPOLATED | cs::FLAG_CLASS_MISS)
            .trusted_range(5.5)
            .pose_source(cs::POSE_SOURCE_STATIC)
            .source_mode(cs::SOURCE_LIDAR_CAMERA)
            .lidar_health(cs::HEALTH_OK)
            .camera_health(cs::HEALTH_STALE)
            .imu_health(cs::HEALTH_MISSING)
            .map_stamp(Time::new(1_234_567_100, 750))
            .last_change(last_change)
            .last_change_stamp(Time::new(1_234_567_800, 250))
            .blind_range(0.875)
            .tracks(5)
            .build()
            .expect("rust builder.build()");
        assert_eq!(encoded, via_rust.as_cdr());
        assert_eq!(encoded, golden_fixture("CostmapStatus"));

        let mut out_bytes: *mut u8 = std::ptr::null_mut();
        let mut built_len: usize = 0;
        assert_eq!(
            edgefirst_msgs_costmap_status_builder_build(b, &mut out_bytes, &mut built_len),
            0
        );
        assert_eq!(
            std::slice::from_raw_parts(out_bytes, built_len),
            via_rust.as_cdr()
        );
        crate::edgefirst_schemas_bytes_free(out_bytes, built_len);

        let mut short = vec![0u8; encoded.len() - 1];
        let mut out_len: usize = 0;
        errno::set_errno(errno::Errno(0));
        assert_eq!(
            edgefirst_msgs_costmap_status_builder_encode_into(
                b,
                short.as_mut_ptr(),
                short.len(),
                &mut out_len,
            ),
            -1
        );
        assert_eq!(test_errno(), libc::ENOBUFS);

        edgefirst_msgs_costmap_status_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_costmap_status_builder_defaults_match_rust_builder() {
    unsafe {
        let b = edgefirst_msgs_costmap_status_builder_new();
        let encoded = costmap_status_encode(b);
        let via_rust = edgefirst_msgs::CostmapStatus::builder().build().unwrap();
        assert_eq!(encoded, via_rust.as_cdr());
        assert_eq!(encoded, golden_fixture("CostmapStatus_empty"));
        edgefirst_msgs_costmap_status_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_costmap_status_builder_last_change_null_selects_unset_reason() {
    let last_change = golden_costmap_last_change();
    let label = CString::new(last_change.label).unwrap();
    unsafe {
        let elem = reason_elem(&last_change, &label);
        let b = edgefirst_msgs_costmap_status_builder_new();
        assert_eq!(
            edgefirst_msgs_costmap_status_builder_set_last_change(b, &elem),
            0
        );
        assert_eq!(
            edgefirst_msgs_costmap_status_builder_set_last_change(b, std::ptr::null()),
            0
        );
        assert_eq!(
            costmap_status_encode(b),
            golden_fixture("CostmapStatus_empty")
        );
        edgefirst_msgs_costmap_status_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_costmap_status_builder_last_change_error_paths() {
    unsafe {
        let null: *mut edgefirst_msgs_costmap_status_builder_t = std::ptr::null_mut();
        let mut elem = reason_elem_init();
        errno::set_errno(errno::Errno(0));
        assert_eq!(
            edgefirst_msgs_costmap_status_builder_set_last_change(null, &elem),
            -1
        );
        assert_eq!(test_errno(), libc::EINVAL);
        edgefirst_msgs_costmap_status_builder_set_map_stamp(null, 1, 2);
        edgefirst_msgs_costmap_status_builder_set_last_change_stamp(null, 1, 2);
        edgefirst_msgs_costmap_status_builder_set_blind_range(null, 1.0);
        edgefirst_msgs_costmap_status_builder_set_tracks(null, 1);

        let b = edgefirst_msgs_costmap_status_builder_new();
        elem.label = std::ptr::null();
        assert_eq!(
            edgefirst_msgs_costmap_status_builder_set_last_change(b, &elem),
            0
        );
        assert_costmap_status_fails(b);

        let bad: [u8; 2] = [0xFF, 0x00];
        elem.label = bad.as_ptr() as *const c_char;
        assert_eq!(
            edgefirst_msgs_costmap_status_builder_set_last_change(b, &elem),
            0
        );
        assert_costmap_status_fails(b);
        edgefirst_msgs_costmap_status_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_planner_status_builder_encode_into_matches_rust_builder() {
    use edgefirst_msgs::planner_status as ps;
    let (cause, last_change, advisories) = (
        golden_cause(),
        golden_planner_last_change(),
        golden_advisories(),
    );
    let held = golden_target();
    let held_frame = CString::new(held.frame_id).unwrap();
    let held_label = CString::new(held.label).unwrap();
    let cause_label = CString::new(cause.label).unwrap();
    let last_change_label = CString::new(last_change.label).unwrap();
    let advisory_labels: Vec<CString> = advisories
        .iter()
        .map(|a| CString::new(a.label).unwrap())
        .collect();
    unsafe {
        let cause_elem = reason_elem(&cause, &cause_label);
        let last_change_elem = reason_elem(&last_change, &last_change_label);
        let advisory_elems: Vec<_> = advisories
            .iter()
            .zip(&advisory_labels)
            .map(|(a, l)| reason_elem(a, l))
            .collect();

        let b = edgefirst_msgs_planner_status_builder_new();
        assert!(!b.is_null());
        edgefirst_msgs_planner_status_builder_set_stamp(b, 1_234_567_890, 123_456_789);
        let frame = CString::new("test_frame").unwrap();
        assert_eq!(
            edgefirst_msgs_planner_status_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        edgefirst_msgs_planner_status_builder_set_reset_stamp(b, 1_234_567_000, 500);
        edgefirst_msgs_planner_status_builder_set_plans(b, 345);
        edgefirst_msgs_planner_status_builder_set_failed_checks(b, 12);
        edgefirst_msgs_planner_status_builder_set_inputs_skipped(b, 4);
        edgefirst_msgs_planner_status_builder_set_changes(b, 9);
        edgefirst_msgs_planner_status_builder_set_reroutes(b, 3);
        edgefirst_msgs_planner_status_builder_set_holds(b, 6);
        edgefirst_msgs_planner_status_builder_set_state(b, ps::STATE_REPLANNING);
        edgefirst_msgs_planner_status_builder_set_length(b, 7.5);
        edgefirst_msgs_planner_status_builder_set_cost(b, 9.25);
        edgefirst_msgs_planner_status_builder_set_known_free_length(b, 3.25);
        edgefirst_msgs_planner_status_builder_set_speed_limit(b, 0.75);
        edgefirst_msgs_planner_status_builder_set_speed_limit_term(b, ps::TERM_TIME_TO_COLLISION);
        edgefirst_msgs_planner_status_builder_set_time_to_collision(b, 2.5);
        assert_eq!(
            edgefirst_msgs_planner_status_builder_set_cause(b, &cause_elem),
            0
        );
        assert_eq!(
            edgefirst_msgs_planner_status_builder_set_last_change(b, &last_change_elem),
            0
        );
        edgefirst_msgs_planner_status_builder_set_last_change_stamp(b, 1_234_567_800, 250);
        assert_eq!(
            edgefirst_msgs_planner_status_builder_set_advisories(
                b,
                advisory_elems.as_ptr(),
                advisory_elems.len(),
            ),
            0
        );
        edgefirst_msgs_planner_status_builder_set_suggested_goal(b, 4.5, -2.25, 0.0);
        let held_elem = target_elem(&held, &held_frame, &held_label);
        assert_eq!(
            edgefirst_msgs_planner_status_builder_set_target(b, &held_elem),
            0
        );

        let encoded = planner_status_encode(b);

        let via_rust = edgefirst_msgs::PlannerStatus::builder()
            .stamp(Time::new(1_234_567_890, 123_456_789))
            .frame_id("test_frame")
            .reset_stamp(Time::new(1_234_567_000, 500))
            .plans(345)
            .failed_checks(12)
            .inputs_skipped(4)
            .changes(9)
            .reroutes(3)
            .holds(6)
            .state(ps::STATE_REPLANNING)
            .length(7.5)
            .cost(9.25)
            .known_free_length(3.25)
            .speed_limit(0.75)
            .speed_limit_term(ps::TERM_TIME_TO_COLLISION)
            .time_to_collision(2.5)
            .cause(cause)
            .last_change(last_change)
            .last_change_stamp(Time::new(1_234_567_800, 250))
            .advisories(&advisories)
            .suggested_goal(Point {
                x: 4.5,
                y: -2.25,
                z: 0.0,
            })
            .target(held)
            .build()
            .expect("rust builder.build()");
        assert_eq!(encoded, via_rust.as_cdr());
        assert_eq!(encoded, golden_fixture("PlannerStatus"));

        let mut out_bytes: *mut u8 = std::ptr::null_mut();
        let mut built_len: usize = 0;
        assert_eq!(
            edgefirst_msgs_planner_status_builder_build(b, &mut out_bytes, &mut built_len),
            0
        );
        assert_eq!(
            std::slice::from_raw_parts(out_bytes, built_len),
            via_rust.as_cdr()
        );
        crate::edgefirst_schemas_bytes_free(out_bytes, built_len);

        let mut short = vec![0u8; encoded.len() - 1];
        let mut out_len: usize = 0;
        errno::set_errno(errno::Errno(0));
        assert_eq!(
            edgefirst_msgs_planner_status_builder_encode_into(
                b,
                short.as_mut_ptr(),
                short.len(),
                &mut out_len,
            ),
            -1
        );
        assert_eq!(test_errno(), libc::ENOBUFS);

        edgefirst_msgs_planner_status_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_planner_status_builder_defaults_match_rust_builder() {
    unsafe {
        let b = edgefirst_msgs_planner_status_builder_new();
        let encoded = planner_status_encode(b);
        let via_rust = edgefirst_msgs::PlannerStatus::builder().build().unwrap();
        assert_eq!(encoded, via_rust.as_cdr());
        assert_eq!(encoded, golden_fixture("PlannerStatus_empty"));
        edgefirst_msgs_planner_status_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_planner_status_builder_reasons_null_select_unset_reasons() {
    let cause = golden_cause();
    let label = CString::new(cause.label).unwrap();
    unsafe {
        let elem = reason_elem(&cause, &label);
        let b = edgefirst_msgs_planner_status_builder_new();
        assert_eq!(edgefirst_msgs_planner_status_builder_set_cause(b, &elem), 0);
        assert_eq!(
            edgefirst_msgs_planner_status_builder_set_last_change(b, &elem),
            0
        );
        assert_eq!(
            edgefirst_msgs_planner_status_builder_set_advisories(b, &elem, 1),
            0
        );
        assert_ne!(
            planner_status_encode(b),
            golden_fixture("PlannerStatus_empty")
        );

        assert_eq!(
            edgefirst_msgs_planner_status_builder_set_cause(b, std::ptr::null()),
            0
        );
        assert_eq!(
            edgefirst_msgs_planner_status_builder_set_last_change(b, std::ptr::null()),
            0
        );
        assert_eq!(
            edgefirst_msgs_planner_status_builder_set_advisories(b, std::ptr::null(), 0),
            0
        );
        assert_eq!(
            planner_status_encode(b),
            golden_fixture("PlannerStatus_empty")
        );
        edgefirst_msgs_planner_status_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_planner_status_builder_reason_error_paths() {
    unsafe {
        let null: *mut edgefirst_msgs_planner_status_builder_t = std::ptr::null_mut();
        let good = reason_elem_init();
        let mut bad = reason_elem_init();
        bad.label = std::ptr::null();

        for rc in [
            edgefirst_msgs_planner_status_builder_set_cause(null, &good),
            edgefirst_msgs_planner_status_builder_set_last_change(null, &good),
            edgefirst_msgs_planner_status_builder_set_advisories(null, &good, 1),
        ] {
            assert_eq!(rc, -1);
        }
        assert_eq!(test_errno(), libc::EINVAL);
        edgefirst_msgs_planner_status_builder_set_changes(null, 1);
        edgefirst_msgs_planner_status_builder_set_reroutes(null, 1);
        edgefirst_msgs_planner_status_builder_set_holds(null, 1);
        edgefirst_msgs_planner_status_builder_set_length(null, 1.0);
        edgefirst_msgs_planner_status_builder_set_cost(null, 1.0);
        edgefirst_msgs_planner_status_builder_set_last_change_stamp(null, 1, 2);
        edgefirst_msgs_planner_status_builder_set_suggested_goal(null, 1.0, 2.0, 3.0);

        let b = edgefirst_msgs_planner_status_builder_new();
        errno::set_errno(errno::Errno(0));
        assert_eq!(
            edgefirst_msgs_planner_status_builder_set_advisories(b, std::ptr::null(), 2),
            -1
        );
        assert_eq!(test_errno(), libc::EINVAL);

        assert_eq!(edgefirst_msgs_planner_status_builder_set_cause(b, &bad), 0);
        assert_planner_status_fails(b);
        assert_eq!(edgefirst_msgs_planner_status_builder_set_cause(b, &good), 0);

        assert_eq!(
            edgefirst_msgs_planner_status_builder_set_last_change(b, &bad),
            0
        );
        assert_planner_status_fails(b);
        assert_eq!(
            edgefirst_msgs_planner_status_builder_set_last_change(b, &good),
            0
        );

        let advisories = [reason_elem_init(), bad];
        assert_eq!(
            edgefirst_msgs_planner_status_builder_set_advisories(b, advisories.as_ptr(), 2),
            0
        );
        assert_planner_status_fails(b);

        assert_eq!(
            edgefirst_msgs_planner_status_builder_set_advisories(b, std::ptr::null(), 0),
            0
        );
        assert_eq!(
            planner_status_encode(b),
            golden_fixture("PlannerStatus_empty")
        );
        edgefirst_msgs_planner_status_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_planner_status_builder_target_null_selects_no_target() {
    let held = golden_target();
    let frame = CString::new(held.frame_id).unwrap();
    let label = CString::new(held.label).unwrap();
    unsafe {
        let elem = target_elem(&held, &frame, &label);
        let b = edgefirst_msgs_planner_status_builder_new();
        assert_eq!(
            edgefirst_msgs_planner_status_builder_set_target(b, &elem),
            0
        );
        let encoded = planner_status_encode(b);
        let decoded = edgefirst_msgs::PlannerStatus::from_cdr(&encoded[..]).unwrap();
        let got = decoded.target();
        assert_eq!(got.stamp, held.stamp);
        assert_eq!((got.frame_id, got.label), (held.frame_id, held.label));
        assert_eq!(
            (got.id, got.state, got.sources, got.track_id),
            (held.id, held.state, held.sources, held.track_id)
        );
        assert_eq!(got.position, held.position);
        assert_eq!(got.velocity, held.velocity);
        assert_eq!(got.position_covariance, held.position_covariance);
        assert_eq!(
            [got.confidence, got.radius, got.standoff, got.unseen],
            [held.confidence, held.radius, held.standoff, held.unseen]
        );

        assert_eq!(
            edgefirst_msgs_planner_status_builder_set_target(b, std::ptr::null()),
            0
        );
        assert_eq!(
            planner_status_encode(b),
            golden_fixture("PlannerStatus_empty")
        );

        let none = target_elem_init();
        assert_eq!(
            edgefirst_msgs_planner_status_builder_set_target(b, &none),
            0
        );
        assert_eq!(
            planner_status_encode(b),
            golden_fixture("PlannerStatus_empty")
        );
        edgefirst_msgs_planner_status_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_planner_status_builder_target_error_paths() {
    unsafe {
        let null: *mut edgefirst_msgs_planner_status_builder_t = std::ptr::null_mut();
        let good = target_elem_init();
        errno::set_errno(errno::Errno(0));
        assert_eq!(
            edgefirst_msgs_planner_status_builder_set_target(null, &good),
            -1
        );
        assert_eq!(test_errno(), libc::EINVAL);

        let b = edgefirst_msgs_planner_status_builder_new();
        let invalid: [u8; 2] = [0xFF, 0x00];
        for text in [std::ptr::null(), invalid.as_ptr() as *const c_char] {
            let mut bad = target_elem_init();
            bad.frame_id = text;
            assert_eq!(edgefirst_msgs_planner_status_builder_set_target(b, &bad), 0);
            assert_planner_status_fails(b);

            let mut bad = target_elem_init();
            bad.label = text;
            assert_eq!(edgefirst_msgs_planner_status_builder_set_target(b, &bad), 0);
            assert_planner_status_fails(b);
        }

        assert_eq!(
            edgefirst_msgs_planner_status_builder_set_target(b, &good),
            0
        );
        assert_eq!(
            planner_status_encode(b),
            golden_fixture("PlannerStatus_empty")
        );
        edgefirst_msgs_planner_status_builder_free(b);
    }
}

// ── ControllerStatus ────────────────────────────────────────────────

fn golden_controller_reason() -> ReasonView<'static> {
    ReasonView {
        code: reason::CODE_OBSTACLE_AHEAD,
        subject: reason::SUBJECT_OBSTACLE,
        motion: reason::MOTION_TOWARDS,
        side: reason::SIDE_AHEAD,
        label: "person",
        subject_id: 17,
        position: Point {
            x: 1.5,
            y: 0.25,
            z: 0.0,
        },
        distance: 1.75,
        along: 1.5,
        time_in: 1.25,
        time_out: 3.5,
        eta: 2.25,
        value: 0.875,
        limit: 0.625,
    }
}

fn twist(lx: f64, ly: f64, lz: f64, ax: f64, ay: f64, az: f64) -> Twist {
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

unsafe fn controller_status_encode(b: *mut edgefirst_msgs_controller_status_builder_t) -> Vec<u8> {
    let mut buf = [0u8; 1024];
    let mut out_len: usize = 0;
    assert_eq!(
        edgefirst_msgs_controller_status_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len
        ),
        0
    );
    buf[..out_len].to_vec()
}

unsafe fn assert_controller_status_fails(b: *mut edgefirst_msgs_controller_status_builder_t) {
    let mut buf = [0u8; 1024];
    let mut out_len: usize = 0;
    let mut out_bytes: *mut u8 = std::ptr::null_mut();
    errno::set_errno(errno::Errno(0));
    assert_eq!(
        edgefirst_msgs_controller_status_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len
        ),
        -1
    );
    assert_eq!(test_errno(), libc::EINVAL);
    errno::set_errno(errno::Errno(0));
    assert_eq!(
        edgefirst_msgs_controller_status_builder_build(b, &mut out_bytes, &mut out_len),
        -1
    );
    assert_eq!(test_errno(), libc::EINVAL);
    assert!(out_bytes.is_null());
}

#[test]
fn edgefirst_msgs_controller_status_builder_encode_into_matches_rust_builder() {
    use edgefirst_msgs::controller_status as cs;
    let reason = golden_controller_reason();
    let label = CString::new(reason.label).unwrap();
    unsafe {
        let reason_elem = reason_elem(&reason, &label);

        let b = edgefirst_msgs_controller_status_builder_new();
        assert!(!b.is_null());
        edgefirst_msgs_controller_status_builder_set_stamp(b, 1_234_567_890, 123_456_789);
        let frame = CString::new("base").unwrap();
        assert_eq!(
            edgefirst_msgs_controller_status_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        edgefirst_msgs_controller_status_builder_set_reset_stamp(b, 1_234_567_000, 500);
        edgefirst_msgs_controller_status_builder_set_stops(b, 14);
        edgefirst_msgs_controller_status_builder_set_slowdowns(b, 27);
        edgefirst_msgs_controller_status_builder_set_waits(b, 5);
        edgefirst_msgs_controller_status_builder_set_blocks(b, 2);
        edgefirst_msgs_controller_status_builder_set_mode(b, cs::MODE_DRIVE);
        edgefirst_msgs_controller_status_builder_set_state(b, cs::STATE_ARRIVED);
        edgefirst_msgs_controller_status_builder_set_owner(b, cs::OWNER_NAVIGATION);
        edgefirst_msgs_controller_status_builder_set_robot_mode(b, cs::ROBOT_MODE_ESTOP);
        edgefirst_msgs_controller_status_builder_set_verdict(b, cs::VERDICT_STOPPED);
        edgefirst_msgs_controller_status_builder_set_speed_cap_term(b, cs::TERM_GUARD);
        edgefirst_msgs_controller_status_builder_set_speed_cap(b, 0.375);
        edgefirst_msgs_controller_status_builder_set_free_distance(b, 1.25);
        edgefirst_msgs_controller_status_builder_set_cross_track_error(b, -0.0625);
        edgefirst_msgs_controller_status_builder_set_goal_distance(b, 8.5);
        edgefirst_msgs_controller_status_builder_set_target_bearing(b, -0.25);
        edgefirst_msgs_controller_status_builder_set_requested(b, 0.75, 0.125, 0.0, 0.0, 0.0, 0.25);
        edgefirst_msgs_controller_status_builder_set_sent(b, 0.375, 0.0625, 0.0, 0.0, 0.0, 0.125);
        edgefirst_msgs_controller_status_builder_set_measured(
            b, 0.5, -0.03125, 0.015625, -0.25, 0.5, 0.1875,
        );
        assert_eq!(
            edgefirst_msgs_controller_status_builder_set_reason(b, &reason_elem),
            0
        );

        let encoded = controller_status_encode(b);
        let via_rust = edgefirst_msgs::ControllerStatus::builder()
            .stamp(Time::new(1_234_567_890, 123_456_789))
            .frame_id("base")
            .reset_stamp(Time::new(1_234_567_000, 500))
            .stops(14)
            .slowdowns(27)
            .waits(5)
            .blocks(2)
            .mode(cs::MODE_DRIVE)
            .state(cs::STATE_ARRIVED)
            .owner(cs::OWNER_NAVIGATION)
            .robot_mode(cs::ROBOT_MODE_ESTOP)
            .verdict(cs::VERDICT_STOPPED)
            .speed_cap_term(cs::TERM_GUARD)
            .speed_cap(0.375)
            .free_distance(1.25)
            .cross_track_error(-0.0625)
            .goal_distance(8.5)
            .target_bearing(-0.25)
            .requested(twist(0.75, 0.125, 0.0, 0.0, 0.0, 0.25))
            .sent(twist(0.375, 0.0625, 0.0, 0.0, 0.0, 0.125))
            .measured(twist(0.5, -0.03125, 0.015625, -0.25, 0.5, 0.1875))
            .reason(reason)
            .build()
            .expect("rust builder.build()");
        assert_eq!(encoded, via_rust.as_cdr());
        assert_eq!(encoded, golden_fixture("ControllerStatus"));

        let mut out_bytes: *mut u8 = std::ptr::null_mut();
        let mut built_len: usize = 0;
        assert_eq!(
            edgefirst_msgs_controller_status_builder_build(b, &mut out_bytes, &mut built_len),
            0
        );
        assert_eq!(
            std::slice::from_raw_parts(out_bytes, built_len),
            via_rust.as_cdr()
        );
        crate::edgefirst_schemas_bytes_free(out_bytes, built_len);

        let mut short = vec![0u8; encoded.len() - 1];
        let mut out_len: usize = 0;
        errno::set_errno(errno::Errno(0));
        assert_eq!(
            edgefirst_msgs_controller_status_builder_encode_into(
                b,
                short.as_mut_ptr(),
                short.len(),
                &mut out_len
            ),
            -1
        );
        assert_eq!(test_errno(), libc::ENOBUFS);

        edgefirst_msgs_controller_status_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_controller_status_builder_defaults_match_rust_builder() {
    unsafe {
        let b = edgefirst_msgs_controller_status_builder_new();
        let encoded = controller_status_encode(b);
        let via_rust = edgefirst_msgs::ControllerStatus::builder().build().unwrap();
        assert_eq!(encoded, via_rust.as_cdr());
        assert_eq!(encoded, golden_fixture("ControllerStatus_empty"));
        edgefirst_msgs_controller_status_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_controller_status_builder_reason_null_selects_unset_reason() {
    let reason = golden_controller_reason();
    let label = CString::new(reason.label).unwrap();
    unsafe {
        let elem = reason_elem(&reason, &label);
        let b = edgefirst_msgs_controller_status_builder_new();
        assert_eq!(
            edgefirst_msgs_controller_status_builder_set_reason(b, &elem),
            0
        );
        assert_ne!(
            controller_status_encode(b),
            golden_fixture("ControllerStatus_empty")
        );
        assert_eq!(
            edgefirst_msgs_controller_status_builder_set_reason(b, std::ptr::null()),
            0
        );
        assert_eq!(
            controller_status_encode(b),
            golden_fixture("ControllerStatus_empty")
        );
        edgefirst_msgs_controller_status_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_controller_status_builder_null_and_error_paths() {
    unsafe {
        let null: *mut edgefirst_msgs_controller_status_builder_t = std::ptr::null_mut();
        let good = reason_elem_init();
        let mut bad = reason_elem_init();
        bad.label = std::ptr::null();
        let frame = CString::new("base").unwrap();

        edgefirst_msgs_controller_status_builder_free(null);
        edgefirst_msgs_controller_status_builder_set_stamp(null, 1, 2);
        edgefirst_msgs_controller_status_builder_set_reset_stamp(null, 1, 2);
        edgefirst_msgs_controller_status_builder_set_stops(null, 1);
        edgefirst_msgs_controller_status_builder_set_slowdowns(null, 1);
        edgefirst_msgs_controller_status_builder_set_waits(null, 1);
        edgefirst_msgs_controller_status_builder_set_blocks(null, 1);
        edgefirst_msgs_controller_status_builder_set_mode(null, 1);
        edgefirst_msgs_controller_status_builder_set_state(null, 1);
        edgefirst_msgs_controller_status_builder_set_owner(null, 1);
        edgefirst_msgs_controller_status_builder_set_robot_mode(null, 1);
        edgefirst_msgs_controller_status_builder_set_verdict(null, 1);
        edgefirst_msgs_controller_status_builder_set_speed_cap_term(null, 1);
        edgefirst_msgs_controller_status_builder_set_speed_cap(null, 1.0);
        edgefirst_msgs_controller_status_builder_set_free_distance(null, 1.0);
        edgefirst_msgs_controller_status_builder_set_cross_track_error(null, 1.0);
        edgefirst_msgs_controller_status_builder_set_goal_distance(null, 1.0);
        edgefirst_msgs_controller_status_builder_set_target_bearing(null, 1.0);
        edgefirst_msgs_controller_status_builder_set_requested(null, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0);
        edgefirst_msgs_controller_status_builder_set_sent(null, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0);
        edgefirst_msgs_controller_status_builder_set_measured(null, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0);
        errno::set_errno(errno::Errno(0));
        assert_eq!(
            edgefirst_msgs_controller_status_builder_set_frame_id(null, frame.as_ptr()),
            -1
        );
        assert_eq!(test_errno(), libc::EINVAL);
        errno::set_errno(errno::Errno(0));
        assert_eq!(
            edgefirst_msgs_controller_status_builder_set_reason(null, &good),
            -1
        );
        assert_eq!(test_errno(), libc::EINVAL);

        let mut buf = [0u8; 1024];
        let mut out_len: usize = 0;
        let mut out_bytes: *mut u8 = std::ptr::null_mut();
        errno::set_errno(errno::Errno(0));
        assert_eq!(
            edgefirst_msgs_controller_status_builder_build(null, &mut out_bytes, &mut out_len),
            -1
        );
        assert_eq!(test_errno(), libc::EINVAL);
        errno::set_errno(errno::Errno(0));
        assert_eq!(
            edgefirst_msgs_controller_status_builder_encode_into(
                null,
                buf.as_mut_ptr(),
                buf.len(),
                &mut out_len
            ),
            -1
        );
        assert_eq!(test_errno(), libc::EINVAL);

        let b = edgefirst_msgs_controller_status_builder_new();
        errno::set_errno(errno::Errno(0));
        assert_eq!(
            edgefirst_msgs_controller_status_builder_set_frame_id(b, std::ptr::null()),
            -1
        );
        assert_eq!(test_errno(), libc::EINVAL);
        let invalid: [u8; 3] = [0xff, 0xfe, 0x00];
        errno::set_errno(errno::Errno(0));
        assert_eq!(
            edgefirst_msgs_controller_status_builder_set_frame_id(
                b,
                invalid.as_ptr() as *const c_char
            ),
            -1
        );
        assert_eq!(test_errno(), libc::EINVAL);

        errno::set_errno(errno::Errno(0));
        assert_eq!(
            edgefirst_msgs_controller_status_builder_encode_into(
                b,
                std::ptr::null_mut(),
                0,
                &mut out_len
            ),
            -1
        );
        assert_eq!(test_errno(), libc::EINVAL);
        errno::set_errno(errno::Errno(0));
        assert_eq!(
            edgefirst_msgs_controller_status_builder_encode_into(
                b,
                buf.as_mut_ptr(),
                buf.len(),
                std::ptr::null_mut()
            ),
            -1
        );
        assert_eq!(test_errno(), libc::EINVAL);

        assert_eq!(
            edgefirst_msgs_controller_status_builder_set_reason(b, &bad),
            0
        );
        assert_controller_status_fails(b);
        assert_eq!(
            edgefirst_msgs_controller_status_builder_set_reason(b, &good),
            0
        );
        assert_eq!(
            controller_status_encode(b),
            golden_fixture("ControllerStatus_empty")
        );
        edgefirst_msgs_controller_status_builder_free(b);
    }
}

// ── std_msgs::Bool / std_msgs::UInt8 ────────────────────────────────

fn std_msgs_fixture(name: &str) -> Vec<u8> {
    let path = format!(
        "{}/../../testdata/cdr/std_msgs/{name}.cdr",
        env!("CARGO_MANIFEST_DIR")
    );
    std::fs::read(&path).unwrap_or_else(|e| panic!("{path}: {e}"))
}

#[test]
fn std_msgs_bool_decodes_and_reproduces_golden_fixture() {
    let golden = std_msgs_fixture("Bool");
    unsafe {
        let mut value = false;
        assert_eq!(
            std_msgs_bool_decode(golden.as_ptr(), golden.len(), &mut value),
            0
        );
        assert!(value);
        assert_eq!(
            std_msgs_bool_decode(golden.as_ptr(), golden.len(), std::ptr::null_mut()),
            0
        );

        let mut written: usize = 0;
        assert_eq!(
            std_msgs_bool_encode(std::ptr::null_mut(), 0, &mut written, true),
            0
        );
        assert_eq!(written, golden.len());
        let mut buf = [0u8; 8];
        written = 0;
        assert_eq!(
            std_msgs_bool_encode(buf.as_mut_ptr(), buf.len(), &mut written, true),
            0
        );
        assert_eq!(&buf[..written], &golden[..]);
        assert_eq!(
            &buf[..written],
            &edgefirst_schemas::cdr::encode_fixed(&std_msgs::Bool { data: true }).unwrap()[..]
        );

        assert_eq!(
            std_msgs_bool_encode(buf.as_mut_ptr(), buf.len(), &mut written, false),
            0
        );
        value = true;
        assert_eq!(std_msgs_bool_decode(buf.as_ptr(), written, &mut value), 0);
        assert!(!value);
    }
}

#[test]
fn std_msgs_bool_error_paths() {
    let golden = std_msgs_fixture("Bool");
    unsafe {
        let mut value = false;
        errno::set_errno(errno::Errno(0));
        assert_eq!(std_msgs_bool_decode(std::ptr::null(), 0, &mut value), -1);
        assert_eq!(test_errno(), libc::EINVAL);
        errno::set_errno(errno::Errno(0));
        assert_eq!(
            std_msgs_bool_decode(golden.as_ptr(), golden.len() - 1, &mut value),
            -1
        );
        assert_eq!(test_errno(), libc::EBADMSG);

        for byte in [2u8, 0xff] {
            let mut invalid = golden.clone();
            *invalid.last_mut().unwrap() = byte;
            value = false;
            errno::set_errno(errno::Errno(0));
            assert_eq!(
                std_msgs_bool_decode(invalid.as_ptr(), invalid.len(), &mut value),
                -1
            );
            assert_eq!(test_errno(), libc::EBADMSG);
            assert!(!value);
        }

        let mut short = [0u8; 4];
        let mut written: usize = 0;
        errno::set_errno(errno::Errno(0));
        assert_eq!(
            std_msgs_bool_encode(short.as_mut_ptr(), short.len(), &mut written, true),
            -1
        );
        assert_eq!(test_errno(), libc::ENOBUFS);
        assert_eq!(written, golden.len());
    }
}

#[test]
fn std_msgs_uint8_decodes_and_reproduces_golden_fixture() {
    let golden = std_msgs_fixture("UInt8");
    unsafe {
        let mut value = 0u8;
        assert_eq!(
            std_msgs_uint8_decode(golden.as_ptr(), golden.len(), &mut value),
            0
        );
        assert_eq!(value, 200);
        assert_eq!(
            std_msgs_uint8_decode(golden.as_ptr(), golden.len(), std::ptr::null_mut()),
            0
        );

        let mut written: usize = 0;
        assert_eq!(
            std_msgs_uint8_encode(std::ptr::null_mut(), 0, &mut written, 200),
            0
        );
        assert_eq!(written, golden.len());
        let mut buf = [0u8; 8];
        written = 0;
        assert_eq!(
            std_msgs_uint8_encode(buf.as_mut_ptr(), buf.len(), &mut written, 200),
            0
        );
        assert_eq!(&buf[..written], &golden[..]);
        assert_eq!(
            &buf[..written],
            &edgefirst_schemas::cdr::encode_fixed(&std_msgs::UInt8 { data: 200 }).unwrap()[..]
        );

        for v in [0u8, 1, 2, 255] {
            assert_eq!(
                std_msgs_uint8_encode(buf.as_mut_ptr(), buf.len(), &mut written, v),
                0
            );
            assert_eq!(std_msgs_uint8_decode(buf.as_ptr(), written, &mut value), 0);
            assert_eq!(value, v);
        }
    }
}

#[test]
fn std_msgs_uint8_error_paths() {
    let golden = std_msgs_fixture("UInt8");
    unsafe {
        let mut value = 0u8;
        errno::set_errno(errno::Errno(0));
        assert_eq!(std_msgs_uint8_decode(std::ptr::null(), 0, &mut value), -1);
        assert_eq!(test_errno(), libc::EINVAL);
        errno::set_errno(errno::Errno(0));
        assert_eq!(
            std_msgs_uint8_decode(golden.as_ptr(), golden.len() - 1, &mut value),
            -1
        );
        assert_eq!(test_errno(), libc::EBADMSG);

        let mut short = [0u8; 4];
        let mut written: usize = 0;
        errno::set_errno(errno::Errno(0));
        assert_eq!(
            std_msgs_uint8_encode(short.as_mut_ptr(), short.len(), &mut written, 200),
            -1
        );
        assert_eq!(test_errno(), libc::ENOBUFS);
        assert_eq!(written, golden.len());
    }
}

#[test]
fn foxglove_msgs_compressed_video_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = foxglove_msgs_compressed_video_builder_new();
        assert!(!b.is_null());
        foxglove_msgs_compressed_video_builder_set_stamp(b, 100, 500_000_000);
        let frame = CString::new("camera").unwrap();
        assert_eq!(
            foxglove_msgs_compressed_video_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        let data: Vec<u8> = vec![0x00, 0x00, 0x00, 0x01, 0x67, 0x42];
        foxglove_msgs_compressed_video_builder_set_data(b, data.as_ptr(), data.len());
        let fmt = CString::new("h264").unwrap();
        assert_eq!(
            foxglove_msgs_compressed_video_builder_set_format(b, fmt.as_ptr()),
            0
        );

        let mut buf = [0u8; 256];
        let mut out_len: usize = 0;
        let rc = foxglove_msgs_compressed_video_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        );
        assert_eq!(rc, 0);

        let via_rust = foxglove_msgs::FoxgloveCompressedVideo::builder()
            .stamp(Time::new(100, 500_000_000))
            .frame_id("camera")
            .data(&data)
            .format("h264")
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        foxglove_msgs_compressed_video_builder_free(b);
    }
}

#[test]
fn foxglove_msgs_compressed_image_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = foxglove_msgs_compressed_image_builder_new();
        assert!(!b.is_null());
        foxglove_msgs_compressed_image_builder_set_stamp(b, 100, 500_000_000);
        let frame = CString::new("camera").unwrap();
        assert_eq!(
            foxglove_msgs_compressed_image_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        let data: Vec<u8> = vec![0xFF, 0xD8, 0xFF, 0xE0, 0x00, 0x10];
        foxglove_msgs_compressed_image_builder_set_data(b, data.as_ptr(), data.len());
        let fmt = CString::new("jpeg").unwrap();
        assert_eq!(
            foxglove_msgs_compressed_image_builder_set_format(b, fmt.as_ptr()),
            0
        );

        let mut buf = [0u8; 256];
        let mut out_len: usize = 0;
        let rc = foxglove_msgs_compressed_image_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        );
        assert_eq!(rc, 0);

        let via_rust = foxglove_msgs::FoxgloveCompressedImage::builder()
            .stamp(Time::new(100, 500_000_000))
            .frame_id("camera")
            .data(&data)
            .format("jpeg")
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        foxglove_msgs_compressed_image_builder_free(b);
    }
}

#[test]
fn foxglove_msgs_text_annotation_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = foxglove_msgs_text_annotation_builder_new();
        assert!(!b.is_null());
        foxglove_msgs_text_annotation_builder_set_timestamp(b, 10, 20);
        foxglove_msgs_text_annotation_builder_set_position(b, 50.0, 75.0);
        let text = CString::new("hello").unwrap();
        assert_eq!(
            foxglove_msgs_text_annotation_builder_set_text(b, text.as_ptr()),
            0
        );
        foxglove_msgs_text_annotation_builder_set_font_size(b, 14.0);
        foxglove_msgs_text_annotation_builder_set_text_color(b, 1.0, 1.0, 1.0, 1.0);
        foxglove_msgs_text_annotation_builder_set_background_color(b, 0.0, 0.0, 0.0, 0.5);

        let mut buf = [0u8; 256];
        let mut out_len: usize = 0;
        let rc = foxglove_msgs_text_annotation_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        );
        assert_eq!(rc, 0);

        let via_rust = foxglove_msgs::FoxgloveTextAnnotation::builder()
            .timestamp(Time::new(10, 20))
            .position(FoxglovePoint2 { x: 50.0, y: 75.0 })
            .text("hello")
            .font_size(14.0)
            .text_color(FoxgloveColor {
                r: 1.0,
                g: 1.0,
                b: 1.0,
                a: 1.0,
            })
            .background_color(FoxgloveColor {
                r: 0.0,
                g: 0.0,
                b: 0.0,
                a: 0.5,
            })
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        foxglove_msgs_text_annotation_builder_free(b);
    }
}

#[test]
fn foxglove_msgs_point_annotation_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = foxglove_msgs_point_annotation_builder_new();
        assert!(!b.is_null());
        foxglove_msgs_point_annotation_builder_set_timestamp(b, 11, 22);
        foxglove_msgs_point_annotation_builder_set_type(b, 2); // LINE_LOOP
        let points = [
            foxglove_msgs_point2_elem_t { x: 0.0, y: 0.0 },
            foxglove_msgs_point2_elem_t { x: 100.0, y: 0.0 },
            foxglove_msgs_point2_elem_t { x: 100.0, y: 100.0 },
        ];
        foxglove_msgs_point_annotation_builder_set_points(b, points.as_ptr(), points.len());
        foxglove_msgs_point_annotation_builder_set_outline_color(b, 0.0, 1.0, 0.0, 1.0);
        let oc = [foxglove_msgs_color_elem_t {
            r: 1.0,
            g: 0.5,
            b: 0.0,
            a: 0.8,
        }];
        foxglove_msgs_point_annotation_builder_set_outline_colors(b, oc.as_ptr(), oc.len());
        foxglove_msgs_point_annotation_builder_set_fill_color(b, 0.0, 0.5, 0.0, 0.3);
        foxglove_msgs_point_annotation_builder_set_thickness(b, 3.0);

        let mut buf = [0u8; 512];
        let mut out_len: usize = 0;
        let rc = foxglove_msgs_point_annotation_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        );
        assert_eq!(rc, 0);

        let pts_rust = [
            FoxglovePoint2 { x: 0.0, y: 0.0 },
            FoxglovePoint2 { x: 100.0, y: 0.0 },
            FoxglovePoint2 { x: 100.0, y: 100.0 },
        ];
        let oc_rust = [FoxgloveColor {
            r: 1.0,
            g: 0.5,
            b: 0.0,
            a: 0.8,
        }];
        let via_rust = foxglove_msgs::FoxglovePointAnnotation::builder()
            .timestamp(Time::new(11, 22))
            .type_(2)
            .points(&pts_rust)
            .outline_color(FoxgloveColor {
                r: 0.0,
                g: 1.0,
                b: 0.0,
                a: 1.0,
            })
            .outline_colors(&oc_rust)
            .fill_color(FoxgloveColor {
                r: 0.0,
                g: 0.5,
                b: 0.0,
                a: 0.3,
            })
            .thickness(3.0)
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        foxglove_msgs_point_annotation_builder_free(b);
    }
}

#[test]
fn foxglove_msgs_image_annotation_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = foxglove_msgs_image_annotation_builder_new();
        assert!(!b.is_null());

        let circles = [foxglove_msgs_circle_annotation_elem_t {
            timestamp_sec: 1,
            timestamp_nanosec: 2,
            position_x: 10.0,
            position_y: 20.0,
            diameter: 5.0,
            thickness: 1.0,
            fill_color_r: 1.0,
            fill_color_g: 0.0,
            fill_color_b: 0.0,
            fill_color_a: 0.5,
            outline_color_r: 0.0,
            outline_color_g: 1.0,
            outline_color_b: 0.0,
            outline_color_a: 1.0,
        }];
        foxglove_msgs_image_annotation_builder_set_circles(b, circles.as_ptr(), circles.len());

        let pts = [
            foxglove_msgs_point2_elem_t { x: 0.0, y: 0.0 },
            foxglove_msgs_point2_elem_t { x: 1.0, y: 1.0 },
        ];
        let ocs: [foxglove_msgs_color_elem_t; 0] = [];
        let point_annotations = [foxglove_msgs_point_annotation_elem_t {
            timestamp_sec: 3,
            timestamp_nanosec: 4,
            type_: 1, // POINTS
            points: pts.as_ptr(),
            points_count: pts.len(),
            outline_color_r: 1.0,
            outline_color_g: 1.0,
            outline_color_b: 1.0,
            outline_color_a: 1.0,
            outline_colors: ocs.as_ptr(),
            outline_colors_count: ocs.len(),
            fill_color_r: 0.2,
            fill_color_g: 0.2,
            fill_color_b: 0.2,
            fill_color_a: 0.5,
            thickness: 2.0,
        }];
        foxglove_msgs_image_annotation_builder_set_points(
            b,
            point_annotations.as_ptr(),
            point_annotations.len(),
        );

        let text = CString::new("label").unwrap();
        let texts = [foxglove_msgs_text_annotation_elem_t {
            timestamp_sec: 5,
            timestamp_nanosec: 6,
            position_x: 40.0,
            position_y: 50.0,
            text: text.as_ptr(),
            font_size: 12.0,
            text_color_r: 1.0,
            text_color_g: 1.0,
            text_color_b: 1.0,
            text_color_a: 1.0,
            background_color_r: 0.0,
            background_color_g: 0.0,
            background_color_b: 0.0,
            background_color_a: 0.7,
        }];
        foxglove_msgs_image_annotation_builder_set_texts(b, texts.as_ptr(), texts.len());

        let mut buf = [0u8; 1024];
        let mut out_len: usize = 0;
        let rc = foxglove_msgs_image_annotation_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        );
        assert_eq!(rc, 0);

        let rust_circles = [FoxgloveCircleAnnotations {
            timestamp: Time::new(1, 2),
            position: FoxglovePoint2 { x: 10.0, y: 20.0 },
            diameter: 5.0,
            thickness: 1.0,
            fill_color: FoxgloveColor {
                r: 1.0,
                g: 0.0,
                b: 0.0,
                a: 0.5,
            },
            outline_color: FoxgloveColor {
                r: 0.0,
                g: 1.0,
                b: 0.0,
                a: 1.0,
            },
        }];
        let rust_points = [FoxglovePointAnnotationView {
            timestamp: Time::new(3, 4),
            type_: 1,
            points: vec![
                FoxglovePoint2 { x: 0.0, y: 0.0 },
                FoxglovePoint2 { x: 1.0, y: 1.0 },
            ],
            outline_color: FoxgloveColor {
                r: 1.0,
                g: 1.0,
                b: 1.0,
                a: 1.0,
            },
            outline_colors: vec![],
            fill_color: FoxgloveColor {
                r: 0.2,
                g: 0.2,
                b: 0.2,
                a: 0.5,
            },
            thickness: 2.0,
        }];
        let rust_texts = [FoxgloveTextAnnotationView {
            timestamp: Time::new(5, 6),
            position: FoxglovePoint2 { x: 40.0, y: 50.0 },
            text: "label",
            font_size: 12.0,
            text_color: FoxgloveColor {
                r: 1.0,
                g: 1.0,
                b: 1.0,
                a: 1.0,
            },
            background_color: FoxgloveColor {
                r: 0.0,
                g: 0.0,
                b: 0.0,
                a: 0.7,
            },
        }];
        let via_rust = foxglove_msgs::FoxgloveImageAnnotation::builder()
            .circles(&rust_circles)
            .points(&rust_points)
            .texts(&rust_texts)
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        foxglove_msgs_image_annotation_builder_free(b);
    }
}

// ============================================================================
// Error-path tests for NULL / invalid-UTF-8 inputs on builder setters.
// ============================================================================

fn test_errno() -> i32 {
    errno::errno().0
}

#[test]
fn sensor_msgs_image_builder_set_frame_id_null_returns_einval() {
    unsafe {
        let b = sensor_msgs_image_builder_new();
        assert!(!b.is_null());
        errno::set_errno(errno::Errno(0));
        let rc = sensor_msgs_image_builder_set_frame_id(b, std::ptr::null());
        assert_eq!(rc, -1);
        assert_eq!(test_errno(), libc::EINVAL);
        sensor_msgs_image_builder_free(b);
    }
}

#[test]
fn sensor_msgs_image_builder_set_frame_id_invalid_utf8_returns_einval() {
    unsafe {
        let b = sensor_msgs_image_builder_new();
        assert!(!b.is_null());
        // 0xFF is not valid UTF-8; NUL-terminated.
        let bad: [u8; 2] = [0xFF, 0x00];
        errno::set_errno(errno::Errno(0));
        let rc = sensor_msgs_image_builder_set_frame_id(b, bad.as_ptr() as *const c_char);
        assert_eq!(rc, -1);
        assert_eq!(test_errno(), libc::EINVAL);
        sensor_msgs_image_builder_free(b);
    }
}

#[test]
fn sensor_msgs_image_builder_set_data_null_with_nonzero_len_returns_einval() {
    unsafe {
        let b = sensor_msgs_image_builder_new();
        assert!(!b.is_null());
        errno::set_errno(errno::Errno(0));
        let rc = sensor_msgs_image_builder_set_data(b, std::ptr::null(), 16);
        assert_eq!(rc, -1);
        assert_eq!(test_errno(), libc::EINVAL);
        // (NULL, 0) is still a valid clear.
        let rc_clear = sensor_msgs_image_builder_set_data(b, std::ptr::null(), 0);
        assert_eq!(rc_clear, 0);
        sensor_msgs_image_builder_free(b);
    }
}

#[test]
fn sensor_msgs_imu_builder_set_orientation_covariance_null_returns_einval() {
    unsafe {
        let b = sensor_msgs_imu_builder_new();
        assert!(!b.is_null());
        errno::set_errno(errno::Errno(0));
        let rc = sensor_msgs_imu_builder_set_orientation_covariance(b, std::ptr::null());
        assert_eq!(rc, -1);
        assert_eq!(test_errno(), libc::EINVAL);
        sensor_msgs_imu_builder_free(b);
    }
}

#[test]
fn sensor_msgs_point_cloud2_builder_fields_null_name_fails_at_build() {
    unsafe {
        let b = sensor_msgs_point_cloud2_builder_new();
        assert!(!b.is_null());
        // Descriptor with NULL name — build() / encode_into() must fail.
        let descs = [sensor_msgs_point_field_elem_t {
            name: std::ptr::null(),
            offset: 0,
            datatype: point_field::FLOAT32,
            count: 1,
        }];
        assert_eq!(
            sensor_msgs_point_cloud2_builder_set_fields(b, descs.as_ptr(), descs.len()),
            0
        );
        let mut buf = [0u8; 1024];
        let mut out_len: usize = 0;
        errno::set_errno(errno::Errno(0));
        let rc = sensor_msgs_point_cloud2_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        );
        assert_eq!(rc, -1);
        assert_eq!(test_errno(), libc::EINVAL);
        sensor_msgs_point_cloud2_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_detect_builder_boxes_null_label_fails_at_build() {
    unsafe {
        let b = edgefirst_msgs_detect_builder_new();
        assert!(!b.is_null());
        let descs = [edgefirst_msgs_detect_box_elem_t {
            center_x: 0.0,
            center_y: 0.0,
            width: 1.0,
            height: 1.0,
            label: std::ptr::null(),
            score: 0.5,
            distance: 0.0,
            speed: 0.0,
            track_id: std::ptr::null(),
            track_lifetime: 0,
            track_created_sec: 0,
            track_created_nanosec: 0,
        }];
        assert_eq!(
            edgefirst_msgs_detect_builder_set_boxes(b, descs.as_ptr(), descs.len()),
            0
        );
        let mut buf = [0u8; 1024];
        let mut out_len: usize = 0;
        errno::set_errno(errno::Errno(0));
        let rc =
            edgefirst_msgs_detect_builder_encode_into(b, buf.as_mut_ptr(), buf.len(), &mut out_len);
        assert_eq!(rc, -1);
        assert_eq!(test_errno(), libc::EINVAL);
        edgefirst_msgs_detect_builder_free(b);
    }
}

// ── nav_msgs + sensor_msgs (DE-2781) builders / Path iterator ────────

enum sensor_msgs_time_reference_builder_t {}
enum nav_msgs_grid_cells_builder_t {}
enum nav_msgs_occupancy_grid_builder_t {}
enum nav_msgs_path_builder_t {}
enum nav_msgs_path_t {}
enum nav_msgs_path_iter_t {}

extern "C" {
    // TimeReference builder
    fn sensor_msgs_time_reference_builder_new() -> *mut sensor_msgs_time_reference_builder_t;
    fn sensor_msgs_time_reference_builder_free(b: *mut sensor_msgs_time_reference_builder_t);
    fn sensor_msgs_time_reference_builder_set_stamp(
        b: *mut sensor_msgs_time_reference_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn sensor_msgs_time_reference_builder_set_frame_id(
        b: *mut sensor_msgs_time_reference_builder_t,
        s: *const c_char,
    ) -> i32;
    fn sensor_msgs_time_reference_builder_set_time_ref(
        b: *mut sensor_msgs_time_reference_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn sensor_msgs_time_reference_builder_set_source(
        b: *mut sensor_msgs_time_reference_builder_t,
        s: *const c_char,
    ) -> i32;
    fn sensor_msgs_time_reference_builder_encode_into(
        b: *mut sensor_msgs_time_reference_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // GridCells builder
    fn nav_msgs_grid_cells_builder_new() -> *mut nav_msgs_grid_cells_builder_t;
    fn nav_msgs_grid_cells_builder_free(b: *mut nav_msgs_grid_cells_builder_t);
    fn nav_msgs_grid_cells_builder_set_stamp(
        b: *mut nav_msgs_grid_cells_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn nav_msgs_grid_cells_builder_set_frame_id(
        b: *mut nav_msgs_grid_cells_builder_t,
        s: *const c_char,
    ) -> i32;
    fn nav_msgs_grid_cells_builder_set_cell_width(b: *mut nav_msgs_grid_cells_builder_t, v: f32);
    fn nav_msgs_grid_cells_builder_set_cell_height(b: *mut nav_msgs_grid_cells_builder_t, v: f32);
    fn nav_msgs_grid_cells_builder_set_cells(
        b: *mut nav_msgs_grid_cells_builder_t,
        xyz: *const f64,
        count: usize,
    ) -> i32;
    fn nav_msgs_grid_cells_builder_encode_into(
        b: *mut nav_msgs_grid_cells_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // OccupancyGrid builder
    fn nav_msgs_occupancy_grid_builder_new() -> *mut nav_msgs_occupancy_grid_builder_t;
    fn nav_msgs_occupancy_grid_builder_free(b: *mut nav_msgs_occupancy_grid_builder_t);
    fn nav_msgs_occupancy_grid_builder_set_stamp(
        b: *mut nav_msgs_occupancy_grid_builder_t,
        sec: i32,
        nsec: u32,
    );
    fn nav_msgs_occupancy_grid_builder_set_frame_id(
        b: *mut nav_msgs_occupancy_grid_builder_t,
        s: *const c_char,
    ) -> i32;
    #[allow(clippy::too_many_arguments)]
    fn nav_msgs_occupancy_grid_builder_set_info(
        b: *mut nav_msgs_occupancy_grid_builder_t,
        map_load_time_sec: i32,
        map_load_time_nanosec: u32,
        resolution: f32,
        width: u32,
        height: u32,
        origin_px: f64,
        origin_py: f64,
        origin_pz: f64,
        origin_ox: f64,
        origin_oy: f64,
        origin_oz: f64,
        origin_ow: f64,
    );
    fn nav_msgs_occupancy_grid_builder_set_data(
        b: *mut nav_msgs_occupancy_grid_builder_t,
        data: *const i8,
        len: usize,
    ) -> i32;
    fn nav_msgs_occupancy_grid_builder_encode_into(
        b: *mut nav_msgs_occupancy_grid_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // Path builder
    fn nav_msgs_path_builder_new() -> *mut nav_msgs_path_builder_t;
    fn nav_msgs_path_builder_free(b: *mut nav_msgs_path_builder_t);
    fn nav_msgs_path_builder_set_stamp(b: *mut nav_msgs_path_builder_t, sec: i32, nsec: u32);
    fn nav_msgs_path_builder_set_frame_id(b: *mut nav_msgs_path_builder_t, s: *const c_char)
        -> i32;
    #[allow(clippy::too_many_arguments)]
    fn nav_msgs_path_builder_add_pose(
        b: *mut nav_msgs_path_builder_t,
        sec: i32,
        nsec: u32,
        frame_id: *const c_char,
        px: f64,
        py: f64,
        pz: f64,
        ox: f64,
        oy: f64,
        oz: f64,
        ow: f64,
    ) -> i32;
    fn nav_msgs_path_builder_encode_into(
        b: *mut nav_msgs_path_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;

    // Path view + iterator
    fn nav_msgs_path_from_cdr(data: *const u8, len: usize) -> *mut nav_msgs_path_t;
    fn nav_msgs_path_free(view: *mut nav_msgs_path_t);
    fn nav_msgs_path_get_len(view: *const nav_msgs_path_t) -> usize;
    #[allow(clippy::too_many_arguments)]
    fn nav_msgs_path_get_pose(
        view: *const nav_msgs_path_t,
        index: usize,
        stamp_sec: *mut i32,
        stamp_nanosec: *mut u32,
        pose_frame_id: *mut *const c_char,
        px: *mut f64,
        py: *mut f64,
        pz: *mut f64,
        ox: *mut f64,
        oy: *mut f64,
        oz: *mut f64,
        ow: *mut f64,
    ) -> i32;
    fn nav_msgs_path_iter_new(view: *const nav_msgs_path_t) -> *mut nav_msgs_path_iter_t;
    #[allow(clippy::too_many_arguments)]
    fn nav_msgs_path_iter_next(
        it: *mut nav_msgs_path_iter_t,
        out_sec: *mut i32,
        out_nanosec: *mut u32,
        out_frame_id: *mut *const c_char,
        out_px: *mut f64,
        out_py: *mut f64,
        out_pz: *mut f64,
        out_ox: *mut f64,
        out_oy: *mut f64,
        out_oz: *mut f64,
        out_ow: *mut f64,
    ) -> i32;
    fn nav_msgs_path_iter_free(it: *mut nav_msgs_path_iter_t);
}

#[test]
fn sensor_msgs_time_reference_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = sensor_msgs_time_reference_builder_new();
        assert!(!b.is_null());
        sensor_msgs_time_reference_builder_set_stamp(b, 12, 34);
        let frame = CString::new("gps_time").unwrap();
        assert_eq!(
            sensor_msgs_time_reference_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        sensor_msgs_time_reference_builder_set_time_ref(b, 1_700_000_000, 500);
        let src = CString::new("gpsd").unwrap();
        assert_eq!(
            sensor_msgs_time_reference_builder_set_source(b, src.as_ptr()),
            0
        );

        let mut buf = [0u8; 256];
        let mut out_len: usize = 0;
        let rc = sensor_msgs_time_reference_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        );
        assert_eq!(rc, 0);

        let via_rust = sensor_msgs::TimeReference::builder()
            .stamp(Time::new(12, 34))
            .frame_id("gps_time")
            .time_ref(Time::new(1_700_000_000, 500))
            .source("gpsd")
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        sensor_msgs_time_reference_builder_free(b);
        sensor_msgs_time_reference_builder_free(std::ptr::null_mut());
    }
}

#[test]
fn nav_msgs_grid_cells_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = nav_msgs_grid_cells_builder_new();
        assert!(!b.is_null());
        nav_msgs_grid_cells_builder_set_stamp(b, 5, 6);
        let frame = CString::new("map").unwrap();
        assert_eq!(
            nav_msgs_grid_cells_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        nav_msgs_grid_cells_builder_set_cell_width(b, 0.5);
        nav_msgs_grid_cells_builder_set_cell_height(b, 0.25);
        // Three cell centres packed as (x, y, z) f64 triples.
        let xyz: [f64; 9] = [1.0, 2.0, 0.0, 3.0, 4.0, 0.0, -5.0, 6.5, 0.0];
        assert_eq!(nav_msgs_grid_cells_builder_set_cells(b, xyz.as_ptr(), 3), 0);

        let mut buf = [0u8; 256];
        let mut out_len: usize = 0;
        let rc =
            nav_msgs_grid_cells_builder_encode_into(b, buf.as_mut_ptr(), buf.len(), &mut out_len);
        assert_eq!(rc, 0);

        let cells = [
            Point {
                x: 1.0,
                y: 2.0,
                z: 0.0,
            },
            Point {
                x: 3.0,
                y: 4.0,
                z: 0.0,
            },
            Point {
                x: -5.0,
                y: 6.5,
                z: 0.0,
            },
        ];
        let via_rust = nav_msgs::GridCells::builder()
            .stamp(Time::new(5, 6))
            .frame_id("map")
            .cell_width(0.5)
            .cell_height(0.25)
            .cells(&cells)
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        nav_msgs_grid_cells_builder_free(b);
    }
}

#[test]
fn nav_msgs_occupancy_grid_builder_encode_into_matches_rust_builder() {
    unsafe {
        let b = nav_msgs_occupancy_grid_builder_new();
        assert!(!b.is_null());
        nav_msgs_occupancy_grid_builder_set_stamp(b, 7, 8);
        let frame = CString::new("map").unwrap();
        assert_eq!(
            nav_msgs_occupancy_grid_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        nav_msgs_occupancy_grid_builder_set_info(
            b, 100, 200, 0.05, 4, 2, -1.0, -2.0, 0.0, 0.0, 0.0, 0.0, 1.0,
        );
        let data: [i8; 8] = [0, 100, -1, 50, 0, 0, 100, -1];
        assert_eq!(
            nav_msgs_occupancy_grid_builder_set_data(b, data.as_ptr(), data.len()),
            0
        );

        let mut buf = [0u8; 256];
        let mut out_len: usize = 0;
        let rc = nav_msgs_occupancy_grid_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        );
        assert_eq!(rc, 0);

        let info = MapMetaData {
            map_load_time: Time::new(100, 200),
            resolution: 0.05,
            width: 4,
            height: 2,
            origin: Pose {
                position: Point {
                    x: -1.0,
                    y: -2.0,
                    z: 0.0,
                },
                orientation: Quaternion {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                    w: 1.0,
                },
            },
        };
        let via_rust = nav_msgs::OccupancyGrid::builder()
            .stamp(Time::new(7, 8))
            .frame_id("map")
            .info(info)
            .data(&data)
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

        nav_msgs_occupancy_grid_builder_free(b);
    }
}

/// Build a Path via the C builder. The poses are deliberately given
/// per-element frame_ids of varying length to exercise the variable-length
/// sequence layout.
unsafe fn build_sample_path_cdr() -> Vec<u8> {
    let b = nav_msgs_path_builder_new();
    assert!(!b.is_null());
    nav_msgs_path_builder_set_stamp(b, 9, 10);
    let frame = CString::new("odom").unwrap();
    assert_eq!(nav_msgs_path_builder_set_frame_id(b, frame.as_ptr()), 0);

    let fids = ["a", "frame_two", "third"];
    for (i, fid) in fids.iter().enumerate() {
        let c = CString::new(*fid).unwrap();
        let k = i as f64;
        assert_eq!(
            nav_msgs_path_builder_add_pose(
                b,
                100 + i as i32,
                i as u32,
                c.as_ptr(),
                k,
                k + 1.0,
                k + 2.0,
                0.0,
                0.0,
                0.0,
                1.0,
            ),
            0
        );
    }

    let mut buf = [0u8; 1024];
    let mut out_len: usize = 0;
    let rc = nav_msgs_path_builder_encode_into(b, buf.as_mut_ptr(), buf.len(), &mut out_len);
    assert_eq!(rc, 0);
    nav_msgs_path_builder_free(b);
    buf[..out_len].to_vec()
}

#[test]
fn nav_msgs_path_builder_encode_into_matches_rust_builder() {
    unsafe {
        let bytes = build_sample_path_cdr();

        let poses = [
            (
                Time::new(100, 0),
                "a",
                Pose {
                    position: Point {
                        x: 0.0,
                        y: 1.0,
                        z: 2.0,
                    },
                    orientation: Quaternion {
                        x: 0.0,
                        y: 0.0,
                        z: 0.0,
                        w: 1.0,
                    },
                },
            ),
            (
                Time::new(101, 1),
                "frame_two",
                Pose {
                    position: Point {
                        x: 1.0,
                        y: 2.0,
                        z: 3.0,
                    },
                    orientation: Quaternion {
                        x: 0.0,
                        y: 0.0,
                        z: 0.0,
                        w: 1.0,
                    },
                },
            ),
            (
                Time::new(102, 2),
                "third",
                Pose {
                    position: Point {
                        x: 2.0,
                        y: 3.0,
                        z: 4.0,
                    },
                    orientation: Quaternion {
                        x: 0.0,
                        y: 0.0,
                        z: 0.0,
                        w: 1.0,
                    },
                },
            ),
        ];
        let via_rust = nav_msgs::Path::builder()
            .stamp(Time::new(9, 10))
            .frame_id("odom")
            .poses(&poses)
            .build()
            .expect("rust builder.build()");
        assert_eq!(bytes.as_slice(), via_rust.as_cdr());
    }
}

#[test]
fn nav_msgs_path_iter_matches_get_pose() {
    unsafe {
        let bytes = build_sample_path_cdr();
        let view = nav_msgs_path_from_cdr(bytes.as_ptr(), bytes.len());
        assert!(!view.is_null());
        let len = nav_msgs_path_get_len(view);
        assert_eq!(len, 3);

        let it = nav_msgs_path_iter_new(view);
        assert!(!it.is_null());

        for i in 0..len {
            // Reference values via the O(n)-per-call indexed accessor.
            let (mut gp_sec, mut gp_nsec) = (0i32, 0u32);
            let mut gp_fid: *const c_char = std::ptr::null();
            let (mut gpx, mut gpy, mut gpz) = (0f64, 0f64, 0f64);
            let (mut gox, mut goy, mut goz, mut gow) = (0f64, 0f64, 0f64, 0f64);
            let rc_get = nav_msgs_path_get_pose(
                view,
                i,
                &mut gp_sec,
                &mut gp_nsec,
                &mut gp_fid,
                &mut gpx,
                &mut gpy,
                &mut gpz,
                &mut gox,
                &mut goy,
                &mut goz,
                &mut gow,
            );
            assert_eq!(rc_get, 0);

            // Same element via the single-pass cursor.
            let (mut it_sec, mut it_nsec) = (0i32, 0u32);
            let mut it_fid: *const c_char = std::ptr::null();
            let (mut ipx, mut ipy, mut ipz) = (0f64, 0f64, 0f64);
            let (mut iox, mut ioy, mut ioz, mut iow) = (0f64, 0f64, 0f64, 0f64);
            let rc_iter = nav_msgs_path_iter_next(
                it,
                &mut it_sec,
                &mut it_nsec,
                &mut it_fid,
                &mut ipx,
                &mut ipy,
                &mut ipz,
                &mut iox,
                &mut ioy,
                &mut ioz,
                &mut iow,
            );
            assert_eq!(rc_iter, 1, "iterator exhausted early at {i}");

            assert_eq!((gp_sec, gp_nsec), (it_sec, it_nsec));
            assert_eq!((gpx, gpy, gpz), (ipx, ipy, ipz));
            assert_eq!((gox, goy, goz, gow), (iox, ioy, ioz, iow));
            let gp_str = std::ffi::CStr::from_ptr(gp_fid).to_str().unwrap();
            let it_str = std::ffi::CStr::from_ptr(it_fid).to_str().unwrap();
            assert_eq!(gp_str, it_str);
        }

        // Cursor is now exhausted: returns 0 and does not advance.
        let rc_end = nav_msgs_path_iter_next(
            it,
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
        );
        assert_eq!(rc_end, 0);

        nav_msgs_path_iter_free(it);
        nav_msgs_path_free(view);

        // NULL iterator → 0 with EINVAL.
        errno::set_errno(errno::Errno(0));
        let rc_null = nav_msgs_path_iter_next(
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
        );
        assert_eq!(rc_null, 0);
        assert_eq!(test_errno(), libc::EINVAL);
        // free NULL is a no-op.
        nav_msgs_path_iter_free(std::ptr::null_mut());
    }
}
