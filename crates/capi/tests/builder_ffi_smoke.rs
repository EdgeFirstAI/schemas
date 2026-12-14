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
use edgefirst_schemas::edgefirst_msgs::{self, Date, DetectBoxView, MaskView};
use edgefirst_schemas::foxglove_msgs::{
    self, FoxgloveCircleAnnotations, FoxgloveColor, FoxglovePoint2, FoxglovePointAnnotationView,
    FoxgloveTextAnnotationView,
};
use edgefirst_schemas::geometry_msgs::{Point, Pose, Quaternion, Vector3};
use edgefirst_schemas::nav_msgs::{self, MapMetaData};
use edgefirst_schemas::sensor_msgs::{
    self, point_field, NavSatStatus, PointFieldView, RegionOfInterest,
};
use edgefirst_schemas::std_msgs;
use std::ffi::CString;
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

#[test]
fn edgefirst_msgs_costmap_status_builder_encode_into_matches_rust_builder() {
    use edgefirst_msgs::costmap_status as cs;
    unsafe {
        let b = edgefirst_msgs_costmap_status_builder_new();
        assert!(!b.is_null());
        edgefirst_msgs_costmap_status_builder_set_stamp(b, 5, 6);
        let frame = CString::new("map").unwrap();
        assert_eq!(
            edgefirst_msgs_costmap_status_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        edgefirst_msgs_costmap_status_builder_set_reset_stamp(b, 1, 2);
        edgefirst_msgs_costmap_status_builder_set_scans_processed(b, 100);
        edgefirst_msgs_costmap_status_builder_set_scans_skipped(b, 4);
        edgefirst_msgs_costmap_status_builder_set_scans_dropped(b, 3);
        edgefirst_msgs_costmap_status_builder_set_class_misses(b, 2);
        edgefirst_msgs_costmap_status_builder_set_conflicts(b, 9);
        edgefirst_msgs_costmap_status_builder_set_flags(b, cs::FLAG_SINGLE_SCAN);
        edgefirst_msgs_costmap_status_builder_set_trusted_range(b, 8.5);
        edgefirst_msgs_costmap_status_builder_set_pose_source(b, cs::POSE_SOURCE_ODOMETRY);
        edgefirst_msgs_costmap_status_builder_set_source_mode(b, cs::SOURCE_LIDAR);
        edgefirst_msgs_costmap_status_builder_set_lidar_health(b, cs::HEALTH_OK);
        edgefirst_msgs_costmap_status_builder_set_camera_health(b, cs::HEALTH_MISSING);
        edgefirst_msgs_costmap_status_builder_set_imu_health(b, cs::HEALTH_STALE);

        let mut buf = [0u8; 256];
        let mut out_len: usize = 0;
        let rc = edgefirst_msgs_costmap_status_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        );
        assert_eq!(rc, 0);

        let via_rust = edgefirst_msgs::CostmapStatus::builder()
            .stamp(Time::new(5, 6))
            .frame_id("map")
            .reset_stamp(Time::new(1, 2))
            .scans_processed(100)
            .scans_skipped(4)
            .scans_dropped(3)
            .class_misses(2)
            .conflicts(9)
            .flags(cs::FLAG_SINGLE_SCAN)
            .trusted_range(8.5)
            .pose_source(cs::POSE_SOURCE_ODOMETRY)
            .source_mode(cs::SOURCE_LIDAR)
            .lidar_health(cs::HEALTH_OK)
            .camera_health(cs::HEALTH_MISSING)
            .imu_health(cs::HEALTH_STALE)
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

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

        edgefirst_msgs_costmap_status_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_costmap_status_builder_defaults_match_rust_builder() {
    unsafe {
        let b = edgefirst_msgs_costmap_status_builder_new();
        let mut buf = [0u8; 256];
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
        let via_rust = edgefirst_msgs::CostmapStatus::builder().build().unwrap();
        assert_eq!(&buf[..out_len], via_rust.as_cdr());
        edgefirst_msgs_costmap_status_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_planner_status_builder_encode_into_matches_rust_builder() {
    use edgefirst_msgs::planner_status as ps;
    unsafe {
        let b = edgefirst_msgs_planner_status_builder_new();
        assert!(!b.is_null());
        edgefirst_msgs_planner_status_builder_set_stamp(b, 7, 8);
        let frame = CString::new("odom").unwrap();
        assert_eq!(
            edgefirst_msgs_planner_status_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        edgefirst_msgs_planner_status_builder_set_reset_stamp(b, 3, 4);
        edgefirst_msgs_planner_status_builder_set_plans(b, 55);
        edgefirst_msgs_planner_status_builder_set_failed_checks(b, 6);
        edgefirst_msgs_planner_status_builder_set_inputs_skipped(b, 1);
        edgefirst_msgs_planner_status_builder_set_known_free_length(b, 4.75);
        edgefirst_msgs_planner_status_builder_set_speed_limit(b, 1.5);
        edgefirst_msgs_planner_status_builder_set_time_to_collision(b, f32::NAN);
        edgefirst_msgs_planner_status_builder_set_state(b, ps::STATE_FOLLOWING);
        edgefirst_msgs_planner_status_builder_set_speed_limit_term(b, ps::TERM_CLEARANCE);

        let mut buf = [0u8; 256];
        let mut out_len: usize = 0;
        let rc = edgefirst_msgs_planner_status_builder_encode_into(
            b,
            buf.as_mut_ptr(),
            buf.len(),
            &mut out_len,
        );
        assert_eq!(rc, 0);

        let via_rust = edgefirst_msgs::PlannerStatus::builder()
            .stamp(Time::new(7, 8))
            .frame_id("odom")
            .reset_stamp(Time::new(3, 4))
            .plans(55)
            .failed_checks(6)
            .inputs_skipped(1)
            .known_free_length(4.75)
            .speed_limit(1.5)
            .time_to_collision(f32::NAN)
            .state(ps::STATE_FOLLOWING)
            .speed_limit_term(ps::TERM_CLEARANCE)
            .build()
            .expect("rust builder.build()");
        assert_eq!(&buf[..out_len], via_rust.as_cdr());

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

        edgefirst_msgs_planner_status_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_planner_status_builder_defaults_match_rust_builder() {
    unsafe {
        let b = edgefirst_msgs_planner_status_builder_new();
        let mut buf = [0u8; 256];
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
        let via_rust = edgefirst_msgs::PlannerStatus::builder().build().unwrap();
        assert_eq!(&buf[..out_len], via_rust.as_cdr());
        edgefirst_msgs_planner_status_builder_free(b);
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
