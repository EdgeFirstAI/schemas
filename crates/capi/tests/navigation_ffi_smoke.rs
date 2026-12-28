// SPDX-License-Identifier: Apache-2.0
// Copyright © 2026 Au-Zone Technologies. All Rights Reserved.

//! Smoke tests for the C FFI of the navigation types of `edgefirst_msgs`:
//! `Reason`, `Target`, `CostmapStatus`, `PlannerStatus`, `ControllerStatus`,
//! `ObstacleTrack`, `ObstacleTrackArray`, `SurfaceGrid` and `LidarInfo`.
//!
//! Views are checked against the golden CDR fixtures under
//! `testdata/cdr/edgefirst_msgs/`; the builders of `Reason`, `Target`,
//! `ObstacleTrack`, `ObstacleTrackArray`, `SurfaceGrid` and `LidarInfo` must
//! reproduce the same fixtures byte for byte, and their in-place setters and
//! NULL and error paths are covered. The `CostmapStatus`, `PlannerStatus` and `ControllerStatus`
//! builders and in-place setters are covered in `builder_ffi_smoke.rs` and
//! `in_place_setters_smoke.rs`.

#![allow(non_camel_case_types)]

// Compiled as an in-crate unit test module (see src/lib.rs), so the crate's
// `#[no_mangle]` FFI exports are defined in this same test binary and the
// `extern "C"` declarations below bind to them directly.

use edgefirst_schemas::builtin_interfaces::Time;
use edgefirst_schemas::edgefirst_msgs::{
    self, controller_status, costmap_status, lidar_info, obstacle_track, planner_status, reason,
    surface_grid, target, ObstacleTrackView, PointSeq, ReasonView, TargetView,
};
use edgefirst_schemas::geometry_msgs::{Point, Vector3};
use std::ffi::{CStr, CString};
use std::mem::MaybeUninit;
use std::os::raw::c_char;
use std::ptr;

enum edgefirst_msgs_reason_t {}
enum edgefirst_msgs_reason_builder_t {}
enum edgefirst_msgs_target_t {}
enum edgefirst_msgs_target_builder_t {}
enum edgefirst_msgs_costmap_status_t {}
enum edgefirst_msgs_planner_status_t {}
enum edgefirst_msgs_controller_status_t {}
enum edgefirst_msgs_obstacle_track_t {}
enum edgefirst_msgs_obstacle_track_builder_t {}
enum edgefirst_msgs_obstacle_track_array_t {}
enum edgefirst_msgs_obstacle_track_array_builder_t {}
enum edgefirst_msgs_surface_grid_t {}
enum edgefirst_msgs_surface_grid_builder_t {}
enum edgefirst_msgs_lidar_info_t {}
enum edgefirst_msgs_lidar_info_builder_t {}

/// C-POD descriptor for an `ObstacleTrack`.
#[repr(C)]
struct edgefirst_msgs_obstacle_track_elem_t {
    id: u32,
    camera_track_id: u32,
    state: u8,
    sources: u8,
    dynamic: bool,
    label: *const c_char,
    confidence: f32,
    position_x: f64,
    position_y: f64,
    position_z: f64,
    velocity_x: f64,
    velocity_y: f64,
    velocity_z: f64,
    position_covariance: [f32; 4],
    velocity_covariance: [f32; 4],
    radius: f32,
    expected_radius: f32,
    length: f32,
    width: f32,
    heading: f32,
    height: f32,
    points: u32,
    age: f32,
    unseen: f32,
    prediction_step: f32,
    prediction: *const f64,
    prediction_count: usize,
    prediction_sigma: *const f32,
    prediction_sigma_count: usize,
}

extern "C" {
    fn edgefirst_msgs_reason_from_cdr(data: *const u8, len: usize) -> *mut edgefirst_msgs_reason_t;
    fn edgefirst_msgs_reason_free(view: *mut edgefirst_msgs_reason_t);
    fn edgefirst_msgs_reason_get_code(view: *const edgefirst_msgs_reason_t) -> u16;
    fn edgefirst_msgs_reason_get_subject(view: *const edgefirst_msgs_reason_t) -> u8;
    fn edgefirst_msgs_reason_get_motion(view: *const edgefirst_msgs_reason_t) -> u8;
    fn edgefirst_msgs_reason_get_side(view: *const edgefirst_msgs_reason_t) -> u8;
    fn edgefirst_msgs_reason_get_label(view: *const edgefirst_msgs_reason_t) -> *const c_char;
    fn edgefirst_msgs_reason_get_subject_id(view: *const edgefirst_msgs_reason_t) -> u32;
    fn edgefirst_msgs_reason_get_position(
        view: *const edgefirst_msgs_reason_t,
        x: *mut f64,
        y: *mut f64,
        z: *mut f64,
    );
    fn edgefirst_msgs_reason_get_distance(view: *const edgefirst_msgs_reason_t) -> f32;
    fn edgefirst_msgs_reason_get_along(view: *const edgefirst_msgs_reason_t) -> f32;
    fn edgefirst_msgs_reason_get_time_in(view: *const edgefirst_msgs_reason_t) -> f32;
    fn edgefirst_msgs_reason_get_time_out(view: *const edgefirst_msgs_reason_t) -> f32;
    fn edgefirst_msgs_reason_get_eta(view: *const edgefirst_msgs_reason_t) -> f32;
    fn edgefirst_msgs_reason_get_value(view: *const edgefirst_msgs_reason_t) -> f32;
    fn edgefirst_msgs_reason_get_limit(view: *const edgefirst_msgs_reason_t) -> f32;
    fn edgefirst_msgs_target_from_cdr(data: *const u8, len: usize) -> *mut edgefirst_msgs_target_t;
    fn edgefirst_msgs_target_free(view: *mut edgefirst_msgs_target_t);
    fn edgefirst_msgs_target_get_stamp_sec(view: *const edgefirst_msgs_target_t) -> i32;
    fn edgefirst_msgs_target_get_stamp_nanosec(view: *const edgefirst_msgs_target_t) -> u32;
    fn edgefirst_msgs_target_get_frame_id(view: *const edgefirst_msgs_target_t) -> *const c_char;
    fn edgefirst_msgs_target_get_id(view: *const edgefirst_msgs_target_t) -> u32;
    fn edgefirst_msgs_target_get_state(view: *const edgefirst_msgs_target_t) -> u8;
    fn edgefirst_msgs_target_get_sources(view: *const edgefirst_msgs_target_t) -> u8;
    fn edgefirst_msgs_target_get_label(view: *const edgefirst_msgs_target_t) -> *const c_char;
    fn edgefirst_msgs_target_get_confidence(view: *const edgefirst_msgs_target_t) -> f32;
    fn edgefirst_msgs_target_get_track_id(view: *const edgefirst_msgs_target_t) -> u32;
    fn edgefirst_msgs_target_get_position(
        view: *const edgefirst_msgs_target_t,
        x: *mut f64,
        y: *mut f64,
        z: *mut f64,
    );
    fn edgefirst_msgs_target_get_velocity(
        view: *const edgefirst_msgs_target_t,
        x: *mut f64,
        y: *mut f64,
        z: *mut f64,
    );
    fn edgefirst_msgs_target_get_position_covariance(
        view: *const edgefirst_msgs_target_t,
        out: *mut f32,
    );
    fn edgefirst_msgs_target_get_radius(view: *const edgefirst_msgs_target_t) -> f32;
    fn edgefirst_msgs_target_get_standoff(view: *const edgefirst_msgs_target_t) -> f32;
    fn edgefirst_msgs_target_get_unseen(view: *const edgefirst_msgs_target_t) -> f32;
    fn edgefirst_msgs_target_as_cdr(
        view: *const edgefirst_msgs_target_t,
        out_len: *mut usize,
    ) -> *const u8;
    fn edgefirst_msgs_target_builder_new() -> *mut edgefirst_msgs_target_builder_t;
    fn edgefirst_msgs_target_builder_free(b: *mut edgefirst_msgs_target_builder_t);
    fn edgefirst_msgs_target_builder_set_stamp(
        b: *mut edgefirst_msgs_target_builder_t,
        sec: i32,
        nanosec: u32,
    );
    fn edgefirst_msgs_target_builder_set_frame_id(
        b: *mut edgefirst_msgs_target_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_target_builder_set_id(b: *mut edgefirst_msgs_target_builder_t, v: u32);
    fn edgefirst_msgs_target_builder_set_state(b: *mut edgefirst_msgs_target_builder_t, v: u8);
    fn edgefirst_msgs_target_builder_set_sources(b: *mut edgefirst_msgs_target_builder_t, v: u8);
    fn edgefirst_msgs_target_builder_set_label(
        b: *mut edgefirst_msgs_target_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_target_builder_set_confidence(
        b: *mut edgefirst_msgs_target_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_target_builder_set_track_id(b: *mut edgefirst_msgs_target_builder_t, v: u32);
    fn edgefirst_msgs_target_builder_set_position(
        b: *mut edgefirst_msgs_target_builder_t,
        x: f64,
        y: f64,
        z: f64,
    );
    fn edgefirst_msgs_target_builder_set_velocity(
        b: *mut edgefirst_msgs_target_builder_t,
        x: f64,
        y: f64,
        z: f64,
    );
    fn edgefirst_msgs_target_builder_set_position_covariance(
        b: *mut edgefirst_msgs_target_builder_t,
        cov: *const f32,
    ) -> i32;
    fn edgefirst_msgs_target_builder_set_radius(b: *mut edgefirst_msgs_target_builder_t, v: f32);
    fn edgefirst_msgs_target_builder_set_standoff(b: *mut edgefirst_msgs_target_builder_t, v: f32);
    fn edgefirst_msgs_target_builder_set_unseen(b: *mut edgefirst_msgs_target_builder_t, v: f32);
    fn edgefirst_msgs_target_builder_build(
        b: *mut edgefirst_msgs_target_builder_t,
        out_bytes: *mut *mut u8,
        out_len: *mut usize,
    ) -> i32;
    fn edgefirst_msgs_target_builder_encode_into(
        b: *mut edgefirst_msgs_target_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;
    fn edgefirst_msgs_target_set_stamp(buf: *mut u8, len: usize, sec: i32, nsec: u32) -> i32;
    fn edgefirst_msgs_target_set_id(buf: *mut u8, len: usize, v: u32) -> i32;
    fn edgefirst_msgs_target_set_state(buf: *mut u8, len: usize, v: u8) -> i32;
    fn edgefirst_msgs_target_set_sources(buf: *mut u8, len: usize, v: u8) -> i32;
    fn edgefirst_msgs_target_set_confidence(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_target_set_track_id(buf: *mut u8, len: usize, v: u32) -> i32;
    fn edgefirst_msgs_target_set_position(buf: *mut u8, len: usize, x: f64, y: f64, z: f64) -> i32;
    fn edgefirst_msgs_target_set_velocity(buf: *mut u8, len: usize, x: f64, y: f64, z: f64) -> i32;
    fn edgefirst_msgs_target_set_position_covariance(
        buf: *mut u8,
        len: usize,
        cov: *const f32,
    ) -> i32;
    fn edgefirst_msgs_target_set_radius(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_target_set_standoff(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_target_set_unseen(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_costmap_status_from_cdr(
        data: *const u8,
        len: usize,
    ) -> *mut edgefirst_msgs_costmap_status_t;
    fn edgefirst_msgs_costmap_status_free(view: *mut edgefirst_msgs_costmap_status_t);
    fn edgefirst_msgs_costmap_status_get_stamp_sec(
        view: *const edgefirst_msgs_costmap_status_t,
    ) -> i32;
    fn edgefirst_msgs_costmap_status_get_stamp_nanosec(
        view: *const edgefirst_msgs_costmap_status_t,
    ) -> u32;
    fn edgefirst_msgs_costmap_status_get_frame_id(
        view: *const edgefirst_msgs_costmap_status_t,
    ) -> *const c_char;
    fn edgefirst_msgs_costmap_status_get_reset_stamp_sec(
        view: *const edgefirst_msgs_costmap_status_t,
    ) -> i32;
    fn edgefirst_msgs_costmap_status_get_reset_stamp_nanosec(
        view: *const edgefirst_msgs_costmap_status_t,
    ) -> u32;
    fn edgefirst_msgs_costmap_status_get_scans_processed(
        view: *const edgefirst_msgs_costmap_status_t,
    ) -> u32;
    fn edgefirst_msgs_costmap_status_get_scans_skipped(
        view: *const edgefirst_msgs_costmap_status_t,
    ) -> u32;
    fn edgefirst_msgs_costmap_status_get_scans_dropped(
        view: *const edgefirst_msgs_costmap_status_t,
    ) -> u32;
    fn edgefirst_msgs_costmap_status_get_class_misses(
        view: *const edgefirst_msgs_costmap_status_t,
    ) -> u32;
    fn edgefirst_msgs_costmap_status_get_conflicts(
        view: *const edgefirst_msgs_costmap_status_t,
    ) -> u32;
    fn edgefirst_msgs_costmap_status_get_flags(view: *const edgefirst_msgs_costmap_status_t)
        -> u32;
    fn edgefirst_msgs_costmap_status_get_trusted_range(
        view: *const edgefirst_msgs_costmap_status_t,
    ) -> f32;
    fn edgefirst_msgs_costmap_status_get_pose_source(
        view: *const edgefirst_msgs_costmap_status_t,
    ) -> u8;
    fn edgefirst_msgs_costmap_status_get_source_mode(
        view: *const edgefirst_msgs_costmap_status_t,
    ) -> u8;
    fn edgefirst_msgs_costmap_status_get_lidar_health(
        view: *const edgefirst_msgs_costmap_status_t,
    ) -> u8;
    fn edgefirst_msgs_costmap_status_get_camera_health(
        view: *const edgefirst_msgs_costmap_status_t,
    ) -> u8;
    fn edgefirst_msgs_costmap_status_get_imu_health(
        view: *const edgefirst_msgs_costmap_status_t,
    ) -> u8;
    fn edgefirst_msgs_costmap_status_get_map_stamp_sec(
        view: *const edgefirst_msgs_costmap_status_t,
    ) -> i32;
    fn edgefirst_msgs_costmap_status_get_map_stamp_nanosec(
        view: *const edgefirst_msgs_costmap_status_t,
    ) -> u32;
    fn edgefirst_msgs_costmap_status_get_last_change(
        view: *const edgefirst_msgs_costmap_status_t,
    ) -> *const edgefirst_msgs_reason_t;
    fn edgefirst_msgs_costmap_status_get_last_change_stamp_sec(
        view: *const edgefirst_msgs_costmap_status_t,
    ) -> i32;
    fn edgefirst_msgs_costmap_status_get_last_change_stamp_nanosec(
        view: *const edgefirst_msgs_costmap_status_t,
    ) -> u32;
    fn edgefirst_msgs_costmap_status_get_blind_range(
        view: *const edgefirst_msgs_costmap_status_t,
    ) -> f32;
    fn edgefirst_msgs_costmap_status_get_tracks(
        view: *const edgefirst_msgs_costmap_status_t,
    ) -> u32;
    fn edgefirst_msgs_costmap_status_as_cdr(
        view: *const edgefirst_msgs_costmap_status_t,
        out_len: *mut usize,
    ) -> *const u8;
    fn edgefirst_msgs_planner_status_from_cdr(
        data: *const u8,
        len: usize,
    ) -> *mut edgefirst_msgs_planner_status_t;
    fn edgefirst_msgs_planner_status_free(view: *mut edgefirst_msgs_planner_status_t);
    fn edgefirst_msgs_planner_status_get_stamp_sec(
        view: *const edgefirst_msgs_planner_status_t,
    ) -> i32;
    fn edgefirst_msgs_planner_status_get_stamp_nanosec(
        view: *const edgefirst_msgs_planner_status_t,
    ) -> u32;
    fn edgefirst_msgs_planner_status_get_frame_id(
        view: *const edgefirst_msgs_planner_status_t,
    ) -> *const c_char;
    fn edgefirst_msgs_planner_status_get_reset_stamp_sec(
        view: *const edgefirst_msgs_planner_status_t,
    ) -> i32;
    fn edgefirst_msgs_planner_status_get_reset_stamp_nanosec(
        view: *const edgefirst_msgs_planner_status_t,
    ) -> u32;
    fn edgefirst_msgs_planner_status_get_plans(view: *const edgefirst_msgs_planner_status_t)
        -> u32;
    fn edgefirst_msgs_planner_status_get_failed_checks(
        view: *const edgefirst_msgs_planner_status_t,
    ) -> u32;
    fn edgefirst_msgs_planner_status_get_inputs_skipped(
        view: *const edgefirst_msgs_planner_status_t,
    ) -> u32;
    fn edgefirst_msgs_planner_status_get_known_free_length(
        view: *const edgefirst_msgs_planner_status_t,
    ) -> f32;
    fn edgefirst_msgs_planner_status_get_speed_limit(
        view: *const edgefirst_msgs_planner_status_t,
    ) -> f32;
    fn edgefirst_msgs_planner_status_get_time_to_collision(
        view: *const edgefirst_msgs_planner_status_t,
    ) -> f32;
    fn edgefirst_msgs_planner_status_get_state(view: *const edgefirst_msgs_planner_status_t) -> u8;
    fn edgefirst_msgs_planner_status_get_speed_limit_term(
        view: *const edgefirst_msgs_planner_status_t,
    ) -> u8;
    fn edgefirst_msgs_planner_status_get_changes(
        view: *const edgefirst_msgs_planner_status_t,
    ) -> u32;
    fn edgefirst_msgs_planner_status_get_reroutes(
        view: *const edgefirst_msgs_planner_status_t,
    ) -> u32;
    fn edgefirst_msgs_planner_status_get_holds(view: *const edgefirst_msgs_planner_status_t)
        -> u32;
    fn edgefirst_msgs_planner_status_get_length(
        view: *const edgefirst_msgs_planner_status_t,
    ) -> f32;
    fn edgefirst_msgs_planner_status_get_cost(view: *const edgefirst_msgs_planner_status_t) -> f32;
    fn edgefirst_msgs_planner_status_get_cause(
        view: *const edgefirst_msgs_planner_status_t,
    ) -> *const edgefirst_msgs_reason_t;
    fn edgefirst_msgs_planner_status_get_last_change(
        view: *const edgefirst_msgs_planner_status_t,
    ) -> *const edgefirst_msgs_reason_t;
    fn edgefirst_msgs_planner_status_get_last_change_stamp_sec(
        view: *const edgefirst_msgs_planner_status_t,
    ) -> i32;
    fn edgefirst_msgs_planner_status_get_last_change_stamp_nanosec(
        view: *const edgefirst_msgs_planner_status_t,
    ) -> u32;
    fn edgefirst_msgs_planner_status_get_advisories_len(
        view: *const edgefirst_msgs_planner_status_t,
    ) -> u32;
    fn edgefirst_msgs_planner_status_get_advisory(
        view: *const edgefirst_msgs_planner_status_t,
        index: u32,
    ) -> *const edgefirst_msgs_reason_t;
    fn edgefirst_msgs_planner_status_get_suggested_goal(
        view: *const edgefirst_msgs_planner_status_t,
        x: *mut f64,
        y: *mut f64,
        z: *mut f64,
    );
    fn edgefirst_msgs_planner_status_get_target(
        view: *const edgefirst_msgs_planner_status_t,
    ) -> *const edgefirst_msgs_target_t;
    fn edgefirst_msgs_planner_status_as_cdr(
        view: *const edgefirst_msgs_planner_status_t,
        out_len: *mut usize,
    ) -> *const u8;
    fn edgefirst_msgs_controller_status_from_cdr(
        data: *const u8,
        len: usize,
    ) -> *mut edgefirst_msgs_controller_status_t;
    fn edgefirst_msgs_controller_status_free(view: *mut edgefirst_msgs_controller_status_t);
    fn edgefirst_msgs_controller_status_get_stamp_sec(
        view: *const edgefirst_msgs_controller_status_t,
    ) -> i32;
    fn edgefirst_msgs_controller_status_get_stamp_nanosec(
        view: *const edgefirst_msgs_controller_status_t,
    ) -> u32;
    fn edgefirst_msgs_controller_status_get_frame_id(
        view: *const edgefirst_msgs_controller_status_t,
    ) -> *const c_char;
    fn edgefirst_msgs_controller_status_get_reset_stamp_sec(
        view: *const edgefirst_msgs_controller_status_t,
    ) -> i32;
    fn edgefirst_msgs_controller_status_get_reset_stamp_nanosec(
        view: *const edgefirst_msgs_controller_status_t,
    ) -> u32;
    fn edgefirst_msgs_controller_status_get_stops(
        view: *const edgefirst_msgs_controller_status_t,
    ) -> u32;
    fn edgefirst_msgs_controller_status_get_slowdowns(
        view: *const edgefirst_msgs_controller_status_t,
    ) -> u32;
    fn edgefirst_msgs_controller_status_get_waits(
        view: *const edgefirst_msgs_controller_status_t,
    ) -> u32;
    fn edgefirst_msgs_controller_status_get_blocks(
        view: *const edgefirst_msgs_controller_status_t,
    ) -> u32;
    fn edgefirst_msgs_controller_status_get_mode(
        view: *const edgefirst_msgs_controller_status_t,
    ) -> u8;
    fn edgefirst_msgs_controller_status_get_state(
        view: *const edgefirst_msgs_controller_status_t,
    ) -> u8;
    fn edgefirst_msgs_controller_status_get_owner(
        view: *const edgefirst_msgs_controller_status_t,
    ) -> u8;
    fn edgefirst_msgs_controller_status_get_robot_mode(
        view: *const edgefirst_msgs_controller_status_t,
    ) -> u8;
    fn edgefirst_msgs_controller_status_get_verdict(
        view: *const edgefirst_msgs_controller_status_t,
    ) -> u8;
    fn edgefirst_msgs_controller_status_get_speed_cap_term(
        view: *const edgefirst_msgs_controller_status_t,
    ) -> u8;
    fn edgefirst_msgs_controller_status_get_speed_cap(
        view: *const edgefirst_msgs_controller_status_t,
    ) -> f32;
    fn edgefirst_msgs_controller_status_get_free_distance(
        view: *const edgefirst_msgs_controller_status_t,
    ) -> f32;
    fn edgefirst_msgs_controller_status_get_cross_track_error(
        view: *const edgefirst_msgs_controller_status_t,
    ) -> f32;
    fn edgefirst_msgs_controller_status_get_goal_distance(
        view: *const edgefirst_msgs_controller_status_t,
    ) -> f32;
    fn edgefirst_msgs_controller_status_get_target_bearing(
        view: *const edgefirst_msgs_controller_status_t,
    ) -> f32;
    fn edgefirst_msgs_controller_status_get_requested(
        view: *const edgefirst_msgs_controller_status_t,
        lx: *mut f64,
        ly: *mut f64,
        lz: *mut f64,
        ax: *mut f64,
        ay: *mut f64,
        az: *mut f64,
    );
    fn edgefirst_msgs_controller_status_get_sent(
        view: *const edgefirst_msgs_controller_status_t,
        lx: *mut f64,
        ly: *mut f64,
        lz: *mut f64,
        ax: *mut f64,
        ay: *mut f64,
        az: *mut f64,
    );
    fn edgefirst_msgs_controller_status_get_measured(
        view: *const edgefirst_msgs_controller_status_t,
        lx: *mut f64,
        ly: *mut f64,
        lz: *mut f64,
        ax: *mut f64,
        ay: *mut f64,
        az: *mut f64,
    );
    fn edgefirst_msgs_controller_status_get_reason(
        view: *const edgefirst_msgs_controller_status_t,
    ) -> *const edgefirst_msgs_reason_t;
    fn edgefirst_msgs_controller_status_as_cdr(
        view: *const edgefirst_msgs_controller_status_t,
        out_len: *mut usize,
    ) -> *const u8;
    fn edgefirst_msgs_obstacle_track_from_cdr(
        data: *const u8,
        len: usize,
    ) -> *mut edgefirst_msgs_obstacle_track_t;
    fn edgefirst_msgs_obstacle_track_free(view: *mut edgefirst_msgs_obstacle_track_t);
    fn edgefirst_msgs_obstacle_track_get_id(view: *const edgefirst_msgs_obstacle_track_t) -> u32;
    fn edgefirst_msgs_obstacle_track_get_camera_track_id(
        view: *const edgefirst_msgs_obstacle_track_t,
    ) -> u32;
    fn edgefirst_msgs_obstacle_track_get_state(view: *const edgefirst_msgs_obstacle_track_t) -> u8;
    fn edgefirst_msgs_obstacle_track_get_sources(
        view: *const edgefirst_msgs_obstacle_track_t,
    ) -> u8;
    fn edgefirst_msgs_obstacle_track_get_dynamic(
        view: *const edgefirst_msgs_obstacle_track_t,
    ) -> bool;
    fn edgefirst_msgs_obstacle_track_get_label(
        view: *const edgefirst_msgs_obstacle_track_t,
    ) -> *const c_char;
    fn edgefirst_msgs_obstacle_track_get_confidence(
        view: *const edgefirst_msgs_obstacle_track_t,
    ) -> f32;
    fn edgefirst_msgs_obstacle_track_get_position(
        view: *const edgefirst_msgs_obstacle_track_t,
        x: *mut f64,
        y: *mut f64,
        z: *mut f64,
    );
    fn edgefirst_msgs_obstacle_track_get_velocity(
        view: *const edgefirst_msgs_obstacle_track_t,
        x: *mut f64,
        y: *mut f64,
        z: *mut f64,
    );
    fn edgefirst_msgs_obstacle_track_get_position_covariance(
        view: *const edgefirst_msgs_obstacle_track_t,
        out: *mut f32,
    );
    fn edgefirst_msgs_obstacle_track_get_velocity_covariance(
        view: *const edgefirst_msgs_obstacle_track_t,
        out: *mut f32,
    );
    fn edgefirst_msgs_obstacle_track_get_radius(
        view: *const edgefirst_msgs_obstacle_track_t,
    ) -> f32;
    fn edgefirst_msgs_obstacle_track_get_expected_radius(
        view: *const edgefirst_msgs_obstacle_track_t,
    ) -> f32;
    fn edgefirst_msgs_obstacle_track_get_length(
        view: *const edgefirst_msgs_obstacle_track_t,
    ) -> f32;
    fn edgefirst_msgs_obstacle_track_get_width(view: *const edgefirst_msgs_obstacle_track_t)
        -> f32;
    fn edgefirst_msgs_obstacle_track_get_heading(
        view: *const edgefirst_msgs_obstacle_track_t,
    ) -> f32;
    fn edgefirst_msgs_obstacle_track_get_height(
        view: *const edgefirst_msgs_obstacle_track_t,
    ) -> f32;
    fn edgefirst_msgs_obstacle_track_get_points(
        view: *const edgefirst_msgs_obstacle_track_t,
    ) -> u32;
    fn edgefirst_msgs_obstacle_track_get_age(view: *const edgefirst_msgs_obstacle_track_t) -> f32;
    fn edgefirst_msgs_obstacle_track_get_unseen(
        view: *const edgefirst_msgs_obstacle_track_t,
    ) -> f32;
    fn edgefirst_msgs_obstacle_track_get_prediction_step(
        view: *const edgefirst_msgs_obstacle_track_t,
    ) -> f32;
    fn edgefirst_msgs_obstacle_track_get_prediction_len(
        view: *const edgefirst_msgs_obstacle_track_t,
    ) -> u32;
    fn edgefirst_msgs_obstacle_track_get_prediction(
        view: *const edgefirst_msgs_obstacle_track_t,
        index: u32,
        x: *mut f64,
        y: *mut f64,
        z: *mut f64,
    ) -> i32;
    fn edgefirst_msgs_obstacle_track_get_prediction_sigma(
        view: *const edgefirst_msgs_obstacle_track_t,
        out_len: *mut usize,
    ) -> *const f32;
    fn edgefirst_msgs_obstacle_track_array_from_cdr(
        data: *const u8,
        len: usize,
    ) -> *mut edgefirst_msgs_obstacle_track_array_t;
    fn edgefirst_msgs_obstacle_track_array_free(view: *mut edgefirst_msgs_obstacle_track_array_t);
    fn edgefirst_msgs_obstacle_track_array_get_stamp_sec(
        view: *const edgefirst_msgs_obstacle_track_array_t,
    ) -> i32;
    fn edgefirst_msgs_obstacle_track_array_get_stamp_nanosec(
        view: *const edgefirst_msgs_obstacle_track_array_t,
    ) -> u32;
    fn edgefirst_msgs_obstacle_track_array_get_frame_id(
        view: *const edgefirst_msgs_obstacle_track_array_t,
    ) -> *const c_char;
    fn edgefirst_msgs_obstacle_track_array_get_tracks_len(
        view: *const edgefirst_msgs_obstacle_track_array_t,
    ) -> u32;
    fn edgefirst_msgs_obstacle_track_array_get_track(
        view: *const edgefirst_msgs_obstacle_track_array_t,
        index: u32,
    ) -> *const edgefirst_msgs_obstacle_track_t;
    fn edgefirst_msgs_obstacle_track_array_as_cdr(
        view: *const edgefirst_msgs_obstacle_track_array_t,
        out_len: *mut usize,
    ) -> *const u8;
    fn edgefirst_msgs_surface_grid_from_cdr(
        data: *const u8,
        len: usize,
    ) -> *mut edgefirst_msgs_surface_grid_t;
    fn edgefirst_msgs_surface_grid_free(view: *mut edgefirst_msgs_surface_grid_t);
    fn edgefirst_msgs_surface_grid_get_stamp_sec(view: *const edgefirst_msgs_surface_grid_t)
        -> i32;
    fn edgefirst_msgs_surface_grid_get_stamp_nanosec(
        view: *const edgefirst_msgs_surface_grid_t,
    ) -> u32;
    fn edgefirst_msgs_surface_grid_get_frame_id(
        view: *const edgefirst_msgs_surface_grid_t,
    ) -> *const c_char;
    fn edgefirst_msgs_surface_grid_get_info(
        view: *const edgefirst_msgs_surface_grid_t,
        map_load_time_sec: *mut i32,
        map_load_time_nanosec: *mut u32,
        resolution: *mut f32,
        width: *mut u32,
        height: *mut u32,
        origin_px: *mut f64,
        origin_py: *mut f64,
        origin_pz: *mut f64,
        origin_ox: *mut f64,
        origin_oy: *mut f64,
        origin_oz: *mut f64,
        origin_ow: *mut f64,
    );
    fn edgefirst_msgs_surface_grid_get_labels_len(
        view: *const edgefirst_msgs_surface_grid_t,
    ) -> u32;
    fn edgefirst_msgs_surface_grid_get_label(
        view: *const edgefirst_msgs_surface_grid_t,
        index: u32,
    ) -> *const c_char;
    fn edgefirst_msgs_surface_grid_get_cost(
        view: *const edgefirst_msgs_surface_grid_t,
        out_len: *mut usize,
    ) -> *const u8;
    fn edgefirst_msgs_surface_grid_get_data(
        view: *const edgefirst_msgs_surface_grid_t,
        out_len: *mut usize,
    ) -> *const u8;
    fn edgefirst_msgs_surface_grid_as_cdr(
        view: *const edgefirst_msgs_surface_grid_t,
        out_len: *mut usize,
    ) -> *const u8;
    fn edgefirst_msgs_lidar_info_from_cdr(
        data: *const u8,
        len: usize,
    ) -> *mut edgefirst_msgs_lidar_info_t;
    fn edgefirst_msgs_lidar_info_free(view: *mut edgefirst_msgs_lidar_info_t);
    fn edgefirst_msgs_lidar_info_get_stamp_sec(view: *const edgefirst_msgs_lidar_info_t) -> i32;
    fn edgefirst_msgs_lidar_info_get_stamp_nanosec(view: *const edgefirst_msgs_lidar_info_t)
        -> u32;
    fn edgefirst_msgs_lidar_info_get_frame_id(
        view: *const edgefirst_msgs_lidar_info_t,
    ) -> *const c_char;
    fn edgefirst_msgs_lidar_info_get_family(
        view: *const edgefirst_msgs_lidar_info_t,
    ) -> *const c_char;
    fn edgefirst_msgs_lidar_info_get_model(
        view: *const edgefirst_msgs_lidar_info_t,
    ) -> *const c_char;
    fn edgefirst_msgs_lidar_info_get_serial(
        view: *const edgefirst_msgs_lidar_info_t,
    ) -> *const c_char;
    fn edgefirst_msgs_lidar_info_get_firmware(
        view: *const edgefirst_msgs_lidar_info_t,
    ) -> *const c_char;
    fn edgefirst_msgs_lidar_info_get_parameter_names_len(
        view: *const edgefirst_msgs_lidar_info_t,
    ) -> u32;
    fn edgefirst_msgs_lidar_info_get_parameter_name(
        view: *const edgefirst_msgs_lidar_info_t,
        index: u32,
    ) -> *const c_char;
    fn edgefirst_msgs_lidar_info_get_parameter_values_len(
        view: *const edgefirst_msgs_lidar_info_t,
    ) -> u32;
    fn edgefirst_msgs_lidar_info_get_parameter_value(
        view: *const edgefirst_msgs_lidar_info_t,
        index: u32,
    ) -> *const c_char;
    fn edgefirst_msgs_lidar_info_get_time_sync(view: *const edgefirst_msgs_lidar_info_t) -> u8;
    fn edgefirst_msgs_lidar_info_get_scan_rate(view: *const edgefirst_msgs_lidar_info_t) -> f32;
    fn edgefirst_msgs_lidar_info_get_scan_duration(view: *const edgefirst_msgs_lidar_info_t)
        -> f32;
    fn edgefirst_msgs_lidar_info_get_points(view: *const edgefirst_msgs_lidar_info_t) -> u32;
    fn edgefirst_msgs_lidar_info_get_columns(view: *const edgefirst_msgs_lidar_info_t) -> u32;
    fn edgefirst_msgs_lidar_info_get_rows(view: *const edgefirst_msgs_lidar_info_t) -> u32;
    fn edgefirst_msgs_lidar_info_get_returns(view: *const edgefirst_msgs_lidar_info_t) -> u8;
    fn edgefirst_msgs_lidar_info_get_range_min(view: *const edgefirst_msgs_lidar_info_t) -> f32;
    fn edgefirst_msgs_lidar_info_get_range_max(view: *const edgefirst_msgs_lidar_info_t) -> f32;
    fn edgefirst_msgs_lidar_info_get_azimuth_min(view: *const edgefirst_msgs_lidar_info_t) -> f32;
    fn edgefirst_msgs_lidar_info_get_azimuth_max(view: *const edgefirst_msgs_lidar_info_t) -> f32;
    fn edgefirst_msgs_lidar_info_get_elevation_min(view: *const edgefirst_msgs_lidar_info_t)
        -> f32;
    fn edgefirst_msgs_lidar_info_get_elevation_max(view: *const edgefirst_msgs_lidar_info_t)
        -> f32;
    fn edgefirst_msgs_lidar_info_get_azimuth_step(view: *const edgefirst_msgs_lidar_info_t) -> f32;
    fn edgefirst_msgs_lidar_info_get_elevation_low(
        view: *const edgefirst_msgs_lidar_info_t,
        out_len: *mut usize,
    ) -> *const f32;
    fn edgefirst_msgs_lidar_info_get_elevation_high(
        view: *const edgefirst_msgs_lidar_info_t,
        out_len: *mut usize,
    ) -> *const f32;
    fn edgefirst_msgs_lidar_info_as_cdr(
        view: *const edgefirst_msgs_lidar_info_t,
        out_len: *mut usize,
    ) -> *const u8;
    fn edgefirst_msgs_reason_builder_new() -> *mut edgefirst_msgs_reason_builder_t;
    fn edgefirst_msgs_reason_builder_free(b: *mut edgefirst_msgs_reason_builder_t);
    fn edgefirst_msgs_reason_builder_set_code(b: *mut edgefirst_msgs_reason_builder_t, v: u16);
    fn edgefirst_msgs_reason_builder_set_subject(b: *mut edgefirst_msgs_reason_builder_t, v: u8);
    fn edgefirst_msgs_reason_builder_set_motion(b: *mut edgefirst_msgs_reason_builder_t, v: u8);
    fn edgefirst_msgs_reason_builder_set_side(b: *mut edgefirst_msgs_reason_builder_t, v: u8);
    fn edgefirst_msgs_reason_builder_set_label(
        b: *mut edgefirst_msgs_reason_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_reason_builder_set_subject_id(
        b: *mut edgefirst_msgs_reason_builder_t,
        v: u32,
    );
    fn edgefirst_msgs_reason_builder_set_position(
        b: *mut edgefirst_msgs_reason_builder_t,
        x: f64,
        y: f64,
        z: f64,
    );
    fn edgefirst_msgs_reason_builder_set_distance(b: *mut edgefirst_msgs_reason_builder_t, v: f32);
    fn edgefirst_msgs_reason_builder_set_along(b: *mut edgefirst_msgs_reason_builder_t, v: f32);
    fn edgefirst_msgs_reason_builder_set_time_in(b: *mut edgefirst_msgs_reason_builder_t, v: f32);
    fn edgefirst_msgs_reason_builder_set_time_out(b: *mut edgefirst_msgs_reason_builder_t, v: f32);
    fn edgefirst_msgs_reason_builder_set_eta(b: *mut edgefirst_msgs_reason_builder_t, v: f32);
    fn edgefirst_msgs_reason_builder_set_value(b: *mut edgefirst_msgs_reason_builder_t, v: f32);
    fn edgefirst_msgs_reason_builder_set_limit(b: *mut edgefirst_msgs_reason_builder_t, v: f32);
    fn edgefirst_msgs_reason_builder_build(
        b: *mut edgefirst_msgs_reason_builder_t,
        out_bytes: *mut *mut u8,
        out_len: *mut usize,
    ) -> i32;
    fn edgefirst_msgs_reason_builder_encode_into(
        b: *mut edgefirst_msgs_reason_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;
    fn edgefirst_msgs_obstacle_track_elem_init(elem: *mut edgefirst_msgs_obstacle_track_elem_t);
    fn edgefirst_msgs_obstacle_track_builder_new() -> *mut edgefirst_msgs_obstacle_track_builder_t;
    fn edgefirst_msgs_obstacle_track_builder_free(b: *mut edgefirst_msgs_obstacle_track_builder_t);
    fn edgefirst_msgs_obstacle_track_builder_set_id(
        b: *mut edgefirst_msgs_obstacle_track_builder_t,
        v: u32,
    );
    fn edgefirst_msgs_obstacle_track_builder_set_camera_track_id(
        b: *mut edgefirst_msgs_obstacle_track_builder_t,
        v: u32,
    );
    fn edgefirst_msgs_obstacle_track_builder_set_state(
        b: *mut edgefirst_msgs_obstacle_track_builder_t,
        v: u8,
    );
    fn edgefirst_msgs_obstacle_track_builder_set_sources(
        b: *mut edgefirst_msgs_obstacle_track_builder_t,
        v: u8,
    );
    fn edgefirst_msgs_obstacle_track_builder_set_dynamic(
        b: *mut edgefirst_msgs_obstacle_track_builder_t,
        v: bool,
    );
    fn edgefirst_msgs_obstacle_track_builder_set_label(
        b: *mut edgefirst_msgs_obstacle_track_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_obstacle_track_builder_set_confidence(
        b: *mut edgefirst_msgs_obstacle_track_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_obstacle_track_builder_set_position(
        b: *mut edgefirst_msgs_obstacle_track_builder_t,
        x: f64,
        y: f64,
        z: f64,
    );
    fn edgefirst_msgs_obstacle_track_builder_set_velocity(
        b: *mut edgefirst_msgs_obstacle_track_builder_t,
        x: f64,
        y: f64,
        z: f64,
    );
    fn edgefirst_msgs_obstacle_track_builder_set_position_covariance(
        b: *mut edgefirst_msgs_obstacle_track_builder_t,
        cov: *const f32,
    ) -> i32;
    fn edgefirst_msgs_obstacle_track_builder_set_velocity_covariance(
        b: *mut edgefirst_msgs_obstacle_track_builder_t,
        cov: *const f32,
    ) -> i32;
    fn edgefirst_msgs_obstacle_track_builder_set_radius(
        b: *mut edgefirst_msgs_obstacle_track_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_obstacle_track_builder_set_expected_radius(
        b: *mut edgefirst_msgs_obstacle_track_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_obstacle_track_builder_set_length(
        b: *mut edgefirst_msgs_obstacle_track_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_obstacle_track_builder_set_width(
        b: *mut edgefirst_msgs_obstacle_track_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_obstacle_track_builder_set_heading(
        b: *mut edgefirst_msgs_obstacle_track_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_obstacle_track_builder_set_height(
        b: *mut edgefirst_msgs_obstacle_track_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_obstacle_track_builder_set_points(
        b: *mut edgefirst_msgs_obstacle_track_builder_t,
        v: u32,
    );
    fn edgefirst_msgs_obstacle_track_builder_set_age(
        b: *mut edgefirst_msgs_obstacle_track_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_obstacle_track_builder_set_unseen(
        b: *mut edgefirst_msgs_obstacle_track_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_obstacle_track_builder_set_prediction_step(
        b: *mut edgefirst_msgs_obstacle_track_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_obstacle_track_builder_set_prediction(
        b: *mut edgefirst_msgs_obstacle_track_builder_t,
        xyz: *const f64,
        count: usize,
    ) -> i32;
    fn edgefirst_msgs_obstacle_track_builder_set_prediction_sigma(
        b: *mut edgefirst_msgs_obstacle_track_builder_t,
        data: *const f32,
        len: usize,
    ) -> i32;
    fn edgefirst_msgs_obstacle_track_builder_build(
        b: *mut edgefirst_msgs_obstacle_track_builder_t,
        out_bytes: *mut *mut u8,
        out_len: *mut usize,
    ) -> i32;
    fn edgefirst_msgs_obstacle_track_builder_encode_into(
        b: *mut edgefirst_msgs_obstacle_track_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;
    fn edgefirst_msgs_obstacle_track_array_builder_new(
    ) -> *mut edgefirst_msgs_obstacle_track_array_builder_t;
    fn edgefirst_msgs_obstacle_track_array_builder_free(
        b: *mut edgefirst_msgs_obstacle_track_array_builder_t,
    );
    fn edgefirst_msgs_obstacle_track_array_builder_set_stamp(
        b: *mut edgefirst_msgs_obstacle_track_array_builder_t,
        sec: i32,
        nanosec: u32,
    );
    fn edgefirst_msgs_obstacle_track_array_builder_set_frame_id(
        b: *mut edgefirst_msgs_obstacle_track_array_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_obstacle_track_array_builder_set_tracks(
        b: *mut edgefirst_msgs_obstacle_track_array_builder_t,
        tracks: *const edgefirst_msgs_obstacle_track_elem_t,
        count: usize,
    ) -> i32;
    fn edgefirst_msgs_obstacle_track_array_builder_build(
        b: *mut edgefirst_msgs_obstacle_track_array_builder_t,
        out_bytes: *mut *mut u8,
        out_len: *mut usize,
    ) -> i32;
    fn edgefirst_msgs_obstacle_track_array_builder_encode_into(
        b: *mut edgefirst_msgs_obstacle_track_array_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;
    fn edgefirst_msgs_surface_grid_builder_new() -> *mut edgefirst_msgs_surface_grid_builder_t;
    fn edgefirst_msgs_surface_grid_builder_free(b: *mut edgefirst_msgs_surface_grid_builder_t);
    fn edgefirst_msgs_surface_grid_builder_set_stamp(
        b: *mut edgefirst_msgs_surface_grid_builder_t,
        sec: i32,
        nanosec: u32,
    );
    fn edgefirst_msgs_surface_grid_builder_set_frame_id(
        b: *mut edgefirst_msgs_surface_grid_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_surface_grid_builder_set_info(
        b: *mut edgefirst_msgs_surface_grid_builder_t,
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
    fn edgefirst_msgs_surface_grid_builder_set_labels(
        b: *mut edgefirst_msgs_surface_grid_builder_t,
        strings: *const *const c_char,
        count: usize,
    ) -> i32;
    fn edgefirst_msgs_surface_grid_builder_set_cost(
        b: *mut edgefirst_msgs_surface_grid_builder_t,
        data: *const u8,
        len: usize,
    ) -> i32;
    fn edgefirst_msgs_surface_grid_builder_set_data(
        b: *mut edgefirst_msgs_surface_grid_builder_t,
        data: *const u8,
        len: usize,
    ) -> i32;
    fn edgefirst_msgs_surface_grid_builder_build(
        b: *mut edgefirst_msgs_surface_grid_builder_t,
        out_bytes: *mut *mut u8,
        out_len: *mut usize,
    ) -> i32;
    fn edgefirst_msgs_surface_grid_builder_encode_into(
        b: *mut edgefirst_msgs_surface_grid_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;
    fn edgefirst_msgs_lidar_info_builder_new() -> *mut edgefirst_msgs_lidar_info_builder_t;
    fn edgefirst_msgs_lidar_info_builder_free(b: *mut edgefirst_msgs_lidar_info_builder_t);
    fn edgefirst_msgs_lidar_info_builder_set_stamp(
        b: *mut edgefirst_msgs_lidar_info_builder_t,
        sec: i32,
        nanosec: u32,
    );
    fn edgefirst_msgs_lidar_info_builder_set_frame_id(
        b: *mut edgefirst_msgs_lidar_info_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_lidar_info_builder_set_family(
        b: *mut edgefirst_msgs_lidar_info_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_lidar_info_builder_set_model(
        b: *mut edgefirst_msgs_lidar_info_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_lidar_info_builder_set_serial(
        b: *mut edgefirst_msgs_lidar_info_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_lidar_info_builder_set_firmware(
        b: *mut edgefirst_msgs_lidar_info_builder_t,
        s: *const c_char,
    ) -> i32;
    fn edgefirst_msgs_lidar_info_builder_set_parameter_names(
        b: *mut edgefirst_msgs_lidar_info_builder_t,
        strings: *const *const c_char,
        count: usize,
    ) -> i32;
    fn edgefirst_msgs_lidar_info_builder_set_parameter_values(
        b: *mut edgefirst_msgs_lidar_info_builder_t,
        strings: *const *const c_char,
        count: usize,
    ) -> i32;
    fn edgefirst_msgs_lidar_info_builder_set_time_sync(
        b: *mut edgefirst_msgs_lidar_info_builder_t,
        v: u8,
    );
    fn edgefirst_msgs_lidar_info_builder_set_scan_rate(
        b: *mut edgefirst_msgs_lidar_info_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_lidar_info_builder_set_scan_duration(
        b: *mut edgefirst_msgs_lidar_info_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_lidar_info_builder_set_points(
        b: *mut edgefirst_msgs_lidar_info_builder_t,
        v: u32,
    );
    fn edgefirst_msgs_lidar_info_builder_set_columns(
        b: *mut edgefirst_msgs_lidar_info_builder_t,
        v: u32,
    );
    fn edgefirst_msgs_lidar_info_builder_set_rows(
        b: *mut edgefirst_msgs_lidar_info_builder_t,
        v: u32,
    );
    fn edgefirst_msgs_lidar_info_builder_set_returns(
        b: *mut edgefirst_msgs_lidar_info_builder_t,
        v: u8,
    );
    fn edgefirst_msgs_lidar_info_builder_set_range_min(
        b: *mut edgefirst_msgs_lidar_info_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_lidar_info_builder_set_range_max(
        b: *mut edgefirst_msgs_lidar_info_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_lidar_info_builder_set_azimuth_min(
        b: *mut edgefirst_msgs_lidar_info_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_lidar_info_builder_set_azimuth_max(
        b: *mut edgefirst_msgs_lidar_info_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_lidar_info_builder_set_elevation_min(
        b: *mut edgefirst_msgs_lidar_info_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_lidar_info_builder_set_elevation_max(
        b: *mut edgefirst_msgs_lidar_info_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_lidar_info_builder_set_azimuth_step(
        b: *mut edgefirst_msgs_lidar_info_builder_t,
        v: f32,
    );
    fn edgefirst_msgs_lidar_info_builder_set_elevation_low(
        b: *mut edgefirst_msgs_lidar_info_builder_t,
        data: *const f32,
        len: usize,
    ) -> i32;
    fn edgefirst_msgs_lidar_info_builder_set_elevation_high(
        b: *mut edgefirst_msgs_lidar_info_builder_t,
        data: *const f32,
        len: usize,
    ) -> i32;
    fn edgefirst_msgs_lidar_info_builder_build(
        b: *mut edgefirst_msgs_lidar_info_builder_t,
        out_bytes: *mut *mut u8,
        out_len: *mut usize,
    ) -> i32;
    fn edgefirst_msgs_lidar_info_builder_encode_into(
        b: *mut edgefirst_msgs_lidar_info_builder_t,
        buf: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> i32;
    fn edgefirst_msgs_reason_set_code(buf: *mut u8, len: usize, v: u16) -> i32;
    fn edgefirst_msgs_reason_set_subject(buf: *mut u8, len: usize, v: u8) -> i32;
    fn edgefirst_msgs_reason_set_motion(buf: *mut u8, len: usize, v: u8) -> i32;
    fn edgefirst_msgs_reason_set_side(buf: *mut u8, len: usize, v: u8) -> i32;
    fn edgefirst_msgs_reason_set_subject_id(buf: *mut u8, len: usize, v: u32) -> i32;
    fn edgefirst_msgs_reason_set_position(buf: *mut u8, len: usize, x: f64, y: f64, z: f64) -> i32;
    fn edgefirst_msgs_reason_set_distance(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_reason_set_along(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_reason_set_time_in(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_reason_set_time_out(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_reason_set_eta(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_reason_set_value(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_reason_set_limit(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_obstacle_track_set_id(buf: *mut u8, len: usize, v: u32) -> i32;
    fn edgefirst_msgs_obstacle_track_set_camera_track_id(buf: *mut u8, len: usize, v: u32) -> i32;
    fn edgefirst_msgs_obstacle_track_set_state(buf: *mut u8, len: usize, v: u8) -> i32;
    fn edgefirst_msgs_obstacle_track_set_sources(buf: *mut u8, len: usize, v: u8) -> i32;
    fn edgefirst_msgs_obstacle_track_set_dynamic(buf: *mut u8, len: usize, v: bool) -> i32;
    fn edgefirst_msgs_obstacle_track_set_confidence(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_obstacle_track_set_position(
        buf: *mut u8,
        len: usize,
        x: f64,
        y: f64,
        z: f64,
    ) -> i32;
    fn edgefirst_msgs_obstacle_track_set_velocity(
        buf: *mut u8,
        len: usize,
        x: f64,
        y: f64,
        z: f64,
    ) -> i32;
    fn edgefirst_msgs_obstacle_track_set_position_covariance(
        buf: *mut u8,
        len: usize,
        cov: *const f32,
    ) -> i32;
    fn edgefirst_msgs_obstacle_track_set_velocity_covariance(
        buf: *mut u8,
        len: usize,
        cov: *const f32,
    ) -> i32;
    fn edgefirst_msgs_obstacle_track_set_radius(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_obstacle_track_set_expected_radius(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_obstacle_track_set_length(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_obstacle_track_set_width(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_obstacle_track_set_heading(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_obstacle_track_set_height(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_obstacle_track_set_points(buf: *mut u8, len: usize, v: u32) -> i32;
    fn edgefirst_msgs_obstacle_track_set_age(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_obstacle_track_set_unseen(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_obstacle_track_set_prediction_step(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_obstacle_track_array_set_stamp(
        buf: *mut u8,
        len: usize,
        sec: i32,
        nsec: u32,
    ) -> i32;
    fn edgefirst_msgs_surface_grid_set_stamp(buf: *mut u8, len: usize, sec: i32, nsec: u32) -> i32;
    fn edgefirst_msgs_lidar_info_set_stamp(buf: *mut u8, len: usize, sec: i32, nsec: u32) -> i32;
    fn edgefirst_msgs_lidar_info_set_time_sync(buf: *mut u8, len: usize, v: u8) -> i32;
    fn edgefirst_msgs_lidar_info_set_scan_rate(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_lidar_info_set_scan_duration(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_lidar_info_set_points(buf: *mut u8, len: usize, v: u32) -> i32;
    fn edgefirst_msgs_lidar_info_set_columns(buf: *mut u8, len: usize, v: u32) -> i32;
    fn edgefirst_msgs_lidar_info_set_rows(buf: *mut u8, len: usize, v: u32) -> i32;
    fn edgefirst_msgs_lidar_info_set_returns(buf: *mut u8, len: usize, v: u8) -> i32;
    fn edgefirst_msgs_lidar_info_set_range_min(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_lidar_info_set_range_max(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_lidar_info_set_azimuth_min(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_lidar_info_set_azimuth_max(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_lidar_info_set_elevation_min(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_lidar_info_set_elevation_max(buf: *mut u8, len: usize, v: f32) -> i32;
    fn edgefirst_msgs_lidar_info_set_azimuth_step(buf: *mut u8, len: usize, v: f32) -> i32;
}

// ============================================================================
// Helpers
// ============================================================================

const STAMP: Time = Time {
    sec: 1_234_567_890,
    nanosec: 123_456_789,
};
const RESET_STAMP: Time = Time {
    sec: 1_234_567_000,
    nanosec: 500,
};
const MAP_STAMP: Time = Time {
    sec: 1_234_567_100,
    nanosec: 750,
};
const CHANGE_STAMP: Time = Time {
    sec: 1_234_567_800,
    nanosec: 250,
};
const FRAME_ID: &str = "test_frame";

type BuildFn<B> = unsafe extern "C" fn(*mut B, *mut *mut u8, *mut usize) -> i32;
type EncodeIntoFn<B> = unsafe extern "C" fn(*mut B, *mut u8, usize, *mut usize) -> i32;

fn fixture(name: &str) -> Vec<u8> {
    let path = format!(
        "{}/../../testdata/cdr/edgefirst_msgs/{name}.cdr",
        env!("CARGO_MANIFEST_DIR")
    );
    std::fs::read(&path).unwrap_or_else(|e| panic!("{path}: {e}"))
}

fn errno() -> i32 {
    errno::errno().0
}

fn clear_errno() {
    errno::set_errno(errno::Errno(0));
}

unsafe fn text<'a>(p: *const c_char) -> &'a str {
    assert!(!p.is_null());
    CStr::from_ptr(p).to_str().unwrap()
}

fn c(s: &str) -> CString {
    CString::new(s).unwrap()
}

fn point(x: f64, y: f64, z: f64) -> Point {
    Point { x, y, z }
}

fn bits3(x: f64, y: f64, z: f64) -> [u64; 3] {
    [x.to_bits(), y.to_bits(), z.to_bits()]
}

fn bits4(v: [f32; 4]) -> [u32; 4] {
    v.map(f32::to_bits)
}

/// Encode with `build` and `encode_into`, check that both give the same
/// bytes and that a buffer one byte short gives ENOBUFS, and return the bytes.
unsafe fn finish<B>(b: *mut B, build: BuildFn<B>, encode_into: EncodeIntoFn<B>) -> Vec<u8> {
    let mut out: *mut u8 = ptr::null_mut();
    let mut len: usize = 0;
    assert_eq!(build(b, &mut out, &mut len), 0);
    let built = std::slice::from_raw_parts(out, len).to_vec();
    crate::edgefirst_schemas_bytes_free(out, len);

    let mut buf = vec![0u8; built.len()];
    let mut written: usize = 0;
    assert_eq!(encode_into(b, buf.as_mut_ptr(), buf.len(), &mut written), 0);
    assert_eq!(written, built.len());
    assert_eq!(buf, built);

    clear_errno();
    assert_eq!(
        encode_into(b, buf.as_mut_ptr(), buf.len() - 1, &mut written),
        -1
    );
    assert_eq!(errno(), libc::ENOBUFS);
    built
}

/// Check that `build` and `encode_into` both fail with `code`.
unsafe fn assert_finish_fails<B>(
    b: *mut B,
    build: BuildFn<B>,
    encode_into: EncodeIntoFn<B>,
    code: i32,
) {
    let mut out: *mut u8 = ptr::null_mut();
    let mut len: usize = 0;
    clear_errno();
    assert_eq!(build(b, &mut out, &mut len), -1);
    assert_eq!(errno(), code);
    assert!(out.is_null());

    let mut buf = [0u8; 1024];
    clear_errno();
    assert_eq!(encode_into(b, buf.as_mut_ptr(), buf.len(), &mut len), -1);
    assert_eq!(errno(), code);
}

/// Check the NULL-argument contract of a builder's `build` and `encode_into`.
unsafe fn assert_finish_null_args<B>(b: *mut B, build: BuildFn<B>, encode_into: EncodeIntoFn<B>) {
    let mut out: *mut u8 = ptr::null_mut();
    let mut len: usize = 0;
    let mut buf = [0u8; 16];

    clear_errno();
    assert_eq!(build(ptr::null_mut(), &mut out, &mut len), -1);
    assert_eq!(errno(), libc::EINVAL);
    clear_errno();
    assert_eq!(build(b, ptr::null_mut(), &mut len), -1);
    assert_eq!(errno(), libc::EINVAL);
    clear_errno();
    assert_eq!(build(b, &mut out, ptr::null_mut()), -1);
    assert_eq!(errno(), libc::EINVAL);

    clear_errno();
    assert_eq!(
        encode_into(ptr::null_mut(), buf.as_mut_ptr(), buf.len(), &mut len),
        -1
    );
    assert_eq!(errno(), libc::EINVAL);
    clear_errno();
    assert_eq!(encode_into(b, ptr::null_mut(), 16, &mut len), -1);
    assert_eq!(errno(), libc::EINVAL);
    clear_errno();
    assert_eq!(
        encode_into(b, buf.as_mut_ptr(), buf.len(), ptr::null_mut()),
        -1
    );
    assert_eq!(errno(), libc::EINVAL);
}

/// Check a `from_cdr` function against NULL data and a truncated buffer.
unsafe fn assert_from_cdr_errors<V>(
    from_cdr: unsafe extern "C" fn(*const u8, usize) -> *mut V,
    valid: &[u8],
) {
    clear_errno();
    assert!(from_cdr(ptr::null(), 0).is_null());
    assert_eq!(errno(), libc::EINVAL);
    clear_errno();
    assert!(from_cdr(valid.as_ptr(), valid.len() - 1).is_null());
    assert_eq!(errno(), libc::EBADMSG);
    clear_errno();
    assert!(from_cdr(valid.as_ptr(), 3).is_null());
    assert_eq!(errno(), libc::EBADMSG);
}

// ── expected values of the golden fixtures ──────────────────────────

fn path_blocked() -> ReasonView<'static> {
    ReasonView {
        code: reason::CODE_PATH_BLOCKED,
        subject: reason::SUBJECT_OBSTACLE,
        motion: reason::MOTION_CROSSING,
        side: reason::SIDE_LEFT,
        label: "person",
        subject_id: 17,
        position: point(1.25, -0.5, 0.0),
        distance: 2.5,
        along: 1.75,
        time_in: 0.5,
        time_out: 3.25,
        eta: 2.0,
        value: 0.125,
        limit: 0.375,
    }
}

fn poses_lost() -> ReasonView<'static> {
    ReasonView {
        code: reason::CODE_POSES_LOST,
        subject: reason::SUBJECT_SENSOR,
        label: "odometry",
        value: 1.5,
        limit: 1.0,
        ..ReasonView::default()
    }
}

fn rerouted() -> ReasonView<'static> {
    ReasonView {
        code: reason::CODE_REROUTED,
        subject: reason::SUBJECT_OBSTACLE,
        motion: reason::MOTION_STATIONARY,
        side: reason::SIDE_RIGHT,
        label: "car",
        position: point(3.0, 1.5, 0.0),
        distance: 3.5,
        along: 3.0,
        value: 0.625,
        ..ReasonView::default()
    }
}

fn advisories() -> [ReasonView<'static>; 3] {
    [
        ReasonView {
            code: reason::CODE_WILL_ENTER,
            subject: reason::SUBJECT_OBSTACLE,
            motion: reason::MOTION_TOWARDS,
            side: reason::SIDE_RIGHT,
            label: "forklift",
            subject_id: 23,
            position: point(5.5, -2.0, 0.0),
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

fn followed() -> TargetView<'static> {
    TargetView {
        stamp: Time {
            sec: 1_234_567_880,
            nanosec: 500_000_000,
        },
        frame_id: FRAME_ID,
        id: 7,
        state: target::STATE_PREDICTED,
        sources: target::SOURCE_CAMERA | target::SOURCE_MARKER,
        label: "person",
        confidence: 0.875,
        track_id: 17,
        position: point(3.5, -0.75, 0.0),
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

const PERSON_PREDICTION: [Point; 3] = [
    Point {
        x: 2.75,
        y: -1.125,
        z: 0.0,
    },
    Point {
        x: 3.0,
        y: -1.0,
        z: 0.0,
    },
    Point {
        x: 3.25,
        y: -0.875,
        z: 0.0,
    },
];
const FORKLIFT_PREDICTION: [Point; 1] = [Point {
    x: 4.0,
    y: -2.0,
    z: 0.0,
}];

fn person() -> ObstacleTrackView<'static> {
    ObstacleTrackView {
        id: 17,
        camera_track_id: 42,
        state: obstacle_track::STATE_CONFIRMED,
        sources: obstacle_track::SOURCE_LIDAR | obstacle_track::SOURCE_CAMERA,
        dynamic: true,
        label: "person",
        confidence: 0.875,
        position: point(2.5, -1.25, 0.0),
        velocity: Vector3 {
            x: 0.5,
            y: 0.25,
            z: 0.0,
        },
        position_covariance: [0.5, 0.125, 0.125, 0.25],
        velocity_covariance: [1.0, -0.0625, -0.0625, 2.0],
        radius: 0.375,
        expected_radius: 0.25,
        length: 0.625,
        width: 0.3125,
        heading: -2.5,
        height: 1.75,
        points: 57,
        age: 12.5,
        unseen: 0.0,
        prediction_step: 0.5,
        prediction: PointSeq::new(&PERSON_PREDICTION),
        prediction_sigma: &[0.125, 0.25, 0.5],
    }
}

fn forklift() -> ObstacleTrackView<'static> {
    ObstacleTrackView {
        id: 23,
        camera_track_id: 0,
        state: obstacle_track::STATE_COASTING,
        sources: obstacle_track::SOURCE_LIDAR,
        dynamic: true,
        label: "forklift",
        confidence: 0.5,
        position: point(5.5, -2.0, 0.0),
        velocity: Vector3 {
            x: -1.5,
            y: 0.0,
            z: 0.0,
        },
        position_covariance: [0.25, 0.0, 0.0, 0.25],
        velocity_covariance: [0.5, 0.0, 0.0, 0.5],
        radius: 1.25,
        expected_radius: 1.5,
        length: 2.0,
        width: 1.125,
        heading: 3.0,
        height: 2.25,
        points: 0,
        age: 3.5,
        unseen: 0.75,
        prediction_step: 1.0,
        prediction: PointSeq::new(&FORKLIFT_PREDICTION),
        prediction_sigma: &[0.75],
    }
}

fn unlabelled() -> ObstacleTrackView<'static> {
    ObstacleTrackView {
        id: 24,
        state: obstacle_track::STATE_TENTATIVE,
        sources: obstacle_track::SOURCE_RADAR,
        position: point(-1.0, 0.5, 0.0),
        radius: 0.125,
        points: 3,
        age: 0.25,
        unseen: 0.0,
        ..ObstacleTrackView::default()
    }
}

const GRID_LABELS: [&str; 4] = ["floor", "carpet", "grass", "a"];
const GRID_COST: [u8; 4] = [0, 10, 100, 55];
const GRID_DATA: [u8; 12] = [0, 0, 1, 1, 0, 2, 2, 255, 3, 0, 255, 255];

const LIDAR_NAMES: [&str; 3] = ["return_mode", "fps", "sync"];
const LIDAR_VALUES: [&str; 3] = ["dual", "10", "gptp"];
const LIDAR_LOW: [f32; 5] = [-0.5, -0.625, -0.75, -0.625, -0.5];
const LIDAR_HIGH: [f32; 5] = [0.5, 0.625, 0.75, 0.625, 0.5];

// ── readers and descriptors shared by the tests ─────────────────────

unsafe fn assert_reason(h: *const edgefirst_msgs_reason_t, want: &ReasonView<'_>) {
    assert!(!h.is_null());
    assert_eq!(edgefirst_msgs_reason_get_code(h), want.code);
    assert_eq!(edgefirst_msgs_reason_get_subject(h), want.subject);
    assert_eq!(edgefirst_msgs_reason_get_motion(h), want.motion);
    assert_eq!(edgefirst_msgs_reason_get_side(h), want.side);
    assert_eq!(text(edgefirst_msgs_reason_get_label(h)), want.label);
    assert_eq!(edgefirst_msgs_reason_get_subject_id(h), want.subject_id);
    let (mut x, mut y, mut z) = (0.0, 0.0, 0.0);
    edgefirst_msgs_reason_get_position(h, &mut x, &mut y, &mut z);
    assert_eq!(
        bits3(x, y, z),
        bits3(want.position.x, want.position.y, want.position.z)
    );
    let got = [
        edgefirst_msgs_reason_get_distance(h),
        edgefirst_msgs_reason_get_along(h),
        edgefirst_msgs_reason_get_time_in(h),
        edgefirst_msgs_reason_get_time_out(h),
        edgefirst_msgs_reason_get_eta(h),
        edgefirst_msgs_reason_get_value(h),
        edgefirst_msgs_reason_get_limit(h),
    ];
    let wanted = [
        want.distance,
        want.along,
        want.time_in,
        want.time_out,
        want.eta,
        want.value,
        want.limit,
    ];
    assert_eq!(got.map(f32::to_bits), wanted.map(f32::to_bits));
}

unsafe fn assert_target(h: *const edgefirst_msgs_target_t, want: &TargetView<'_>) {
    assert!(!h.is_null());
    assert_eq!(edgefirst_msgs_target_get_stamp_sec(h), want.stamp.sec);
    assert_eq!(
        edgefirst_msgs_target_get_stamp_nanosec(h),
        want.stamp.nanosec
    );
    assert_eq!(text(edgefirst_msgs_target_get_frame_id(h)), want.frame_id);
    assert_eq!(edgefirst_msgs_target_get_id(h), want.id);
    assert_eq!(edgefirst_msgs_target_get_state(h), want.state);
    assert_eq!(edgefirst_msgs_target_get_sources(h), want.sources);
    assert_eq!(text(edgefirst_msgs_target_get_label(h)), want.label);
    assert_eq!(edgefirst_msgs_target_get_track_id(h), want.track_id);
    let (mut x, mut y, mut z) = (0.0, 0.0, 0.0);
    edgefirst_msgs_target_get_position(h, &mut x, &mut y, &mut z);
    assert_eq!(
        bits3(x, y, z),
        bits3(want.position.x, want.position.y, want.position.z)
    );
    edgefirst_msgs_target_get_velocity(h, &mut x, &mut y, &mut z);
    assert_eq!(
        bits3(x, y, z),
        bits3(want.velocity.x, want.velocity.y, want.velocity.z)
    );
    let mut cov = [0.0f32; 4];
    edgefirst_msgs_target_get_position_covariance(h, cov.as_mut_ptr());
    assert_eq!(bits4(cov), bits4(want.position_covariance));
    let got = [
        edgefirst_msgs_target_get_confidence(h),
        edgefirst_msgs_target_get_radius(h),
        edgefirst_msgs_target_get_standoff(h),
        edgefirst_msgs_target_get_unseen(h),
    ];
    let wanted = [want.confidence, want.radius, want.standoff, want.unseen];
    assert_eq!(got.map(f32::to_bits), wanted.map(f32::to_bits));
}

unsafe fn assert_track(h: *const edgefirst_msgs_obstacle_track_t, want: &ObstacleTrackView<'_>) {
    assert!(!h.is_null());
    assert_eq!(edgefirst_msgs_obstacle_track_get_id(h), want.id);
    assert_eq!(
        edgefirst_msgs_obstacle_track_get_camera_track_id(h),
        want.camera_track_id
    );
    assert_eq!(edgefirst_msgs_obstacle_track_get_state(h), want.state);
    assert_eq!(edgefirst_msgs_obstacle_track_get_sources(h), want.sources);
    assert_eq!(edgefirst_msgs_obstacle_track_get_dynamic(h), want.dynamic);
    assert_eq!(text(edgefirst_msgs_obstacle_track_get_label(h)), want.label);
    assert_eq!(
        edgefirst_msgs_obstacle_track_get_confidence(h).to_bits(),
        want.confidence.to_bits()
    );
    let (mut x, mut y, mut z) = (0.0, 0.0, 0.0);
    edgefirst_msgs_obstacle_track_get_position(h, &mut x, &mut y, &mut z);
    assert_eq!(
        bits3(x, y, z),
        bits3(want.position.x, want.position.y, want.position.z)
    );
    edgefirst_msgs_obstacle_track_get_velocity(h, &mut x, &mut y, &mut z);
    assert_eq!(
        bits3(x, y, z),
        bits3(want.velocity.x, want.velocity.y, want.velocity.z)
    );
    let mut cov = [0.0f32; 4];
    edgefirst_msgs_obstacle_track_get_position_covariance(h, cov.as_mut_ptr());
    assert_eq!(bits4(cov), bits4(want.position_covariance));
    edgefirst_msgs_obstacle_track_get_velocity_covariance(h, cov.as_mut_ptr());
    assert_eq!(bits4(cov), bits4(want.velocity_covariance));
    let got = [
        edgefirst_msgs_obstacle_track_get_radius(h),
        edgefirst_msgs_obstacle_track_get_expected_radius(h),
        edgefirst_msgs_obstacle_track_get_length(h),
        edgefirst_msgs_obstacle_track_get_width(h),
        edgefirst_msgs_obstacle_track_get_heading(h),
        edgefirst_msgs_obstacle_track_get_height(h),
        edgefirst_msgs_obstacle_track_get_age(h),
        edgefirst_msgs_obstacle_track_get_unseen(h),
        edgefirst_msgs_obstacle_track_get_prediction_step(h),
    ];
    let wanted = [
        want.radius,
        want.expected_radius,
        want.length,
        want.width,
        want.heading,
        want.height,
        want.age,
        want.unseen,
        want.prediction_step,
    ];
    assert_eq!(got.map(f32::to_bits), wanted.map(f32::to_bits));
    assert_eq!(edgefirst_msgs_obstacle_track_get_points(h), want.points);

    let n = edgefirst_msgs_obstacle_track_get_prediction_len(h);
    assert_eq!(n as usize, want.prediction.len());
    for (i, p) in want.prediction.iter().enumerate() {
        assert_eq!(
            edgefirst_msgs_obstacle_track_get_prediction(h, i as u32, &mut x, &mut y, &mut z),
            0
        );
        assert_eq!(bits3(x, y, z), bits3(p.x, p.y, p.z));
    }
    clear_errno();
    assert_eq!(
        edgefirst_msgs_obstacle_track_get_prediction(h, n, &mut x, &mut y, &mut z),
        -1
    );
    assert_eq!(errno(), libc::EINVAL);

    let mut sigma_len: usize = usize::MAX;
    let sigma = edgefirst_msgs_obstacle_track_get_prediction_sigma(h, &mut sigma_len);
    assert_eq!(sigma_len, want.prediction_sigma.len());
    if sigma_len > 0 {
        assert_eq!(
            std::slice::from_raw_parts(sigma, sigma_len),
            want.prediction_sigma
        );
    }
}

unsafe fn track_elem_init() -> edgefirst_msgs_obstacle_track_elem_t {
    let mut e = MaybeUninit::<edgefirst_msgs_obstacle_track_elem_t>::uninit();
    edgefirst_msgs_obstacle_track_elem_init(e.as_mut_ptr());
    e.assume_init()
}

fn xyz(points: &PointSeq<'_>) -> Vec<f64> {
    points.iter().flat_map(|p| [p.x, p.y, p.z]).collect()
}

/// Descriptor carrying every field of `want`; `label` must be its label and
/// `prediction` its predicted positions as xyz triples.
unsafe fn track_elem(
    want: &ObstacleTrackView<'_>,
    label: &CStr,
    prediction: &[f64],
) -> edgefirst_msgs_obstacle_track_elem_t {
    let mut e = track_elem_init();
    e.id = want.id;
    e.camera_track_id = want.camera_track_id;
    e.state = want.state;
    e.sources = want.sources;
    e.dynamic = want.dynamic;
    e.label = label.as_ptr();
    e.confidence = want.confidence;
    e.position_x = want.position.x;
    e.position_y = want.position.y;
    e.position_z = want.position.z;
    e.velocity_x = want.velocity.x;
    e.velocity_y = want.velocity.y;
    e.velocity_z = want.velocity.z;
    e.position_covariance = want.position_covariance;
    e.velocity_covariance = want.velocity_covariance;
    e.radius = want.radius;
    e.expected_radius = want.expected_radius;
    e.length = want.length;
    e.width = want.width;
    e.heading = want.heading;
    e.height = want.height;
    e.points = want.points;
    e.age = want.age;
    e.unseen = want.unseen;
    e.prediction_step = want.prediction_step;
    if !prediction.is_empty() {
        e.prediction = prediction.as_ptr();
        e.prediction_count = prediction.len() / 3;
    }
    if !want.prediction_sigma.is_empty() {
        e.prediction_sigma = want.prediction_sigma.as_ptr();
        e.prediction_sigma_count = want.prediction_sigma.len();
    }
    e
}

// ============================================================================
// Reason
// ============================================================================

#[test]
fn edgefirst_msgs_reason_view_decodes_golden_fixture() {
    let bytes = fixture("Reason");
    unsafe {
        let v = edgefirst_msgs_reason_from_cdr(bytes.as_ptr(), bytes.len());
        assert_reason(v, &path_blocked());
        edgefirst_msgs_reason_free(v);
    }
}

#[test]
fn edgefirst_msgs_reason_view_decodes_empty_fixture() {
    let bytes = fixture("Reason_empty");
    unsafe {
        let v = edgefirst_msgs_reason_from_cdr(bytes.as_ptr(), bytes.len());
        assert_reason(v, &ReasonView::default());
        edgefirst_msgs_reason_free(v);
    }
}

#[test]
fn edgefirst_msgs_reason_builder_matches_golden_fixture() {
    let want = path_blocked();
    let label = c(want.label);
    unsafe {
        let b = edgefirst_msgs_reason_builder_new();
        assert!(!b.is_null());
        edgefirst_msgs_reason_builder_set_code(b, want.code);
        edgefirst_msgs_reason_builder_set_subject(b, want.subject);
        edgefirst_msgs_reason_builder_set_motion(b, want.motion);
        edgefirst_msgs_reason_builder_set_side(b, want.side);
        assert_eq!(
            edgefirst_msgs_reason_builder_set_label(b, label.as_ptr()),
            0
        );
        edgefirst_msgs_reason_builder_set_subject_id(b, want.subject_id);
        edgefirst_msgs_reason_builder_set_position(
            b,
            want.position.x,
            want.position.y,
            want.position.z,
        );
        edgefirst_msgs_reason_builder_set_distance(b, want.distance);
        edgefirst_msgs_reason_builder_set_along(b, want.along);
        edgefirst_msgs_reason_builder_set_time_in(b, want.time_in);
        edgefirst_msgs_reason_builder_set_time_out(b, want.time_out);
        edgefirst_msgs_reason_builder_set_eta(b, want.eta);
        edgefirst_msgs_reason_builder_set_value(b, want.value);
        edgefirst_msgs_reason_builder_set_limit(b, want.limit);
        let bytes = finish(
            b,
            edgefirst_msgs_reason_builder_build,
            edgefirst_msgs_reason_builder_encode_into,
        );
        assert_eq!(bytes, fixture("Reason"));
        edgefirst_msgs_reason_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_reason_builder_defaults_match_empty_fixture() {
    unsafe {
        let b = edgefirst_msgs_reason_builder_new();
        let bytes = finish(
            b,
            edgefirst_msgs_reason_builder_build,
            edgefirst_msgs_reason_builder_encode_into,
        );
        assert_eq!(bytes, fixture("Reason_empty"));
        edgefirst_msgs_reason_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_reason_view_null_and_error_paths() {
    let bytes = fixture("Reason");
    unsafe {
        assert_from_cdr_errors(edgefirst_msgs_reason_from_cdr, &bytes);
        edgefirst_msgs_reason_free(ptr::null_mut());

        let null: *const edgefirst_msgs_reason_t = ptr::null();
        assert_eq!(edgefirst_msgs_reason_get_code(null), 0);
        assert_eq!(edgefirst_msgs_reason_get_subject(null), 0);
        assert_eq!(edgefirst_msgs_reason_get_motion(null), 0);
        assert_eq!(edgefirst_msgs_reason_get_side(null), 0);
        assert!(edgefirst_msgs_reason_get_label(null).is_null());
        assert_eq!(edgefirst_msgs_reason_get_subject_id(null), 0);
        let (mut x, mut y, mut z) = (7.0, 8.0, 9.0);
        edgefirst_msgs_reason_get_position(null, &mut x, &mut y, &mut z);
        assert_eq!((x, y, z), (7.0, 8.0, 9.0));
        assert_eq!(edgefirst_msgs_reason_get_distance(null), 0.0);
        assert_eq!(edgefirst_msgs_reason_get_along(null), 0.0);
        assert_eq!(edgefirst_msgs_reason_get_time_in(null), 0.0);
        assert_eq!(edgefirst_msgs_reason_get_time_out(null), 0.0);
        assert_eq!(edgefirst_msgs_reason_get_eta(null), 0.0);
        assert_eq!(edgefirst_msgs_reason_get_value(null), 0.0);
        assert_eq!(edgefirst_msgs_reason_get_limit(null), 0.0);

        let v = edgefirst_msgs_reason_from_cdr(bytes.as_ptr(), bytes.len());
        edgefirst_msgs_reason_get_position(v, ptr::null_mut(), &mut y, ptr::null_mut());
        assert_eq!(y, -0.5);
        edgefirst_msgs_reason_free(v);
    }
}

#[test]
fn edgefirst_msgs_reason_builder_null_and_error_paths() {
    unsafe {
        let null: *mut edgefirst_msgs_reason_builder_t = ptr::null_mut();
        edgefirst_msgs_reason_builder_free(null);
        edgefirst_msgs_reason_builder_set_code(null, 1);
        edgefirst_msgs_reason_builder_set_position(null, 1.0, 2.0, 3.0);
        edgefirst_msgs_reason_builder_set_limit(null, 1.0);
        let label = c("x");
        clear_errno();
        assert_eq!(
            edgefirst_msgs_reason_builder_set_label(null, label.as_ptr()),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);

        let b = edgefirst_msgs_reason_builder_new();
        clear_errno();
        assert_eq!(edgefirst_msgs_reason_builder_set_label(b, ptr::null()), -1);
        assert_eq!(errno(), libc::EINVAL);
        let bad: [u8; 2] = [0xFF, 0x00];
        clear_errno();
        assert_eq!(
            edgefirst_msgs_reason_builder_set_label(b, bad.as_ptr() as *const c_char),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);
        assert_finish_null_args(
            b,
            edgefirst_msgs_reason_builder_build,
            edgefirst_msgs_reason_builder_encode_into,
        );
        edgefirst_msgs_reason_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_reason_in_place_setters() {
    let mut buf = fixture("Reason");
    let len = buf.len();
    let p = buf.as_mut_ptr();
    unsafe {
        assert_eq!(
            edgefirst_msgs_reason_set_code(p, len, reason::CODE_YIELDING),
            0
        );
        assert_eq!(
            edgefirst_msgs_reason_set_subject(p, len, reason::SUBJECT_VOID),
            0
        );
        assert_eq!(
            edgefirst_msgs_reason_set_motion(p, len, reason::MOTION_AWAY),
            0
        );
        assert_eq!(
            edgefirst_msgs_reason_set_side(p, len, reason::SIDE_AHEAD),
            0
        );
        assert_eq!(edgefirst_msgs_reason_set_subject_id(p, len, 99), 0);
        assert_eq!(edgefirst_msgs_reason_set_position(p, len, 7.0, 8.0, 9.0), 0);
        assert_eq!(edgefirst_msgs_reason_set_distance(p, len, 10.5), 0);
        assert_eq!(edgefirst_msgs_reason_set_along(p, len, 11.5), 0);
        assert_eq!(edgefirst_msgs_reason_set_time_in(p, len, 12.5), 0);
        assert_eq!(edgefirst_msgs_reason_set_time_out(p, len, 13.5), 0);
        assert_eq!(edgefirst_msgs_reason_set_eta(p, len, 14.5), 0);
        assert_eq!(edgefirst_msgs_reason_set_value(p, len, 15.5), 0);
        assert_eq!(edgefirst_msgs_reason_set_limit(p, len, 16.5), 0);
    }
    let want = ReasonView {
        code: reason::CODE_YIELDING,
        subject: reason::SUBJECT_VOID,
        motion: reason::MOTION_AWAY,
        side: reason::SIDE_AHEAD,
        label: "person",
        subject_id: 99,
        position: point(7.0, 8.0, 9.0),
        distance: 10.5,
        along: 11.5,
        time_in: 12.5,
        time_out: 13.5,
        eta: 14.5,
        value: 15.5,
        limit: 16.5,
    };
    unsafe {
        let v = edgefirst_msgs_reason_from_cdr(buf.as_ptr(), len);
        assert_reason(v, &want);
        edgefirst_msgs_reason_free(v);
    }
}

#[test]
fn edgefirst_msgs_reason_in_place_errors() {
    let rc = unsafe { edgefirst_msgs_reason_set_code(ptr::null_mut(), 0, 1) };
    assert_eq!(rc, -1);
    assert_eq!(errno(), libc::EINVAL);

    let mut buf = fixture("Reason");
    let short = buf.len() - 1;
    let rc = unsafe { edgefirst_msgs_reason_set_limit(buf.as_mut_ptr(), short, 1.0) };
    assert_eq!(rc, -1);
    assert_eq!(errno(), libc::EBADMSG);
}

// ============================================================================
// Target
// ============================================================================

#[test]
fn edgefirst_msgs_target_view_decodes_golden_fixture() {
    let bytes = fixture("Target");
    unsafe {
        let v = edgefirst_msgs_target_from_cdr(bytes.as_ptr(), bytes.len());
        assert_target(v, &followed());
        let mut cdr_len: usize = 0;
        let cdr = edgefirst_msgs_target_as_cdr(v, &mut cdr_len);
        assert_eq!(cdr, bytes.as_ptr());
        assert_eq!(cdr_len, bytes.len());
        assert_eq!(edgefirst_msgs_target_as_cdr(v, ptr::null_mut()), cdr);
        edgefirst_msgs_target_free(v);
    }
}

#[test]
fn edgefirst_msgs_target_view_decodes_empty_fixture() {
    let bytes = fixture("Target_empty");
    unsafe {
        let v = edgefirst_msgs_target_from_cdr(bytes.as_ptr(), bytes.len());
        assert_target(v, &TargetView::default());
        edgefirst_msgs_target_free(v);
    }
}

#[test]
fn edgefirst_msgs_target_builder_matches_golden_fixture() {
    let want = followed();
    let frame_id = c(want.frame_id);
    let label = c(want.label);
    unsafe {
        let b = edgefirst_msgs_target_builder_new();
        assert!(!b.is_null());
        edgefirst_msgs_target_builder_set_stamp(b, want.stamp.sec, want.stamp.nanosec);
        assert_eq!(
            edgefirst_msgs_target_builder_set_frame_id(b, frame_id.as_ptr()),
            0
        );
        edgefirst_msgs_target_builder_set_id(b, want.id);
        edgefirst_msgs_target_builder_set_state(b, want.state);
        edgefirst_msgs_target_builder_set_sources(b, want.sources);
        assert_eq!(
            edgefirst_msgs_target_builder_set_label(b, label.as_ptr()),
            0
        );
        edgefirst_msgs_target_builder_set_confidence(b, want.confidence);
        edgefirst_msgs_target_builder_set_track_id(b, want.track_id);
        edgefirst_msgs_target_builder_set_position(
            b,
            want.position.x,
            want.position.y,
            want.position.z,
        );
        edgefirst_msgs_target_builder_set_velocity(
            b,
            want.velocity.x,
            want.velocity.y,
            want.velocity.z,
        );
        assert_eq!(
            edgefirst_msgs_target_builder_set_position_covariance(
                b,
                want.position_covariance.as_ptr()
            ),
            0
        );
        edgefirst_msgs_target_builder_set_radius(b, want.radius);
        edgefirst_msgs_target_builder_set_standoff(b, want.standoff);
        edgefirst_msgs_target_builder_set_unseen(b, want.unseen);
        let bytes = finish(
            b,
            edgefirst_msgs_target_builder_build,
            edgefirst_msgs_target_builder_encode_into,
        );
        assert_eq!(bytes, fixture("Target"));
        edgefirst_msgs_target_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_target_builder_defaults_match_empty_fixture() {
    unsafe {
        let b = edgefirst_msgs_target_builder_new();
        let bytes = finish(
            b,
            edgefirst_msgs_target_builder_build,
            edgefirst_msgs_target_builder_encode_into,
        );
        assert_eq!(bytes, fixture("Target_empty"));
        edgefirst_msgs_target_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_target_view_null_and_error_paths() {
    let bytes = fixture("Target");
    unsafe {
        assert_from_cdr_errors(edgefirst_msgs_target_from_cdr, &bytes);
        edgefirst_msgs_target_free(ptr::null_mut());

        let null: *const edgefirst_msgs_target_t = ptr::null();
        assert_eq!(edgefirst_msgs_target_get_stamp_sec(null), 0);
        assert_eq!(edgefirst_msgs_target_get_stamp_nanosec(null), 0);
        assert!(edgefirst_msgs_target_get_frame_id(null).is_null());
        assert_eq!(edgefirst_msgs_target_get_id(null), 0);
        assert_eq!(edgefirst_msgs_target_get_state(null), 0);
        assert_eq!(edgefirst_msgs_target_get_sources(null), 0);
        assert!(edgefirst_msgs_target_get_label(null).is_null());
        assert_eq!(edgefirst_msgs_target_get_confidence(null), 0.0);
        assert_eq!(edgefirst_msgs_target_get_track_id(null), 0);
        let (mut x, mut y, mut z) = (7.0, 8.0, 9.0);
        edgefirst_msgs_target_get_position(null, &mut x, &mut y, &mut z);
        assert_eq!((x, y, z), (7.0, 8.0, 9.0));
        edgefirst_msgs_target_get_velocity(null, &mut x, &mut y, &mut z);
        assert_eq!((x, y, z), (7.0, 8.0, 9.0));
        let mut cov = [7.0f32; 4];
        edgefirst_msgs_target_get_position_covariance(null, cov.as_mut_ptr());
        assert_eq!(cov, [7.0; 4]);
        assert_eq!(edgefirst_msgs_target_get_radius(null), 0.0);
        assert_eq!(edgefirst_msgs_target_get_standoff(null), 0.0);
        assert_eq!(edgefirst_msgs_target_get_unseen(null), 0.0);
        let mut cdr_len: usize = 9;
        clear_errno();
        assert!(edgefirst_msgs_target_as_cdr(null, &mut cdr_len).is_null());
        assert_eq!(cdr_len, 0);
        assert_eq!(errno(), 0);

        let v = edgefirst_msgs_target_from_cdr(bytes.as_ptr(), bytes.len());
        edgefirst_msgs_target_get_position(v, ptr::null_mut(), &mut y, ptr::null_mut());
        assert_eq!(y, -0.75);
        edgefirst_msgs_target_get_velocity(v, &mut x, ptr::null_mut(), ptr::null_mut());
        assert_eq!(x, 0.5);
        edgefirst_msgs_target_get_position_covariance(v, ptr::null_mut());
        edgefirst_msgs_target_free(v);
    }
}

#[test]
fn edgefirst_msgs_target_builder_null_and_error_paths() {
    unsafe {
        let null: *mut edgefirst_msgs_target_builder_t = ptr::null_mut();
        edgefirst_msgs_target_builder_free(null);
        edgefirst_msgs_target_builder_set_stamp(null, 1, 2);
        edgefirst_msgs_target_builder_set_id(null, 1);
        edgefirst_msgs_target_builder_set_position(null, 1.0, 2.0, 3.0);
        edgefirst_msgs_target_builder_set_velocity(null, 1.0, 2.0, 3.0);
        edgefirst_msgs_target_builder_set_unseen(null, 1.0);
        let name = c("x");
        let cov = [0.0f32; 4];
        clear_errno();
        assert_eq!(
            edgefirst_msgs_target_builder_set_frame_id(null, name.as_ptr()),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);
        clear_errno();
        assert_eq!(
            edgefirst_msgs_target_builder_set_label(null, name.as_ptr()),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);
        clear_errno();
        assert_eq!(
            edgefirst_msgs_target_builder_set_position_covariance(null, cov.as_ptr()),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);

        let b = edgefirst_msgs_target_builder_new();
        let bad: [u8; 2] = [0xFF, 0x00];
        for set in [
            edgefirst_msgs_target_builder_set_frame_id
                as unsafe extern "C" fn(*mut edgefirst_msgs_target_builder_t, *const c_char) -> i32,
            edgefirst_msgs_target_builder_set_label,
        ] {
            clear_errno();
            assert_eq!(set(b, ptr::null()), -1);
            assert_eq!(errno(), libc::EINVAL);
            clear_errno();
            assert_eq!(set(b, bad.as_ptr() as *const c_char), -1);
            assert_eq!(errno(), libc::EINVAL);
        }
        clear_errno();
        assert_eq!(
            edgefirst_msgs_target_builder_set_position_covariance(b, ptr::null()),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);
        assert_finish_null_args(
            b,
            edgefirst_msgs_target_builder_build,
            edgefirst_msgs_target_builder_encode_into,
        );
        edgefirst_msgs_target_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_target_in_place_setters() {
    let mut buf = fixture("Target");
    let len = buf.len();
    let p = buf.as_mut_ptr();
    let cov = [20.5f32, 21.5, 22.5, 23.5];
    unsafe {
        assert_eq!(edgefirst_msgs_target_set_stamp(p, len, 42, 43), 0);
        assert_eq!(edgefirst_msgs_target_set_id(p, len, 99), 0);
        assert_eq!(
            edgefirst_msgs_target_set_state(p, len, target::STATE_LOST),
            0
        );
        assert_eq!(
            edgefirst_msgs_target_set_sources(p, len, target::SOURCE_RADIO),
            0
        );
        assert_eq!(edgefirst_msgs_target_set_confidence(p, len, 0.5), 0);
        assert_eq!(edgefirst_msgs_target_set_track_id(p, len, 98), 0);
        assert_eq!(edgefirst_msgs_target_set_position(p, len, 7.0, 8.0, 9.0), 0);
        assert_eq!(
            edgefirst_msgs_target_set_velocity(p, len, 10.0, 11.0, 12.0),
            0
        );
        assert_eq!(
            edgefirst_msgs_target_set_position_covariance(p, len, cov.as_ptr()),
            0
        );
        assert_eq!(edgefirst_msgs_target_set_radius(p, len, 13.5), 0);
        assert_eq!(edgefirst_msgs_target_set_standoff(p, len, 14.5), 0);
        assert_eq!(edgefirst_msgs_target_set_unseen(p, len, 15.5), 0);
    }
    let want = TargetView {
        stamp: Time {
            sec: 42,
            nanosec: 43,
        },
        frame_id: FRAME_ID,
        id: 99,
        state: target::STATE_LOST,
        sources: target::SOURCE_RADIO,
        label: "person",
        confidence: 0.5,
        track_id: 98,
        position: point(7.0, 8.0, 9.0),
        velocity: Vector3 {
            x: 10.0,
            y: 11.0,
            z: 12.0,
        },
        position_covariance: cov,
        radius: 13.5,
        standoff: 14.5,
        unseen: 15.5,
    };
    unsafe {
        let v = edgefirst_msgs_target_from_cdr(buf.as_ptr(), len);
        assert_target(v, &want);
        edgefirst_msgs_target_free(v);
    }
}

#[test]
fn edgefirst_msgs_target_in_place_errors() {
    clear_errno();
    let rc = unsafe { edgefirst_msgs_target_set_id(ptr::null_mut(), 0, 1) };
    assert_eq!(rc, -1);
    assert_eq!(errno(), libc::EINVAL);

    let mut buf = fixture("Target");
    let len = buf.len();
    clear_errno();
    let rc = unsafe {
        edgefirst_msgs_target_set_position_covariance(buf.as_mut_ptr(), len, ptr::null())
    };
    assert_eq!(rc, -1);
    assert_eq!(errno(), libc::EINVAL);

    clear_errno();
    let rc = unsafe { edgefirst_msgs_target_set_unseen(buf.as_mut_ptr(), len - 1, 1.0) };
    assert_eq!(rc, -1);
    assert_eq!(errno(), libc::EBADMSG);
}

#[test]
fn edgefirst_msgs_target_constants_match_schema() {
    assert_eq!(
        [
            target::STATE_NONE,
            target::STATE_OBSERVED,
            target::STATE_PREDICTED,
            target::STATE_LOST,
        ],
        [0, 1, 2, 3]
    );
    assert_eq!(
        [
            target::SOURCE_LIDAR,
            target::SOURCE_CAMERA,
            target::SOURCE_RADAR,
            target::SOURCE_MARKER,
            target::SOURCE_RADIO,
            target::SOURCE_OPERATOR,
        ],
        [1, 2, 4, 8, 16, 32]
    );
}

// ============================================================================
// CostmapStatus
// ============================================================================

#[test]
fn edgefirst_msgs_costmap_status_view_decodes_golden_fixture() {
    let bytes = fixture("CostmapStatus");
    unsafe {
        let v = edgefirst_msgs_costmap_status_from_cdr(bytes.as_ptr(), bytes.len());
        assert!(!v.is_null());
        assert_eq!(edgefirst_msgs_costmap_status_get_stamp_sec(v), STAMP.sec);
        assert_eq!(
            edgefirst_msgs_costmap_status_get_stamp_nanosec(v),
            STAMP.nanosec
        );
        assert_eq!(
            text(edgefirst_msgs_costmap_status_get_frame_id(v)),
            FRAME_ID
        );
        assert_eq!(
            edgefirst_msgs_costmap_status_get_reset_stamp_sec(v),
            RESET_STAMP.sec
        );
        assert_eq!(
            edgefirst_msgs_costmap_status_get_reset_stamp_nanosec(v),
            RESET_STAMP.nanosec
        );
        assert_eq!(edgefirst_msgs_costmap_status_get_scans_processed(v), 1200);
        assert_eq!(edgefirst_msgs_costmap_status_get_scans_skipped(v), 7);
        assert_eq!(edgefirst_msgs_costmap_status_get_scans_dropped(v), 3);
        assert_eq!(edgefirst_msgs_costmap_status_get_class_misses(v), 11);
        assert_eq!(edgefirst_msgs_costmap_status_get_conflicts(v), 42);
        assert_eq!(edgefirst_msgs_costmap_status_get_flags(v), 5);
        assert_eq!(edgefirst_msgs_costmap_status_get_trusted_range(v), 5.5);
        assert_eq!(
            edgefirst_msgs_costmap_status_get_pose_source(v),
            costmap_status::POSE_SOURCE_STATIC
        );
        assert_eq!(
            edgefirst_msgs_costmap_status_get_source_mode(v),
            costmap_status::SOURCE_LIDAR_CAMERA
        );
        assert_eq!(
            edgefirst_msgs_costmap_status_get_lidar_health(v),
            costmap_status::HEALTH_OK
        );
        assert_eq!(
            edgefirst_msgs_costmap_status_get_camera_health(v),
            costmap_status::HEALTH_STALE
        );
        assert_eq!(
            edgefirst_msgs_costmap_status_get_imu_health(v),
            costmap_status::HEALTH_MISSING
        );
        assert_eq!(
            edgefirst_msgs_costmap_status_get_map_stamp_sec(v),
            MAP_STAMP.sec
        );
        assert_eq!(
            edgefirst_msgs_costmap_status_get_map_stamp_nanosec(v),
            MAP_STAMP.nanosec
        );
        let last_change = edgefirst_msgs_costmap_status_get_last_change(v);
        assert_reason(last_change, &poses_lost());
        assert_eq!(
            edgefirst_msgs_costmap_status_get_last_change_stamp_sec(v),
            CHANGE_STAMP.sec
        );
        assert_eq!(
            edgefirst_msgs_costmap_status_get_last_change_stamp_nanosec(v),
            CHANGE_STAMP.nanosec
        );
        assert_eq!(edgefirst_msgs_costmap_status_get_blind_range(v), 0.875);
        assert_eq!(edgefirst_msgs_costmap_status_get_tracks(v), 5);

        let mut cdr_len: usize = 0;
        let cdr = edgefirst_msgs_costmap_status_as_cdr(v, &mut cdr_len);
        assert_eq!(cdr, bytes.as_ptr());
        assert_eq!(cdr_len, bytes.len());

        clear_errno();
        edgefirst_msgs_reason_free(last_change as *mut edgefirst_msgs_reason_t);
        assert_eq!(errno(), libc::EINVAL);
        assert_reason(
            edgefirst_msgs_costmap_status_get_last_change(v),
            &poses_lost(),
        );
        edgefirst_msgs_costmap_status_free(v);
    }
}

#[test]
fn edgefirst_msgs_costmap_status_view_decodes_empty_fixture() {
    let bytes = fixture("CostmapStatus_empty");
    unsafe {
        let v = edgefirst_msgs_costmap_status_from_cdr(bytes.as_ptr(), bytes.len());
        assert!(!v.is_null());
        assert_eq!(edgefirst_msgs_costmap_status_get_stamp_sec(v), 0);
        assert_eq!(text(edgefirst_msgs_costmap_status_get_frame_id(v)), "");
        assert_eq!(edgefirst_msgs_costmap_status_get_flags(v), 0);
        assert!(edgefirst_msgs_costmap_status_get_trusted_range(v).is_nan());
        assert_eq!(edgefirst_msgs_costmap_status_get_map_stamp_sec(v), 0);
        assert_eq!(edgefirst_msgs_costmap_status_get_map_stamp_nanosec(v), 0);
        assert_reason(
            edgefirst_msgs_costmap_status_get_last_change(v),
            &ReasonView::default(),
        );
        assert_eq!(
            edgefirst_msgs_costmap_status_get_last_change_stamp_sec(v),
            0
        );
        assert!(edgefirst_msgs_costmap_status_get_blind_range(v).is_nan());
        assert_eq!(edgefirst_msgs_costmap_status_get_tracks(v), 0);
        edgefirst_msgs_costmap_status_free(v);
    }
}

#[test]
fn edgefirst_msgs_costmap_status_view_null_and_error_paths() {
    let bytes = fixture("CostmapStatus");
    unsafe {
        assert_from_cdr_errors(edgefirst_msgs_costmap_status_from_cdr, &bytes);
        let null: *const edgefirst_msgs_costmap_status_t = ptr::null();
        assert_eq!(edgefirst_msgs_costmap_status_get_map_stamp_sec(null), 0);
        assert_eq!(edgefirst_msgs_costmap_status_get_map_stamp_nanosec(null), 0);
        clear_errno();
        assert!(edgefirst_msgs_costmap_status_get_last_change(null).is_null());
        assert_eq!(errno(), libc::EINVAL);
        assert_eq!(
            edgefirst_msgs_costmap_status_get_last_change_stamp_sec(null),
            0
        );
        assert_eq!(
            edgefirst_msgs_costmap_status_get_last_change_stamp_nanosec(null),
            0
        );
        assert_eq!(edgefirst_msgs_costmap_status_get_blind_range(null), 0.0);
        assert_eq!(edgefirst_msgs_costmap_status_get_tracks(null), 0);
        let mut cdr_len: usize = 9;
        assert!(edgefirst_msgs_costmap_status_as_cdr(null, &mut cdr_len).is_null());
        assert_eq!(cdr_len, 0);
    }
}

// ============================================================================
// PlannerStatus
// ============================================================================

#[test]
fn edgefirst_msgs_planner_status_view_decodes_golden_fixture() {
    let bytes = fixture("PlannerStatus");
    unsafe {
        let v = edgefirst_msgs_planner_status_from_cdr(bytes.as_ptr(), bytes.len());
        assert!(!v.is_null());
        assert_eq!(edgefirst_msgs_planner_status_get_stamp_sec(v), STAMP.sec);
        assert_eq!(
            edgefirst_msgs_planner_status_get_stamp_nanosec(v),
            STAMP.nanosec
        );
        assert_eq!(
            text(edgefirst_msgs_planner_status_get_frame_id(v)),
            FRAME_ID
        );
        assert_eq!(
            edgefirst_msgs_planner_status_get_reset_stamp_sec(v),
            RESET_STAMP.sec
        );
        assert_eq!(
            edgefirst_msgs_planner_status_get_reset_stamp_nanosec(v),
            RESET_STAMP.nanosec
        );
        assert_eq!(edgefirst_msgs_planner_status_get_plans(v), 345);
        assert_eq!(edgefirst_msgs_planner_status_get_failed_checks(v), 12);
        assert_eq!(edgefirst_msgs_planner_status_get_inputs_skipped(v), 4);
        assert_eq!(edgefirst_msgs_planner_status_get_changes(v), 9);
        assert_eq!(edgefirst_msgs_planner_status_get_reroutes(v), 3);
        assert_eq!(edgefirst_msgs_planner_status_get_holds(v), 6);
        assert_eq!(
            edgefirst_msgs_planner_status_get_state(v),
            planner_status::STATE_REPLANNING
        );
        assert_eq!(edgefirst_msgs_planner_status_get_length(v), 7.5);
        assert_eq!(edgefirst_msgs_planner_status_get_cost(v), 9.25);
        assert_eq!(edgefirst_msgs_planner_status_get_known_free_length(v), 3.25);
        assert_eq!(edgefirst_msgs_planner_status_get_speed_limit(v), 0.75);
        assert_eq!(
            edgefirst_msgs_planner_status_get_speed_limit_term(v),
            planner_status::TERM_TIME_TO_COLLISION
        );
        assert_eq!(edgefirst_msgs_planner_status_get_time_to_collision(v), 2.5);
        assert_reason(edgefirst_msgs_planner_status_get_cause(v), &path_blocked());
        assert_reason(
            edgefirst_msgs_planner_status_get_last_change(v),
            &rerouted(),
        );
        assert_eq!(
            edgefirst_msgs_planner_status_get_last_change_stamp_sec(v),
            CHANGE_STAMP.sec
        );
        assert_eq!(
            edgefirst_msgs_planner_status_get_last_change_stamp_nanosec(v),
            CHANGE_STAMP.nanosec
        );
        let want = advisories();
        assert_eq!(
            edgefirst_msgs_planner_status_get_advisories_len(v) as usize,
            want.len()
        );
        for (i, w) in want.iter().enumerate() {
            assert_reason(edgefirst_msgs_planner_status_get_advisory(v, i as u32), w);
        }
        clear_errno();
        assert!(edgefirst_msgs_planner_status_get_advisory(v, want.len() as u32).is_null());
        assert_eq!(errno(), libc::EINVAL);
        let (mut x, mut y, mut z) = (0.0, 0.0, 0.0);
        edgefirst_msgs_planner_status_get_suggested_goal(v, &mut x, &mut y, &mut z);
        assert_eq!((x, y, z), (4.5, -2.25, 0.0));
        assert_target(edgefirst_msgs_planner_status_get_target(v), &followed());

        let mut cdr_len: usize = 0;
        let cdr = edgefirst_msgs_planner_status_as_cdr(v, &mut cdr_len);
        assert_eq!(cdr, bytes.as_ptr());
        assert_eq!(cdr_len, bytes.len());

        let advisory = edgefirst_msgs_planner_status_get_advisory(v, 0);
        clear_errno();
        edgefirst_msgs_reason_free(advisory as *mut edgefirst_msgs_reason_t);
        assert_eq!(errno(), libc::EINVAL);
        assert_reason(edgefirst_msgs_planner_status_get_advisory(v, 0), &want[0]);

        let held = edgefirst_msgs_planner_status_get_target(v);
        clear_errno();
        edgefirst_msgs_target_free(held as *mut edgefirst_msgs_target_t);
        assert_eq!(errno(), libc::EINVAL);
        let mut held_len: usize = 9;
        clear_errno();
        assert!(edgefirst_msgs_target_as_cdr(held, &mut held_len).is_null());
        assert_eq!(held_len, 0);
        assert_eq!(errno(), libc::EINVAL);
        assert_target(edgefirst_msgs_planner_status_get_target(v), &followed());
        edgefirst_msgs_planner_status_free(v);
    }
}

#[test]
fn edgefirst_msgs_planner_status_view_decodes_empty_fixture() {
    let bytes = fixture("PlannerStatus_empty");
    unsafe {
        let v = edgefirst_msgs_planner_status_from_cdr(bytes.as_ptr(), bytes.len());
        assert!(!v.is_null());
        assert_eq!(text(edgefirst_msgs_planner_status_get_frame_id(v)), "");
        assert_eq!(edgefirst_msgs_planner_status_get_changes(v), 0);
        assert_eq!(edgefirst_msgs_planner_status_get_reroutes(v), 0);
        assert_eq!(edgefirst_msgs_planner_status_get_holds(v), 0);
        assert!(edgefirst_msgs_planner_status_get_length(v).is_nan());
        assert!(edgefirst_msgs_planner_status_get_cost(v).is_nan());
        assert_reason(
            edgefirst_msgs_planner_status_get_cause(v),
            &ReasonView::default(),
        );
        assert_reason(
            edgefirst_msgs_planner_status_get_last_change(v),
            &ReasonView::default(),
        );
        assert_eq!(
            edgefirst_msgs_planner_status_get_last_change_stamp_sec(v),
            0
        );
        assert_eq!(edgefirst_msgs_planner_status_get_advisories_len(v), 0);
        clear_errno();
        assert!(edgefirst_msgs_planner_status_get_advisory(v, 0).is_null());
        assert_eq!(errno(), libc::EINVAL);
        let (mut x, mut y, mut z) = (0.0f64, 0.0f64, 0.0f64);
        edgefirst_msgs_planner_status_get_suggested_goal(v, &mut x, &mut y, &mut z);
        assert!(x.is_nan() && y.is_nan() && z.is_nan());
        assert_target(
            edgefirst_msgs_planner_status_get_target(v),
            &TargetView::default(),
        );
        edgefirst_msgs_planner_status_free(v);
    }
}

#[test]
fn edgefirst_msgs_planner_status_view_null_and_error_paths() {
    let bytes = fixture("PlannerStatus");
    unsafe {
        assert_from_cdr_errors(edgefirst_msgs_planner_status_from_cdr, &bytes);
        let null: *const edgefirst_msgs_planner_status_t = ptr::null();
        assert_eq!(edgefirst_msgs_planner_status_get_changes(null), 0);
        assert_eq!(edgefirst_msgs_planner_status_get_reroutes(null), 0);
        assert_eq!(edgefirst_msgs_planner_status_get_holds(null), 0);
        assert_eq!(edgefirst_msgs_planner_status_get_length(null), 0.0);
        assert_eq!(edgefirst_msgs_planner_status_get_cost(null), 0.0);
        clear_errno();
        assert!(edgefirst_msgs_planner_status_get_cause(null).is_null());
        assert_eq!(errno(), libc::EINVAL);
        clear_errno();
        assert!(edgefirst_msgs_planner_status_get_last_change(null).is_null());
        assert_eq!(errno(), libc::EINVAL);
        assert_eq!(
            edgefirst_msgs_planner_status_get_last_change_stamp_sec(null),
            0
        );
        assert_eq!(
            edgefirst_msgs_planner_status_get_last_change_stamp_nanosec(null),
            0
        );
        assert_eq!(edgefirst_msgs_planner_status_get_advisories_len(null), 0);
        clear_errno();
        assert!(edgefirst_msgs_planner_status_get_advisory(null, 0).is_null());
        assert_eq!(errno(), libc::EINVAL);
        let (mut x, mut y, mut z) = (7.0, 8.0, 9.0);
        edgefirst_msgs_planner_status_get_suggested_goal(null, &mut x, &mut y, &mut z);
        assert_eq!((x, y, z), (7.0, 8.0, 9.0));
        clear_errno();
        assert!(edgefirst_msgs_planner_status_get_target(null).is_null());
        assert_eq!(errno(), libc::EINVAL);
        let mut cdr_len: usize = 9;
        assert!(edgefirst_msgs_planner_status_as_cdr(null, &mut cdr_len).is_null());
        assert_eq!(cdr_len, 0);
    }
}

// ============================================================================
// ControllerStatus
// ============================================================================

fn obstacle_ahead() -> ReasonView<'static> {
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

type TwistGetter = unsafe extern "C" fn(
    *const edgefirst_msgs_controller_status_t,
    *mut f64,
    *mut f64,
    *mut f64,
    *mut f64,
    *mut f64,
    *mut f64,
);

unsafe fn controller_twist(
    v: *const edgefirst_msgs_controller_status_t,
    get: TwistGetter,
) -> [f64; 6] {
    let mut t = [0.0f64; 6];
    let p = t.as_mut_ptr();
    get(v, p, p.add(1), p.add(2), p.add(3), p.add(4), p.add(5));
    t
}

#[test]
fn edgefirst_msgs_controller_status_view_decodes_golden_fixture() {
    use controller_status as cs;
    let bytes = fixture("ControllerStatus");
    unsafe {
        let v = edgefirst_msgs_controller_status_from_cdr(bytes.as_ptr(), bytes.len());
        assert!(!v.is_null());
        assert_eq!(edgefirst_msgs_controller_status_get_stamp_sec(v), STAMP.sec);
        assert_eq!(
            edgefirst_msgs_controller_status_get_stamp_nanosec(v),
            STAMP.nanosec
        );
        assert_eq!(
            text(edgefirst_msgs_controller_status_get_frame_id(v)),
            "base"
        );
        assert_eq!(
            edgefirst_msgs_controller_status_get_reset_stamp_sec(v),
            RESET_STAMP.sec
        );
        assert_eq!(
            edgefirst_msgs_controller_status_get_reset_stamp_nanosec(v),
            RESET_STAMP.nanosec
        );
        assert_eq!(edgefirst_msgs_controller_status_get_stops(v), 14);
        assert_eq!(edgefirst_msgs_controller_status_get_slowdowns(v), 27);
        assert_eq!(edgefirst_msgs_controller_status_get_waits(v), 5);
        assert_eq!(edgefirst_msgs_controller_status_get_blocks(v), 2);
        assert_eq!(edgefirst_msgs_controller_status_get_mode(v), cs::MODE_DRIVE);
        assert_eq!(
            edgefirst_msgs_controller_status_get_state(v),
            cs::STATE_ARRIVED
        );
        assert_eq!(
            edgefirst_msgs_controller_status_get_owner(v),
            cs::OWNER_NAVIGATION
        );
        assert_eq!(
            edgefirst_msgs_controller_status_get_robot_mode(v),
            cs::ROBOT_MODE_ESTOP
        );
        assert_eq!(
            edgefirst_msgs_controller_status_get_verdict(v),
            cs::VERDICT_STOPPED
        );
        assert_eq!(
            edgefirst_msgs_controller_status_get_speed_cap_term(v),
            cs::TERM_GUARD
        );
        assert_eq!(edgefirst_msgs_controller_status_get_speed_cap(v), 0.375);
        assert_eq!(edgefirst_msgs_controller_status_get_free_distance(v), 1.25);
        assert_eq!(
            edgefirst_msgs_controller_status_get_cross_track_error(v),
            -0.0625
        );
        assert_eq!(edgefirst_msgs_controller_status_get_goal_distance(v), 8.5);
        assert_eq!(
            edgefirst_msgs_controller_status_get_target_bearing(v),
            -0.25
        );
        assert_eq!(
            controller_twist(v, edgefirst_msgs_controller_status_get_requested),
            [0.75, 0.125, 0.0, 0.0, 0.0, 0.25]
        );
        assert_eq!(
            controller_twist(v, edgefirst_msgs_controller_status_get_sent),
            [0.375, 0.0625, 0.0, 0.0, 0.0, 0.125]
        );
        assert_eq!(
            controller_twist(v, edgefirst_msgs_controller_status_get_measured),
            [0.5, -0.03125, 0.015625, -0.25, 0.5, 0.1875]
        );
        let mut lx = 0.0f64;
        let mut az = 0.0f64;
        edgefirst_msgs_controller_status_get_requested(
            v,
            &mut lx,
            ptr::null_mut(),
            ptr::null_mut(),
            ptr::null_mut(),
            ptr::null_mut(),
            &mut az,
        );
        assert_eq!((lx, az), (0.75, 0.25));
        assert_reason(
            edgefirst_msgs_controller_status_get_reason(v),
            &obstacle_ahead(),
        );

        let mut cdr_len: usize = 0;
        let cdr = edgefirst_msgs_controller_status_as_cdr(v, &mut cdr_len);
        assert_eq!(cdr, bytes.as_ptr());
        assert_eq!(cdr_len, bytes.len());

        let reason = edgefirst_msgs_controller_status_get_reason(v);
        clear_errno();
        edgefirst_msgs_reason_free(reason as *mut edgefirst_msgs_reason_t);
        assert_eq!(errno(), libc::EINVAL);
        assert_reason(
            edgefirst_msgs_controller_status_get_reason(v),
            &obstacle_ahead(),
        );
        edgefirst_msgs_controller_status_free(v);
    }
}

#[test]
fn edgefirst_msgs_controller_status_view_decodes_empty_fixture() {
    let bytes = fixture("ControllerStatus_empty");
    unsafe {
        let v = edgefirst_msgs_controller_status_from_cdr(bytes.as_ptr(), bytes.len());
        assert!(!v.is_null());
        assert_eq!(edgefirst_msgs_controller_status_get_stamp_sec(v), 0);
        assert_eq!(edgefirst_msgs_controller_status_get_stamp_nanosec(v), 0);
        assert_eq!(text(edgefirst_msgs_controller_status_get_frame_id(v)), "");
        assert_eq!(edgefirst_msgs_controller_status_get_reset_stamp_sec(v), 0);
        assert_eq!(
            edgefirst_msgs_controller_status_get_reset_stamp_nanosec(v),
            0
        );
        assert_eq!(edgefirst_msgs_controller_status_get_stops(v), 0);
        assert_eq!(edgefirst_msgs_controller_status_get_slowdowns(v), 0);
        assert_eq!(edgefirst_msgs_controller_status_get_waits(v), 0);
        assert_eq!(edgefirst_msgs_controller_status_get_blocks(v), 0);
        assert_eq!(edgefirst_msgs_controller_status_get_mode(v), 0);
        assert_eq!(edgefirst_msgs_controller_status_get_state(v), 0);
        assert_eq!(edgefirst_msgs_controller_status_get_owner(v), 0);
        assert_eq!(edgefirst_msgs_controller_status_get_robot_mode(v), 0);
        assert_eq!(edgefirst_msgs_controller_status_get_verdict(v), 0);
        assert_eq!(edgefirst_msgs_controller_status_get_speed_cap_term(v), 0);
        assert!(edgefirst_msgs_controller_status_get_speed_cap(v).is_nan());
        assert!(edgefirst_msgs_controller_status_get_free_distance(v).is_nan());
        assert!(edgefirst_msgs_controller_status_get_cross_track_error(v).is_nan());
        assert!(edgefirst_msgs_controller_status_get_goal_distance(v).is_nan());
        assert!(edgefirst_msgs_controller_status_get_target_bearing(v).is_nan());
        assert!(
            controller_twist(v, edgefirst_msgs_controller_status_get_requested)
                .iter()
                .all(|c| c.is_nan())
        );
        assert!(
            controller_twist(v, edgefirst_msgs_controller_status_get_sent)
                .iter()
                .all(|c| c.is_nan())
        );
        assert!(
            controller_twist(v, edgefirst_msgs_controller_status_get_measured)
                .iter()
                .all(|c| c.is_nan())
        );
        assert_reason(
            edgefirst_msgs_controller_status_get_reason(v),
            &ReasonView::default(),
        );
        edgefirst_msgs_controller_status_free(v);
    }
}

#[test]
fn edgefirst_msgs_controller_status_view_null_and_error_paths() {
    let bytes = fixture("ControllerStatus");
    unsafe {
        assert_from_cdr_errors(edgefirst_msgs_controller_status_from_cdr, &bytes);
        edgefirst_msgs_controller_status_free(ptr::null_mut());
        let null: *const edgefirst_msgs_controller_status_t = ptr::null();
        assert_eq!(edgefirst_msgs_controller_status_get_stamp_sec(null), 0);
        assert_eq!(edgefirst_msgs_controller_status_get_stamp_nanosec(null), 0);
        assert!(edgefirst_msgs_controller_status_get_frame_id(null).is_null());
        assert_eq!(
            edgefirst_msgs_controller_status_get_reset_stamp_sec(null),
            0
        );
        assert_eq!(
            edgefirst_msgs_controller_status_get_reset_stamp_nanosec(null),
            0
        );
        assert_eq!(edgefirst_msgs_controller_status_get_stops(null), 0);
        assert_eq!(edgefirst_msgs_controller_status_get_slowdowns(null), 0);
        assert_eq!(edgefirst_msgs_controller_status_get_waits(null), 0);
        assert_eq!(edgefirst_msgs_controller_status_get_blocks(null), 0);
        assert_eq!(edgefirst_msgs_controller_status_get_mode(null), 0);
        assert_eq!(edgefirst_msgs_controller_status_get_state(null), 0);
        assert_eq!(edgefirst_msgs_controller_status_get_owner(null), 0);
        assert_eq!(edgefirst_msgs_controller_status_get_robot_mode(null), 0);
        assert_eq!(edgefirst_msgs_controller_status_get_verdict(null), 0);
        assert_eq!(edgefirst_msgs_controller_status_get_speed_cap_term(null), 0);
        assert_eq!(edgefirst_msgs_controller_status_get_speed_cap(null), 0.0);
        assert_eq!(
            edgefirst_msgs_controller_status_get_free_distance(null),
            0.0
        );
        assert_eq!(
            edgefirst_msgs_controller_status_get_cross_track_error(null),
            0.0
        );
        assert_eq!(
            edgefirst_msgs_controller_status_get_goal_distance(null),
            0.0
        );
        assert_eq!(
            edgefirst_msgs_controller_status_get_target_bearing(null),
            0.0
        );
        for get in [
            edgefirst_msgs_controller_status_get_requested as TwistGetter,
            edgefirst_msgs_controller_status_get_sent,
            edgefirst_msgs_controller_status_get_measured,
        ] {
            let mut t = [7.0f64; 6];
            let p = t.as_mut_ptr();
            get(null, p, p.add(1), p.add(2), p.add(3), p.add(4), p.add(5));
            assert_eq!(t, [7.0; 6]);
        }
        clear_errno();
        assert!(edgefirst_msgs_controller_status_get_reason(null).is_null());
        assert_eq!(errno(), libc::EINVAL);
        let mut cdr_len: usize = 9;
        assert!(edgefirst_msgs_controller_status_as_cdr(null, &mut cdr_len).is_null());
        assert_eq!(cdr_len, 0);
    }
}

// ============================================================================
// ObstacleTrack
// ============================================================================

#[test]
fn edgefirst_msgs_obstacle_track_view_decodes_golden_fixture() {
    let bytes = fixture("ObstacleTrack");
    unsafe {
        let v = edgefirst_msgs_obstacle_track_from_cdr(bytes.as_ptr(), bytes.len());
        assert_track(v, &person());
        edgefirst_msgs_obstacle_track_free(v);
    }
}

#[test]
fn edgefirst_msgs_obstacle_track_view_decodes_empty_fixture() {
    let bytes = fixture("ObstacleTrack_empty");
    unsafe {
        let v = edgefirst_msgs_obstacle_track_from_cdr(bytes.as_ptr(), bytes.len());
        assert_track(v, &ObstacleTrackView::default());
        edgefirst_msgs_obstacle_track_free(v);
    }
}

#[test]
fn edgefirst_msgs_obstacle_track_builder_matches_golden_fixture() {
    let want = person();
    let label = c(want.label);
    let prediction = xyz(&want.prediction);
    unsafe {
        let b = edgefirst_msgs_obstacle_track_builder_new();
        assert!(!b.is_null());
        edgefirst_msgs_obstacle_track_builder_set_id(b, want.id);
        edgefirst_msgs_obstacle_track_builder_set_camera_track_id(b, want.camera_track_id);
        edgefirst_msgs_obstacle_track_builder_set_state(b, want.state);
        edgefirst_msgs_obstacle_track_builder_set_sources(b, want.sources);
        edgefirst_msgs_obstacle_track_builder_set_dynamic(b, want.dynamic);
        assert_eq!(
            edgefirst_msgs_obstacle_track_builder_set_label(b, label.as_ptr()),
            0
        );
        edgefirst_msgs_obstacle_track_builder_set_confidence(b, want.confidence);
        edgefirst_msgs_obstacle_track_builder_set_position(
            b,
            want.position.x,
            want.position.y,
            want.position.z,
        );
        edgefirst_msgs_obstacle_track_builder_set_velocity(
            b,
            want.velocity.x,
            want.velocity.y,
            want.velocity.z,
        );
        assert_eq!(
            edgefirst_msgs_obstacle_track_builder_set_position_covariance(
                b,
                want.position_covariance.as_ptr()
            ),
            0
        );
        assert_eq!(
            edgefirst_msgs_obstacle_track_builder_set_velocity_covariance(
                b,
                want.velocity_covariance.as_ptr()
            ),
            0
        );
        edgefirst_msgs_obstacle_track_builder_set_radius(b, want.radius);
        edgefirst_msgs_obstacle_track_builder_set_expected_radius(b, want.expected_radius);
        edgefirst_msgs_obstacle_track_builder_set_length(b, want.length);
        edgefirst_msgs_obstacle_track_builder_set_width(b, want.width);
        edgefirst_msgs_obstacle_track_builder_set_heading(b, want.heading);
        edgefirst_msgs_obstacle_track_builder_set_height(b, want.height);
        edgefirst_msgs_obstacle_track_builder_set_points(b, want.points);
        edgefirst_msgs_obstacle_track_builder_set_age(b, want.age);
        edgefirst_msgs_obstacle_track_builder_set_unseen(b, want.unseen);
        edgefirst_msgs_obstacle_track_builder_set_prediction_step(b, want.prediction_step);
        assert_eq!(
            edgefirst_msgs_obstacle_track_builder_set_prediction(
                b,
                prediction.as_ptr(),
                prediction.len() / 3
            ),
            0
        );
        assert_eq!(
            edgefirst_msgs_obstacle_track_builder_set_prediction_sigma(
                b,
                want.prediction_sigma.as_ptr(),
                want.prediction_sigma.len()
            ),
            0
        );
        let bytes = finish(
            b,
            edgefirst_msgs_obstacle_track_builder_build,
            edgefirst_msgs_obstacle_track_builder_encode_into,
        );
        assert_eq!(bytes, fixture("ObstacleTrack"));

        assert_eq!(
            edgefirst_msgs_obstacle_track_builder_set_prediction(b, ptr::null(), 0),
            0
        );
        assert_eq!(
            edgefirst_msgs_obstacle_track_builder_set_prediction_sigma(b, ptr::null(), 0),
            0
        );
        let cleared = finish(
            b,
            edgefirst_msgs_obstacle_track_builder_build,
            edgefirst_msgs_obstacle_track_builder_encode_into,
        );
        let decoded = edgefirst_msgs::ObstacleTrack::from_cdr(&cleared[..]).unwrap();
        assert_eq!(decoded.prediction_len(), 0);
        assert!(decoded.prediction_sigma().is_empty());
        edgefirst_msgs_obstacle_track_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_obstacle_track_builder_defaults_match_empty_fixture() {
    unsafe {
        let b = edgefirst_msgs_obstacle_track_builder_new();
        let bytes = finish(
            b,
            edgefirst_msgs_obstacle_track_builder_build,
            edgefirst_msgs_obstacle_track_builder_encode_into,
        );
        assert_eq!(bytes, fixture("ObstacleTrack_empty"));
        edgefirst_msgs_obstacle_track_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_obstacle_track_elem_init_gives_unknown_track() {
    unsafe {
        let e = track_elem_init();
        assert_eq!((e.id, e.camera_track_id, e.state, e.sources), (0, 0, 0, 0));
        assert!(!e.dynamic);
        assert_eq!(text(e.label), "");
        assert!(e.confidence.is_nan());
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
        for v in e.position_covariance.iter().chain(&e.velocity_covariance) {
            assert!(v.is_nan());
        }
        for v in [
            e.radius,
            e.expected_radius,
            e.length,
            e.width,
            e.heading,
            e.height,
            e.age,
            e.unseen,
        ] {
            assert!(v.is_nan());
        }
        assert_eq!(e.points, 0);
        assert_eq!(e.prediction_step, 0.0);
        assert!(e.prediction.is_null());
        assert_eq!(e.prediction_count, 0);
        assert!(e.prediction_sigma.is_null());
        assert_eq!(e.prediction_sigma_count, 0);
        edgefirst_msgs_obstacle_track_elem_init(ptr::null_mut());
    }
}

#[test]
fn edgefirst_msgs_obstacle_track_view_null_and_error_paths() {
    let bytes = fixture("ObstacleTrack");
    unsafe {
        assert_from_cdr_errors(edgefirst_msgs_obstacle_track_from_cdr, &bytes);
        edgefirst_msgs_obstacle_track_free(ptr::null_mut());

        let null: *const edgefirst_msgs_obstacle_track_t = ptr::null();
        assert_eq!(edgefirst_msgs_obstacle_track_get_id(null), 0);
        assert_eq!(edgefirst_msgs_obstacle_track_get_camera_track_id(null), 0);
        assert_eq!(edgefirst_msgs_obstacle_track_get_state(null), 0);
        assert_eq!(edgefirst_msgs_obstacle_track_get_sources(null), 0);
        assert!(!edgefirst_msgs_obstacle_track_get_dynamic(null));
        assert!(edgefirst_msgs_obstacle_track_get_label(null).is_null());
        assert_eq!(edgefirst_msgs_obstacle_track_get_confidence(null), 0.0);
        let (mut x, mut y, mut z) = (7.0, 8.0, 9.0);
        edgefirst_msgs_obstacle_track_get_position(null, &mut x, &mut y, &mut z);
        edgefirst_msgs_obstacle_track_get_velocity(null, &mut x, &mut y, &mut z);
        assert_eq!((x, y, z), (7.0, 8.0, 9.0));
        let mut cov = [5.0f32; 4];
        edgefirst_msgs_obstacle_track_get_position_covariance(null, cov.as_mut_ptr());
        edgefirst_msgs_obstacle_track_get_velocity_covariance(null, cov.as_mut_ptr());
        assert_eq!(cov, [5.0; 4]);
        assert_eq!(edgefirst_msgs_obstacle_track_get_radius(null), 0.0);
        assert_eq!(edgefirst_msgs_obstacle_track_get_expected_radius(null), 0.0);
        assert_eq!(edgefirst_msgs_obstacle_track_get_length(null), 0.0);
        assert_eq!(edgefirst_msgs_obstacle_track_get_width(null), 0.0);
        assert_eq!(edgefirst_msgs_obstacle_track_get_heading(null), 0.0);
        assert_eq!(edgefirst_msgs_obstacle_track_get_height(null), 0.0);
        assert_eq!(edgefirst_msgs_obstacle_track_get_points(null), 0);
        assert_eq!(edgefirst_msgs_obstacle_track_get_age(null), 0.0);
        assert_eq!(edgefirst_msgs_obstacle_track_get_unseen(null), 0.0);
        assert_eq!(edgefirst_msgs_obstacle_track_get_prediction_step(null), 0.0);
        assert_eq!(edgefirst_msgs_obstacle_track_get_prediction_len(null), 0);
        clear_errno();
        assert_eq!(
            edgefirst_msgs_obstacle_track_get_prediction(null, 0, &mut x, &mut y, &mut z),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);
        let mut n: usize = 9;
        assert!(edgefirst_msgs_obstacle_track_get_prediction_sigma(null, &mut n).is_null());
        assert_eq!(n, 0);

        let v = edgefirst_msgs_obstacle_track_from_cdr(bytes.as_ptr(), bytes.len());
        edgefirst_msgs_obstacle_track_get_position_covariance(v, ptr::null_mut());
        assert!(!edgefirst_msgs_obstacle_track_get_prediction_sigma(v, ptr::null_mut()).is_null());
        assert_eq!(
            edgefirst_msgs_obstacle_track_get_prediction(
                v,
                0,
                ptr::null_mut(),
                ptr::null_mut(),
                ptr::null_mut()
            ),
            0
        );
        edgefirst_msgs_obstacle_track_free(v);
    }
}

#[test]
fn edgefirst_msgs_obstacle_track_builder_null_and_error_paths() {
    unsafe {
        let null: *mut edgefirst_msgs_obstacle_track_builder_t = ptr::null_mut();
        let cov = [0.0f32; 4];
        let xyz = [0.0f64; 3];
        let label = c("x");
        edgefirst_msgs_obstacle_track_builder_free(null);
        edgefirst_msgs_obstacle_track_builder_set_id(null, 1);
        edgefirst_msgs_obstacle_track_builder_set_dynamic(null, true);
        edgefirst_msgs_obstacle_track_builder_set_position(null, 1.0, 2.0, 3.0);
        edgefirst_msgs_obstacle_track_builder_set_velocity(null, 1.0, 2.0, 3.0);
        for rc in [
            edgefirst_msgs_obstacle_track_builder_set_label(null, label.as_ptr()),
            edgefirst_msgs_obstacle_track_builder_set_position_covariance(null, cov.as_ptr()),
            edgefirst_msgs_obstacle_track_builder_set_velocity_covariance(null, cov.as_ptr()),
            edgefirst_msgs_obstacle_track_builder_set_prediction(null, xyz.as_ptr(), 1),
            edgefirst_msgs_obstacle_track_builder_set_prediction_sigma(null, cov.as_ptr(), 1),
        ] {
            assert_eq!(rc, -1);
        }

        let b = edgefirst_msgs_obstacle_track_builder_new();
        clear_errno();
        assert_eq!(
            edgefirst_msgs_obstacle_track_builder_set_label(b, ptr::null()),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);
        clear_errno();
        assert_eq!(
            edgefirst_msgs_obstacle_track_builder_set_position_covariance(b, ptr::null()),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);
        clear_errno();
        assert_eq!(
            edgefirst_msgs_obstacle_track_builder_set_velocity_covariance(b, ptr::null()),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);
        clear_errno();
        assert_eq!(
            edgefirst_msgs_obstacle_track_builder_set_prediction(b, ptr::null(), 2),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);
        clear_errno();
        assert_eq!(
            edgefirst_msgs_obstacle_track_builder_set_prediction_sigma(b, ptr::null(), 2),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);
        assert_finish_null_args(
            b,
            edgefirst_msgs_obstacle_track_builder_build,
            edgefirst_msgs_obstacle_track_builder_encode_into,
        );
        edgefirst_msgs_obstacle_track_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_obstacle_track_in_place_setters() {
    let mut buf = fixture("ObstacleTrack");
    let len = buf.len();
    let p = buf.as_mut_ptr();
    let position_covariance = [1.0f32, 2.0, 3.0, 4.0];
    let velocity_covariance = [5.0f32, 6.0, 7.0, 8.0];
    unsafe {
        assert_eq!(edgefirst_msgs_obstacle_track_set_id(p, len, 101), 0);
        assert_eq!(
            edgefirst_msgs_obstacle_track_set_camera_track_id(p, len, 102),
            0
        );
        assert_eq!(
            edgefirst_msgs_obstacle_track_set_state(p, len, obstacle_track::STATE_COASTING),
            0
        );
        assert_eq!(
            edgefirst_msgs_obstacle_track_set_sources(p, len, obstacle_track::SOURCE_RADAR),
            0
        );
        assert_eq!(edgefirst_msgs_obstacle_track_set_dynamic(p, len, false), 0);
        assert_eq!(
            edgefirst_msgs_obstacle_track_set_confidence(p, len, 0.25),
            0
        );
        assert_eq!(
            edgefirst_msgs_obstacle_track_set_position(p, len, 7.0, 8.0, 9.0),
            0
        );
        assert_eq!(
            edgefirst_msgs_obstacle_track_set_velocity(p, len, 10.0, 11.0, 12.0),
            0
        );
        assert_eq!(
            edgefirst_msgs_obstacle_track_set_position_covariance(
                p,
                len,
                position_covariance.as_ptr()
            ),
            0
        );
        assert_eq!(
            edgefirst_msgs_obstacle_track_set_velocity_covariance(
                p,
                len,
                velocity_covariance.as_ptr()
            ),
            0
        );
        assert_eq!(edgefirst_msgs_obstacle_track_set_radius(p, len, 13.5), 0);
        assert_eq!(
            edgefirst_msgs_obstacle_track_set_expected_radius(p, len, 14.5),
            0
        );
        assert_eq!(edgefirst_msgs_obstacle_track_set_length(p, len, 19.5), 0);
        assert_eq!(edgefirst_msgs_obstacle_track_set_width(p, len, 20.5), 0);
        assert_eq!(edgefirst_msgs_obstacle_track_set_heading(p, len, -1.5), 0);
        assert_eq!(edgefirst_msgs_obstacle_track_set_height(p, len, 15.5), 0);
        assert_eq!(edgefirst_msgs_obstacle_track_set_points(p, len, 103), 0);
        assert_eq!(edgefirst_msgs_obstacle_track_set_age(p, len, 16.5), 0);
        assert_eq!(edgefirst_msgs_obstacle_track_set_unseen(p, len, 17.5), 0);
        assert_eq!(
            edgefirst_msgs_obstacle_track_set_prediction_step(p, len, 18.5),
            0
        );
    }
    let got = edgefirst_msgs::ObstacleTrack::from_cdr(&buf[..]).unwrap();
    let want = person();
    assert_eq!(got.id(), 101);
    assert_eq!(got.camera_track_id(), 102);
    assert_eq!(got.state(), obstacle_track::STATE_COASTING);
    assert_eq!(got.sources(), obstacle_track::SOURCE_RADAR);
    assert!(!got.dynamic());
    assert_eq!(got.label(), want.label);
    assert_eq!(got.confidence(), 0.25);
    assert_eq!(got.position(), point(7.0, 8.0, 9.0));
    assert_eq!(
        got.velocity(),
        Vector3 {
            x: 10.0,
            y: 11.0,
            z: 12.0
        }
    );
    assert_eq!(got.position_covariance(), position_covariance);
    assert_eq!(got.velocity_covariance(), velocity_covariance);
    assert_eq!(got.radius(), 13.5);
    assert_eq!(got.expected_radius(), 14.5);
    assert_eq!(got.length(), 19.5);
    assert_eq!(got.width(), 20.5);
    assert_eq!(got.heading(), -1.5);
    assert_eq!(got.height(), 15.5);
    assert_eq!(got.points(), 103);
    assert_eq!(got.age(), 16.5);
    assert_eq!(got.unseen(), 17.5);
    assert_eq!(got.prediction_step(), 18.5);
    assert_eq!(got.prediction().to_vec(), want.prediction.to_vec());
    assert_eq!(got.prediction_sigma(), want.prediction_sigma);
}

#[test]
fn edgefirst_msgs_obstacle_track_in_place_errors() {
    let rc = unsafe { edgefirst_msgs_obstacle_track_set_id(ptr::null_mut(), 0, 1) };
    assert_eq!(rc, -1);
    assert_eq!(errno(), libc::EINVAL);

    let mut buf = fixture("ObstacleTrack");
    let len = buf.len();
    clear_errno();
    let rc = unsafe {
        edgefirst_msgs_obstacle_track_set_position_covariance(buf.as_mut_ptr(), len, ptr::null())
    };
    assert_eq!(rc, -1);
    assert_eq!(errno(), libc::EINVAL);
    clear_errno();
    let rc = unsafe {
        edgefirst_msgs_obstacle_track_set_velocity_covariance(buf.as_mut_ptr(), len, ptr::null())
    };
    assert_eq!(rc, -1);
    assert_eq!(errno(), libc::EINVAL);

    clear_errno();
    let rc =
        unsafe { edgefirst_msgs_obstacle_track_set_prediction_step(buf.as_mut_ptr(), 20, 1.0) };
    assert_eq!(rc, -1);
    assert_eq!(errno(), libc::EBADMSG);
}

// ============================================================================
// ObstacleTrackArray
// ============================================================================

#[test]
fn edgefirst_msgs_obstacle_track_array_view_decodes_golden_fixture() {
    let bytes = fixture("ObstacleTrackArray");
    unsafe {
        let v = edgefirst_msgs_obstacle_track_array_from_cdr(bytes.as_ptr(), bytes.len());
        assert!(!v.is_null());
        assert_eq!(
            edgefirst_msgs_obstacle_track_array_get_stamp_sec(v),
            STAMP.sec
        );
        assert_eq!(
            edgefirst_msgs_obstacle_track_array_get_stamp_nanosec(v),
            STAMP.nanosec
        );
        assert_eq!(
            text(edgefirst_msgs_obstacle_track_array_get_frame_id(v)),
            FRAME_ID
        );
        let want = [person(), forklift(), unlabelled()];
        assert_eq!(
            edgefirst_msgs_obstacle_track_array_get_tracks_len(v) as usize,
            want.len()
        );
        for (i, w) in want.iter().enumerate() {
            assert_track(
                edgefirst_msgs_obstacle_track_array_get_track(v, i as u32),
                w,
            );
        }
        clear_errno();
        assert!(edgefirst_msgs_obstacle_track_array_get_track(v, 3).is_null());
        assert_eq!(errno(), libc::EINVAL);

        let mut cdr_len: usize = 0;
        let cdr = edgefirst_msgs_obstacle_track_array_as_cdr(v, &mut cdr_len);
        assert_eq!(cdr, bytes.as_ptr());
        assert_eq!(cdr_len, bytes.len());

        let track = edgefirst_msgs_obstacle_track_array_get_track(v, 1);
        clear_errno();
        edgefirst_msgs_obstacle_track_free(track as *mut edgefirst_msgs_obstacle_track_t);
        assert_eq!(errno(), libc::EINVAL);
        assert_track(
            edgefirst_msgs_obstacle_track_array_get_track(v, 1),
            &want[1],
        );
        edgefirst_msgs_obstacle_track_array_free(v);
    }
}

#[test]
fn edgefirst_msgs_obstacle_track_array_view_decodes_empty_fixture() {
    let bytes = fixture("ObstacleTrackArray_empty");
    unsafe {
        let v = edgefirst_msgs_obstacle_track_array_from_cdr(bytes.as_ptr(), bytes.len());
        assert!(!v.is_null());
        assert_eq!(edgefirst_msgs_obstacle_track_array_get_stamp_sec(v), 0);
        assert_eq!(edgefirst_msgs_obstacle_track_array_get_stamp_nanosec(v), 0);
        assert_eq!(
            text(edgefirst_msgs_obstacle_track_array_get_frame_id(v)),
            ""
        );
        assert_eq!(edgefirst_msgs_obstacle_track_array_get_tracks_len(v), 0);
        clear_errno();
        assert!(edgefirst_msgs_obstacle_track_array_get_track(v, 0).is_null());
        assert_eq!(errno(), libc::EINVAL);
        edgefirst_msgs_obstacle_track_array_free(v);
    }
}

#[test]
fn edgefirst_msgs_obstacle_track_array_view_null_and_error_paths() {
    let bytes = fixture("ObstacleTrackArray");
    unsafe {
        assert_from_cdr_errors(edgefirst_msgs_obstacle_track_array_from_cdr, &bytes);
        edgefirst_msgs_obstacle_track_array_free(ptr::null_mut());
        let null: *const edgefirst_msgs_obstacle_track_array_t = ptr::null();
        assert_eq!(edgefirst_msgs_obstacle_track_array_get_stamp_sec(null), 0);
        assert_eq!(
            edgefirst_msgs_obstacle_track_array_get_stamp_nanosec(null),
            0
        );
        assert!(edgefirst_msgs_obstacle_track_array_get_frame_id(null).is_null());
        assert_eq!(edgefirst_msgs_obstacle_track_array_get_tracks_len(null), 0);
        clear_errno();
        assert!(edgefirst_msgs_obstacle_track_array_get_track(null, 0).is_null());
        assert_eq!(errno(), libc::EINVAL);
        let mut cdr_len: usize = 9;
        assert!(edgefirst_msgs_obstacle_track_array_as_cdr(null, &mut cdr_len).is_null());
        assert_eq!(cdr_len, 0);
    }
}

#[test]
fn edgefirst_msgs_obstacle_track_array_builder_matches_golden_fixture() {
    let want = [person(), forklift(), unlabelled()];
    let labels: Vec<CString> = want.iter().map(|t| c(t.label)).collect();
    let predictions: Vec<Vec<f64>> = want.iter().map(|t| xyz(&t.prediction)).collect();
    let frame = c(FRAME_ID);
    unsafe {
        let elems: Vec<_> = want
            .iter()
            .zip(&labels)
            .zip(&predictions)
            .map(|((t, l), p)| track_elem(t, l, p))
            .collect();
        let b = edgefirst_msgs_obstacle_track_array_builder_new();
        assert!(!b.is_null());
        edgefirst_msgs_obstacle_track_array_builder_set_stamp(b, STAMP.sec, STAMP.nanosec);
        assert_eq!(
            edgefirst_msgs_obstacle_track_array_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        assert_eq!(
            edgefirst_msgs_obstacle_track_array_builder_set_tracks(b, elems.as_ptr(), elems.len()),
            0
        );
        let bytes = finish(
            b,
            edgefirst_msgs_obstacle_track_array_builder_build,
            edgefirst_msgs_obstacle_track_array_builder_encode_into,
        );
        assert_eq!(bytes, fixture("ObstacleTrackArray"));
        edgefirst_msgs_obstacle_track_array_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_obstacle_track_array_builder_defaults_match_empty_fixture() {
    unsafe {
        let b = edgefirst_msgs_obstacle_track_array_builder_new();
        let bytes = finish(
            b,
            edgefirst_msgs_obstacle_track_array_builder_build,
            edgefirst_msgs_obstacle_track_array_builder_encode_into,
        );
        assert_eq!(bytes, fixture("ObstacleTrackArray_empty"));

        let elem = track_elem_init();
        assert_eq!(
            edgefirst_msgs_obstacle_track_array_builder_set_tracks(b, &elem, 1),
            0
        );
        assert_eq!(
            edgefirst_msgs_obstacle_track_array_builder_set_tracks(b, ptr::null(), 0),
            0
        );
        let cleared = finish(
            b,
            edgefirst_msgs_obstacle_track_array_builder_build,
            edgefirst_msgs_obstacle_track_array_builder_encode_into,
        );
        assert_eq!(cleared, fixture("ObstacleTrackArray_empty"));
        edgefirst_msgs_obstacle_track_array_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_obstacle_track_array_builder_null_and_error_paths() {
    unsafe {
        let null: *mut edgefirst_msgs_obstacle_track_array_builder_t = ptr::null_mut();
        let frame = c("x");
        let good = track_elem_init();
        edgefirst_msgs_obstacle_track_array_builder_free(null);
        edgefirst_msgs_obstacle_track_array_builder_set_stamp(null, 1, 2);
        clear_errno();
        assert_eq!(
            edgefirst_msgs_obstacle_track_array_builder_set_frame_id(null, frame.as_ptr()),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);
        clear_errno();
        assert_eq!(
            edgefirst_msgs_obstacle_track_array_builder_set_tracks(null, &good, 1),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);

        let b = edgefirst_msgs_obstacle_track_array_builder_new();
        clear_errno();
        assert_eq!(
            edgefirst_msgs_obstacle_track_array_builder_set_frame_id(b, ptr::null()),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);
        clear_errno();
        assert_eq!(
            edgefirst_msgs_obstacle_track_array_builder_set_tracks(b, ptr::null(), 1),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);
        assert_finish_null_args(
            b,
            edgefirst_msgs_obstacle_track_array_builder_build,
            edgefirst_msgs_obstacle_track_array_builder_encode_into,
        );

        let mut null_label = track_elem_init();
        null_label.label = ptr::null();
        let mut null_prediction = track_elem_init();
        null_prediction.prediction_count = 2;
        let mut null_sigma = track_elem_init();
        null_sigma.prediction_sigma_count = 2;
        for bad in [null_label, null_prediction, null_sigma] {
            let elems = [track_elem_init(), bad];
            assert_eq!(
                edgefirst_msgs_obstacle_track_array_builder_set_tracks(b, elems.as_ptr(), 2),
                0
            );
            assert_finish_fails(
                b,
                edgefirst_msgs_obstacle_track_array_builder_build,
                edgefirst_msgs_obstacle_track_array_builder_encode_into,
                libc::EINVAL,
            );
        }
        edgefirst_msgs_obstacle_track_array_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_obstacle_track_array_in_place_set_stamp() {
    let mut buf = fixture("ObstacleTrackArray");
    let len = buf.len();
    assert_eq!(
        unsafe { edgefirst_msgs_obstacle_track_array_set_stamp(buf.as_mut_ptr(), len, 10, 20) },
        0
    );
    let got = edgefirst_msgs::ObstacleTrackArray::from_cdr(&buf[..]).unwrap();
    assert_eq!(got.stamp(), Time::new(10, 20));
    assert_eq!(got.frame_id(), FRAME_ID);
    assert_eq!(got.tracks_len(), 3);

    clear_errno();
    let rc = unsafe { edgefirst_msgs_obstacle_track_array_set_stamp(ptr::null_mut(), 0, 1, 2) };
    assert_eq!(rc, -1);
    assert_eq!(errno(), libc::EINVAL);
    clear_errno();
    let rc =
        unsafe { edgefirst_msgs_obstacle_track_array_set_stamp(buf.as_mut_ptr(), len - 1, 1, 2) };
    assert_eq!(rc, -1);
    assert_eq!(errno(), libc::EBADMSG);
}

// ============================================================================
// SurfaceGrid
// ============================================================================

unsafe fn assert_surface_grid_golden(bytes: &[u8], frame_id: &str) {
    let v = edgefirst_msgs_surface_grid_from_cdr(bytes.as_ptr(), bytes.len());
    assert!(!v.is_null());
    assert_eq!(edgefirst_msgs_surface_grid_get_stamp_sec(v), STAMP.sec);
    assert_eq!(
        edgefirst_msgs_surface_grid_get_stamp_nanosec(v),
        STAMP.nanosec
    );
    assert_eq!(text(edgefirst_msgs_surface_grid_get_frame_id(v)), frame_id);

    let (mut sec, mut nanosec, mut resolution, mut width, mut height) = (0i32, 0u32, 0f32, 0, 0);
    let mut origin = [9.0f64; 7];
    let o = origin.as_mut_ptr();
    edgefirst_msgs_surface_grid_get_info(
        v,
        &mut sec,
        &mut nanosec,
        &mut resolution,
        &mut width,
        &mut height,
        o,
        o.add(1),
        o.add(2),
        o.add(3),
        o.add(4),
        o.add(5),
        o.add(6),
    );
    assert_eq!(Time::new(sec, nanosec), RESET_STAMP);
    assert_eq!((resolution, width, height), (0.25, 4, 3));
    assert_eq!(origin, [-0.5, -0.375, 0.0, 0.0, 0.0, 0.0, 1.0]);
    edgefirst_msgs_surface_grid_get_info(
        v,
        ptr::null_mut(),
        ptr::null_mut(),
        &mut resolution,
        ptr::null_mut(),
        ptr::null_mut(),
        ptr::null_mut(),
        ptr::null_mut(),
        ptr::null_mut(),
        ptr::null_mut(),
        ptr::null_mut(),
        ptr::null_mut(),
        ptr::null_mut(),
    );
    assert_eq!(resolution, 0.25);

    assert_eq!(
        edgefirst_msgs_surface_grid_get_labels_len(v) as usize,
        GRID_LABELS.len()
    );
    for (i, label) in GRID_LABELS.iter().enumerate() {
        assert_eq!(
            text(edgefirst_msgs_surface_grid_get_label(v, i as u32)),
            *label
        );
    }
    clear_errno();
    assert!(edgefirst_msgs_surface_grid_get_label(v, 4).is_null());
    assert_eq!(errno(), libc::EINVAL);

    let mut n: usize = 0;
    let cost = edgefirst_msgs_surface_grid_get_cost(v, &mut n);
    assert_eq!(std::slice::from_raw_parts(cost, n), GRID_COST);
    let data = edgefirst_msgs_surface_grid_get_data(v, &mut n);
    assert_eq!(std::slice::from_raw_parts(data, n), GRID_DATA);
    assert!(!edgefirst_msgs_surface_grid_get_data(v, ptr::null_mut()).is_null());

    let mut cdr_len: usize = 0;
    let cdr = edgefirst_msgs_surface_grid_as_cdr(v, &mut cdr_len);
    assert_eq!(cdr, bytes.as_ptr());
    assert_eq!(cdr_len, bytes.len());
    edgefirst_msgs_surface_grid_free(v);
}

unsafe fn surface_grid_golden_bytes(frame_id: &str) -> Vec<u8> {
    let frame = c(frame_id);
    let labels: Vec<CString> = GRID_LABELS.iter().map(|l| c(l)).collect();
    let label_ptrs: Vec<*const c_char> = labels.iter().map(|l| l.as_ptr()).collect();
    let b = edgefirst_msgs_surface_grid_builder_new();
    assert!(!b.is_null());
    edgefirst_msgs_surface_grid_builder_set_stamp(b, STAMP.sec, STAMP.nanosec);
    assert_eq!(
        edgefirst_msgs_surface_grid_builder_set_frame_id(b, frame.as_ptr()),
        0
    );
    edgefirst_msgs_surface_grid_builder_set_info(
        b,
        RESET_STAMP.sec,
        RESET_STAMP.nanosec,
        0.25,
        4,
        3,
        -0.5,
        -0.375,
        0.0,
        0.0,
        0.0,
        0.0,
        1.0,
    );
    assert_eq!(
        edgefirst_msgs_surface_grid_builder_set_labels(b, label_ptrs.as_ptr(), label_ptrs.len()),
        0
    );
    assert_eq!(
        edgefirst_msgs_surface_grid_builder_set_cost(b, GRID_COST.as_ptr(), GRID_COST.len()),
        0
    );
    assert_eq!(
        edgefirst_msgs_surface_grid_builder_set_data(b, GRID_DATA.as_ptr(), GRID_DATA.len()),
        0
    );
    let bytes = finish(
        b,
        edgefirst_msgs_surface_grid_builder_build,
        edgefirst_msgs_surface_grid_builder_encode_into,
    );
    edgefirst_msgs_surface_grid_builder_free(b);
    bytes
}

#[test]
fn edgefirst_msgs_surface_grid_view_decodes_golden_fixture() {
    unsafe { assert_surface_grid_golden(&fixture("SurfaceGrid"), FRAME_ID) }
}

#[test]
fn edgefirst_msgs_surface_grid_view_decodes_short_frame_id_fixture() {
    unsafe { assert_surface_grid_golden(&fixture("SurfaceGrid_short_frame_id"), "odom") }
}

#[test]
fn edgefirst_msgs_surface_grid_view_decodes_empty_fixture() {
    let bytes = fixture("SurfaceGrid_empty");
    unsafe {
        let v = edgefirst_msgs_surface_grid_from_cdr(bytes.as_ptr(), bytes.len());
        assert!(!v.is_null());
        assert_eq!(edgefirst_msgs_surface_grid_get_stamp_sec(v), 0);
        assert_eq!(text(edgefirst_msgs_surface_grid_get_frame_id(v)), "");
        let (mut resolution, mut width, mut ow) = (9.0f32, 9u32, 9.0f64);
        edgefirst_msgs_surface_grid_get_info(
            v,
            ptr::null_mut(),
            ptr::null_mut(),
            &mut resolution,
            &mut width,
            ptr::null_mut(),
            ptr::null_mut(),
            ptr::null_mut(),
            ptr::null_mut(),
            ptr::null_mut(),
            ptr::null_mut(),
            ptr::null_mut(),
            &mut ow,
        );
        assert_eq!((resolution, width, ow), (0.0, 0, 0.0));
        assert_eq!(edgefirst_msgs_surface_grid_get_labels_len(v), 0);
        let mut n: usize = 9;
        edgefirst_msgs_surface_grid_get_cost(v, &mut n);
        assert_eq!(n, 0);
        n = 9;
        edgefirst_msgs_surface_grid_get_data(v, &mut n);
        assert_eq!(n, 0);
        edgefirst_msgs_surface_grid_free(v);
    }
}

#[test]
fn edgefirst_msgs_surface_grid_view_null_and_error_paths() {
    let bytes = fixture("SurfaceGrid");
    unsafe {
        assert_from_cdr_errors(edgefirst_msgs_surface_grid_from_cdr, &bytes);
        edgefirst_msgs_surface_grid_free(ptr::null_mut());
        let null: *const edgefirst_msgs_surface_grid_t = ptr::null();
        assert_eq!(edgefirst_msgs_surface_grid_get_stamp_sec(null), 0);
        assert_eq!(edgefirst_msgs_surface_grid_get_stamp_nanosec(null), 0);
        assert!(edgefirst_msgs_surface_grid_get_frame_id(null).is_null());
        let mut resolution = 9.0f32;
        edgefirst_msgs_surface_grid_get_info(
            null,
            ptr::null_mut(),
            ptr::null_mut(),
            &mut resolution,
            ptr::null_mut(),
            ptr::null_mut(),
            ptr::null_mut(),
            ptr::null_mut(),
            ptr::null_mut(),
            ptr::null_mut(),
            ptr::null_mut(),
            ptr::null_mut(),
            ptr::null_mut(),
        );
        assert_eq!(resolution, 9.0);
        assert_eq!(edgefirst_msgs_surface_grid_get_labels_len(null), 0);
        assert!(edgefirst_msgs_surface_grid_get_label(null, 0).is_null());
        let mut n: usize = 9;
        assert!(edgefirst_msgs_surface_grid_get_cost(null, &mut n).is_null());
        assert_eq!(n, 0);
        n = 9;
        assert!(edgefirst_msgs_surface_grid_get_data(null, &mut n).is_null());
        assert_eq!(n, 0);
        n = 9;
        assert!(edgefirst_msgs_surface_grid_as_cdr(null, &mut n).is_null());
        assert_eq!(n, 0);
    }
}

#[test]
fn edgefirst_msgs_surface_grid_builder_matches_golden_fixture() {
    unsafe {
        assert_eq!(surface_grid_golden_bytes(FRAME_ID), fixture("SurfaceGrid"));
    }
}

#[test]
fn edgefirst_msgs_surface_grid_builder_matches_short_frame_id_fixture() {
    unsafe {
        assert_eq!(
            surface_grid_golden_bytes("odom"),
            fixture("SurfaceGrid_short_frame_id")
        );
    }
}

#[test]
fn edgefirst_msgs_surface_grid_builder_defaults_match_empty_fixture() {
    unsafe {
        let b = edgefirst_msgs_surface_grid_builder_new();
        let bytes = finish(
            b,
            edgefirst_msgs_surface_grid_builder_build,
            edgefirst_msgs_surface_grid_builder_encode_into,
        );
        assert_eq!(bytes, fixture("SurfaceGrid_empty"));

        let label = c("floor");
        let labels = [label.as_ptr()];
        assert_eq!(
            edgefirst_msgs_surface_grid_builder_set_labels(b, labels.as_ptr(), 1),
            0
        );
        assert_eq!(
            edgefirst_msgs_surface_grid_builder_set_cost(b, GRID_COST.as_ptr(), 1),
            0
        );
        assert_eq!(
            edgefirst_msgs_surface_grid_builder_set_data(b, GRID_DATA.as_ptr(), 1),
            0
        );
        assert_eq!(
            edgefirst_msgs_surface_grid_builder_set_labels(b, ptr::null(), 0),
            0
        );
        assert_eq!(
            edgefirst_msgs_surface_grid_builder_set_cost(b, ptr::null(), 0),
            0
        );
        assert_eq!(
            edgefirst_msgs_surface_grid_builder_set_data(b, ptr::null(), 0),
            0
        );
        let cleared = finish(
            b,
            edgefirst_msgs_surface_grid_builder_build,
            edgefirst_msgs_surface_grid_builder_encode_into,
        );
        assert_eq!(cleared, fixture("SurfaceGrid_empty"));
        edgefirst_msgs_surface_grid_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_surface_grid_builder_null_and_error_paths() {
    unsafe {
        let null: *mut edgefirst_msgs_surface_grid_builder_t = ptr::null_mut();
        let label = c("floor");
        let labels = [label.as_ptr()];
        edgefirst_msgs_surface_grid_builder_free(null);
        edgefirst_msgs_surface_grid_builder_set_stamp(null, 1, 2);
        edgefirst_msgs_surface_grid_builder_set_info(
            null, 0, 0, 0.0, 0, 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0,
        );
        for rc in [
            edgefirst_msgs_surface_grid_builder_set_frame_id(null, label.as_ptr()),
            edgefirst_msgs_surface_grid_builder_set_labels(null, labels.as_ptr(), 1),
            edgefirst_msgs_surface_grid_builder_set_cost(null, GRID_COST.as_ptr(), 1),
            edgefirst_msgs_surface_grid_builder_set_data(null, GRID_DATA.as_ptr(), 1),
        ] {
            assert_eq!(rc, -1);
        }

        let b = edgefirst_msgs_surface_grid_builder_new();
        clear_errno();
        assert_eq!(
            edgefirst_msgs_surface_grid_builder_set_frame_id(b, ptr::null()),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);
        clear_errno();
        assert_eq!(
            edgefirst_msgs_surface_grid_builder_set_labels(b, ptr::null(), 2),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);
        let with_null = [label.as_ptr(), ptr::null()];
        clear_errno();
        assert_eq!(
            edgefirst_msgs_surface_grid_builder_set_labels(b, with_null.as_ptr(), 2),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);
        let bad: [u8; 2] = [0xFF, 0x00];
        let with_bad = [label.as_ptr(), bad.as_ptr() as *const c_char];
        clear_errno();
        assert_eq!(
            edgefirst_msgs_surface_grid_builder_set_labels(b, with_bad.as_ptr(), 2),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);
        clear_errno();
        assert_eq!(
            edgefirst_msgs_surface_grid_builder_set_cost(b, ptr::null(), 2),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);
        clear_errno();
        assert_eq!(
            edgefirst_msgs_surface_grid_builder_set_data(b, ptr::null(), 2),
            -1
        );
        assert_eq!(errno(), libc::EINVAL);
        assert_finish_null_args(
            b,
            edgefirst_msgs_surface_grid_builder_build,
            edgefirst_msgs_surface_grid_builder_encode_into,
        );
        let bytes = finish(
            b,
            edgefirst_msgs_surface_grid_builder_build,
            edgefirst_msgs_surface_grid_builder_encode_into,
        );
        assert_eq!(bytes, fixture("SurfaceGrid_empty"));
        edgefirst_msgs_surface_grid_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_surface_grid_in_place_set_stamp() {
    let mut buf = fixture("SurfaceGrid");
    let len = buf.len();
    assert_eq!(
        unsafe { edgefirst_msgs_surface_grid_set_stamp(buf.as_mut_ptr(), len, 10, 20) },
        0
    );
    let got = edgefirst_msgs::SurfaceGrid::from_cdr(&buf[..]).unwrap();
    assert_eq!(got.stamp(), Time::new(10, 20));
    assert_eq!(got.frame_id(), FRAME_ID);
    assert_eq!(got.data(), GRID_DATA);

    clear_errno();
    let rc = unsafe { edgefirst_msgs_surface_grid_set_stamp(ptr::null_mut(), 0, 1, 2) };
    assert_eq!(rc, -1);
    assert_eq!(errno(), libc::EINVAL);
    clear_errno();
    let rc = unsafe { edgefirst_msgs_surface_grid_set_stamp(buf.as_mut_ptr(), len - 1, 1, 2) };
    assert_eq!(rc, -1);
    assert_eq!(errno(), libc::EBADMSG);
}

// ============================================================================
// LidarInfo
// ============================================================================

#[test]
fn edgefirst_msgs_lidar_info_view_decodes_golden_fixture() {
    let bytes = fixture("LidarInfo");
    unsafe {
        let v = edgefirst_msgs_lidar_info_from_cdr(bytes.as_ptr(), bytes.len());
        assert!(!v.is_null());
        assert_eq!(edgefirst_msgs_lidar_info_get_stamp_sec(v), STAMP.sec);
        assert_eq!(
            edgefirst_msgs_lidar_info_get_stamp_nanosec(v),
            STAMP.nanosec
        );
        assert_eq!(text(edgefirst_msgs_lidar_info_get_frame_id(v)), FRAME_ID);
        assert_eq!(text(edgefirst_msgs_lidar_info_get_family(v)), "robosense");
        assert_eq!(text(edgefirst_msgs_lidar_info_get_model(v)), "E1R");
        assert_eq!(text(edgefirst_msgs_lidar_info_get_serial(v)), "1A2B3C4D5E");
        assert_eq!(text(edgefirst_msgs_lidar_info_get_firmware(v)), "1.2.3");
        assert_eq!(edgefirst_msgs_lidar_info_get_parameter_names_len(v), 3);
        assert_eq!(edgefirst_msgs_lidar_info_get_parameter_values_len(v), 3);
        for i in 0..3 {
            assert_eq!(
                text(edgefirst_msgs_lidar_info_get_parameter_name(v, i as u32)),
                LIDAR_NAMES[i]
            );
            assert_eq!(
                text(edgefirst_msgs_lidar_info_get_parameter_value(v, i as u32)),
                LIDAR_VALUES[i]
            );
        }
        clear_errno();
        assert!(edgefirst_msgs_lidar_info_get_parameter_name(v, 3).is_null());
        assert_eq!(errno(), libc::EINVAL);
        clear_errno();
        assert!(edgefirst_msgs_lidar_info_get_parameter_value(v, 3).is_null());
        assert_eq!(errno(), libc::EINVAL);
        assert_eq!(
            edgefirst_msgs_lidar_info_get_time_sync(v),
            lidar_info::TIME_SYNC_GPTP
        );
        assert_eq!(edgefirst_msgs_lidar_info_get_scan_rate(v), 10.0);
        assert_eq!(edgefirst_msgs_lidar_info_get_scan_duration(v), 0.09375);
        assert_eq!(edgefirst_msgs_lidar_info_get_points(v), 26000);
        assert_eq!(edgefirst_msgs_lidar_info_get_columns(v), 0);
        assert_eq!(edgefirst_msgs_lidar_info_get_rows(v), 0);
        assert_eq!(edgefirst_msgs_lidar_info_get_returns(v), 2);
        assert_eq!(edgefirst_msgs_lidar_info_get_range_min(v), 0.25);
        assert_eq!(edgefirst_msgs_lidar_info_get_range_max(v), 30.0);
        assert_eq!(edgefirst_msgs_lidar_info_get_azimuth_min(v), -1.0);
        assert_eq!(edgefirst_msgs_lidar_info_get_azimuth_max(v), 1.0);
        assert_eq!(edgefirst_msgs_lidar_info_get_elevation_min(v), -0.75);
        assert_eq!(edgefirst_msgs_lidar_info_get_elevation_max(v), 0.75);
        assert_eq!(edgefirst_msgs_lidar_info_get_azimuth_step(v), 0.5);
        let mut n: usize = 0;
        let low = edgefirst_msgs_lidar_info_get_elevation_low(v, &mut n);
        assert_eq!(std::slice::from_raw_parts(low, n), LIDAR_LOW);
        let high = edgefirst_msgs_lidar_info_get_elevation_high(v, &mut n);
        assert_eq!(std::slice::from_raw_parts(high, n), LIDAR_HIGH);
        assert!(!edgefirst_msgs_lidar_info_get_elevation_low(v, ptr::null_mut()).is_null());

        let mut cdr_len: usize = 0;
        let cdr = edgefirst_msgs_lidar_info_as_cdr(v, &mut cdr_len);
        assert_eq!(cdr, bytes.as_ptr());
        assert_eq!(cdr_len, bytes.len());
        edgefirst_msgs_lidar_info_free(v);
    }
}

#[test]
fn edgefirst_msgs_lidar_info_view_decodes_empty_fixture() {
    let bytes = fixture("LidarInfo_empty");
    unsafe {
        let v = edgefirst_msgs_lidar_info_from_cdr(bytes.as_ptr(), bytes.len());
        assert!(!v.is_null());
        assert_eq!(edgefirst_msgs_lidar_info_get_stamp_sec(v), 0);
        assert_eq!(edgefirst_msgs_lidar_info_get_stamp_nanosec(v), 0);
        for s in [
            edgefirst_msgs_lidar_info_get_frame_id(v),
            edgefirst_msgs_lidar_info_get_family(v),
            edgefirst_msgs_lidar_info_get_model(v),
            edgefirst_msgs_lidar_info_get_serial(v),
            edgefirst_msgs_lidar_info_get_firmware(v),
        ] {
            assert_eq!(text(s), "");
        }
        assert_eq!(edgefirst_msgs_lidar_info_get_parameter_names_len(v), 0);
        assert_eq!(edgefirst_msgs_lidar_info_get_parameter_values_len(v), 0);
        assert_eq!(
            edgefirst_msgs_lidar_info_get_time_sync(v),
            lidar_info::TIME_SYNC_UNKNOWN
        );
        for f in [
            edgefirst_msgs_lidar_info_get_scan_rate(v),
            edgefirst_msgs_lidar_info_get_scan_duration(v),
            edgefirst_msgs_lidar_info_get_range_min(v),
            edgefirst_msgs_lidar_info_get_range_max(v),
            edgefirst_msgs_lidar_info_get_azimuth_min(v),
            edgefirst_msgs_lidar_info_get_azimuth_max(v),
            edgefirst_msgs_lidar_info_get_elevation_min(v),
            edgefirst_msgs_lidar_info_get_elevation_max(v),
            edgefirst_msgs_lidar_info_get_azimuth_step(v),
        ] {
            assert!(f.is_nan());
        }
        assert_eq!(edgefirst_msgs_lidar_info_get_points(v), 0);
        assert_eq!(edgefirst_msgs_lidar_info_get_columns(v), 0);
        assert_eq!(edgefirst_msgs_lidar_info_get_rows(v), 0);
        assert_eq!(edgefirst_msgs_lidar_info_get_returns(v), 0);
        let mut n: usize = 9;
        edgefirst_msgs_lidar_info_get_elevation_low(v, &mut n);
        assert_eq!(n, 0);
        n = 9;
        edgefirst_msgs_lidar_info_get_elevation_high(v, &mut n);
        assert_eq!(n, 0);
        edgefirst_msgs_lidar_info_free(v);
    }
}

#[test]
fn edgefirst_msgs_lidar_info_view_null_and_error_paths() {
    let bytes = fixture("LidarInfo");
    unsafe {
        assert_from_cdr_errors(edgefirst_msgs_lidar_info_from_cdr, &bytes);
        edgefirst_msgs_lidar_info_free(ptr::null_mut());
        let null: *const edgefirst_msgs_lidar_info_t = ptr::null();
        assert_eq!(edgefirst_msgs_lidar_info_get_stamp_sec(null), 0);
        assert_eq!(edgefirst_msgs_lidar_info_get_stamp_nanosec(null), 0);
        for s in [
            edgefirst_msgs_lidar_info_get_frame_id(null),
            edgefirst_msgs_lidar_info_get_family(null),
            edgefirst_msgs_lidar_info_get_model(null),
            edgefirst_msgs_lidar_info_get_serial(null),
            edgefirst_msgs_lidar_info_get_firmware(null),
            edgefirst_msgs_lidar_info_get_parameter_name(null, 0),
            edgefirst_msgs_lidar_info_get_parameter_value(null, 0),
        ] {
            assert!(s.is_null());
        }
        assert_eq!(edgefirst_msgs_lidar_info_get_parameter_names_len(null), 0);
        assert_eq!(edgefirst_msgs_lidar_info_get_parameter_values_len(null), 0);
        assert_eq!(edgefirst_msgs_lidar_info_get_time_sync(null), 0);
        for f in [
            edgefirst_msgs_lidar_info_get_scan_rate(null),
            edgefirst_msgs_lidar_info_get_scan_duration(null),
            edgefirst_msgs_lidar_info_get_range_min(null),
            edgefirst_msgs_lidar_info_get_range_max(null),
            edgefirst_msgs_lidar_info_get_azimuth_min(null),
            edgefirst_msgs_lidar_info_get_azimuth_max(null),
            edgefirst_msgs_lidar_info_get_elevation_min(null),
            edgefirst_msgs_lidar_info_get_elevation_max(null),
            edgefirst_msgs_lidar_info_get_azimuth_step(null),
        ] {
            assert_eq!(f, 0.0);
        }
        assert_eq!(edgefirst_msgs_lidar_info_get_points(null), 0);
        assert_eq!(edgefirst_msgs_lidar_info_get_columns(null), 0);
        assert_eq!(edgefirst_msgs_lidar_info_get_rows(null), 0);
        assert_eq!(edgefirst_msgs_lidar_info_get_returns(null), 0);
        let mut n: usize = 9;
        assert!(edgefirst_msgs_lidar_info_get_elevation_low(null, &mut n).is_null());
        assert_eq!(n, 0);
        n = 9;
        assert!(edgefirst_msgs_lidar_info_get_elevation_high(null, &mut n).is_null());
        assert_eq!(n, 0);
        n = 9;
        assert!(edgefirst_msgs_lidar_info_as_cdr(null, &mut n).is_null());
        assert_eq!(n, 0);
    }
}

#[test]
fn edgefirst_msgs_lidar_info_builder_matches_golden_fixture() {
    let frame = c(FRAME_ID);
    let (family, model, serial, firmware) = (c("robosense"), c("E1R"), c("1A2B3C4D5E"), c("1.2.3"));
    let names: Vec<CString> = LIDAR_NAMES.iter().map(|s| c(s)).collect();
    let values: Vec<CString> = LIDAR_VALUES.iter().map(|s| c(s)).collect();
    let name_ptrs: Vec<*const c_char> = names.iter().map(|s| s.as_ptr()).collect();
    let value_ptrs: Vec<*const c_char> = values.iter().map(|s| s.as_ptr()).collect();
    unsafe {
        let b = edgefirst_msgs_lidar_info_builder_new();
        assert!(!b.is_null());
        edgefirst_msgs_lidar_info_builder_set_stamp(b, STAMP.sec, STAMP.nanosec);
        assert_eq!(
            edgefirst_msgs_lidar_info_builder_set_frame_id(b, frame.as_ptr()),
            0
        );
        assert_eq!(
            edgefirst_msgs_lidar_info_builder_set_family(b, family.as_ptr()),
            0
        );
        assert_eq!(
            edgefirst_msgs_lidar_info_builder_set_model(b, model.as_ptr()),
            0
        );
        assert_eq!(
            edgefirst_msgs_lidar_info_builder_set_serial(b, serial.as_ptr()),
            0
        );
        assert_eq!(
            edgefirst_msgs_lidar_info_builder_set_firmware(b, firmware.as_ptr()),
            0
        );
        assert_eq!(
            edgefirst_msgs_lidar_info_builder_set_parameter_names(b, name_ptrs.as_ptr(), 3),
            0
        );
        assert_eq!(
            edgefirst_msgs_lidar_info_builder_set_parameter_values(b, value_ptrs.as_ptr(), 3),
            0
        );
        edgefirst_msgs_lidar_info_builder_set_time_sync(b, lidar_info::TIME_SYNC_GPTP);
        edgefirst_msgs_lidar_info_builder_set_scan_rate(b, 10.0);
        edgefirst_msgs_lidar_info_builder_set_scan_duration(b, 0.09375);
        edgefirst_msgs_lidar_info_builder_set_points(b, 26000);
        edgefirst_msgs_lidar_info_builder_set_columns(b, 0);
        edgefirst_msgs_lidar_info_builder_set_rows(b, 0);
        edgefirst_msgs_lidar_info_builder_set_returns(b, 2);
        edgefirst_msgs_lidar_info_builder_set_range_min(b, 0.25);
        edgefirst_msgs_lidar_info_builder_set_range_max(b, 30.0);
        edgefirst_msgs_lidar_info_builder_set_azimuth_min(b, -1.0);
        edgefirst_msgs_lidar_info_builder_set_azimuth_max(b, 1.0);
        edgefirst_msgs_lidar_info_builder_set_elevation_min(b, -0.75);
        edgefirst_msgs_lidar_info_builder_set_elevation_max(b, 0.75);
        edgefirst_msgs_lidar_info_builder_set_azimuth_step(b, 0.5);
        assert_eq!(
            edgefirst_msgs_lidar_info_builder_set_elevation_low(b, LIDAR_LOW.as_ptr(), 5),
            0
        );
        assert_eq!(
            edgefirst_msgs_lidar_info_builder_set_elevation_high(b, LIDAR_HIGH.as_ptr(), 5),
            0
        );
        let bytes = finish(
            b,
            edgefirst_msgs_lidar_info_builder_build,
            edgefirst_msgs_lidar_info_builder_encode_into,
        );
        assert_eq!(bytes, fixture("LidarInfo"));
        edgefirst_msgs_lidar_info_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_lidar_info_builder_defaults_match_empty_fixture() {
    unsafe {
        let b = edgefirst_msgs_lidar_info_builder_new();
        let bytes = finish(
            b,
            edgefirst_msgs_lidar_info_builder_build,
            edgefirst_msgs_lidar_info_builder_encode_into,
        );
        assert_eq!(bytes, fixture("LidarInfo_empty"));

        let name = c("fps");
        let names = [name.as_ptr()];
        assert_eq!(
            edgefirst_msgs_lidar_info_builder_set_parameter_names(b, names.as_ptr(), 1),
            0
        );
        assert_eq!(
            edgefirst_msgs_lidar_info_builder_set_parameter_values(b, names.as_ptr(), 1),
            0
        );
        assert_eq!(
            edgefirst_msgs_lidar_info_builder_set_elevation_low(b, LIDAR_LOW.as_ptr(), 1),
            0
        );
        assert_eq!(
            edgefirst_msgs_lidar_info_builder_set_elevation_high(b, LIDAR_HIGH.as_ptr(), 1),
            0
        );
        assert_eq!(
            edgefirst_msgs_lidar_info_builder_set_parameter_names(b, ptr::null(), 0),
            0
        );
        assert_eq!(
            edgefirst_msgs_lidar_info_builder_set_parameter_values(b, ptr::null(), 0),
            0
        );
        assert_eq!(
            edgefirst_msgs_lidar_info_builder_set_elevation_low(b, ptr::null(), 0),
            0
        );
        assert_eq!(
            edgefirst_msgs_lidar_info_builder_set_elevation_high(b, ptr::null(), 0),
            0
        );
        let cleared = finish(
            b,
            edgefirst_msgs_lidar_info_builder_build,
            edgefirst_msgs_lidar_info_builder_encode_into,
        );
        assert_eq!(cleared, fixture("LidarInfo_empty"));
        edgefirst_msgs_lidar_info_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_lidar_info_builder_null_and_error_paths() {
    unsafe {
        let null: *mut edgefirst_msgs_lidar_info_builder_t = ptr::null_mut();
        let s = c("x");
        let strings = [s.as_ptr()];
        edgefirst_msgs_lidar_info_builder_free(null);
        edgefirst_msgs_lidar_info_builder_set_stamp(null, 1, 2);
        edgefirst_msgs_lidar_info_builder_set_time_sync(null, 1);
        edgefirst_msgs_lidar_info_builder_set_points(null, 1);
        edgefirst_msgs_lidar_info_builder_set_azimuth_step(null, 1.0);
        for rc in [
            edgefirst_msgs_lidar_info_builder_set_frame_id(null, s.as_ptr()),
            edgefirst_msgs_lidar_info_builder_set_family(null, s.as_ptr()),
            edgefirst_msgs_lidar_info_builder_set_model(null, s.as_ptr()),
            edgefirst_msgs_lidar_info_builder_set_serial(null, s.as_ptr()),
            edgefirst_msgs_lidar_info_builder_set_firmware(null, s.as_ptr()),
            edgefirst_msgs_lidar_info_builder_set_parameter_names(null, strings.as_ptr(), 1),
            edgefirst_msgs_lidar_info_builder_set_parameter_values(null, strings.as_ptr(), 1),
            edgefirst_msgs_lidar_info_builder_set_elevation_low(null, LIDAR_LOW.as_ptr(), 1),
            edgefirst_msgs_lidar_info_builder_set_elevation_high(null, LIDAR_HIGH.as_ptr(), 1),
        ] {
            assert_eq!(rc, -1);
        }

        let b = edgefirst_msgs_lidar_info_builder_new();
        let bad: [u8; 2] = [0xFF, 0x00];
        let with_null = [s.as_ptr(), ptr::null()];
        let with_bad = [s.as_ptr(), bad.as_ptr() as *const c_char];
        let failures: [&dyn Fn() -> i32; 13] = [
            &|| edgefirst_msgs_lidar_info_builder_set_frame_id(b, ptr::null()),
            &|| edgefirst_msgs_lidar_info_builder_set_family(b, ptr::null()),
            &|| edgefirst_msgs_lidar_info_builder_set_model(b, bad.as_ptr() as *const c_char),
            &|| edgefirst_msgs_lidar_info_builder_set_serial(b, ptr::null()),
            &|| edgefirst_msgs_lidar_info_builder_set_firmware(b, ptr::null()),
            &|| edgefirst_msgs_lidar_info_builder_set_parameter_names(b, ptr::null(), 2),
            &|| edgefirst_msgs_lidar_info_builder_set_parameter_names(b, with_null.as_ptr(), 2),
            &|| edgefirst_msgs_lidar_info_builder_set_parameter_names(b, with_bad.as_ptr(), 2),
            &|| edgefirst_msgs_lidar_info_builder_set_parameter_values(b, ptr::null(), 2),
            &|| edgefirst_msgs_lidar_info_builder_set_parameter_values(b, with_null.as_ptr(), 2),
            &|| edgefirst_msgs_lidar_info_builder_set_parameter_values(b, with_bad.as_ptr(), 2),
            &|| edgefirst_msgs_lidar_info_builder_set_elevation_low(b, ptr::null(), 2),
            &|| edgefirst_msgs_lidar_info_builder_set_elevation_high(b, ptr::null(), 2),
        ];
        for fail in failures {
            clear_errno();
            assert_eq!(fail(), -1);
            assert_eq!(errno(), libc::EINVAL);
        }
        assert_finish_null_args(
            b,
            edgefirst_msgs_lidar_info_builder_build,
            edgefirst_msgs_lidar_info_builder_encode_into,
        );
        let bytes = finish(
            b,
            edgefirst_msgs_lidar_info_builder_build,
            edgefirst_msgs_lidar_info_builder_encode_into,
        );
        assert_eq!(bytes, fixture("LidarInfo_empty"));
        edgefirst_msgs_lidar_info_builder_free(b);
    }
}

#[test]
fn edgefirst_msgs_lidar_info_in_place_setters() {
    let mut buf = fixture("LidarInfo");
    let len = buf.len();
    let p = buf.as_mut_ptr();
    unsafe {
        assert_eq!(edgefirst_msgs_lidar_info_set_stamp(p, len, 10, 20), 0);
        assert_eq!(
            edgefirst_msgs_lidar_info_set_time_sync(p, len, lidar_info::TIME_SYNC_PTP),
            0
        );
        assert_eq!(edgefirst_msgs_lidar_info_set_scan_rate(p, len, 20.0), 0);
        assert_eq!(edgefirst_msgs_lidar_info_set_scan_duration(p, len, 0.5), 0);
        assert_eq!(edgefirst_msgs_lidar_info_set_points(p, len, 101), 0);
        assert_eq!(edgefirst_msgs_lidar_info_set_columns(p, len, 102), 0);
        assert_eq!(edgefirst_msgs_lidar_info_set_rows(p, len, 103), 0);
        assert_eq!(edgefirst_msgs_lidar_info_set_returns(p, len, 3), 0);
        assert_eq!(edgefirst_msgs_lidar_info_set_range_min(p, len, 1.5), 0);
        assert_eq!(edgefirst_msgs_lidar_info_set_range_max(p, len, 2.5), 0);
        assert_eq!(edgefirst_msgs_lidar_info_set_azimuth_min(p, len, 3.5), 0);
        assert_eq!(edgefirst_msgs_lidar_info_set_azimuth_max(p, len, 4.5), 0);
        assert_eq!(edgefirst_msgs_lidar_info_set_elevation_min(p, len, 5.5), 0);
        assert_eq!(edgefirst_msgs_lidar_info_set_elevation_max(p, len, 6.5), 0);
        assert_eq!(edgefirst_msgs_lidar_info_set_azimuth_step(p, len, 7.5), 0);
    }
    let got = edgefirst_msgs::LidarInfo::from_cdr(&buf[..]).unwrap();
    assert_eq!(got.stamp(), Time::new(10, 20));
    assert_eq!(got.frame_id(), FRAME_ID);
    assert_eq!(got.firmware(), "1.2.3");
    assert_eq!(got.parameter_values(), LIDAR_VALUES);
    assert_eq!(got.time_sync(), lidar_info::TIME_SYNC_PTP);
    assert_eq!(got.scan_rate(), 20.0);
    assert_eq!(got.scan_duration(), 0.5);
    assert_eq!(got.points(), 101);
    assert_eq!(got.columns(), 102);
    assert_eq!(got.rows(), 103);
    assert_eq!(got.returns(), 3);
    assert_eq!(got.range_min(), 1.5);
    assert_eq!(got.range_max(), 2.5);
    assert_eq!(got.azimuth_min(), 3.5);
    assert_eq!(got.azimuth_max(), 4.5);
    assert_eq!(got.elevation_min(), 5.5);
    assert_eq!(got.elevation_max(), 6.5);
    assert_eq!(got.azimuth_step(), 7.5);
    assert_eq!(got.elevation_low(), LIDAR_LOW);
    assert_eq!(got.elevation_high(), LIDAR_HIGH);
}

#[test]
fn edgefirst_msgs_lidar_info_in_place_errors() {
    let rc = unsafe { edgefirst_msgs_lidar_info_set_points(ptr::null_mut(), 0, 1) };
    assert_eq!(rc, -1);
    assert_eq!(errno(), libc::EINVAL);

    let mut buf = fixture("LidarInfo");
    let short = buf.len() - 1;
    clear_errno();
    let rc = unsafe { edgefirst_msgs_lidar_info_set_azimuth_step(buf.as_mut_ptr(), short, 1.0) };
    assert_eq!(rc, -1);
    assert_eq!(errno(), libc::EBADMSG);
}

#[test]
fn edgefirst_msgs_surface_grid_constants_match_schema() {
    assert_eq!(surface_grid::COST_FREE, 0);
    assert_eq!(surface_grid::COST_IMPASSABLE, 100);
    assert_eq!(surface_grid::CLASS_UNKNOWN, 255);
}
