// SPDX-License-Identifier: Apache-2.0
// Copyright © 2026 Au-Zone Technologies. All Rights Reserved.

//! The constants of the navigation messages keep their numbers.
//!
//! Each table lists a constant's name in the `.msg` file, the Rust constant
//! and the number it must have. Each table is also compared with the
//! constants declared in the `.msg` file.

use std::collections::BTreeMap;
use std::path::Path;

use edgefirst_schemas::edgefirst_msgs::{
    controller_status, costmap_status, lidar_info, obstacle_track, passage, planner_status, reason,
    surface_grid, target,
};

/// Constants declared in `edgefirst_msgs/msg/<message>.msg`, by name.
fn msg_constants(message: &str) -> BTreeMap<String, u64> {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../edgefirst_msgs/msg")
        .join(format!("{message}.msg"));
    let text =
        std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("read {}: {e}", path.display()));
    text.lines()
        .filter_map(|line| {
            let line = line.split('#').next()?;
            let (decl, value) = line.split_once('=')?;
            let mut decl = decl.split_whitespace();
            let ty = decl.next()?;
            let name = decl.next()?;
            assert!(
                matches!(ty, "uint8" | "uint16" | "uint32"),
                "{message}.msg: constant {name} has type {ty}"
            );
            let value = value.trim().parse().unwrap_or_else(|e| {
                panic!("{message}.msg: constant {name} has value {value:?}: {e}")
            });
            Some((name.to_string(), value))
        })
        .collect()
}

/// Checks each Rust constant against its number, and the table against the
/// constants of the `.msg` file.
fn check(message: &str, table: &[(&str, u64, u64)]) {
    let mut expected = BTreeMap::new();
    for &(name, rust, number) in table {
        assert_eq!(rust, number, "{message}: {name}");
        assert!(
            expected.insert(name.to_string(), number).is_none(),
            "{message}: {name} listed twice"
        );
    }
    assert_eq!(msg_constants(message), expected, "{message}.msg");
}

#[test]
fn reason_constants_keep_their_numbers() {
    check(
        "Reason",
        &[
            ("CODE_NONE", reason::CODE_NONE.into(), 0),
            (
                "CODE_GOAL_NOT_FINITE",
                reason::CODE_GOAL_NOT_FINITE.into(),
                1,
            ),
            (
                "CODE_GOAL_OUTSIDE_GRID",
                reason::CODE_GOAL_OUTSIDE_GRID.into(),
                2,
            ),
            (
                "CODE_GOAL_OUTSIDE_VIEW",
                reason::CODE_GOAL_OUTSIDE_VIEW.into(),
                3,
            ),
            ("CODE_GOAL_BLOCKED", reason::CODE_GOAL_BLOCKED.into(), 4),
            (
                "CODE_GOAL_FRAME_UNKNOWN",
                reason::CODE_GOAL_FRAME_UNKNOWN.into(),
                5,
            ),
            (
                "CODE_GOAL_BEYOND_GRID",
                reason::CODE_GOAL_BEYOND_GRID.into(),
                6,
            ),
            ("CODE_AT_STANDOFF", reason::CODE_AT_STANDOFF.into(), 7),
            ("CODE_PATH_BLOCKED", reason::CODE_PATH_BLOCKED.into(), 20),
            ("CODE_NO_OPENING", reason::CODE_NO_OPENING.into(), 21),
            ("CODE_START_BLOCKED", reason::CODE_START_BLOCKED.into(), 22),
            (
                "CODE_VIEW_OBSTRUCTED",
                reason::CODE_VIEW_OBSTRUCTED.into(),
                23,
            ),
            ("CODE_UNSEEN_FLOOR", reason::CODE_UNSEEN_FLOOR.into(), 24),
            ("CODE_NO_GRID", reason::CODE_NO_GRID.into(), 25),
            ("CODE_GRID_REFUSED", reason::CODE_GRID_REFUSED.into(), 26),
            (
                "CODE_COLLISION_PREDICTED",
                reason::CODE_COLLISION_PREDICTED.into(),
                27,
            ),
            (
                "CODE_PASSAGE_CLOSED",
                reason::CODE_PASSAGE_CLOSED.into(),
                28,
            ),
            ("CODE_NEW_GOAL", reason::CODE_NEW_GOAL.into(), 40),
            ("CODE_REROUTED", reason::CODE_REROUTED.into(), 41),
            ("CODE_SHORTER_FOUND", reason::CODE_SHORTER_FOUND.into(), 42),
            ("CODE_OPENED", reason::CODE_OPENED.into(), 43),
            ("CODE_CUT_BACK", reason::CODE_CUT_BACK.into(), 44),
            ("CODE_GOAL_CLEARED", reason::CODE_GOAL_CLEARED.into(), 45),
            ("CODE_FRAME_CHANGED", reason::CODE_FRAME_CHANGED.into(), 46),
            ("CODE_OFF_PATH", reason::CODE_OFF_PATH.into(), 47),
            ("CODE_EXTENDED", reason::CODE_EXTENDED.into(), 48),
            ("CODE_TARGET_SET", reason::CODE_TARGET_SET.into(), 49),
            ("CODE_TARGET_MOVED", reason::CODE_TARGET_MOVED.into(), 50),
            (
                "CODE_PASSAGE_OPENED",
                reason::CODE_PASSAGE_OPENED.into(),
                51,
            ),
            ("CODE_WILL_ENTER", reason::CODE_WILL_ENTER.into(), 60),
            ("CODE_IN_CORRIDOR", reason::CODE_IN_CORRIDOR.into(), 61),
            ("CODE_WILL_CLEAR", reason::CODE_WILL_CLEAR.into(), 62),
            ("CODE_HELD", reason::CODE_HELD.into(), 63),
            ("CODE_SURFACE_COST", reason::CODE_SURFACE_COST.into(), 64),
            ("CODE_YIELD", reason::CODE_YIELD.into(), 65),
            ("CODE_TARGET_HIDDEN", reason::CODE_TARGET_HIDDEN.into(), 66),
            ("CODE_TARGET_LOST", reason::CODE_TARGET_LOST.into(), 67),
            ("CODE_TARGET_SILENT", reason::CODE_TARGET_SILENT.into(), 68),
            ("CODE_UNSEEN_AHEAD", reason::CODE_UNSEEN_AHEAD.into(), 69),
            ("CODE_KEEPING_VIEW", reason::CODE_KEEPING_VIEW.into(), 70),
            ("CODE_PASSAGE_AHEAD", reason::CODE_PASSAGE_AHEAD.into(), 71),
            (
                "CODE_OBSTACLE_AHEAD",
                reason::CODE_OBSTACLE_AHEAD.into(),
                80,
            ),
            ("CODE_TURN_BLOCKED", reason::CODE_TURN_BLOCKED.into(), 81),
            (
                "CODE_DYNAMIC_MARGIN",
                reason::CODE_DYNAMIC_MARGIN.into(),
                82,
            ),
            (
                "CODE_UNSEEN_DIRECTION",
                reason::CODE_UNSEEN_DIRECTION.into(),
                83,
            ),
            ("CODE_DATA_STALE", reason::CODE_DATA_STALE.into(), 84),
            ("CODE_NO_POSE", reason::CODE_NO_POSE.into(), 85),
            ("CODE_BAD_COMMAND", reason::CODE_BAD_COMMAND.into(), 86),
            ("CODE_OPERATOR_STOP", reason::CODE_OPERATOR_STOP.into(), 87),
            ("CODE_WAITING", reason::CODE_WAITING.into(), 88),
            ("CODE_NO_PROGRESS", reason::CODE_NO_PROGRESS.into(), 89),
            ("CODE_ARRIVED", reason::CODE_ARRIVED.into(), 90),
            ("CODE_NOT_IN_AUTO", reason::CODE_NOT_IN_AUTO.into(), 91),
            ("CODE_SPEED_CAPPED", reason::CODE_SPEED_CAPPED.into(), 92),
            ("CODE_YIELDING", reason::CODE_YIELDING.into(), 93),
            ("CODE_TURN_LIMITED", reason::CODE_TURN_LIMITED.into(), 94),
            ("CODE_HOLDING", reason::CODE_HOLDING.into(), 95),
            ("CODE_AT_PASSAGE", reason::CODE_AT_PASSAGE.into(), 96),
            (
                "CODE_MANUAL_OVERRIDE",
                reason::CODE_MANUAL_OVERRIDE.into(),
                97,
            ),
            ("CODE_PREVIEW", reason::CODE_PREVIEW.into(), 98),
            ("CODE_MAP_STARTED", reason::CODE_MAP_STARTED.into(), 100),
            ("CODE_POSES_STARTED", reason::CODE_POSES_STARTED.into(), 101),
            ("CODE_POSES_LOST", reason::CODE_POSES_LOST.into(), 102),
            (
                "CODE_POSES_RESTARTED",
                reason::CODE_POSES_RESTARTED.into(),
                103,
            ),
            ("SUBJECT_NONE", reason::SUBJECT_NONE.into(), 0),
            ("SUBJECT_OBSTACLE", reason::SUBJECT_OBSTACLE.into(), 1),
            ("SUBJECT_SURFACE", reason::SUBJECT_SURFACE.into(), 2),
            ("SUBJECT_VOID", reason::SUBJECT_VOID.into(), 3),
            ("SUBJECT_UNSEEN", reason::SUBJECT_UNSEEN.into(), 4),
            ("SUBJECT_HIDDEN", reason::SUBJECT_HIDDEN.into(), 5),
            ("SUBJECT_GRID_EDGE", reason::SUBJECT_GRID_EDGE.into(), 6),
            ("SUBJECT_SENSOR", reason::SUBJECT_SENSOR.into(), 7),
            ("SUBJECT_TARGET", reason::SUBJECT_TARGET.into(), 8),
            ("SUBJECT_PASSAGE", reason::SUBJECT_PASSAGE.into(), 9),
            ("MOTION_UNKNOWN", reason::MOTION_UNKNOWN.into(), 0),
            ("MOTION_STATIONARY", reason::MOTION_STATIONARY.into(), 1),
            ("MOTION_TOWARDS", reason::MOTION_TOWARDS.into(), 2),
            ("MOTION_AWAY", reason::MOTION_AWAY.into(), 3),
            ("MOTION_CROSSING", reason::MOTION_CROSSING.into(), 4),
            ("MOTION_ALONG", reason::MOTION_ALONG.into(), 5),
            ("MOTION_AGAINST", reason::MOTION_AGAINST.into(), 6),
            ("SIDE_UNKNOWN", reason::SIDE_UNKNOWN.into(), 0),
            ("SIDE_LEFT", reason::SIDE_LEFT.into(), 1),
            ("SIDE_RIGHT", reason::SIDE_RIGHT.into(), 2),
            ("SIDE_AHEAD", reason::SIDE_AHEAD.into(), 3),
        ],
    );
}

#[test]
fn target_constants_keep_their_numbers() {
    check(
        "Target",
        &[
            ("STATE_NONE", target::STATE_NONE.into(), 0),
            ("STATE_OBSERVED", target::STATE_OBSERVED.into(), 1),
            ("STATE_PREDICTED", target::STATE_PREDICTED.into(), 2),
            ("STATE_LOST", target::STATE_LOST.into(), 3),
            ("SOURCE_LIDAR", target::SOURCE_LIDAR.into(), 1),
            ("SOURCE_CAMERA", target::SOURCE_CAMERA.into(), 2),
            ("SOURCE_RADAR", target::SOURCE_RADAR.into(), 4),
            ("SOURCE_MARKER", target::SOURCE_MARKER.into(), 8),
            ("SOURCE_RADIO", target::SOURCE_RADIO.into(), 16),
            ("SOURCE_OPERATOR", target::SOURCE_OPERATOR.into(), 32),
        ],
    );
}

#[test]
fn costmap_status_constants_keep_their_numbers() {
    check(
        "CostmapStatus",
        &[
            (
                "FLAG_POSE_EXTRAPOLATED",
                costmap_status::FLAG_POSE_EXTRAPOLATED.into(),
                1,
            ),
            (
                "FLAG_SINGLE_SCAN",
                costmap_status::FLAG_SINGLE_SCAN.into(),
                2,
            ),
            ("FLAG_CLASS_MISS", costmap_status::FLAG_CLASS_MISS.into(), 4),
            ("FLAG_OBSTRUCTED", costmap_status::FLAG_OBSTRUCTED.into(), 8),
            (
                "POSE_SOURCE_UNKNOWN",
                costmap_status::POSE_SOURCE_UNKNOWN.into(),
                0,
            ),
            (
                "POSE_SOURCE_ODOMETRY",
                costmap_status::POSE_SOURCE_ODOMETRY.into(),
                1,
            ),
            (
                "POSE_SOURCE_EXTERNAL",
                costmap_status::POSE_SOURCE_EXTERNAL.into(),
                2,
            ),
            (
                "POSE_SOURCE_STATIC",
                costmap_status::POSE_SOURCE_STATIC.into(),
                3,
            ),
            (
                "POSE_SOURCE_NONE",
                costmap_status::POSE_SOURCE_NONE.into(),
                4,
            ),
            ("SOURCE_UNKNOWN", costmap_status::SOURCE_UNKNOWN.into(), 0),
            (
                "SOURCE_LIDAR_CAMERA",
                costmap_status::SOURCE_LIDAR_CAMERA.into(),
                1,
            ),
            ("SOURCE_LIDAR", costmap_status::SOURCE_LIDAR.into(), 2),
            ("SOURCE_CAMERA", costmap_status::SOURCE_CAMERA.into(), 3),
            ("SOURCE_NONE", costmap_status::SOURCE_NONE.into(), 4),
            ("HEALTH_UNKNOWN", costmap_status::HEALTH_UNKNOWN.into(), 0),
            ("HEALTH_OK", costmap_status::HEALTH_OK.into(), 1),
            ("HEALTH_STALE", costmap_status::HEALTH_STALE.into(), 2),
            ("HEALTH_MISSING", costmap_status::HEALTH_MISSING.into(), 3),
        ],
    );
}

#[test]
fn planner_status_constants_keep_their_numbers() {
    check(
        "PlannerStatus",
        &[
            ("STATE_UNKNOWN", planner_status::STATE_UNKNOWN.into(), 0),
            ("STATE_NO_GOAL", planner_status::STATE_NO_GOAL.into(), 1),
            ("STATE_PLANNING", planner_status::STATE_PLANNING.into(), 2),
            ("STATE_FOLLOWING", planner_status::STATE_FOLLOWING.into(), 3),
            (
                "STATE_REPLANNING",
                planner_status::STATE_REPLANNING.into(),
                4,
            ),
            ("STATE_NO_PATH", planner_status::STATE_NO_PATH.into(), 5),
            (
                "STATE_GOAL_BLOCKED",
                planner_status::STATE_GOAL_BLOCKED.into(),
                6,
            ),
            (
                "STATE_GOAL_REFUSED",
                planner_status::STATE_GOAL_REFUSED.into(),
                7,
            ),
            ("STATE_AT_TARGET", planner_status::STATE_AT_TARGET.into(), 8),
            ("TERM_NONE", planner_status::TERM_NONE.into(), 0),
            (
                "TERM_STOPPING_DISTANCE",
                planner_status::TERM_STOPPING_DISTANCE.into(),
                1,
            ),
            (
                "TERM_TIME_TO_COLLISION",
                planner_status::TERM_TIME_TO_COLLISION.into(),
                2,
            ),
            ("TERM_CLEARANCE", planner_status::TERM_CLEARANCE.into(), 3),
            ("TERM_CURVATURE", planner_status::TERM_CURVATURE.into(), 4),
            ("TERM_YIELD", planner_status::TERM_YIELD.into(), 5),
            ("TERM_SEEN_FLOOR", planner_status::TERM_SEEN_FLOOR.into(), 6),
            ("TERM_TARGET", planner_status::TERM_TARGET.into(), 7),
            ("TERM_PASSAGE", planner_status::TERM_PASSAGE.into(), 8),
        ],
    );
}

#[test]
fn controller_status_constants_keep_their_numbers() {
    check(
        "ControllerStatus",
        &[
            ("MODE_UNKNOWN", controller_status::MODE_UNKNOWN.into(), 0),
            ("MODE_WATCH", controller_status::MODE_WATCH.into(), 1),
            ("MODE_DRIVE", controller_status::MODE_DRIVE.into(), 2),
            ("MODE_PREVIEW", controller_status::MODE_PREVIEW.into(), 3),
            ("STATE_UNKNOWN", controller_status::STATE_UNKNOWN.into(), 0),
            ("STATE_IDLE", controller_status::STATE_IDLE.into(), 1),
            (
                "STATE_FOLLOWING",
                controller_status::STATE_FOLLOWING.into(),
                2,
            ),
            (
                "STATE_YIELDING",
                controller_status::STATE_YIELDING.into(),
                3,
            ),
            ("STATE_BLOCKED", controller_status::STATE_BLOCKED.into(), 4),
            ("STATE_ARRIVED", controller_status::STATE_ARRIVED.into(), 5),
            ("STATE_PAUSED", controller_status::STATE_PAUSED.into(), 6),
            ("STATE_HOLDING", controller_status::STATE_HOLDING.into(), 7),
            (
                "STATE_AT_PASSAGE",
                controller_status::STATE_AT_PASSAGE.into(),
                8,
            ),
            ("OWNER_NONE", controller_status::OWNER_NONE.into(), 0),
            (
                "OWNER_NAVIGATION",
                controller_status::OWNER_NAVIGATION.into(),
                1,
            ),
            ("OWNER_FOLLOW", controller_status::OWNER_FOLLOW.into(), 2),
            ("OWNER_TELEOP", controller_status::OWNER_TELEOP.into(), 3),
            (
                "OWNER_OPERATOR_STOP",
                controller_status::OWNER_OPERATOR_STOP.into(),
                4,
            ),
            (
                "ROBOT_MODE_UNKNOWN",
                controller_status::ROBOT_MODE_UNKNOWN.into(),
                0,
            ),
            (
                "ROBOT_MODE_MANUAL",
                controller_status::ROBOT_MODE_MANUAL.into(),
                1,
            ),
            (
                "ROBOT_MODE_AUTO",
                controller_status::ROBOT_MODE_AUTO.into(),
                2,
            ),
            (
                "ROBOT_MODE_HOLD",
                controller_status::ROBOT_MODE_HOLD.into(),
                3,
            ),
            (
                "ROBOT_MODE_ESTOP",
                controller_status::ROBOT_MODE_ESTOP.into(),
                4,
            ),
            (
                "VERDICT_UNKNOWN",
                controller_status::VERDICT_UNKNOWN.into(),
                0,
            ),
            ("VERDICT_ADMIT", controller_status::VERDICT_ADMIT.into(), 1),
            (
                "VERDICT_SLOWED",
                controller_status::VERDICT_SLOWED.into(),
                2,
            ),
            (
                "VERDICT_STOPPED",
                controller_status::VERDICT_STOPPED.into(),
                3,
            ),
            ("TERM_NONE", controller_status::TERM_NONE.into(), 0),
            (
                "TERM_ROBOT_LIMIT",
                controller_status::TERM_ROBOT_LIMIT.into(),
                1,
            ),
            ("TERM_PLANNER", controller_status::TERM_PLANNER.into(), 2),
            (
                "TERM_CURVATURE",
                controller_status::TERM_CURVATURE.into(),
                3,
            ),
            (
                "TERM_CLEARANCE",
                controller_status::TERM_CLEARANCE.into(),
                4,
            ),
            ("TERM_APPROACH", controller_status::TERM_APPROACH.into(), 5),
            ("TERM_GUARD", controller_status::TERM_GUARD.into(), 6),
            ("TERM_TARGET", controller_status::TERM_TARGET.into(), 7),
            (
                "TERM_SEEN_FLOOR",
                controller_status::TERM_SEEN_FLOOR.into(),
                8,
            ),
            ("TERM_PASSAGE", controller_status::TERM_PASSAGE.into(), 9),
        ],
    );
}

#[test]
fn obstacle_track_constants_keep_their_numbers() {
    check(
        "ObstacleTrack",
        &[
            ("STATE_UNKNOWN", obstacle_track::STATE_UNKNOWN.into(), 0),
            ("STATE_TENTATIVE", obstacle_track::STATE_TENTATIVE.into(), 1),
            ("STATE_CONFIRMED", obstacle_track::STATE_CONFIRMED.into(), 2),
            ("STATE_COASTING", obstacle_track::STATE_COASTING.into(), 3),
            ("SOURCE_LIDAR", obstacle_track::SOURCE_LIDAR.into(), 1),
            ("SOURCE_CAMERA", obstacle_track::SOURCE_CAMERA.into(), 2),
            ("SOURCE_RADAR", obstacle_track::SOURCE_RADAR.into(), 4),
        ],
    );
    check("ObstacleTrackArray", &[]);
}

#[test]
fn passage_constants_keep_their_numbers() {
    check(
        "Passage",
        &[
            ("KIND_UNKNOWN", passage::KIND_UNKNOWN.into(), 0),
            ("KIND_OPENING", passage::KIND_OPENING.into(), 1),
            ("KIND_SWING", passage::KIND_SWING.into(), 2),
            ("KIND_DOUBLE_SWING", passage::KIND_DOUBLE_SWING.into(), 3),
            ("KIND_SLIDING", passage::KIND_SLIDING.into(), 4),
            (
                "KIND_DOUBLE_SLIDING",
                passage::KIND_DOUBLE_SLIDING.into(),
                5,
            ),
            ("KIND_RISING", passage::KIND_RISING.into(), 6),
            ("KIND_REVOLVING", passage::KIND_REVOLVING.into(), 7),
            ("STATE_UNKNOWN", passage::STATE_UNKNOWN.into(), 0),
            ("STATE_CLOSED", passage::STATE_CLOSED.into(), 1),
            ("STATE_OPENING", passage::STATE_OPENING.into(), 2),
            ("STATE_OPEN", passage::STATE_OPEN.into(), 3),
            ("STATE_CLOSING", passage::STATE_CLOSING.into(), 4),
            ("STATE_PARTLY_OPEN", passage::STATE_PARTLY_OPEN.into(), 5),
            ("SOURCE_LIDAR", passage::SOURCE_LIDAR.into(), 1),
            ("SOURCE_CAMERA", passage::SOURCE_CAMERA.into(), 2),
            ("SOURCE_RADAR", passage::SOURCE_RADAR.into(), 4),
            ("SOURCE_MARKER", passage::SOURCE_MARKER.into(), 8),
            ("SOURCE_RADIO", passage::SOURCE_RADIO.into(), 16),
            ("SOURCE_OPERATOR", passage::SOURCE_OPERATOR.into(), 32),
            ("SOURCE_MAP", passage::SOURCE_MAP.into(), 64),
            ("SOURCE_CONTROLLER", passage::SOURCE_CONTROLLER.into(), 128),
            ("OPENS_UNKNOWN", passage::OPENS_UNKNOWN.into(), 0),
            ("OPENS_ON_APPROACH", passage::OPENS_ON_APPROACH.into(), 1),
            ("OPENS_ON_REQUEST", passage::OPENS_ON_REQUEST.into(), 2),
            ("OPENS_BY_PUSH", passage::OPENS_BY_PUSH.into(), 3),
            ("OPENS_BY_PERSON", passage::OPENS_BY_PERSON.into(), 4),
            ("OPENS_NEVER", passage::OPENS_NEVER.into(), 5),
        ],
    );
    check("PassageArray", &[]);
}

#[test]
fn surface_grid_constants_keep_their_numbers() {
    check(
        "SurfaceGrid",
        &[
            ("COST_FREE", surface_grid::COST_FREE.into(), 0),
            ("COST_IMPASSABLE", surface_grid::COST_IMPASSABLE.into(), 100),
            ("CLASS_UNKNOWN", surface_grid::CLASS_UNKNOWN.into(), 255),
        ],
    );
}

#[test]
fn lidar_info_constants_keep_their_numbers() {
    check(
        "LidarInfo",
        &[
            ("TIME_SYNC_UNKNOWN", lidar_info::TIME_SYNC_UNKNOWN.into(), 0),
            ("TIME_SYNC_NONE", lidar_info::TIME_SYNC_NONE.into(), 1),
            ("TIME_SYNC_PTP", lidar_info::TIME_SYNC_PTP.into(), 2),
            ("TIME_SYNC_GPTP", lidar_info::TIME_SYNC_GPTP.into(), 3),
        ],
    );
}
