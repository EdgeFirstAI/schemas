# SPDX-License-Identifier: Apache-2.0
# Copyright © 2026 Au-Zone Technologies. All Rights Reserved.

# Controller Status Message Interface - edgefirst_msgs/msg/ControllerStatus
#
# EXPERIMENTAL: draft schema for testing the navigation prototype. Fields,
# constants and the CDR layout are likely to change, including breaking
# changes, until the schema is finalized.
#
# Published by the controller service each control cycle.
#
# Rules:
#   - header.stamp is the time of the control cycle.
#   - header.frame_id is the frame of the robot's base; the twists are
#     expressed in it.
#   - Counters count from the last reset and are monotonic until the next one.
#   - A consumer drops accumulated state when reset_stamp changes.
#   - Unknown scalars: NaN. Unknown enums: the *_UNKNOWN value (0).
#   - A Reason with code 0 is no reason.

std_msgs/Header header

# Time the service last reset its state.
builtin_interfaces/Time reset_stamp

# Commands stopped by the guard.
uint32 stops

# Commands slowed by the guard.
uint32 slowdowns

# Times the robot stopped short to let a tracked obstacle pass.
uint32 waits

# Times the supervisor entered STATE_BLOCKED.
uint32 blocks

# What the service does with commands.
uint8 MODE_UNKNOWN = 0
uint8 MODE_WATCH   = 1  # Watches the command the robot executes and can only stop it
uint8 MODE_DRIVE   = 2  # Publishes the robot's commands
uint8 MODE_PREVIEW = 3  # Reads the goal and the path and publishes no commands
uint8 mode

# Supervisor state.
uint8 STATE_UNKNOWN   = 0
uint8 STATE_IDLE      = 1  # No goal, or not told to go
uint8 STATE_FOLLOWING = 2  # Driving along the published path
uint8 STATE_YIELDING  = 3  # Slowing or stopped short so a tracked obstacle passes
uint8 STATE_BLOCKED   = 4  # Stopped: held by the guard, no progress, or no path
uint8 STATE_ARRIVED   = 5  # Within the tolerance of the goal
uint8 STATE_PAUSED    = 6  # Another source owns the robot, or the robot is not in its automatic mode
uint8 STATE_HOLDING   = 7  # At the standoff from the target, until it moves
uint8 STATE_AT_PASSAGE = 8  # Stopped short of a passage until it opens
uint8 state

# Source whose command is being sent.
uint8 OWNER_NONE          = 0
uint8 OWNER_NAVIGATION    = 1  # The path follower
uint8 OWNER_FOLLOW        = 2  # A follow application's own commands
uint8 OWNER_TELEOP        = 3  # Remote driving
uint8 OWNER_OPERATOR_STOP = 4  # An operator's stop is held
uint8 owner

# Mode of the robot's motion controller.
uint8 ROBOT_MODE_UNKNOWN = 0
uint8 ROBOT_MODE_MANUAL  = 1  # Driven by its transmitter
uint8 ROBOT_MODE_AUTO    = 2  # Takes commands from the host
uint8 ROBOT_MODE_HOLD    = 3  # Decelerated to zero and held
uint8 ROBOT_MODE_ESTOP   = 4  # Emergency stop latched
uint8 robot_mode

# What the guard did with the latest command.
uint8 VERDICT_UNKNOWN = 0
uint8 VERDICT_ADMIT   = 1  # Passed unchanged
uint8 VERDICT_SLOWED  = 2  # Scaled down
uint8 VERDICT_STOPPED = 3  # Replaced by a stop
uint8 verdict

# Term that set speed_cap.
uint8 TERM_NONE        = 0
uint8 TERM_ROBOT_LIMIT = 1  # The motion controller's own limit
uint8 TERM_PLANNER     = 2  # The planner's speed_limit
uint8 TERM_CURVATURE   = 3
uint8 TERM_CLEARANCE   = 4
uint8 TERM_APPROACH    = 5  # Nearing the end of the path
uint8 TERM_GUARD       = 6  # The guard's free distance
uint8 TERM_TARGET      = 7  # The target's speed, near the standoff
uint8 TERM_SEEN_FLOOR  = 8  # Stopping within the part of the path on floor known to be free
uint8 TERM_PASSAGE     = 9  # Passing through a passage
uint8 speed_cap_term

# Speed in m/s the follower is held to. NaN = none.
float32 speed_cap

# Distance in metres the swept footprint is clear for. NaN = unknown.
float32 free_distance

# Distance in metres of the base from the path. NaN = no path.
float32 cross_track_error

# Distance in metres from the base to the goal. NaN = no goal.
float32 goal_distance

# Bearing in radians of the target's position from the way the base faces,
# positive to the left. NaN = no target.
float32 target_bearing

# Command asked for by the owner. NaN = none.
geometry_msgs/Twist requested

# Command sent to the robot. NaN = none.
geometry_msgs/Twist sent

# Motion the robot reports. NaN = unknown.
geometry_msgs/Twist measured

# Why the latest command was stopped or slowed, or why the state is not
# STATE_FOLLOWING. Code 0 when neither.
Reason reason
