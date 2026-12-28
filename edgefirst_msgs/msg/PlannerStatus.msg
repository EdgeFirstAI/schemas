# SPDX-License-Identifier: Apache-2.0
# Copyright © 2026 Au-Zone Technologies. All Rights Reserved.

# Planner Status Message Interface - edgefirst_msgs/msg/PlannerStatus
#
# EXPERIMENTAL: draft schema for testing the navigation prototype. Fields,
# constants and the CDR layout are likely to change, including breaking
# changes, until the schema is finalized.
#
# Published by the planner service each planning cycle.
#
# Rules:
#   - header.stamp is the stamp of the scan behind the grid the plan was
#     last checked against, not the publish time.
#   - header.frame_id is the frame the plan is expressed in.
#   - Counters count from the last reset and are monotonic until the next one.
#   - A consumer drops accumulated state when reset_stamp changes.
#   - Unknown scalars: NaN. Unknown enums: the *_UNKNOWN value (0).
#   - A Reason with code 0 is no reason.
#   - Positions are in header.frame_id.

std_msgs/Header header

# Time the service last reset its state.
builtin_interfaces/Time reset_stamp

# Planning fields completed.
uint32 plans

# Checks of the current plan against a new grid that failed and caused a replan.
uint32 failed_checks

# Inputs passed over because a newer input was waiting.
uint32 inputs_skipped

# Changes of the published path. Each sets last_change.
uint32 changes

# Changes of the published path with the code CODE_REROUTED.
uint32 reroutes

# Paths found and not taken because the current one was kept.
uint32 holds

# Planner state.
uint8 STATE_UNKNOWN      = 0
uint8 STATE_NO_GOAL      = 1  # No goal set; planning toward the best exit
uint8 STATE_PLANNING     = 2  # Goal set; no plan computed yet
uint8 STATE_FOLLOWING    = 3  # The plan is clear on the latest grid
uint8 STATE_REPLANNING   = 4  # The plan failed a check; the part still clear is published
uint8 STATE_NO_PATH      = 5  # A completed field found no path
uint8 STATE_GOAL_BLOCKED = 6  # The goal cannot be reached now and stays set
uint8 STATE_GOAL_REFUSED = 7  # The goal was refused; nothing changes until another is set
uint8 STATE_AT_TARGET    = 8  # Within the standoff of the target; no path is needed
uint8 state

# Length in metres of the published path. NaN = no path.
float32 length

# Cost of the published path, in metres of free floor. NaN = no path.
float32 cost

# Length in metres of the plan that lies on cells known to be free. NaN = unknown.
float32 known_free_length

# Advisory speed limit in m/s. NaN = no limit computed.
float32 speed_limit

# Term that set speed_limit.
uint8 TERM_NONE              = 0
uint8 TERM_STOPPING_DISTANCE = 1
uint8 TERM_TIME_TO_COLLISION = 2
uint8 TERM_CLEARANCE         = 3
uint8 TERM_CURVATURE         = 4
uint8 TERM_YIELD             = 5  # Arriving later lets a tracked obstacle pass
uint8 TERM_SEEN_FLOOR        = 6  # Stopping within the part of the path on floor known to be free
uint8 TERM_TARGET            = 7  # The target's speed, near the standoff
uint8 TERM_PASSAGE           = 8  # Passing through a passage
uint8 speed_limit_term

# Time to collision with a tracked obstacle in seconds. NaN = none computed.
float32 time_to_collision

# Why the state is not STATE_FOLLOWING. Code 0 when it is.
Reason cause

# Why the published path last changed.
Reason last_change

# Stamp of the scan behind the grid on which the published path last changed.
builtin_interfaces/Time last_change_stamp

# What may affect the path and has not changed it, soonest first. At most 8.
Reason[] advisories

# Nearest position a blocked or refused goal could be moved to. NaN = none.
geometry_msgs/Point suggested_goal

# The target the planner holds, as last received, placed in the frame of this
# message's header. state STATE_NONE = no target.
Target target
