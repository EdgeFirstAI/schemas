# SPDX-License-Identifier: Apache-2.0
# Copyright © 2026 Au-Zone Technologies. All Rights Reserved.

# Target Message Interface - edgefirst_msgs/msg/Target
#
# EXPERIMENTAL: draft schema for testing the navigation prototype. Fields,
# constants and the CDR layout are likely to change, including breaking
# changes, until the schema is finalized.
#
# Something for the robot to go to and stay near: a person, a marker, a radio
# tag or any other object whose position a service estimates. The header's
# stamp is the time the position is for and its frame is the frame of
# position and velocity. The z of the position is the height of the floor
# there.
#
# Rules:
#   - Unknown scalars: NaN. Unknown label: "". Unknown track_id: 0.
#   - Carried inside PlannerStatus, position and velocity are in the frame
#     of that message's header.

std_msgs/Header header

# Identity of the target, chosen by its publisher. Another id is another target.
uint32 id

# What the publisher knows of the target at the header's stamp.
uint8 STATE_NONE      = 0  # No target; a receiver drops the one it holds
uint8 STATE_OBSERVED  = 1  # Observed
uint8 STATE_PREDICTED = 2  # Not observed; position and velocity are estimates
uint8 STATE_LOST      = 3  # No longer estimated; position is the last estimate
uint8 state

# Means behind the estimate, as a bitmask of SOURCE_* values.
uint8 SOURCE_LIDAR    = 1
uint8 SOURCE_CAMERA   = 2
uint8 SOURCE_RADAR    = 4
uint8 SOURCE_MARKER   = 8   # A fiducial marker
uint8 SOURCE_RADIO    = 16  # A radio tag
uint8 SOURCE_OPERATOR = 32  # Chosen by a person
uint8 sources

# Label of the target's class.
string label

# Confidence from 0 to 1 that the estimate is of the intended target.
float32 confidence

# ObstacleTrack.id of the target among the costmap's tracks.
uint32 track_id

# Position of the centre of the target.
geometry_msgs/Point position

# Velocity in m/s.
geometry_msgs/Vector3 velocity

# Covariance of position in x and y, 2 by 2, row-major, in m².
float32[4] position_covariance

# Radius in metres of the target on the floor. Obstacles within it are the target.
float32 radius

# Distance in metres to keep from position. 0 = go to it. NaN = the receiver's setting.
float32 standoff

# Seconds since the target was last observed. 0 while observed.
float32 unseen
