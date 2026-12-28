# SPDX-License-Identifier: Apache-2.0
# Copyright © 2026 Au-Zone Technologies. All Rights Reserved.

# Obstacle Track Message Interface - edgefirst_msgs/msg/ObstacleTrack
#
# EXPERIMENTAL: draft schema for testing the navigation prototype. Fields,
# constants and the CDR layout are likely to change, including breaking
# changes, until the schema is finalized.
#
# One object on the floor followed from scan to scan. Positions and
# velocities are in the frame of the header of the ObstacleTrackArray that
# carries the track. The z of a position is the height of the floor there.
#
# Rules:
#   - Unknown scalars: NaN. Unknown enums: the *_UNKNOWN value (0).
#   - Unknown label: "".

# Identity of the track. Not reused until the publisher resets.
uint32 id

# The vision model's track of the same object. 0 = none.
uint32 camera_track_id

# Life of the track.
uint8 STATE_UNKNOWN   = 0
uint8 STATE_TENTATIVE = 1  # Seen too few times to be relied on
uint8 STATE_CONFIRMED = 2
uint8 STATE_COASTING  = 3  # Not matched in the latest scans; position predicted
uint8 state

# Sensors behind the latest update, as a bitmask of SOURCE_* values.
uint8 SOURCE_LIDAR  = 1
uint8 SOURCE_CAMERA = 2
uint8 SOURCE_RADAR  = 4
uint8 sources

# True when the object is expected to move: by its class, or because it has moved.
bool dynamic

# Label of the object's class.
string label

# Share of the track's points that carried the label, 0 to 1.
float32 confidence

# Position of the centre of the track.
geometry_msgs/Point position

# Velocity in m/s. NaN until known.
geometry_msgs/Vector3 velocity

# Covariance of position in x and y, 2 by 2, row-major, in m².
float32[4] position_covariance

# Covariance of velocity in x and y, 2 by 2, row-major, in (m/s)².
float32[4] velocity_covariance

# Radius in metres of the circle on the floor that holds the object. Obstacle
# points within it belong to the track.
float32 radius

# Radius in metres the object's class is expected to have.
float32 expected_radius

# Box on the floor that holds the object, centred on position and within the
# circle of radius: length along heading and width across it, in metres.
# NaN = unknown; the object is then the circle.
float32 length
float32 width

# Direction of the box's length, in radians about z from the frame's x axis
# towards its y axis. NaN = unknown.
float32 heading

# Height in metres of the top of the object above the floor.
float32 height

# Obstacle points of this scan within the radius.
uint32 points

# Seconds since the track began.
float32 age

# Seconds since the track was last matched to a measurement.
float32 unseen

# Seconds between the entries of prediction. 0 = no prediction.
float32 prediction_step

# Predicted positions after 1, 2, 3 … steps. At most 16.
geometry_msgs/Point[] prediction

# Standard deviation in metres of each predicted position.
float32[] prediction_sigma
