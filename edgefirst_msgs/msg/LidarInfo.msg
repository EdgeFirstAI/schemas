# SPDX-License-Identifier: Apache-2.0
# Copyright © 2026 Au-Zone Technologies. All Rights Reserved.

# LiDAR Information Message Interface - edgefirst_msgs/msg/LidarInfo
#
# EXPERIMENTAL: draft schema for testing the navigation prototype. Fields,
# constants and the CDR layout are likely to change, including breaking
# changes, until the schema is finalized.
#
# What a LiDAR is, how it is configured and what it is known to do.
#
# Rules:
#   - header.frame_id is the frame of the sensor's points.
#   - Angles are in radians in that frame: azimuth about z from x towards y,
#     elevation up from the x-y plane.
#   - Unknown text: "". Unknown scalars: NaN. Unknown counts: 0.
#     Unknown enums: the *_UNKNOWN value (0).

std_msgs/Header header

# Family of the device, such as "robosense" or "ouster".
string family

# Model of the device, such as "E1R" or "OS1-64".
string model

# Serial number of the device.
string serial

# Firmware version of the device.
string firmware

# Parameters set on the device or read from it, under the device's own
# names. parameter_values holds the value of each as text, in the same order.
string[] parameter_names
string[] parameter_values

# Source of the stamps of the device's scans.
uint8 TIME_SYNC_UNKNOWN = 0
uint8 TIME_SYNC_NONE    = 1  # The host's clock at arrival
uint8 TIME_SYNC_PTP     = 2
uint8 TIME_SYNC_GPTP    = 3
uint8 time_sync

# Scans per second.
float32 scan_rate

# Seconds from the first point of a scan to its last.
float32 scan_duration

# Most points a scan holds.
uint32 points

# Points in a row of an organized scan. 0 = the scan is not organized.
uint32 columns

# Rows of an organized scan. 0 = the scan is not organized.
uint32 rows

# Returns kept for each ray.
uint8 returns

# Nearest and farthest range measured, in metres.
float32 range_min
float32 range_max

# Horizontal field of view.
float32 azimuth_min
float32 azimuth_max

# Vertical field of view where it is widest.
float32 elevation_min
float32 elevation_max

# Angle between the entries of elevation_low and elevation_high.
# 0 = the field of view is a rectangle and both are empty.
float32 azimuth_step

# Lowest ray at azimuth_min, azimuth_min + azimuth_step, and so on. At most 360.
float32[] elevation_low

# Highest ray at the same azimuths.
float32[] elevation_high
