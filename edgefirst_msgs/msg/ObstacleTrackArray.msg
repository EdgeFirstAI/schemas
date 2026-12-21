# SPDX-License-Identifier: Apache-2.0
# Copyright © 2026 Au-Zone Technologies. All Rights Reserved.

# Obstacle Track Array Message Interface - edgefirst_msgs/msg/ObstacleTrackArray
#
# EXPERIMENTAL: draft schema for testing the navigation prototype. Fields,
# constants and the CDR layout are likely to change, including breaking
# changes, until the schema is finalized.
#
# The tracks of one scan. Published by the costmap service for every scan,
# before the grid of that scan.
#
# Rules:
#   - header.stamp is the stamp of the source scan, not the publish time.
#   - header.frame_id is the frame the tracks are expressed in.

std_msgs/Header header

# Tracks of this scan. At most 64.
ObstacleTrack[] tracks
