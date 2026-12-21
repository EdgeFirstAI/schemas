# SPDX-License-Identifier: Apache-2.0
# Copyright © 2026 Au-Zone Technologies. All Rights Reserved.

# Surface Grid Message Interface - edgefirst_msgs/msg/SurfaceGrid
#
# EXPERIMENTAL: draft schema for testing the navigation prototype. Fields,
# constants and the CDR layout are likely to change, including breaking
# changes, until the schema is finalized.
#
# The class of floor surface in each cell of a costmap grid.
#
# Rules:
#   - header.stamp is the stamp of the source scan, not the publish time.
#   - header.frame_id is the frame the grid is expressed in.
#   - info describes the same cells as the costmap grid of the same stamp.
#   - labels and cost have the same length.

std_msgs/Header header

# Cells of the grid.
nav_msgs/MapMetaData info

# Labels of the surface classes. At most 255.
string[] labels

# Cost of crossing each class, indexed as labels.
uint8 COST_FREE       = 0    # As free floor
uint8 COST_IMPASSABLE = 100  # Not to be crossed
uint8[] cost

# Index into labels of each cell's class, row-major from the grid's origin.
uint8 CLASS_UNKNOWN = 255
uint8[] data
