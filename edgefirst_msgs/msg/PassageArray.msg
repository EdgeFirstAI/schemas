# SPDX-License-Identifier: Apache-2.0
# Copyright © 2026 Au-Zone Technologies. All Rights Reserved.

# Passage Array Message Interface - edgefirst_msgs/msg/PassageArray
#
# EXPERIMENTAL: draft schema for testing the navigation prototype. Fields,
# constants and the CDR layout are likely to change, including breaking
# changes, until the schema is finalized.
#
# Every passage one source knows. Published by any service.
#
# Rules:
#   - header.stamp is the time the states are for.
#   - header.frame_id is the frame the passages are expressed in.
#   - A passage absent from a later array of the same source is no longer
#     known to it.

std_msgs/Header header

# Name of the publisher. The id of a passage is unique within it.
string source

# Passages the source knows. At most 256.
Passage[] passages
