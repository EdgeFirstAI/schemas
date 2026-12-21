# SPDX-License-Identifier: Apache-2.0
# Copyright © 2026 Au-Zone Technologies. All Rights Reserved.

# Passage Message Interface - edgefirst_msgs/msg/Passage
#
# EXPERIMENTAL: draft schema for testing the navigation prototype. Fields,
# constants and the CDR layout are likely to change, including breaking
# changes, until the schema is finalized.
#
# A way through that can be open or closed: a door, a gate, a lift door or a
# barrier. start and end are on the floor, in the frame of the header of the
# PassageArray that carries the passage.
#
# Rules:
#   - Unknown scalars: NaN. Unknown enums: the *_UNKNOWN value (0).
#   - Unknown label: "".

# Identity of the passage, chosen by its publisher. Not reused until the
# publisher resets.
uint32 id

# How the passage closes.
uint8 KIND_UNKNOWN        = 0
uint8 KIND_OPENING        = 1  # Nothing closes it
uint8 KIND_SWING          = 2  # One leaf hinged at start
uint8 KIND_DOUBLE_SWING   = 3  # Leaves hinged at start and at end
uint8 KIND_SLIDING        = 4  # One panel slides from end towards start
uint8 KIND_DOUBLE_SLIDING = 5  # Panels slide apart from the middle
uint8 KIND_RISING         = 6  # Rises clear of the floor: a shutter, an overhead door or a barrier arm
uint8 KIND_REVOLVING      = 7
uint8 kind

# State of the passage.
uint8 STATE_UNKNOWN     = 0
uint8 STATE_CLOSED      = 1
uint8 STATE_OPENING     = 2
uint8 STATE_OPEN        = 3
uint8 STATE_CLOSING     = 4
uint8 STATE_PARTLY_OPEN = 5  # At rest, neither closed nor fully open
uint8 state

# What the passage is known from, as a bitmask of SOURCE_* values.
uint8 SOURCE_LIDAR      = 1
uint8 SOURCE_CAMERA     = 2
uint8 SOURCE_RADAR      = 4
uint8 SOURCE_MARKER     = 8    # A fiducial marker
uint8 SOURCE_RADIO      = 16   # A radio tag
uint8 SOURCE_OPERATOR   = 32   # Given by a person
uint8 SOURCE_MAP        = 64   # A map of the site
uint8 SOURCE_CONTROLLER = 128  # The passage's own controller
uint8 sources

# What opens the passage.
uint8 OPENS_UNKNOWN     = 0
uint8 OPENS_ON_APPROACH = 1  # By itself when something nears it
uint8 OPENS_ON_REQUEST  = 2  # When a service asks its controller
uint8 OPENS_BY_PUSH     = 3  # The robot pushes it open
uint8 OPENS_BY_PERSON   = 4  # A person opens it
uint8 OPENS_NEVER       = 5  # Not to be used
uint8 opens

# Label of the passage's class, such as "door", "gate" or "lift".
string label

# Confidence from 0 to 1 that there is a passage here.
float32 confidence

# Ends of the opening.
geometry_msgs/Point start
geometry_msgs/Point end

# Width in metres open now.
float32 clear_width

# Angle in radians a leaf turns about its hinge from closed to fully open,
# positive when the leaf at start opens to the left of the line from start to
# end. 0 = no leaf swings.
float32 swing

# Angle in radians a leaf is turned from closed now, signed as swing.
float32 angle

# Seconds since the passage was last observed.
float32 unseen

# Seconds since state last changed.
float32 since_change
