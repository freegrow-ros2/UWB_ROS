# Full tag data including position and anchor distances (lec format)
builtin_interfaces/Time stamp
string tag_id                          # Tag ID
float64 x                              # Tag X (meters)
float64 y                              # Tag Y (meters)
float64 z                              # Tag Z (meters)
int32 quality                          # Quality factor (0-100)
int32 anchor_count                     # Number of anchors used
q1_gateway_msgs/AnchorDistance[] anchors  # Distance to each anchor
