geometry_msgs/Point position
float64 yaw
# Exploration's A* route ending at `position`. Non-empty only when that search succeeded, so it always belongs to this exact viewpoint; empty means plan your own.
geometry_msgs/Point[] path
