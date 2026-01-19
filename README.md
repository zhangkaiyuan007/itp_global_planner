# itp_global_planner ROS 2 Package
The itp_global_planner package implements a graph-based global planner for 2026 helios sentry navigation system. The underlying method utilized an interactive topological graph to generate smooth global paths, optimizing for shortest distance via Dijkstra's algorithm
while supporting dynamic graph editing and persistence through rviz interactive markers.

The planner is write in ros2 humble
