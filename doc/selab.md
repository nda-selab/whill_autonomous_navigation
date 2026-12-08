# Selab scripts

```bash
ros2 launch whill_nav2_bringup autonomous_navigation.launch.py   localization_mode:=slam   prior_2d_map:=$HOME/data/selab/nav2_map_csf/map.yaml   prior_3d_map:=$HOME/data/selab/pointcloud_2016-02-12-01-30-04_replay_loop_closed.ply
```

```bash
ros2 run nav2_waypoint_tools waypoint_route_runner.py   --route "$HOME/data/selab/nav2_map_csf/waypoints.yaml"   --map-yaml "$HOME/data/selab/nav2_map_csf/map.yaml"   --nav2-params "$(ros2 pkg prefix --share whill_nav2_bringup)/config/nav2_params.yaml"   --execute   --enable-route-recovery   --localization-mode slam   --initial-speed-limit 0.25   --max-goal-time 600.0
```
