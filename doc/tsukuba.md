# Tsukuba scripts

## Execute Autonomous Navigation

```bash
ros2 launch whill_nav2_bringup autonomous_navigation.launch.py \
  localization_mode:=slam \
  prior_2d_map:=$HOME/data/tsukuba/map/map.yaml \
  prior_3d_map:=$HOME/data/tsukuba/pointcloud_ds_2016-02-12-01-54-42_replay_loop_closed.ply \
  enable_web_monitor:=false \
  web_monitor_route_yaml:="$HOME/data/selab/nav2_map_csf/waypoints.yaml" \
  web_monitor_enable_costmap:=false 
```

```bash
ros2 run nav2_waypoint_tools waypoint_route_runner.py \
  --route "$HOME/data/tsukuba/map/waypoints.yaml" \
  --map-yaml "$HOME/data/tsukuba/map/map.yaml" \
  --nav2-params "$(ros2 pkg prefix --share whill_nav2_bringup)/config/nav2_params.yaml" \
  --execute \
  --enable-route-recovery \
  --localization-mode slam \
  --initial-speed-limit 1.60 \
  --max-goal-time 600.0
```

## Edit waypoints

```bash
ros2 run nav2_map_server map_server \
  --ros-args -p yaml_filename:="$HOME/data/tsukuba/map/map.yaml" 
```

```bash
ros2 lifecycle set /map_server configure
ros2 lifecycle set /map_server activate
```

```bash
ros2 launch nav2_waypoint_tools waypoint_editor.launch.py \
  map_yaml:="$HOME/data/tsukuba/map/map.yaml" \
  waypoints_file:="$HOME/data/tsukuba/map/waypoints.yaml" \
  nav2_params_file:="$(ros2 pkg prefix --share whill_nav2_bringup)/config/nav2_params.yaml"
```

```bash
rviz2
```