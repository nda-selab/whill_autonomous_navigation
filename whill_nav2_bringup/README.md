# WHILL Nav2 Bringup

## 既知環境下における自律移動

自律移動システムの起動
```bash
ros2 launch whill_nav2_bringup autonomous_navigation.launch.py \
  localization_mode:=slam \
  prior_2d_map:=/path/to/map.yaml \
  prior_3d_map:=/path/to/map.ply \
  enable_web_monitor:=true \
  web_monitor_route_yaml:="$HOME/data/selab/nav2_map_csf/waypoints.yaml" \
  web_monitor_enable_costmap:=true  
```
- EKFモードの場合は`localization_mode:=ekf`に変更
- 起動後，RVizの「2D Pose Estimate」からロボットの初期位置・姿勢を設定
- `map → odom`のTFが配信され，Nav2の自己位置が正常に取得できることを確認してから自律走行を開始


属性付き経路による走行
```bash
ros2 run nav2_waypoint_tools waypoint_route_runner.py \
  --route "/path/to/waypoints.yaml" \
  --map-yaml "/path/to/map.yaml" \
  --nav2-params "$(ros2 pkg prefix --share whill_nav2_bringup)/config/nav2_params.yaml" \
  --enable-route-recovery \
  --localization-mode slam \
  --initial-speed-limit 0.25 \
  --max-goal-time 600.0 \
  --execute
```
- EKFモードの場合は，`--localization-mode ekf`に変更して`--ekf-3d`を追加

---

## 未知環境下における自律移動

自律移動システムの起動
```bash
ros2 launch whill_nav2_bringup local_navigation.launch.py \
  localization_mode:=slam \
  use_rviz:=true
```

探索自律走行の実行
```bash
ros2 run nav2_waypoint_tools exploration_runner.py \
  --heading-deg 0.0 \
  --exploration-radius 15.0 \
  --initial-speed-limit 0.25 \
  --recovery-timeout 30.0 \
  --recovery-interval 1.0 \
  --recovery-progress 0.20 \
  --execute
```

---

## 安全状態の確認

```bash
ros2 topic echo /navigation/safety_status --once
```

## 安全停止後の走行再開

```bash
ros2 service call /navigation/resume std_srvs/srv/Trigger '{}'
```

## RVizの再表示

```bash
ros2 run rviz2 rviz2 -d ~/ros2_ws/src/whill_autonomous_navigation/whill_nav2_bringup/rviz/whill_navigation.rviz
```