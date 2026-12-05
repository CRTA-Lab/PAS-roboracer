# Week 9: mapping and localization

IMPORTANT: Localization is NOT needed in the simulator, since the car is already localized. But, u can still run the algorithms to compare with.

```bash
ros2 launch particle_filter localize_launch.py sim:=true
```

```bash
ros2 launch rf2o_laser_odometry rf2o_laser_odometry.launch.py \
  config:=/sim_ws/src/rf2o_laser_odometry/config/rf2o_sim.yaml
```

The car builds a map, then finds itself on that map, then fuses that position
with odometry into a single smooth estimate.

```
1. mapping        /scan + /odom --> slam_toolbox --> map (.yaml + .pgm)
2. odometry       /scan --> rf2o_laser_odometry --> /odom_rf2o
3. localization   map + /scan + odom --> particle_filter --> /pf/pose/odom
4. fusion         /odom_rf2o + /pf/pose/odom --> robot_localization (EKF) --> /odometry/filtered
```

| Folder | What it is |
|---|---|
| [`particle_filter/`](particle_filter) | MCL localization on a known map, plus the maps |
| [`rf2o_laser_odometry/`](rf2o_laser_odometry) | odometry from consecutive laser scans |

Workflow on the real car:

## 1. Mapping: slam_toolbox

```bash
ros2 launch slam_toolbox online_async_launch.py
```

Drive the car slowly around the whole track and watch `/map` grow in RViz.
When the map is complete, save it into the particle filter's maps folder:

```bash
ros2 run nav2_map_server map_saver_cli -f <path to>/particle_filter/maps/my_map
```

This writes `my_map.yaml` and `my_map.pgm`. Rebuild `particle_filter` so the
new map is installed.

## 2. Global odometry: particle filter

```bash
ros2 launch particle_filter localize_launch.py map:=my_map
```

Set the starting pose with **2D Pose Estimate** in RViz. See
[its README](particle_filter/README.md) for maps, topics and parameters.

## 3. Local odometry (optional): rf2o

```bash
ros2 launch rf2o_laser_odometry rf2o_laser_odometry.launch.py
```

Publishes `/odom_rf2o`. See [its README](rf2o_laser_odometry/README.md).

## 4. Fusion (optional): robot_localization

An EKF combines the fast, smooth, but drifting odometry with the slower,
drift-free particle filter pose. A minimal parameter file, `ekf.yaml`:

```yaml
ekf_filter_node:
  ros__parameters:
    frequency: 30.0
    two_d_mode: true
    map_frame: map
    odom_frame: odom
    base_link_frame: base_link
    world_frame: map            # fuse a global pose -> publish map -> odom

    # rf2o: forward speed and yaw rate
    odom0: /odom_rf2o
    odom0_config: [false, false, false,  false, false, false,
                   true,  false, false,  false, false, true,
                   false, false, false]

    # particle filter: x, y, yaw
    odom1: /pf/pose/odom
    odom1_config: [true,  true,  false,  false, false, true,
                   false, false, false,  false, false, false,
                   false, false, false]
```

```bash
ros2 run robot_localization ekf_node --ros-args -r __node:=ekf_filter_node \
  --params-file ekf.yaml -p use_sim_time:=true
```

The fused pose is on `/odometry/filtered`.

Only one node may publish each TF. With the EKF running:

- the EKF publishes `map -> odom`, so start the particle filter with
  `tf_mode: 'none'` in `localize.yaml`
- rf2o (or the simulator) publishes `odom -> base_link`

Try `publish_rate:=2.0` on the particle filter: the EKF keeps the pose smooth
between the slow updates.

## Links

- slam_toolbox: https://github.com/SteveMacenski/slam_toolbox
- robot_localization: https://docs.ros.org/en/jazzy/p/robot_localization/
- particle filter source: https://github.com/CL2-UWaterloo/particle_filter
