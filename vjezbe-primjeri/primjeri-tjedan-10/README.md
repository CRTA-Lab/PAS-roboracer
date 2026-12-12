# Week 10: waypoints and pure pursuit

| Folder | What it is |
|---|---|
| [`waypoint_generator/`](waypoint_generator) | records the car's path (x, y) from odometry into a CSV |
| [`pure_pursuit/`](pure_pursuit) | follows a raceline from a CSV; `waypoint_visualizer` draws the raceline |

```
1. record      /ego_racecar/odom --> waypoint_generator --> waypoints.csv (x, y)
2. (optional)  add a speed column --> raceline.csv (x, y, v)
3. follow      raceline.csv + odom --> pure_pursuit --> /drive
```

## Raceline CSV

One point per line, no header:

```
x, y          # path only: drawn in one colour, speed chosen from the steering angle
x, y, v       # with a speed profile [m/s]: drawn blue (slow) .. red (fast), the car drives v
```

The racelines in `pure_pursuit/racelines/` are installed with the package. `waypoints_path` in the config files and
`raceline:=` on the command line take either a file name from that folder (`crta_track1_path.csv`, `.csv` optional)
or an absolute path. A new file in `racelines/` needs a rebuild (`colcon build`) to be found by name.
`levine_centerline` matches the default sim map (`maps/levine`).

## 1. Record waypoints

With the sim running, drive the car around the track (keyboard teleop or your own controller) and run:

```bash
ros2 run waypoint_generator waypoint_generator
```

By default, points are appended to `/sim_ws/src/student/waypoints_odom.csv` in the container, which is
`student/waypoints_odom.csv` on your machine. To record into a file with a different name, set `save_path`:

```bash
ros2 run waypoint_generator waypoint_generator --ros-args -p save_path:=/sim_ws/src/student/my_line.csv
```

Keep the file inside `/sim_ws/src/student/`: that folder is on your machine, anything else in the container is lost
when the container is recreated.

## 2. Pure pursuit + visualizer

```bash
ros2 launch pure_pursuit sim_pure_pursuit_launch.py                                                  # raceline from config/sim_config.yaml
ros2 launch pure_pursuit sim_pure_pursuit_launch.py raceline:=e7_floor5                              # racelines/e7_floor5.csv
ros2 launch pure_pursuit sim_pure_pursuit_launch.py raceline:=/sim_ws/src/student/my_raceline.csv    # intented to be used without rebuilding
ros2 launch pure_pursuit sim_pure_pursuit_launch.py pure_pursuit:=false                              # only draw the raceline
```

The raceline is published on `/waypoints` (frame `map`). In Foxglove, enable `/waypoints` in the 3D panel; in RViz
add a MarkerArray display on `/waypoints`. Also useful: `/lookahead_waypoint` (red) and `/current_waypoint` (blue).

To reset the car, use **2D Pose Estimate** in RViz (or publish `/initialpose`).

## 3. Tuning without rebuilding

All pure pursuit parameters (raceline, lookahead, `K_p`, speed, ...) are in `vjezbe-primjeri/config/sim_config.yaml` in this repo. 
That folder is mounted at `/sim_ws/config` in the container, so edit the file on your machine and
 relaunch `sim_pure_pursuit_launch.py`: no rebuild needed.

While it runs, parameters can also be changed live:

```bash
ros2 param set pure_pursuit K_p 0.3
ros2 param set pure_pursuit velocity_percentage 0.7
ros2 param set pure_pursuit min_lookahead 0.5
ros2 param set pure_pursuit max_lookahead 2.0
```

Lookahead: `min(max(min_lookahead, max_lookahead * v / lookahead_ratio), max_lookahead)`.

