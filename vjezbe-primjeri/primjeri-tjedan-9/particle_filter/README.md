# Particle filter localization

Monte Carlo Localization (MCL) for the car. It answers the question
"where am I on a known map?" using the lidar scan and the wheel odometry.

The implementation comes from the University of Waterloo F1TENTH / Roboracer team:
**https://github.com/CL2-UWaterloo/particle_filter**.
That code is a ROS 2 port of the MIT RACECAR particle filter by Corey Walsh
(ROS 2 port by Hongrui Zheng). It uses
[RangeLibc](https://github.com/f1tenth/range_libc) for fast 2D ray casting.
The changes made for this course are listed [below](#changes-from-the-waterloo-version).

## The idea

The filter keeps a few thousand guesses ("particles") of the car's pose
`(x, y, theta)`. Every laser scan it does three things:

1. **Motion model**: move every particle by the odometry change since the
   last scan, plus some random noise.
2. **Sensor model**: for every particle, ray cast the map to get the scan
   the car *would* see from there. Compare it with the real scan. The better
   the match, the bigger the particle's weight.
3. **Resample**: draw a new set of particles, with heavy particles picked
   more often.

The published pose is the weighted mean of the particles.

```
/odom ---> motion model --+
                          +--> weights --> resample --> mean pose --> TF map -> odom, /pf/pose/odom
/scan ---> sensor model --+
            (ray casting in the map)
```

## Run

Real car:

```bash
ros2 launch particle_filter localize_launch.py
```

Simulator (start the simulator first):

```bash
ros2 launch particle_filter localize_launch.py sim:=true
```

With `sim:=true` the launch file uses
[`config/localize_sim.yaml`](config/localize_sim.yaml) and starts no map
server. The simulator already runs one with its own map, and a second one
would clash with it, so `map:=` is ignored.

Rebuild after you add or change a map, because maps are copied into the
install folder at build time.

Then in RViz:

1. Set the fixed frame to `map`.
2. Add `/map` (Map), `/pf/viz/particles` (PoseArray) and
   `/pf/viz/inferred_pose` (Pose).
3. Click **2D Pose Estimate** and drag where the car is and which way it
   faces. The particles spread around that pose.
4. Drive the car. The particles should shrink into a tight cloud that follows it.

To spread the particles over the whole free map instead (global
localization), use the **Publish Point** tool and click anywhere on the map.

## Maps

Maps are in the [`maps/`](maps) folder of this package. Each map is a `.yaml`
file with an image (`.pgm` or `.png`) next to it.

| Map | |
|---|---|
| `Hockenheim_map` | race track (default) |
| `Silverstone_map` | race track |
| `cps_2023`, `cps_2023_old` | |
| `e7_floor3_merged` | |
| `e7_floor5`, `e7_floor5_bigger`, `e7_floor5_biggest` | |

```bash
ros2 launch particle_filter localize_launch.py map:=Silverstone_map       # a map from maps/
ros2 launch particle_filter localize_launch.py map:=/abs/path/to/map.yaml # any map file
ros2 launch particle_filter localize_launch.py maps_dir:=/my/maps map:=lab1
```

The default map is set in [`config/localize.yaml`](config/localize.yaml)
(`map_server: map`). In the simulator the map always comes from the
simulator (`sim:=true`).

## Launch arguments

| Argument | Default | Meaning |
|---|---|---|
| `sim` | `false` | `true` = next to the simulator: its map, `localize_sim.yaml` |
| `map` | from the config | map name in `maps_dir`, or a path to a `.yaml` (not used with `sim:=true`) |
| `maps_dir` | `maps/` of this package | folder with the maps |
| `localize_config` | `localize.yaml` (`sim:=true`: `localize_sim.yaml`) | parameter file |
| `publish_rate` | from the config (10 Hz) | pose output rate in Hz, `0` = after every scan |
| `use_sim_time` | `false` | use `/clock`, e.g. when playing a rosbag with `--clock` |

## Topics

| Topic | Type | Direction |
|---|---|---|
| `/scan` | LaserScan | in |
| `/odom` | Odometry | in |
| `/initialpose` | PoseWithCovarianceStamped | in, RViz "2D Pose Estimate" |
| `/clicked_point` | PointStamped | in, RViz "Publish Point" (global init) |
| `/pf/pose/odom` | Odometry | out, the estimated pose |
| `/pf/viz/inferred_pose` | PoseStamped | out, for RViz |
| `/pf/viz/particles` | PoseArray | out, for RViz |
| `/pf/viz/fake_scan` | LaserScan | out, the scan ray cast from the estimated pose |
| TF `map -> odom` | | out (see `tf_mode`) |

## Parameters

All in [`config/localize.yaml`](config/localize.yaml). The ones you will
most likely change:

| Parameter | Default | Meaning |
|---|---|---|
| `scan_topic`, `odometry_topic` | `/scan`, `/odom` | input topics |
| `max_particles` | 4000 | number of particles |
| `angle_step` | 18 | use every n-th lidar beam |
| `range_method` | `rmgpu` | RangeLibc ray casting method, see below |
| `publish_rate` | 10.0 | pose output rate in Hz, `0` = after every scan |
| `tf_mode` | `map_to_odom` | `map_to_odom`, `map_to_laser` or `none` |
| `motion_dispersion_x/y/theta` | 0.05 / 0.025 / 0.25 | motion model noise |
| `z_hit`, `z_short`, `z_max`, `z_rand`, `sigma_hit` | | sensor model mix |

`range_method`:

- `rmgpu`: ray marching on the GPU. The fastest, but needs RangeLibc built with CUDA.
- `cddt` / `pcddt`: the fastest on the CPU with a short startup. Use this without a GPU.
- `glt`: fast on the CPU, but slow to start.
- `rm`, `bl`: ray marching and Bresenham's line, slower.

Keep `rangelib_variant: 2` with `rmgpu`; variant 3 does not work with it.

## Changes from the Waterloo version

- **`publish_rate`**: the filter still updates on every scan, but publishes
  the pose at a fixed rate. A low value (e.g. `publish_rate:=2.0`) turns
  the filter into a slow "global sensor".
- **`tf_mode`**: the original publishes `map -> laser`, which clashes with
  the `base_link -> laser` TF of the car. The default is now
  `map -> odom` (the ROS convention, as in AMCL), so the TF tree is
  `map -> odom -> base_link -> laser`. `transform_tolerance` future-dates
  this transform so lookups at "now" succeed.
- **Launch**: `map`, `maps_dir` and `publish_rate` launch arguments.
  Maps are loaded from this package's `maps/` folder.

## Reference

- Source: https://github.com/CL2-UWaterloo/particle_filter
- RangeLibc: https://github.com/f1tenth/range_libc
- C. Walsh, S. Karaman, *CDDT: Fast Approximate 2D Ray Casting for
  Accelerated Localization*, 2017. http://arxiv.org/abs/1705.01167
