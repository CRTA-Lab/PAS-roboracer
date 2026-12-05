# rf2o_laser_odometry

Estimation of 2D odometry based on planar laser scans. rf2o is a fast and precise method to estimate the planar motion of a lidar from consecutive range scans. Useful for mobile robots with inaccurate wheel odometry.

For every scanned point we formulate the range flow constraint equation in terms of the sensor velocity, and minimize a robust function of the resulting geometric constraints to obtain the motion estimate. Conversely to traditional approaches, this method does not search for correspondences but performs dense scan alignment based on the scan gradients, in the fashion of dense 3D visual odometry.

The very low computational cost (0.9 milliseconds on a single CPU core) together whit its high precision, makes RF2O a suitable method for those robotic applications that require planar odometry.

For a full description of the algorithm, please refer to: **Planar Odometry from a Radial Laser Scanner. A Range Flow-based Approach. ICRA 2016** Available at: http://mapir.uma.es/papersrepo/2016/2016_Jaimez_ICRA_RF2O.pdf

## Launch

Real car:

```bash
ros2 launch rf2o_laser_odometry rf2o_laser_odometry.launch.py
```

Simulator:

```bash
ros2 launch rf2o_laser_odometry rf2o_laser_odometry.launch.py \
  config:=/sim_ws/src/rf2o_laser_odometry/config/rf2o_sim.yaml
```

It reads `/scan` and publishes the odometry on `/odom_rf2o` at 20 Hz.
The parameters are in [`config/`](config):

| Parameter | [`rf2o.yaml`](config/rf2o.yaml) (car) | [`rf2o_sim.yaml`](config/rf2o_sim.yaml) | Meaning |
|---|---|---|---|
| `laser_scan_topic` | `/scan` | `/scan` | input scan |
| `odom_topic` | `/odom_rf2o` | `/odom_rf2o` | output odometry |
| `publish_tf` | `true` | `false` | publish TF `odom_frame_id -> base_frame_id` |
| `base_frame_id` | `base_link` | `ego_racecar/base_link` | the car's frame |
| `odom_frame_id` | `odom` | `odom` | odometry frame |
| `init_pose_from_topic` | `''` | `''` | `''` = start at (0, 0, 0) |
| `freq` | 20.0 | 20.0 | update rate in Hz |

The simulator publishes the car's TF itself, so `rf2o_sim.yaml` turns
`publish_tf` off. Otherwise two nodes would publish the same transform.
Turn it off on the car too if something else (e.g. the VESC driver)
already publishes `odom -> base_link`.

The yaml files also work without the launch file:

```bash
ros2 run rf2o_laser_odometry rf2o_laser_odometry_node --ros-args \
  --params-file /sim_ws/src/rf2o_laser_odometry/config/rf2o_sim.yaml
```

To use it as the odometry for the particle filter, set
`odometry_topic: '/odom_rf2o'` in `particle_filter/config/localize_sim.yaml`
(or `localize.yaml` on the car).
