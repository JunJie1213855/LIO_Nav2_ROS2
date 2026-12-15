# srf_laser_odometry
**Robust Planar Odometry Based on Symmetric Range Flow and Multi-Scan Alignment**

This pkgs offers a fast and reliable estimation of 2D odometry based on planar laser scans.

SRF is the continuation of [RF2O](https://github.com/MAPIRlab/rf2o_laser_odometry), a fast and precise method to estimate the planar motion of a lidar from consecutive range scans. SRF presents a dense method for estimating planar motion with a laser scanner. Starting from a symmetric representation of geometric consistency between scans, we derive a precise range flow constraint and express the motion of the scan observations as a function of the rigid motion of the scanner. In contrast to existing techniques, which align the incoming scan with either the previous one or the last selected keyscan, we propose a combined and efficient formulation to jointly align all these three scans at every iteration. This new formulation preserves the advantages of keyscan-based strategies but is more robust against suboptimal selection of keyscans and the presence of moving objects.

An extensive evaluation of this method is presented with simulated and real data in both static and dynamic environments [Journal Article](http://mapir.isa.uma.es/work/SRF-Odometry). Results show that our approach is one order of magnitude faster and significantly more accurate than existing methods in all the conducted experiments. With a runtime of about one~millisecond, it is suitable for those robotic applications that require planar odometry with low computational cost.

For a full description of the algorithm, please refer to: 
- M. Jaimez, J. Monroy, M. Lopez-Antequera, J. Gonzalez-Jimenez,
**Robust Planar Odometry based on Symmetric Range Flow and Multi-Scan Alignment**. *IEEE Transactions on Robotics, pp. 1623--1635, 2018* [SRF paper](http://mapir.isa.uma.es/work/SRF-Odometry)


# ROS 2 Humble

This checkout is a local ROS 2 port for Ubuntu 22.04. The SRF core supports MRPT 2.x and Eigen 3.4; the node uses `rclcpp` and `tf2`. Neither ROS 1 nor `mrpt_bridge` is required. This package estimates planar laser odometry and does not fuse IMU data.

## Build

```bash
source /opt/ros/humble/setup.bash
cd /home/ros/rosws/2d_lio_ws
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
PYTHONNOUSERSITE=1 colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp  # Tested on this WSL host
```

The system dependencies are Eigen 3 and MRPT 2 (`libeigen3-dev`, `libmrpt-dev`).

## Run

Supply `sensor_msgs/msg/LaserScan` and a fixed TF from `base_link` to the scan's `header.frame_id`. TF frame names must not start with `/`.

```bash
ros2 launch srf_laser_odometry srf_laser_odometry.launch.py
# Change topics, frames or alignment mode:
ros2 launch srf_laser_odometry srf_laser_odometry.launch.py \
  laser_scan_topic:=/laser_scan operation_mode:=HYBRID publish_tf:=false
```

| Parameter | Default | Meaning |
| --- | --- | --- |
| `laser_scan_topic` | `/scan` | LaserScan input; sensor-data QoS, best effort |
| `odom_topic` | `/odom_srf` | Odometry output |
| `base_frame_id` | `base_link` | Robot base frame |
| `odom_frame_id` | `odom` | Odometry reference frame |
| `publish_tf` | `true` | Publish odom to base TF |
| `init_pose_from_topic` | empty | Optional initial Odometry pose; wait for this topic when set |
| `operation_mode` | `HYBRID` | `CS`: consecutive, `KS`: keyscan, `HYBRID`: three scans |
| `laser_decimation` | `1` | Process every Nth scan after initialization |
| `laser_min_range` | `-1.0` | Extra lower range bound; -1 uses scan metadata |
| `laser_max_range` | `-1.0` | Extra upper range bound; -1 uses scan metadata |
| `use_sim_time` | `false` | Use ROS clock for simulation/bag replay |

Truncated scans are published on `~/srf_laser_truncated`. NaN, infinity and out-of-range measurements are discarded. The node waits for the laser extrinsic TF before initializing. It rejects non-increasing timestamps and scan geometry changes. The planar core expects at least 32 beams with a positive angle increment; the wrapper corrects the scan angular center relative to the sensor frame.

When comparing SRF with RF2O, enable `publish_tf` on only one estimator, or use separate odometry frames. Both can read the same `/scan` topic.

## ROS 2 bag replay

The bag must contain laser scans and the laser extrinsic TF (`/tf_static` or `/tf`).

```bash
ros2 launch srf_laser_odometry test_odometry_simulation.launch.py \
  bag_path:=/absolute/path/to/ros2_bag laser_scan_topic:=/scan
```

This launch plays the bag with `--clock` and starts SRF with `use_sim_time=true`. Set `publish_tf:=false` if the bag already contains the same odom-to-base TF. It does not start Stage or a navigation stack. The original ROS 1 Stage/move_base/RViz examples are preserved under `legacy/ros1/launch/` for reference and are excluded from installation.

## Text export

```bash
ros2 run srf_laser_odometry srf_to_txt_node --ros-args \
  -p output_file:=/tmp/poses_srf.txt -p scan_frequency:=10.0 -p laser_decimation:=1
```

This comparison tool preserves the original six-stream output: ground truth, SRF CS, SRF KS, SRF HYBRID, CSM and PSM. It writes one row after receiving a fresh message from every stream; it uses the latest poses, without timestamp synchronization. All six topic names are parameters (`gt_odom_topic`, `srf_cs_odom_topic`, `srf_ks_odom_topic`, `srf_hybrid_odom_topic`, `csm_odom_topic`, `psm_odom_topic`). CSM and PSM estimators are external and are not included here. The first column is the configured scan frequency divided by decimation, not a measured rate.

## Integration tests

The tests exercise all three SRF modes and RF2O with stationary/moving synthetic scans, nonzero laser extrinsics, simulated time, missing TF recovery, and the six-stream text exporter.

```bash
source /opt/ros/humble/setup.bash
cd /home/ros/rosws/2d_lio_ws
# Isolate system pytest from incompatible plugins in the user site-packages.
PYTHONNOUSERSITE=1 colcon build --symlink-install --cmake-force-configure
source install/setup.bash
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp PYTHONNOUSERSITE=1 \
  colcon test --packages-select srf_laser_odometry --event-handlers console_direct+
colcon test-result --verbose
```

On the tested WSL host, the default Fast DDS discovers nodes but does not deliver cross-process data. The runtime checks use the installed Cyclone DDS implementation. In each terminal running a publisher, estimator or viewer on this host, use `export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` before starting ROS processes. No system-wide ROS or network settings are changed by this package.
