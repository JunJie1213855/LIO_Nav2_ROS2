# rf2o_laser_odometry

Estimation of 2D odometry based on planar laser scans. rf2o is a fast and precise method to estimate the planar motion of a lidar from consecutive range scans. Useful for mobile robots with inaccurate wheel odometry.

For every scanned point we formulate the range flow constraint equation in terms of the sensor velocity, and minimize a robust function of the resulting geometric constraints to obtain the motion estimate. Conversely to traditional approaches, this method does not search for correspondences but performs dense scan alignment based on the scan gradients, in the fashion of dense 3D visual odometry.

The very low computational cost (0.9 milliseconds on a single CPU core) together whit its high precision, makes RF2O a suitable method for those robotic applications that require planar odometry.

For a full description of the algorithm, please refer to: **Planar Odometry from a Radial Laser Scanner. A Range Flow-based Approach. ICRA 2016** Available at: http://mapir.uma.es/papersrepo/2016/2016_Jaimez_ICRA_RF2O.pdf

## ROS 2 Humble (Ubuntu 22.04)

```bash
source /opt/ros/humble/setup.bash
cd /home/ros/rosws/2d_lio_ws
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
PYTHONNOUSERSITE=1 colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp  # Tested on this WSL host
ros2 launch rf2o_laser_odometry rf2o_laser_odometry.launch.py
```

The launch exposes `laser_scan_topic` (`/scan`), `odom_topic` (`/odom_rf2o`), `base_frame_id` (`base_link`), `odom_frame_id` (`odom`), `publish_tf` (`true`), `init_pose_from_topic` (empty), `freq` (`20.0`) and `use_sim_time` (`false`). Provide a fixed base-to-laser TF before processing scans.

```bash
ros2 launch rf2o_laser_odometry rf2o_laser_odometry.launch.py \
  laser_scan_topic:=/laser_scan publish_tf:=false use_sim_time:=true
```

When running alongside SRF, publish the shared odom-to-base TF from only one estimator, or select separate odometry frames. This package is planar laser odometry; IMU fusion is not implemented.

Scans are processed directly in the subscription callback, so odometry and TF are published without a polling period. The legacy `freq` parameter is accepted for launch compatibility but does not throttle scan processing.
