-- Cartographer 2D mapping configuration for the get_urdf Gazebo simulation.
--
-- Robot: get_urdf/model/diff_robot_2d_laser_odom.urdf
--   /scan_raw  sensor_msgs/LaserScan, frame laser, 720 beams, 10 Hz, 0.05-25 m
--   /imu       sensor_msgs/Imu, 200 Hz
--   /odom_sim  nav_msgs/Odometry from the Gazebo diff-drive plugin (ground-truth wheel odometry)
--
-- This is a pure-Cartographer pipeline: there is no RF2O or slam_toolbox.
-- The current simulation URDF sets publish_odom_tf=false, so Cartographer also owns
-- the odom frame: tracking_frame=published_frame=base_footprint and provide_odom_frame=true
-- make it publish map->odom and odom->base_footprint. The launch file remaps:
--   scan -> /scan_raw, imu -> /imu, odom -> /odom_sim
-- and runs nav2_planner_bringup/tf_to_odom.py to provide /odom (nav_msgs/Odometry) to Nav2.
--
-- Based on the workspace's working cartographer_2d.lua / cartographer_simple.lua settings,
-- adapted for this simulated single-line robot (LaserScan + IMU + wheel odometry prior).

include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "base_footprint",
  published_frame = "base_footprint",
  odom_frame = "odom",
  -- 当前仿真的 URDF 不发布 odom TF；由 Cartographer 自己发布 map->odom 和 odom->base_footprint。
  provide_odom_frame = true,
  publish_frame_projected_to_2d = false,
  use_pose_extrapolator = true,
  -- /odom_sim（Gazebo diff_drive 轮式里程计）作为运动先验；不是 Cartographer 自己发布的 /odom。
  use_odometry = false,
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,
  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 30e-3,
  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}

MAP_BUILDER.use_trajectory_builder_2d = true

-- Simulation laser: 720 beams, 10 Hz, range 0.05-25 m.
TRAJECTORY_BUILDER_2D.min_range = 0.1
TRAJECTORY_BUILDER_2D.max_range = 25.0
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 5.0
TRAJECTORY_BUILDER_2D.use_imu_data = true
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true
-- 有轮式里程计 + IMU 先验，搜索窗口沿用本仓库 cartographer_2d.lua 的保守值。
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.15
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(15.)
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.translation_delta_cost_weight = 0.1
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.rotation_delta_cost_weight = 0.1

POSE_GRAPH.optimize_every_n_nodes = 90
POSE_GRAPH.constraint_builder.min_score = 0.65
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.6

return options
