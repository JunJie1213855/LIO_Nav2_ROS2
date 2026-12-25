-- Cartographer 2D — MID360 single process (no FAST-LIO / no external odometry)
--
-- Sensor input is a COMPRESSED 2D POINT CLOUD, not LaserScan:
--   /cloud_2d  sensor_msgs/PointCloud2 (x,y,z=0,intensity, frame livox_frame)
--              produced by cartographer_bag_tools/pointcloud_to_cloud2d from /livox/lidar
--   num_point_clouds=1 subscribes Cartographer topic "points2" (launch remaps points2 -> /cloud_2d).
--   num_laser_scans=0 and num_multi_echo_laser_scans=0: /scan LaserScan is not an input.
--   /livox/imu is remapped to imu (use_imu_data=true).
--
-- With no external odometry, Cartographer publishes odom->base_footprint itself:
--   tracking_frame=base_footprint, published_frame=base_footprint, provide_odom_frame=true.
--
-- Based on the original cartographer_simple.lua; only the rangefinder input type changed.

include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "base_footprint",
  published_frame = "base_footprint",
  odom_frame = "odom",
  provide_odom_frame = true,
  publish_frame_projected_to_2d = false,
  use_odometry = false,
  use_nav_sat = false,
  use_landmarks = false,
  -- CHANGED: no LaserScan topics; one PointCloud2 topic "points2" -> /cloud_2d
  num_laser_scans = 0,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 1,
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

TRAJECTORY_BUILDER_2D.min_range = 0.45
TRAJECTORY_BUILDER_2D.max_range = 40.0
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 5.0
TRAJECTORY_BUILDER_2D.use_imu_data = true
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true
-- No odometry prior: wider search window (same as original simple config).
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.3
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(30.)
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.translation_delta_cost_weight = 0.1
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.rotation_delta_cost_weight = 0.1

POSE_GRAPH.optimize_every_n_nodes = 90
POSE_GRAPH.constraint_builder.min_score = 0.65
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.6

return options
