-- Cartographer 2D — MID360 + FAST-LIO + sensor_scan_generation (full pipeline, with odom prior)
--
-- Sensor input is a COMPRESSED 2D POINT CLOUD, not LaserScan:
--   /cloud_2d  sensor_msgs/PointCloud2 (x,y,z=0,intensity, frame livox_frame)
--              produced by cartographer_bag_tools/pointcloud_to_cloud2d from /lidar_frame_pcd
--   num_point_clouds=1 subscribes Cartographer topic "points2" (launch remaps points2 -> /cloud_2d).
--   num_laser_scans=0 and num_multi_echo_laser_scans=0: the LaserScan /scan from the old
--   pointcloud_to_laserscan path is NOT an input here.
--
-- Other inputs:
--   /livox/imu  sensor_msgs/Imu  (remap imu)
--   /odom       nav_msgs/Odometry from sensor_scan_generation + TF odom->base_footprint
--               (use_odometry=true, provide_odom_frame=false, published_frame=odom)
--
-- Based on the original cartographer_mapping.lua; only the rangefinder input type changed
-- (LaserScan -> PointCloud2). Frames/odom usage and 2D trajectory/loop-closure settings
-- stay the same as the original MID360 mapping config.

include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "base_footprint",
  published_frame = "odom",
  odom_frame = "odom",
  -- fast-lio -> sensor_scan_generation publishes TF odom -> base_footprint
  provide_odom_frame = false,
  publish_frame_projected_to_2d = false,
  -- use sensor_scan_generation's /odom as the motion prior
  use_odometry = true,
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

-- 2D trajectory builder settings (MID360 + compressed cloud)
TRAJECTORY_BUILDER_2D.min_range = 0.45
TRAJECTORY_BUILDER_2D.max_range = 40.0
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 5.0
TRAJECTORY_BUILDER_2D.use_imu_data = true
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.15
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(20.)
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.translation_delta_cost_weight = 0.1
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.rotation_delta_cost_weight = 0.1
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(0.5)

-- Pose graph / loop closure (same as original)
POSE_GRAPH.optimize_every_n_nodes = 90
POSE_GRAPH.constraint_builder.min_score = 0.65
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.6
POSE_GRAPH.constraint_builder.sampling_ratio = 0.3
POSE_GRAPH.constraint_builder.max_constraint_distance = 15.0
POSE_GRAPH.global_sampling_ratio = 0.001
POSE_GRAPH.optimization_problem.huber_scale = 1e1
POSE_GRAPH.optimization_problem.local_slam_pose_translation_weight = 1e5
POSE_GRAPH.optimization_problem.local_slam_pose_rotation_weight = 1e5
POSE_GRAPH.optimization_problem.odometry_translation_weight = 1e5
POSE_GRAPH.optimization_problem.odometry_rotation_weight = 1e5

return options
