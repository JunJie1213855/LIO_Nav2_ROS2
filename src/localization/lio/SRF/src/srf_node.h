/*********************************************************************
*
* Software License Agreement (GPLv3 License)
*
*  Authors: Mariano Jaimez Tarifa and Javier Monroy
*           MAPIR group, University of Malaga, Spain
*           http://mapir.uma.es
*
*  Date: January 2016
*
* This pkgs offers a fast and reliable estimation of 2D odometry based on planar laser scans.
* SRF is a fast and precise method to estimate the planar motion of a lidar from consecutive range scans. 
* SRF presents a dense method for estimating planar motion with a laser scanner. Starting from a symmetric 
* representation of geometric consistency between scans, we derive a precise range flow constraint and 
* express the motion of the scan observations as a function of the rigid motion of the scanner. 
* In contrast to existing techniques, which align the incoming scan with either the previous one or the last 
* selected keyscan, we propose a combined and efficient formulation to jointly align all these three scans at 
* every iteration. This new formulation preserves the advantages of keyscan-based strategies but is more robust 
* against suboptimal selection of keyscans and the presence of moving objects.
*
*  More Info: http://mapir.isa.uma.es/work/SRF-Odometry
*********************************************************************/

#pragma once

#include <memory>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include "laser_odometry_refscans.h"

class CLaserOdometry2D : public rclcpp::Node
{
public:
  CLaserOdometry2D();

private:
  void laserCallback(sensor_msgs::msg::LaserScan::ConstSharedPtr scan);
  void initialPoseCallback(nav_msgs::msg::Odometry::ConstSharedPtr pose);
  bool initialize(const sensor_msgs::msg::LaserScan &scan);
  void publish(const sensor_msgs::msg::LaserScan &scan, double dt);

  SRF_RefS srf_;
  std::string base_frame_, odom_frame_, scan_frame_, mode_;
  double min_range_, max_range_, angle_min_{0.0}, angle_increment_{0.0};
  int decimation_, scan_counter_{0};
  bool publish_tf_, initialized_{false}, initial_pose_ready_{false};
  mrpt::poses::CPose2D initial_pose_, laser_on_robot_, robot_pose_;
  rclcpp::Time last_stamp_{0, 0, RCL_ROS_TIME};
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr initial_pose_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
};
