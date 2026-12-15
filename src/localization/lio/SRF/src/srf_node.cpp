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

#include "srf_node.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <stdexcept>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

CLaserOdometry2D::CLaserOdometry2D() : Node("srf_laser_odometry")
{
  const auto scan_topic = declare_parameter<std::string>("laser_scan_topic", "/scan");
  const auto odom_topic = declare_parameter<std::string>("odom_topic", "/odom_srf");
  const auto initial_topic = declare_parameter<std::string>("init_pose_from_topic", "");
  base_frame_ = declare_parameter<std::string>("base_frame_id", "base_link");
  odom_frame_ = declare_parameter<std::string>("odom_frame_id", "odom");
  publish_tf_ = declare_parameter<bool>("publish_tf", true);
  decimation_ = declare_parameter<int>("laser_decimation", 1);
  min_range_ = declare_parameter<double>("laser_min_range", -1.0);
  max_range_ = declare_parameter<double>("laser_max_range", -1.0);
  mode_ = declare_parameter<std::string>("operation_mode", "HYBRID");
  if (decimation_ < 1 || (mode_ != "CS" && mode_ != "KS" && mode_ != "HYBRID") ||
      !std::isfinite(min_range_) || !std::isfinite(max_range_) ||
      (min_range_ < 0.0 && min_range_ != -1.0) ||
      (max_range_ <= 0.0 && max_range_ != -1.0) ||
      (min_range_ >= 0.0 && max_range_ > 0.0 && min_range_ >= max_range_) ||
      base_frame_.empty() || odom_frame_.empty() ||
      base_frame_.front() == '/' || odom_frame_.front() == '/')
    throw std::invalid_argument("Invalid SRF parameters: check mode, decimation, ranges and TF frame IDs");

  initial_pose_ready_ = initial_topic.empty();
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic, 5);
  scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("~/srf_laser_truncated", rclcpp::SensorDataQoS());
  scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
    scan_topic, rclcpp::SensorDataQoS().keep_last(1),
    std::bind(&CLaserOdometry2D::laserCallback, this, std::placeholders::_1));
  if (!initial_topic.empty())
    initial_pose_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      initial_topic, rclcpp::QoS(1).best_effort(),
      std::bind(&CLaserOdometry2D::initialPoseCallback, this, std::placeholders::_1));
  RCLCPP_INFO(get_logger(), "SRF %s: %s -> %s", mode_.c_str(), scan_topic.c_str(), odom_topic.c_str());
}

void CLaserOdometry2D::initialPoseCallback(nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
  if (initial_pose_ready_) return;
  const auto &p = msg->pose.pose;
  const auto &q = p.orientation;
  const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
  if (!std::isfinite(p.position.x) || !std::isfinite(p.position.y) ||
      !std::isfinite(norm) || norm < 1e-12) {
    RCLCPP_WARN(get_logger(), "Ignoring invalid initial pose");
    return;
  }
  initial_pose_ = mrpt::poses::CPose2D(p.position.x, p.position.y, tf2::getYaw(q));
  initial_pose_ready_ = true;
}

bool CLaserOdometry2D::initialize(const sensor_msgs::msg::LaserScan &scan)
{
  geometry_msgs::msg::TransformStamped transform;
  try {
    transform = tf_buffer_->lookupTransform(base_frame_, scan.header.frame_id, tf2::TimePointZero);
  } catch (const tf2::TransformException &ex) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Waiting for laser TF: %s", ex.what());
    return false;
  }
  // The core assumes a scan centered about zero. Account for its angular offset in the extrinsic.
  const double center = scan.angle_min + 0.5 * (scan.ranges.size()-1) * scan.angle_increment;
  laser_on_robot_ = mrpt::poses::CPose2D(
    transform.transform.translation.x, transform.transform.translation.y,
    tf2::getYaw(transform.transform.rotation) + center);
  const unsigned int method = mode_ == "CS" ? 0 : (mode_ == "KS" ? 1 : 2);
  srf_.initialize(scan.ranges.size(), (scan.ranges.size()-1) * scan.angle_increment, method);
  robot_pose_ = initial_pose_;
  srf_.laser_pose = robot_pose_ + laser_on_robot_;
  srf_.laser_oldpose = srf_.laser_pose;
  scan_frame_ = scan.header.frame_id;
  angle_min_ = scan.angle_min;
  angle_increment_ = scan.angle_increment;
  for (size_t i = 0; i < scan.ranges.size(); ++i) srf_.range_wf(i) = scan.ranges[i];
  srf_.createScanPyramid();
  last_stamp_ = rclcpp::Time(scan.header.stamp);
  scan_counter_ = 0;
  initialized_ = true;
  RCLCPP_INFO(get_logger(), "SRF initialized with %zu laser beams", scan.ranges.size());
  return true;
}

void CLaserOdometry2D::laserCallback(sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
{
  if (!initial_pose_ready_) return;
  if (msg->ranges.size() < 32 || msg->header.frame_id.empty() ||
      !std::isfinite(msg->angle_min) || !std::isfinite(msg->angle_increment) ||
      msg->angle_increment <= 0.0f || !std::isfinite(msg->range_min) ||
      !std::isfinite(msg->range_max) || msg->range_min < 0 || msg->range_max <= msg->range_min) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Ignoring invalid LaserScan geometry");
    return;
  }
  if (initialized_ && (msg->ranges.size() != srf_.width || msg->header.frame_id != scan_frame_ ||
      std::abs(msg->angle_min-angle_min_) > 1e-6 ||
      std::abs(msg->angle_increment-angle_increment_) > 1e-6)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "LaserScan geometry changed; scan ignored");
    return;
  }
  const auto stamp = rclcpp::Time(msg->header.stamp);
  if (initialized_ && stamp <= last_stamp_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Ignoring non-increasing scan timestamp");
    return;
  }
  auto scan = *msg;
  const double minimum = std::max<double>(scan.range_min, min_range_ < 0 ? scan.range_min : min_range_);
  const double maximum = std::min<double>(scan.range_max, max_range_ < 0 ? scan.range_max : max_range_);
  size_t valid = 0;
  for (auto &range : scan.ranges) {
    if (!std::isfinite(range) || range <= 0 || range < minimum || range > maximum) range = 0.0f;
    else ++valid;
  }
  if (valid < 20) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Too few valid laser ranges");
    return;
  }
  if (!initialized_) {
    initialize(scan);
    return;
  }
  if (++scan_counter_ % decimation_ != 0) return;
  for (size_t i = 0; i < scan.ranges.size(); ++i) srf_.range_wf(i) = scan.ranges[i];
  scan_pub_->publish(scan);
  srf_.odometryCalculation();
  publish(scan, (stamp-last_stamp_).seconds());
  last_stamp_ = stamp;
}

void CLaserOdometry2D::publish(const sensor_msgs::msg::LaserScan &scan, double dt)
{
  const auto previous = robot_pose_;
  robot_pose_ = srf_.laser_pose + (-laser_on_robot_);
  nav_msgs::msg::Odometry odom;
  odom.header.stamp = scan.header.stamp;
  odom.header.frame_id = odom_frame_;
  odom.child_frame_id = base_frame_;
  odom.pose.pose.position.x = robot_pose_.x();
  odom.pose.pose.position.y = robot_pose_.y();
  tf2::Quaternion q;
  q.setRPY(0, 0, robot_pose_.phi());
  odom.pose.pose.orientation = tf2::toMsg(q);
  const double dx = robot_pose_.x()-previous.x(), dy = robot_pose_.y()-previous.y();
  odom.twist.twist.linear.x = (std::cos(previous.phi())*dx + std::sin(previous.phi())*dy)/dt;
  odom.twist.twist.linear.y = (-std::sin(previous.phi())*dx + std::cos(previous.phi())*dy)/dt;
  const double angle = robot_pose_.phi()-previous.phi();
  odom.twist.twist.angular.z = std::atan2(std::sin(angle), std::cos(angle))/dt;
  odom_pub_->publish(odom);
  if (publish_tf_) {
    geometry_msgs::msg::TransformStamped transform;
    transform.header = odom.header;
    transform.child_frame_id = base_frame_;
    transform.transform.translation.x = robot_pose_.x();
    transform.transform.translation.y = robot_pose_.y();
    transform.transform.rotation = odom.pose.pose.orientation;
    tf_broadcaster_->sendTransform(transform);
  }
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<CLaserOdometry2D>());
  } catch (const std::exception &ex) {
    RCLCPP_ERROR(rclcpp::get_logger("srf_laser_odometry"), "%s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
