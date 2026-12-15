// Export ground-truth and comparison odometry streams in the original SRF text format.
// Original authors: Mariano Jaimez and Javier Monroy. GPL-3.0-only.
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
#include <stdexcept>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

class OdometryTextWriter : public rclcpp::Node
{
public:
  OdometryTextWriter() : Node("srf_to_txt")
  {
    frequency_ = declare_parameter<double>("scan_frequency", 10.0);
    const int decimation = declare_parameter<int>("laser_decimation", 1);
    if (frequency_ <= 0 || !std::isfinite(frequency_) || decimation < 1)
      throw std::invalid_argument("scan_frequency and laser_decimation must be positive");
    frequency_ /= decimation;
    const auto filename = declare_parameter<std::string>("output_file", "poses_srf_to_txt.txt");
    file_.open(filename);
    if (!file_) throw std::runtime_error("Cannot open output_file: " + filename);
    file_ << "Freq(Hz) GT_pose(x y theta) SRF_CS_pose(x y theta) SRF_KS_pose(x y theta) "
          << "SRF_HYBRID_pose(x y theta) CSM_pose(x y theta) PSM_pose(x y theta)\n";
    const std::array<std::string, 6> names = {
      "gt_odom_topic", "srf_cs_odom_topic", "srf_ks_odom_topic",
      "srf_hybrid_odom_topic", "csm_odom_topic", "psm_odom_topic"};
    const std::array<std::string, 6> defaults = {
      "/robot_0/base_pose_ground_truth", "/odom_srf_cs", "/odom_srf_ks",
      "/odom_srf_hybrid", "/odom_csm", "/odom_psm"};
    for (size_t i = 0; i < subscriptions_.size(); ++i) {
      const auto topic = declare_parameter<std::string>(names[i], defaults[i]);
      subscriptions_[i] = create_subscription<nav_msgs::msg::Odometry>(
        topic, rclcpp::QoS(1).best_effort(),
        [this, i](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
          const auto &p = msg->pose.pose;
          const auto &q = p.orientation;
          const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
          if (!std::isfinite(p.position.x) || !std::isfinite(p.position.y) ||
              !std::isfinite(norm) || norm < 1e-12) return;
          poses_[i] = {p.position.x, p.position.y, tf2::getYaw(q)};
          ready_[i] = true;
          for (bool ready : ready_) if (!ready) return;
          file_ << std::fixed << std::setprecision(2) << frequency_;
          for (const auto &pose : poses_)
            for (double value : pose) file_ << ' ' << std::setprecision(8) << value;
          file_ << std::endl;
          ready_.fill(false);
        });
    }
    RCLCPP_INFO(get_logger(), "Writing %s; waiting for all six odometry streams", filename.c_str());
  }
private:
  double frequency_;
  std::ofstream file_;
  std::array<bool, 6> ready_{};
  std::array<std::array<double, 3>, 6> poses_{};
  std::array<rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr, 6> subscriptions_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try { rclcpp::spin(std::make_shared<OdometryTextWriter>()); }
  catch (const std::exception &ex) {
    RCLCPP_ERROR(rclcpp::get_logger("srf_to_txt"), "%s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
