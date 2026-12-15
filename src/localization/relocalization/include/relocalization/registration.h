#pragma once

#ifndef RELOCALIZATION_REGISTRATION_H
#define RELOCALIZATION_REGISTRATION_H

#include <memory>
#include <vector>

#include <Eigen/Eigen>
#include <kiss_matcher/KISSMatcher.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <small_gicp/pcl/pcl_point.hpp>
#include <small_gicp/pcl/pcl_point_traits.hpp>
#include <small_gicp/pcl/pcl_registration.hpp>

#include "rclcpp/rclcpp.hpp"
#include "relocalization/point_cloud_utils.h"

namespace kiss_matcher {
struct GICPConfig {
  int num_threads_               = 4;
  int correspondence_randomness_ = 20;
  int max_num_iter_              = 20;

  double max_corr_dist_              = 1.0;
  double scale_factor_for_corr_dist_ = 5.0;
  double overlap_threshold_          = 90.0;
  std::string algorithm_ = "VGICP";
  int min_inliers_ = 0;
  double max_mean_error_ = -1.0;
  double translation_epsilon_ = 5e-4;
  double rotation_epsilon_ = 2e-3;
  bool require_convergence_ = false;
};

struct RegistrationConfig {
  bool verbose_                    = false;
  bool enable_global_registration_ = true;
  size_t num_inliers_threshold_    = 100;
  double min_inlier_ratio_ = 0.0;
  double voxel_res_                = 0.1;
  GICPConfig gicp_config_;
  KISSMatcherConfig matcher_config_;
};

// Registration Output
struct RegOutput {
  bool is_valid_            = false;
  bool is_converged_        = false;
  size_t num_final_inliers_ = 0;
  double overlapness_       = 0.0;
  Eigen::Matrix4d pose_     = Eigen::Matrix4d::Identity();
};

class GlobalRegistration {
 private:
  // For coarse-to-fine alignment
  std::shared_ptr<kiss_matcher::KISSMatcher> global_reg_handler_                        = nullptr;
  std::shared_ptr<small_gicp::RegistrationPCL<PointType, PointType>> local_reg_handler_ = nullptr;

  pcl::PointCloud<PointType>::Ptr coarse_aligned_;
  pcl::PointCloud<PointType>::Ptr aligned_;
  RegistrationConfig config_;

  rclcpp::Logger logger_;

 public:
  explicit GlobalRegistration(const RegistrationConfig &config, const rclcpp::Logger &logger);
  ~GlobalRegistration();
  RegOutput icpAlignment(const pcl::PointCloud<PointType> &src,
                         const pcl::PointCloud<PointType> &tgt);

  RegOutput coarseToFineAlignment(const pcl::PointCloud<PointType> &src,
                                  const pcl::PointCloud<PointType> &tgt);

};
}  // namespace kiss_matcher
#endif  // RELOCALIZATION_REGISTRATION_H
