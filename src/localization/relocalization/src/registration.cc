#include "relocalization/registration.h"

#include <limits>

using namespace kiss_matcher;

GlobalRegistration::GlobalRegistration(const RegistrationConfig &config, const rclcpp::Logger &logger)
    : config_(config), logger_(logger) {

  auto &gc          = config_.gicp_config_;

  coarse_aligned_.reset(new pcl::PointCloud<PointType>());
  aligned_.reset(new pcl::PointCloud<PointType>());

  global_reg_handler_ = std::make_shared<kiss_matcher::KISSMatcher>(config_.matcher_config_);
  local_reg_handler_  = std::make_shared<small_gicp::RegistrationPCL<PointType, PointType>>();

  local_reg_handler_->setNumThreads(gc.num_threads_);
  local_reg_handler_->setCorrespondenceRandomness(gc.correspondence_randomness_);
  local_reg_handler_->setMaxCorrespondenceDistance(gc.max_corr_dist_);
  local_reg_handler_->setVoxelResolution(config.voxel_res_);
  local_reg_handler_->setRegistrationType(gc.algorithm_);
  local_reg_handler_->setMaximumIterations(gc.max_num_iter_);
  local_reg_handler_->setTransformationEpsilon(gc.translation_epsilon_);
  local_reg_handler_->setRotationEpsilon(gc.rotation_epsilon_);
}

GlobalRegistration::~GlobalRegistration() {}

RegOutput GlobalRegistration::icpAlignment(const pcl::PointCloud<PointType> &src,
                                    const pcl::PointCloud<PointType> &tgt) {
  RegOutput reg_output;
  aligned_->clear();
  if (src.empty() || tgt.empty()) {
    return reg_output;
  }
  // merge subkeyframes before ICP
  pcl::PointCloud<PointType>::Ptr src_cloud(new pcl::PointCloud<PointType>());
  pcl::PointCloud<PointType>::Ptr tgt_cloud(new pcl::PointCloud<PointType>());
  *src_cloud = src;
  *tgt_cloud = tgt;
  local_reg_handler_->setInputTarget(tgt_cloud);
  local_reg_handler_->setInputSource(src_cloud);

  local_reg_handler_->align(*aligned_);

  const auto &local_reg_result = local_reg_handler_->getRegistrationResult();

  double overlapness =
      static_cast<double>(local_reg_result.num_inliers) / src_cloud->size() * 100.0;
  reg_output.overlapness_ = overlapness;

  // NOTE(hlim): fine_T_coarse
  reg_output.pose_ = local_reg_handler_->getFinalTransformation().cast<double>();
  const auto & gc = config_.gicp_config_;
  const double mean_error = local_reg_result.num_inliers > 0
    ? local_reg_result.error / local_reg_result.num_inliers
    : std::numeric_limits<double>::infinity();
  reg_output.is_converged_ = local_reg_result.converged;
  if (local_reg_result.num_inliers >= static_cast<size_t>(gc.min_inliers_) &&
      overlapness > gc.overlap_threshold_ &&
      (!gc.require_convergence_ || local_reg_result.converged) &&
      (gc.max_mean_error_ < 0.0 || mean_error <= gc.max_mean_error_) &&
      reg_output.pose_.allFinite()) {
    reg_output.is_valid_     = true;


  }
  if (config_.verbose_) {
    if (overlapness > config_.gicp_config_.overlap_threshold_) {
      RCLCPP_INFO(logger_,
                  "Overlapness: \033[1;32m%.2f%% > %.2f%%\033[0m",
                  overlapness,
                  config_.gicp_config_.overlap_threshold_);
    } else {
      RCLCPP_WARN(logger_,
                  "Overlapness: %.2f%% < %.2f%%\033[0m",
                  overlapness,
                  config_.gicp_config_.overlap_threshold_);
    }
  }
  return reg_output;
}

RegOutput GlobalRegistration::coarseToFineAlignment(const pcl::PointCloud<PointType> &src,
                                             const pcl::PointCloud<PointType> &tgt) {
  RegOutput reg_output;
  coarse_aligned_->clear();
  if (src.empty() || tgt.empty()) {
    return reg_output;
  }
  // Reset the previous solver result before matching another cloud.
  global_reg_handler_->resetSolver();

  const auto &src_vec = convertCloudToVec(src);
  const auto &tgt_vec = convertCloudToVec(tgt);

  const auto &solution = global_reg_handler_->estimate(src_vec, tgt_vec);

  Eigen::Matrix4d coarse_alignment      = Eigen::Matrix4d::Identity();
  coarse_alignment.block<3, 3>(0, 0)    = solution.rotation.cast<double>();
  coarse_alignment.topRightCorner(3, 1) = solution.translation.cast<double>();

  *coarse_aligned_ = transformPcd(src, coarse_alignment);

  const size_t num_inliers      = global_reg_handler_->getNumFinalInliers();
  reg_output.num_final_inliers_ = num_inliers;
  const size_t num_correspondences = global_reg_handler_->getFinalCorrespondences().size();
  const double inlier_ratio = num_correspondences > 0
    ? static_cast<double>(num_inliers) / num_correspondences : 0.0;
  if (config_.verbose_) {
    if (num_inliers > config_.num_inliers_threshold_) {
      RCLCPP_INFO(logger_,
                  "\033[1;32m# final inliers: %lu > %lu\033[0m",
                  num_inliers,
                  config_.num_inliers_threshold_);
    } else {
      RCLCPP_WARN(
          logger_, "# final inliers: %lu < %lu", num_inliers, config_.num_inliers_threshold_);
    }
  }

  if (config_.verbose_) {
    RCLCPP_INFO(logger_, "KISS inliers=%zu, correspondences=%zu, ratio=%.3f",
      num_inliers, num_correspondences, inlier_ratio);
  }

  // NOTE(hlim): A small number of inliers suggests that the initial alignment may have failed,
  // so fine alignment is meaningless.
  if (!solution.valid || num_inliers < config_.num_inliers_threshold_ ||
      inlier_ratio < config_.min_inlier_ratio_) {
    return reg_output;
  } else {
    const auto &fine_output = icpAlignment(*coarse_aligned_, tgt);
    reg_output              = fine_output;
    reg_output.num_final_inliers_ = num_inliers;
    reg_output.pose_        = fine_output.pose_ * coarse_alignment;

  }
  return reg_output;
}
