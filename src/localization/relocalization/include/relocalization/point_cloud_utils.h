#pragma once

#include <cmath>
#include <vector>

#include <Eigen/Core>
#include <pcl/common/transforms.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

using PointType = pcl::PointXYZI;

namespace kiss_matcher {
template <typename T>
inline pcl::PointCloud<T> transformPcd(const pcl::PointCloud<T> &cloud_in,
                                       const Eigen::Matrix4d &pose) {
  if (cloud_in.empty()) {
    return cloud_in;
  }
  pcl::PointCloud<T> cloud_out;
  pcl::transformPointCloud(cloud_in, cloud_out, pose);
  return cloud_out;
}

template <typename T>
inline std::vector<Eigen::Vector3f> convertCloudToVec(const pcl::PointCloud<T> &cloud) {
  std::vector<Eigen::Vector3f> vec;
  vec.reserve(cloud.size());
  for (const auto &pt : cloud.points) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) continue;
    vec.emplace_back(pt.x, pt.y, pt.z);
  }
  return vec;
}
}  // namespace kiss_matcher
