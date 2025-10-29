#include "cluster_metrics.hpp"

#include <algorithm>
#include <stdexcept>

namespace cluster_metrics {

namespace {
struct ClusterAccumulator {
  std::size_t count = 0;
  Eigen::Vector3d sum_position = Eigen::Vector3d::Zero();
  Eigen::Vector3d sum_normal = Eigen::Vector3d::Zero();
  double sum_position_square_norm = 0.0;
};
}  // namespace

ClusterMetricMap ComputeClusterMetrics(
    const pcl::PointCloud<pcl::PointNormal>& cloud,
    const std::vector<int>& labels) {
  if (cloud.size() != labels.size()) {
    throw std::invalid_argument(
        "Point cloud size must match the size of the label vector.");
  }

  ClusterMetricMap metrics;
  metrics.reserve(labels.size());

  std::unordered_map<int, ClusterAccumulator> accumulators;
  accumulators.reserve(labels.size());

  for (std::size_t idx = 0; idx < labels.size(); ++idx) {
    const int label = labels[idx];
    const auto& point = cloud.points[idx];

    auto& accumulator = accumulators[label];
    accumulator.count += 1;

    const Eigen::Vector3d position =
        point.getVector3fMap().cast<double>();
    accumulator.sum_position += position;
    accumulator.sum_position_square_norm += position.squaredNorm();

    const Eigen::Vector3d normal =
        point.getNormalVector3fMap().cast<double>();
    accumulator.sum_normal += normal;
  }

  metrics.reserve(accumulators.size());

  for (auto& pair : accumulators) {
    const int label = pair.first;
    const ClusterAccumulator& accumulator = pair.second;

    ClusterMetrics cluster_metric;
    cluster_metric.count = accumulator.count;

    if (accumulator.count > 0) {
      cluster_metric.centroid = accumulator.sum_position /
                                static_cast<double>(accumulator.count);
      cluster_metric.intra_cluster_squared_distance_sum =
          accumulator.sum_position_square_norm -
          static_cast<double>(accumulator.count) *
              cluster_metric.centroid.squaredNorm();

      Eigen::Vector3d mean_normal = accumulator.sum_normal;
      const double normal_norm = mean_normal.norm();
      if (normal_norm > 1e-12) {
        mean_normal /= normal_norm;
        cluster_metric.mean_normal = mean_normal;
      } else {
        cluster_metric.mean_normal = Eigen::Vector3d::Zero();
      }
    }

    metrics.emplace(label, cluster_metric);
  }

  for (std::size_t idx = 0; idx < labels.size(); ++idx) {
    const int label = labels[idx];
    auto metric_it = metrics.find(label);
    if (metric_it == metrics.end()) {
      continue;
    }

    ClusterMetrics& cluster_metric = metric_it->second;
    if (cluster_metric.count == 0) {
      continue;
    }

    const auto& point = cloud.points[idx];
    const Eigen::Vector3d position =
        point.getVector3fMap().cast<double>();
    cluster_metric.intra_cluster_distance_sum +=
        (position - cluster_metric.centroid).norm();

    const Eigen::Vector3d normal =
        point.getNormalVector3fMap().cast<double>();
    const double normal_norm = normal.norm();
    if (normal_norm <= 1e-12 || cluster_metric.mean_normal.isZero(1e-12)) {
      continue;
    }

    const Eigen::Vector3d normal_unit = normal / normal_norm;
    double dot = cluster_metric.mean_normal.dot(normal_unit);
    dot = std::max(-1.0, std::min(1.0, dot));
    cluster_metric.normal_difference_sum += 1.0 - dot;
  }

  return metrics;
}

}  // namespace cluster_metrics
