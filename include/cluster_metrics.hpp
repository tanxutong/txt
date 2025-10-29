#pragma once

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <Eigen/Core>

#include <cstddef>
#include <unordered_map>
#include <vector>

namespace cluster_metrics {

/**
 * @brief Metrics describing intra-cluster geometry and normal variation for a
 *        point cloud cluster.
 */
struct ClusterMetrics {
  std::size_t count = 0;                      ///< Number of points in the cluster.
  Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
  Eigen::Vector3d mean_normal = Eigen::Vector3d::Zero();
  double intra_cluster_distance_sum = 0.0;    ///< Sum of Euclidean distances to the centroid.
  double intra_cluster_squared_distance_sum = 0.0; ///< Sum of squared Euclidean distances to the centroid.
  double normal_difference_sum = 0.0;         ///< Sum of normal direction differences (1 - dot product) vs. mean normal.
};

using ClusterMetricMap = std::unordered_map<int, ClusterMetrics>;

/**
 * @brief Compute per-cluster geometric and normal metrics for a point cloud.
 *
 * The function assumes that the input point cloud contains positions and
 * normals (e.g., pcl::PointNormal). The label vector must be the same size as
 * the number of points and contain the cluster identifier for each point
 * (labels can be arbitrary integers).
 *
 * The implementation performs two linear passes over the data:
 *  1. Aggregate centroids and mean normals per cluster.
 *  2. Accumulate the sum of Euclidean distances to the centroid and the sum of
 *     normal differences relative to the mean normal.
 *
 * For the normal difference we compute (1 - cos(theta)) for each point, where
 * theta is the angle between the point's normal and the normalized mean normal
 * of its cluster. This metric is efficient to evaluate and correlates with
 * angular deviation while avoiding the expensive arccos operation.
 *
 * @param cloud   Input point cloud with normals.
 * @param labels  Cluster labels corresponding to each point in the cloud.
 * @return Mapping from cluster identifier to the computed metrics.
 * @throws std::invalid_argument if the cloud size does not match the label
 *         vector size.
 */
ClusterMetricMap ComputeClusterMetrics(
    const pcl::PointCloud<pcl::PointNormal>& cloud,
    const std::vector<int>& labels);

}  // namespace cluster_metrics
