# Cluster Metrics for PCL Point Clouds

This module provides an efficient implementation for computing intra-cluster
geometric and normal variation metrics for point clouds using **PCL 1.8.1**.

Given a `pcl::PointCloud<pcl::PointNormal>` and a corresponding label vector,
the library computes for each cluster:

- The centroid and mean normal direction.
- The sum of Euclidean distances (and squared distances) from points to their
  cluster centroid.
- The sum of normal direction differences relative to the cluster mean normal.

## Usage

```cpp
#include "cluster_metrics.hpp"
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

int main() {
  pcl::PointCloud<pcl::PointNormal> cloud;
  std::vector<int> labels;
  // populate cloud and labels ...

  cluster_metrics::ClusterMetricMap metrics =
      cluster_metrics::ComputeClusterMetrics(cloud, labels);

  for (const auto& entry : metrics) {
    int label = entry.first;
    const auto& metric = entry.second;
    // Use metric.intra_cluster_distance_sum, metric.normal_difference_sum, etc.
  }
}
```

## Building

A `CMakeLists.txt` is provided. To build the static library, run:

```bash
mkdir build && cd build
cmake ..
make
```

Ensure that PCL 1.8.1 is available and discoverable by CMake (via
`CMAKE_PREFIX_PATH` or your system package manager).
