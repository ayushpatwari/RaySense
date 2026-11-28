#pragma once

#include "raysense/scan.hpp"

#include <cstddef>
#include <vector>

namespace raysense
{
using Cluster = std::vector<std::size_t>;
using Clusters = std::vector<Cluster>;

bool areScanNeighbors(const ScanPoint& a, const ScanPoint& b,
                     float angularStepRadians, float baseTolerancePixels,
                     std::size_t totalRayCount = 0);

// Points must be ordered by increasing rayIndex. Returned indices refer to points.
Clusters clusterScanPoints(const std::vector<ScanPoint>& points,
                          float angularStepRadians, float baseTolerancePixels,
                          std::size_t totalRayCount, std::size_t minClusterPoints);
}
