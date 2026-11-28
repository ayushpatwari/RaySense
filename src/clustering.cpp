#include "raysense/clustering.hpp"
#include "raysense/geometry.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace raysense
{
bool areScanNeighbors(
    const ScanPoint& a,
    const ScanPoint& b,
    float angularStepRadians,
    float baseTolerancePixels,
    std::size_t totalRayCount
)
{
    const bool consecutive = b.rayIndex == a.rayIndex + 1;
    const bool acrossSeam = totalRayCount > 1 &&
        a.rayIndex == totalRayCount - 1 && b.rayIndex == 0;
    if (!consecutive && !acrossSeam)
    {
        return false;
    }

    const float nearerRange = std::min(a.range, b.range);
    const float expectedSpacing = 2.f * nearerRange * std::sin(angularStepRadians / 2.f);
    const float threshold = baseTolerancePixels + 2.f * expectedSpacing;

    return squaredDistance(a.position, b.position) <= threshold * threshold;
}

Clusters clusterScanPoints(
    const std::vector<ScanPoint>& points,
    float angularStepRadians,
    float baseTolerancePixels,
    std::size_t totalRayCount,
    std::size_t minClusterPoints
)
{
    std::vector<std::vector<std::size_t>> clusters;

    if (points.empty()) {
        return clusters;
    }

    std::vector<std::size_t> cluster {0};

    for (std::size_t i = 1; i < points.size(); i++)
    {
        if (!areScanNeighbors(points[i-1], points[i], angularStepRadians, baseTolerancePixels))
        {
            clusters.push_back(cluster);
            cluster.clear();
        }

        cluster.push_back(i);
    }

    clusters.push_back(cluster);

    // Scan order wraps from the last emitted ray back to ray zero.
    // Missing boundary rays must leave a gap, even if endpoint positions are close.
    if (clusters.size() > 1 &&
        areScanNeighbors(points.back(), points.front(), angularStepRadians,
                         baseTolerancePixels, totalRayCount))
    {
        // Keep circular scan order: trailing group, then leading group.
        auto& trailing = clusters.back();
        const auto& leading = clusters.front();
        trailing.insert(trailing.end(), leading.begin(), leading.end());
        clusters.front() = std::move(trailing);
        clusters.pop_back();
    }

    // Filter after seam merging so small seam fragments can form a valid cluster.
    std::erase_if(clusters, [minClusterPoints](const auto& cluster)
    {
        return cluster.size() < minClusterPoints;
    });

    return clusters;
}
}
