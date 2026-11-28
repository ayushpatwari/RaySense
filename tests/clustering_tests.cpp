#include "raysense/clustering.hpp"

#include <gtest/gtest.h>
#include <numbers>

using namespace raysense;

namespace
{
constexpr float step = 2.f * std::numbers::pi_v<float> / 180.f;
const std::vector<ScanPoint> seam{
    {{0,0},100,0}, {{1,0},100,1}, {{100,0},100,90},
    {{-2,0},100,178}, {{-1,0},100,179}
};
}

TEST(Clustering, EmptyAndSingleton)
{
    EXPECT_TRUE(clusterScanPoints({}, step, 3, 180, 3).empty());
    const std::vector<ScanPoint> one{{{0,0},100,0}};
    EXPECT_EQ(clusterScanPoints(one, step, 3, 180, 1), (Clusters{{0}}));
}

TEST(Clustering, SplitsMissingRaysAndDistanceJumps)
{
    const std::vector<ScanPoint> points{
        {{0,0},100,10}, {{1,0},100,11}, {{2,0},100,13}, {{100,0},100,14}};
    EXPECT_EQ(clusterScanPoints(points, step, 3, 180, 1), (Clusters{{0,1},{2},{3}}));
}

TEST(Clustering, MergesSeamBeforeFiltering)
{
    EXPECT_EQ(clusterScanPoints(seam, step, 3, 180, 3), (Clusters{{3,4,0,1}}));
}

TEST(Clustering, MissingBoundaryRayPreventsMerge)
{
    auto points = seam;
    points.pop_back();
    EXPECT_EQ(clusterScanPoints(points, step, 3, 180, 1).size(), 3u);
    points = seam;
    points.erase(points.begin());
    EXPECT_EQ(clusterScanPoints(points, step, 3, 180, 1).size(), 3u);
}

TEST(Clustering, RemovesConsecutiveUndersizedGroups)
{
    const std::vector<ScanPoint> points{
        {{0,0},100,10}, {{100,0},100,20}, {{200,0},100,30}};
    EXPECT_TRUE(clusterScanPoints(points, step, 3, 180, 3).empty());
}
