#include "raysense/geometry.hpp"

#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <vector>

using namespace raysense;

namespace
{
sf::RectangleShape makeBox(sf::Vector2f position)
{
    sf::RectangleShape box({20.f,20.f});
    box.setPosition(position);
    return box;
}
const std::vector<sf::RectangleShape> box{makeBox({100.f,100.f})};
}

TEST(RayIntersection, HitsAllFourSides)
{
    EXPECT_EQ(nearestRayHitDistance({50,110}, {1,0}, 250, box), 50.f);
    EXPECT_EQ(nearestRayHitDistance({170,110}, {-1,0}, 250, box), 50.f);
    EXPECT_EQ(nearestRayHitDistance({110,50}, {0,1}, 250, box), 50.f);
    EXPECT_EQ(nearestRayHitDistance({110,170}, {0,-1}, 250, box), 50.f);
}

TEST(RayIntersection, RejectsBehindOutsideSpanAndOutOfRange)
{
    EXPECT_FALSE(nearestRayHitDistance({50,110}, {-1,0}, 250, box));
    EXPECT_FALSE(nearestRayHitDistance({50,90}, {1,0}, 250, box));
    EXPECT_FALSE(nearestRayHitDistance({50,110}, {1,0}, 49, box));
}

TEST(RayIntersection, IncludesExactRangeAndSurfaceOrigin)
{
    EXPECT_EQ(nearestRayHitDistance({50,110}, {1,0}, 50, box), 50.f);
    EXPECT_EQ(nearestRayHitDistance({100,110}, {1,0}, 250, box), 0.f);
}

TEST(RayIntersection, HandlesDiagonalCorner)
{
    const float component = std::sqrt(0.5f);
    const auto hit = nearestRayHitDistance({50,50}, {component,component}, 250, box);
    ASSERT_TRUE(hit);
    EXPECT_NEAR(*hit, std::sqrt(5000.f), 0.001f);
}

TEST(RayIntersection, NearestHitIsIndependentOfObstacleOrder)
{
    std::vector<sf::RectangleShape> bounds{makeBox({200,100}), box.front()};
    EXPECT_EQ(nearestRayHitDistance({50,110}, {1,0}, 250, bounds), 50.f);
    std::reverse(bounds.begin(), bounds.end());
    EXPECT_EQ(nearestRayHitDistance({50,110}, {1,0}, 250, bounds), 50.f);
    EXPECT_FALSE(nearestRayHitDistance({0,0}, {1,0}, 250, {}));
}
