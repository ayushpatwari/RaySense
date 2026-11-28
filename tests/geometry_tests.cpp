#include "raysense/geometry.hpp"

#include <gtest/gtest.h>

using namespace raysense;

TEST(SquaredDistance, ThreeFourFiveTriangle)
{
    EXPECT_FLOAT_EQ(squaredDistance({0.f, 0.f}, {3.f, 4.f}), 25.f);
}

TEST(SquaredDistance, IdenticalPointsHaveZeroDistance)
{
    EXPECT_FLOAT_EQ(squaredDistance({-3.f, 7.f}, {-3.f, 7.f}), 0.f);
}

TEST(SquaredDistance, HandlesNegativeCoordinates)
{
    EXPECT_FLOAT_EQ(squaredDistance({-4.f, -6.f}, {-1.f, -2.f}), 25.f);
    EXPECT_FLOAT_EQ(squaredDistance({-3.f, -4.f}, {3.f, 4.f}), 100.f);
}

TEST(SquaredDistance, IsSymmetric)
{
    const sf::Vector2f a{-2.5f, 1.25f};
    const sf::Vector2f b{4.5f, -2.75f};
    EXPECT_FLOAT_EQ(squaredDistance(a, b), squaredDistance(b, a));
}

TEST(SquaredDistance, HandlesFractionalCoordinates)
{
    EXPECT_FLOAT_EQ(squaredDistance({0.25f, -0.5f}, {0.75f, 0.25f}), 0.8125f);
}
