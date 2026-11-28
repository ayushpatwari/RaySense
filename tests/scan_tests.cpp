#include "raysense/scan.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <numbers>
#include <stdexcept>

using namespace raysense;

TEST(LidarScan, FullCircleHasNoDuplicateRay)
{
    LidarSensor sensor;
    const auto& scan = sensor.capture({500,350}, 0, {});
    EXPECT_EQ(scan.rayCount, 180u);
    ASSERT_EQ(scan.mappingRays.size(), 180u);
    EXPECT_TRUE(scan.points.empty());
    EXPECT_NEAR(scan.mappingRays[0].endpoint.x,500.f,0.001f);
    EXPECT_NEAR(scan.mappingRays[0].endpoint.y,100.f,0.001f);
    for (const auto& ray : scan.mappingRays)
    {
        EXPECT_FALSE(ray.hit);
        EXPECT_NEAR(std::hypot(ray.endpoint.x-ray.origin.x, ray.endpoint.y-ray.origin.y),250.f,0.001f);
    }
}

TEST(LidarScan, HeadingRotatesDirections)
{
    LidarSensor sensor;
    const auto& scan = sensor.capture({500,350}, std::numbers::pi_v<float>/2.f, {});
    EXPECT_NEAR(scan.mappingRays.front().endpoint.x,750.f,0.001f);
    EXPECT_NEAR(scan.mappingRays.front().endpoint.y,350.f,0.001f);
}

TEST(LidarScan, ExactRangeHitAndZeroNoise)
{
    SensorConfig config;
    config.noiseStdDevPixels = 0.f;
    LidarSensor sensor(config);
    sf::RectangleShape wall({1000.f,20.f});
    const std::vector<sf::RectangleShape> obstacles{wall};
    const auto& scan = sensor.capture({500,270},0,obstacles);
    ASSERT_FALSE(scan.points.empty());
    EXPECT_EQ(scan.points.front().rayIndex,0u);
    EXPECT_FLOAT_EQ(scan.points.front().range,250.f);
    EXPECT_NEAR(scan.points.front().position.y,20.f,0.001f);
    EXPECT_TRUE(scan.mappingRays.front().hit);
}

TEST(LidarScan, ReusesBuffersAndClearsPreviousHits)
{
    LidarSensor sensor;
    sf::RectangleShape wall({1000.f,20.f});
    const std::vector<sf::RectangleShape> obstacles{wall};
    const auto& first = sensor.capture({500,100},0,obstacles);
    const auto* rayBuffer = first.mappingRays.data();
    const auto* pointBuffer = first.points.data();
    ASSERT_FALSE(first.points.empty());
    const auto& second = sensor.capture({500,350},0,{});
    EXPECT_TRUE(second.points.empty());
    EXPECT_EQ(second.mappingRays.data(),rayBuffer);
    EXPECT_EQ(second.points.data(),pointBuffer);
}

TEST(LidarScan, FixedSeedReproducesNoiseAndKeepsMeasurementsBounded)
{
    LidarSensor first;
    LidarSensor second;
    sf::RectangleShape wall({1000.f,20.f});
    const std::vector<sf::RectangleShape> obstacles{wall};
    const auto& a = first.capture({500,100},0,obstacles);
    const auto& b = second.capture({500,100},0,obstacles);
    ASSERT_EQ(a.points.size(),b.points.size());
    for (std::size_t i=0; i<a.points.size(); ++i)
    {
        EXPECT_FLOAT_EQ(a.points[i].range,b.points[i].range);
        EXPECT_GE(a.points[i].range,0.f);
        EXPECT_LE(a.points[i].range,250.f);
        EXPECT_EQ(a.points[i].position,a.mappingRays[a.points[i].rayIndex].endpoint);
    }
}

TEST(LidarScan, RejectsInvalidConfiguration)
{
    SensorConfig config;
    config.angularResolutionDegrees = 0.f;
    EXPECT_THROW(LidarSensor{config},std::invalid_argument);
    config.angularResolutionDegrees = 2.f;
    config.noiseStdDevPixels = -1.f;
    EXPECT_THROW(LidarSensor{config},std::invalid_argument);
}
