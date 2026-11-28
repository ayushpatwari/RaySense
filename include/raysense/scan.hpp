#pragma once

#include <SFML/Graphics/RectangleShape.hpp>
#include <SFML/Graphics/Vertex.hpp>

#include <cstddef>
#include <random>
#include <vector>

namespace raysense
{
struct ScanPoint
{
    sf::Vector2f position;
    float range;
    std::size_t rayIndex;
};

struct MappingRay
{
    sf::Vector2f origin;
    sf::Vector2f endpoint;
    bool hit;
};

struct SensorConfig
{
    float rangePixels = 250.f;
    float angularResolutionDegrees = 2.f;
    float periodSeconds = 0.01f;
    float noiseStdDevPixels = 1.8f;
    unsigned int seed = 42;
};

struct Scan
{
    std::vector<ScanPoint> points;
    std::vector<MappingRay> mappingRays;
    std::vector<sf::Vertex> rays;
    std::size_t rayCount = 0;
};

// Owns scan data and the random stream; timing remains in Application.
class LidarSensor
{
public:
    explicit LidarSensor(SensorConfig config = {});
    const Scan& capture(sf::Vector2f origin, float headingRadians,
                        const std::vector<sf::RectangleShape>& obstacles);
    const Scan& latestScan() const { return scan_; }
    const SensorConfig& config() const { return config_; }

private:
    SensorConfig config_;
    std::mt19937 randomEngine_;
    std::normal_distribution<float> rangeNoise_;
    Scan scan_;
};
}
