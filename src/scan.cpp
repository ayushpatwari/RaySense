#include "raysense/scan.hpp"
#include "raysense/geometry.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace raysense
{
LidarSensor::LidarSensor(SensorConfig config)
    : config_(config), randomEngine_(config.seed),
      rangeNoise_(0.f, config.noiseStdDevPixels > 0.f ? config.noiseStdDevPixels : 1.f)
{
    if (!std::isfinite(config.rangePixels) || config.rangePixels <= 0.f ||
        !std::isfinite(config.angularResolutionDegrees) || config.angularResolutionDegrees <= 0.f ||
        config.angularResolutionDegrees > 360.f ||
        !std::isfinite(config.periodSeconds) || config.periodSeconds <= 0.f ||
        !std::isfinite(config.noiseStdDevPixels) || config.noiseStdDevPixels < 0.f)
    {
        throw std::invalid_argument("Invalid LiDAR configuration");
    }
}

const Scan& LidarSensor::capture(sf::Vector2f origin, float headingRadians,
                               const std::vector<sf::RectangleShape>& obstacles)
{
    scan_.points.clear();
    scan_.mappingRays.clear();
    scan_.rays.clear();
    std::size_t rayIndex = 0;
    for (float offsetDegrees = 0.f; offsetDegrees < 360.f;
         offsetDegrees += config_.angularResolutionDegrees)
    {
        const float rayAngle = headingRadians + sf::degrees(offsetDegrees).asRadians();
        const sf::Vector2f direction{std::sin(rayAngle), -std::cos(rayAngle)};
        const auto hitDistance = nearestRayHitDistance(origin, direction, config_.rangePixels, obstacles);
        const float drawDistance = hitDistance.value_or(config_.rangePixels);
        const sf::Vector2f rayEnd = origin + direction * drawDistance;
        MappingRay mappingRay{origin, rayEnd, false};
        if (hitDistance)
        {
            const float error = config_.noiseStdDevPixels > 0.f ? rangeNoise_(randomEngine_) : 0.f;
            const float noisyDistance = std::clamp(drawDistance + error, 0.f, config_.rangePixels);
            const sf::Vector2f measuredPoint = origin + direction * noisyDistance;
            scan_.points.push_back({measuredPoint, noisyDistance, rayIndex});
            mappingRay.endpoint = measuredPoint;
            mappingRay.hit = true;
        }
        scan_.rays.push_back(sf::Vertex{origin, sf::Color::White});
        scan_.rays.push_back(sf::Vertex{rayEnd, sf::Color::White});
        scan_.mappingRays.push_back(mappingRay);
        ++rayIndex;
    }
    scan_.rayCount = rayIndex;
    return scan_;
}
}
