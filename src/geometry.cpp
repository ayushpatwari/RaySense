#include "raysense/geometry.hpp"

#include <cmath>

namespace raysense
{
float squaredDistance(sf::Vector2f a, sf::Vector2f b)
{
    const float dx = a.x - b.x;
    const float dy = a.y - b.y;
    return dx * dx + dy * dy;
}

std::optional<float> nearestRayHitDistance(
    sf::Vector2f origin, sf::Vector2f direction, float maxRange,
    const std::vector<sf::RectangleShape>& obstacles)
{
    constexpr float directionEpsilon = 0.00001f;
    std::optional<float> closestDistance;

    for (const auto& obstacle : obstacles)
    {
        const sf::FloatRect bounds = obstacle.getGlobalBounds();
        const float left = bounds.position.x;
        const float right = left + bounds.size.x;
        const float top = bounds.position.y;
        const float bottom = top + bounds.size.y;

        // Horizontal edges: solve origin.y + direction.y * distance = edgeY.
        if (std::abs(direction.y) > directionEpsilon)
        {
            for (const float edgeY : {top, bottom})
            {
                const float distance = (edgeY - origin.y) / direction.y;
                if (distance >= 0.f && distance <= maxRange &&
                    (!closestDistance || distance < *closestDistance))
                {
                    const float hitX = origin.x + direction.x * distance;
                    if (hitX >= left && hitX <= right)
                    {
                        closestDistance = distance;
                    }
                }
            }
        }

        // Vertical edges: solve origin.x + direction.x * distance = edgeX.
        if (std::abs(direction.x) > directionEpsilon)
        {
            for (const float edgeX : {left, right})
            {
                const float distance = (edgeX - origin.x) / direction.x;
                if (distance >= 0.f && distance <= maxRange &&
                    (!closestDistance || distance < *closestDistance))
                {
                    const float hitY = origin.y + direction.y * distance;
                    if (hitY >= top && hitY <= bottom)
                    {
                        closestDistance = distance;
                    }
                }
            }
        }
    }

    return closestDistance;
}
}
