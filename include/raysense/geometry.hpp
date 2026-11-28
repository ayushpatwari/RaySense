#pragma once

#include <SFML/Graphics/RectangleShape.hpp>

#include <optional>
#include <vector>

namespace raysense
{
float squaredDistance(sf::Vector2f a, sf::Vector2f b);

// Unit direction, axis-aligned obstacles. Hits exactly at maxRange are valid.
std::optional<float> nearestRayHitDistance(
    sf::Vector2f origin, sf::Vector2f direction, float maxRange,
    const std::vector<sf::RectangleShape>& obstacles);
}
