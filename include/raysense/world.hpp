#pragma once

#include <SFML/Graphics/RectangleShape.hpp>

#include <vector>

namespace raysense
{
struct World
{
    std::vector<sf::RectangleShape> obstacles;
};

sf::RectangleShape makeRectangle(sf::Vector2f size, sf::Vector2f position, sf::Color color);
World makeDefaultWorld();
}
