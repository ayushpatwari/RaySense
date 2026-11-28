#include "raysense/world.hpp"

namespace raysense
{
sf::RectangleShape makeRectangle(sf::Vector2f size, sf::Vector2f position, sf::Color color)
{
    sf::RectangleShape rectangle(size);
    rectangle.setPosition(position);
    rectangle.setFillColor(color);
    return rectangle;
}

World makeDefaultWorld()
{
    const sf::Color color{200, 200, 200};
    World world;
    world.obstacles = {
        makeRectangle({110.f, 70.f}, {120.f, 100.f}, color),
        makeRectangle({100.f, 100.f}, {760.f, 130.f}, color),
        makeRectangle({150.f, 65.f}, {160.f, 500.f}, color),
        makeRectangle({1000.f, 20.f}, {0.f, 0.f}, color),
        makeRectangle({1000.f, 20.f}, {0.f, 680.f}, color),
        makeRectangle({20.f, 660.f}, {0.f, 20.f}, color),
        makeRectangle({20.f, 660.f}, {980.f, 20.f}, color)
    };
    return world;
}
}
