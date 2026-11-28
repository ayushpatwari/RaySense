#pragma once

#include "raysense/clustering.hpp"
#include "raysense/occupancy.hpp"
#include "raysense/world.hpp"

#include <SFML/Graphics/CircleShape.hpp>
#include <SFML/Graphics/RenderTarget.hpp>

namespace raysense
{
class SceneRenderer
{
public:
    SceneRenderer();
    void draw(sf::RenderTarget& target, const World& world,
              const sf::RectangleShape& vehicle, const Scan& scan,
              const Clusters& clusters, const std::vector<OccupancyCell>& grid,
              GridConfig gridConfig, bool showObstacles);

private:
    sf::RectangleShape gridCell_;
    sf::CircleShape pointMarker_{3.f};
    sf::CircleShape sensorDot_{6.f};
};
}
