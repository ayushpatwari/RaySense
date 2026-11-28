#pragma once

#include "raysense/clustering.hpp"
#include "raysense/occupancy.hpp"
#include "raysense/renderer.hpp"
#include "raysense/scan.hpp"
#include "raysense/world.hpp"

#include <SFML/Graphics/RenderWindow.hpp>
#include <SFML/System/Clock.hpp>

namespace raysense
{
class Application
{
public:
    Application();
    int run();

private:
    void processEvents();
    void updateVehicle(float dt);
    void updateScan();

    sf::RenderWindow window_;
    World world_;
    sf::RectangleShape vehicle_;
    LidarSensor sensor_;
    GridConfig gridConfig_;
    std::vector<OccupancyCell> grid_;
    Clusters clusters_;
    SceneRenderer renderer_;
    sf::Clock sensorClock_;
    bool showObstacles_ = true;
};
}
