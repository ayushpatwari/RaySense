#include "raysense/application.hpp"

#include <SFML/Window/Event.hpp>
#include <SFML/Window/Keyboard.hpp>

#include <algorithm>
#include <cmath>

namespace raysense
{
namespace
{
constexpr float dtCapSeconds = 0.05f;
constexpr float speedPixelsPerSecond = 150.f;
constexpr float rotationDegreesPerSecond = 45.f;
constexpr float clusterBaseTolerance = 3.f;
constexpr std::size_t minClusterPoints = 3;
const sf::Color vehicleColor{56, 189, 248};
}

Application::Application()
    : window_(sf::VideoMode({1000u, 700u}), "RaySense"),
      world_(makeDefaultWorld()),
      vehicle_(makeRectangle({24.f, 40.f}, {500.f, 350.f}, vehicleColor)),
      grid_(static_cast<std::size_t>(gridConfig_.columns * gridConfig_.rows))
{
    window_.setVerticalSyncEnabled(true);
    window_.setKeyRepeatEnabled(false);
    vehicle_.setOrigin(vehicle_.getSize() / 2.f);
    vehicle_.setOutlineThickness(2.f);
    vehicle_.setOutlineColor(sf::Color{14, 116, 144});
}

int Application::run()
{
    sf::Clock frameClock;
    while (window_.isOpen())
    {
        const float dt = std::min(frameClock.restart().asSeconds(), dtCapSeconds);
        processEvents();
        if (!window_.isOpen())
        {
            break;
        }
        updateVehicle(dt);
        if (sensorClock_.getElapsedTime().asSeconds() >= sensor_.config().periodSeconds)
        {
            (void)sensorClock_.restart();
            updateScan();
        }
        renderer_.draw(window_, world_, vehicle_, sensor_.latestScan(), clusters_, grid_, gridConfig_, showObstacles_);
        window_.display();
    }
    return 0;
}

void Application::processEvents()
{
    while (const auto event = window_.pollEvent())
    {
        if (event->is<sf::Event::Closed>())
        {
            window_.close();
        }
        else if (const auto* key = event->getIf<sf::Event::KeyPressed>())
        {
            if (key->code == sf::Keyboard::Key::M)
            {
                showObstacles_ = !showObstacles_;
            }
            else if (key->code == sf::Keyboard::Key::R)
            {
                std::fill(grid_.begin(), grid_.end(), OccupancyCell{});
            }
        }
    }
}

void Application::updateVehicle(float dt)
{
    float distance = 0.f;
    float rotation = 0.f;
    if (window_.hasFocus())
    {
        using Key = sf::Keyboard::Key;
        if (sf::Keyboard::isKeyPressed(Key::W)) distance += speedPixelsPerSecond * dt;
        if (sf::Keyboard::isKeyPressed(Key::S)) distance -= speedPixelsPerSecond * dt;
        if (sf::Keyboard::isKeyPressed(Key::A)) rotation -= rotationDegreesPerSecond * dt;
        if (sf::Keyboard::isKeyPressed(Key::D)) rotation += rotationDegreesPerSecond * dt;
    }
    const auto savedPosition = vehicle_.getPosition();
    const auto savedRotation = vehicle_.getRotation();
    vehicle_.rotate(sf::degrees(rotation));
    const float angle = vehicle_.getRotation().asRadians();
    vehicle_.move(sf::Vector2f{std::sin(angle), -std::cos(angle)} * distance);
    const auto bounds = vehicle_.getGlobalBounds();
    const bool blocked = std::any_of(world_.obstacles.begin(), world_.obstacles.end(),
        [&](const sf::RectangleShape& obstacle)
        {
            return bounds.findIntersection(obstacle.getGlobalBounds()).has_value();
        });
    if (blocked)
    {
        vehicle_.setPosition(savedPosition);
        vehicle_.setRotation(savedRotation);
    }
    vehicle_.setFillColor(blocked ? sf::Color::Red : vehicleColor);
}

void Application::updateScan()
{
    const auto& scan = sensor_.capture(
        vehicle_.getPosition(), vehicle_.getRotation().asRadians(), world_.obstacles);
    updateOccupancyGrid(grid_, scan.mappingRays, gridConfig_.cellSizePixels,
                        gridConfig_.columns, gridConfig_.rows);
    const float angularStep = sf::degrees(sensor_.config().angularResolutionDegrees).asRadians();
    clusters_ = clusterScanPoints(scan.points, angularStep, clusterBaseTolerance,
                                 scan.rayCount, minClusterPoints);
}
}
