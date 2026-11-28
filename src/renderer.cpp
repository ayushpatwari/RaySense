#include "raysense/renderer.hpp"

#include <SFML/Graphics/PrimitiveType.hpp>

#include <array>
#include <cmath>

namespace raysense
{
namespace
{
const sf::Color backgroundColor{18, 22, 30};
const sf::Color occupiedColor{255, 100, 130, 80};
const sf::Color freeColor{50, 130, 95, 45};
const std::array<sf::Color, 6> palette{
    sf::Color{255, 100, 130}, sf::Color{80, 220, 160},
    sf::Color{100, 170, 255}, sf::Color{255, 210, 80},
    sf::Color{190, 130, 255}, sf::Color{255, 150, 70}
};
}

SceneRenderer::SceneRenderer()
{
    pointMarker_.setOrigin({3.f, 3.f});
    sensorDot_.setOrigin({6.f, 6.f});
    sensorDot_.setFillColor(sf::Color{255, 244, 194});
    sensorDot_.setOutlineThickness(2.f);
    sensorDot_.setOutlineColor(backgroundColor);
}

void SceneRenderer::draw(sf::RenderTarget& target, const World& world,
                         const sf::RectangleShape& vehicle, const Scan& scan,
                         const Clusters& clusters, const std::vector<OccupancyCell>& grid,
                         GridConfig gridConfig, bool showObstacles)
{
    target.clear(backgroundColor);
    const float cellSize = static_cast<float>(gridConfig.cellSizePixels);
    gridCell_.setSize({cellSize, cellSize});
    for (int row = 0; row < gridConfig.rows; ++row)
    {
        for (int column = 0; column < gridConfig.columns; ++column)
        {
            const auto index = static_cast<std::size_t>(row * gridConfig.columns + column);
            const auto state = classifyCell(grid[index]);
            if (state == CellState::Unknown) continue;
            gridCell_.setFillColor(state == CellState::Occupied ? occupiedColor : freeColor);
            gridCell_.setPosition({static_cast<float>(column) * cellSize,
                                   static_cast<float>(row) * cellSize});
            target.draw(gridCell_);
        }
    }
    if (showObstacles)
    {
        for (const auto& obstacle : world.obstacles)
        {
            target.draw(obstacle);
        }
    }
    target.draw(vehicle);
    // Beam lines remain hidden, as in the original points-only view.
    // target.draw(scan.rays.data(), scan.rays.size(), sf::PrimitiveType::Lines);
    constexpr float headingLength = 18.f;
    const float angle = vehicle.getRotation().asRadians();
    const sf::Vector2f forward{std::sin(angle), -std::cos(angle)};
    const std::array<sf::Vertex, 2> heading{
        sf::Vertex{vehicle.getPosition(), sf::Color::White},
        sf::Vertex{vehicle.getPosition() + forward * headingLength, sf::Color::White}
    };
    target.draw(heading.data(), heading.size(), sf::PrimitiveType::Lines);

    for (std::size_t clusterIndex = 0; clusterIndex < clusters.size(); ++clusterIndex)
    {
        pointMarker_.setFillColor(palette[clusterIndex % palette.size()]);
        for (const auto pointIndex : clusters[clusterIndex])
        {
            pointMarker_.setPosition(scan.points[pointIndex].position);
            target.draw(pointMarker_);
        }
    }
    sensorDot_.setPosition(vehicle.getPosition());
    target.draw(sensorDot_);
}
}
