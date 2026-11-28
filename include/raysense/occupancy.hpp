#pragma once

#include "raysense/scan.hpp"

#include <cstddef>
#include <optional>
#include <vector>

namespace raysense
{
struct OccupancyCell
{
    float evidence = 0.f;
    bool observed = false;
};

enum class CellState { Unknown, Free, Occupied };

struct GridConfig
{
    int cellSizePixels = 20;
    int columns = 50;
    int rows = 35;
};

std::optional<std::size_t> worldToGridIndex(
    sf::Vector2f position, int cellSizePixels, int columns, int rows);

// Includes origin and valid endpoint; excludes side cells touched only at a corner.
std::vector<std::size_t> traceGridCells(
    const MappingRay& ray, int cellSizePixels, int columns, int rows);

// One observation per cell per scan; occupied endpoints take priority.
void updateOccupancyGrid(
    std::vector<OccupancyCell>& grid, const std::vector<MappingRay>& rays,
    int cellSizePixels, int columns, int rows);

CellState classifyCell(const OccupancyCell& cell);
}
