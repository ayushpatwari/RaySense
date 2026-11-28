#include "raysense/occupancy.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace raysense
{
std::optional<std::size_t> worldToGridIndex(
    sf::Vector2f position,
    int cellSizePixels,
    int columns,
    int rows
)
{
    if (cellSizePixels <= 0 || columns <= 0 || rows <= 0) return std::nullopt;

    const float x = position.x;
    const float y = position.y;

    if (!std::isfinite(x) || !std::isfinite(y)) return std::nullopt;
    if (x < 0.f || x >= columns * cellSizePixels) return std::nullopt;
    if (y < 0.f || y >= rows * cellSizePixels) return std::nullopt;

    const auto column = static_cast<int>(std::floor(x / cellSizePixels));
    const auto row = static_cast<int>(std::floor(y / cellSizePixels));

    return row * columns + column;
}

std::vector<std::size_t> traceGridCells(
    const MappingRay& ray,
    int cellSizePixels,
    int columns,
    int rows
)
{
    std::vector<std::size_t> cells;
    const auto originIndex = worldToGridIndex(ray.origin, cellSizePixels, columns, rows);
    if (!originIndex || !std::isfinite(ray.endpoint.x) || !std::isfinite(ray.endpoint.y))
    {
        return cells;
    }

    const auto endpointIndex = worldToGridIndex(ray.endpoint, cellSizePixels, columns, rows);
    const auto columnCount = static_cast<std::size_t>(columns);
    int column = static_cast<int>(*originIndex % columnCount);
    int row = static_cast<int>(*originIndex / columnCount);
    cells.push_back(*originIndex);

    // Unlike the sensor's unit direction, this displacement spans the segment:
    // position(t) = origin + displacement * t, with 0 <= t <= 1.
    const double dx = static_cast<double>(ray.endpoint.x) - ray.origin.x;
    const double dy = static_cast<double>(ray.endpoint.y) - ray.origin.y;
    const int stepX = (dx > 0.0) - (dx < 0.0);
    const int stepY = (dy > 0.0) - (dy < 0.0);
    const double infinity = std::numeric_limits<double>::infinity();
    const double cellSize = cellSizePixels;

    // tDelta is the time between successive crossings on one axis.
    // An axis with no movement never crosses a boundary.
    const double tDeltaX = stepX == 0 ? infinity : cellSize / std::abs(dx);
    const double tDeltaY = stepY == 0 ? infinity : cellSize / std::abs(dy);
    const double boundaryX = (static_cast<double>(column) + (stepX > 0 ? 1.0 : 0.0)) * cellSize;
    const double boundaryY = (static_cast<double>(row) + (stepY > 0 ? 1.0 : 0.0)) * cellSize;
    double tMaxX = stepX == 0 ? infinity : (boundaryX - ray.origin.x) / dx;
    double tMaxY = stepY == 0 ? infinity : (boundaryY - ray.origin.y) / dy;

    while (true)
    {
        if (endpointIndex && cells.back() == *endpointIndex)
        {
            break;
        }

        const double nextCrossing = std::min(tMaxX, tMaxY);
        if (nextCrossing >= 1.0)
        {
            // Handle endpoints exactly on a boundary using the same cell rule
            // as worldToGridIndex, rather than stepping beyond the segment.
            if (endpointIndex && cells.back() != *endpointIndex)
            {
                cells.push_back(*endpointIndex);
            }
            break;
        }

        const bool crossX = tMaxX <= tMaxY;
        const bool crossY = tMaxY <= tMaxX;
        if (crossX)
        {
            column += stepX;
            tMaxX += tDeltaX;
        }
        if (crossY)
        {
            row += stepY;
            tMaxY += tDeltaY;
        }

        // A ray may end outside the map; stop as soon as it exits.
        if (column < 0 || column >= columns || row < 0 || row >= rows)
        {
            break;
        }
        cells.push_back(static_cast<std::size_t>(row) * columnCount +
                        static_cast<std::size_t>(column));
    }

    return cells;
}

void updateOccupancyGrid(
    std::vector<OccupancyCell>& grid,
    const std::vector<MappingRay>& mappingRays,
    int cellSizePixels, int columns, int rows)
{
    if (cellSizePixels <= 0 || columns <= 0 || rows <= 0 ||
        grid.size() != static_cast<std::size_t>(columns) * static_cast<std::size_t>(rows))
    {
        return;
    }

    std::vector<CellState> observations(grid.size(), CellState::Unknown);

    // Pass 1: observe free cells along each beam, excluding measured hit cells.
    for (const auto& ray : mappingRays)
    {
        const auto cells = traceGridCells(ray, cellSizePixels, columns, rows);
        const auto endpointIndex = worldToGridIndex(ray.endpoint, cellSizePixels, columns, rows);
        for (const auto index : cells)
        {
            if (ray.hit && endpointIndex && index == *endpointIndex)
            {
                continue;
            }
            observations[index] = CellState::Free;
        }
    }

    // Pass 2: keep every valid measured hit occupied, regardless of ray order.
    for (const auto& ray : mappingRays)
    {
        if (!ray.hit || !worldToGridIndex(ray.origin, cellSizePixels, columns, rows))
        {
            continue;
        }
        const auto endpointIndex = worldToGridIndex(ray.endpoint, cellSizePixels, columns, rows);
        if (endpointIndex)
        {
            observations[*endpointIndex] = CellState::Occupied;
        }
    }

    constexpr float freeEvidence = -0.4f;
    constexpr float occupiedEvidence = 0.85f;
    constexpr float minEvidence = -4.f;
    constexpr float maxEvidence = 4.f;

    // Repeated beams in a cell count only once in this scan.
    for (std::size_t index = 0; index < grid.size(); ++index)
    {
        if (observations[index] == CellState::Unknown)
        {
            continue;
        }
        const float change = observations[index] == CellState::Occupied
            ? occupiedEvidence : freeEvidence;
        auto& cell = grid[index];
        cell.evidence = std::clamp(cell.evidence + change, minEvidence, maxEvidence);
        cell.observed = true;
    }
}

CellState classifyCell(const OccupancyCell& cell)
{
    if (!cell.observed) return CellState::Unknown;

    if (cell.evidence >= 0.7f)
    {
        return CellState::Occupied;
    }
    else if (cell.evidence <= -0.7f)
    {
        return CellState::Free;
    }

    return CellState::Unknown;
}
}
