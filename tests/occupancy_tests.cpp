#include "raysense/occupancy.hpp"

#include <gtest/gtest.h>
#include <algorithm>
#include <limits>
#include <stdexcept>

using namespace raysense;

namespace
{
// Test fixture keeps setup concise while exercising the public mapping function.
struct TestGrid
{
    explicit TestGrid(GridConfig config) : config(config), data(
        static_cast<std::size_t>(config.columns * config.rows)) {}
    void update(const std::vector<MappingRay>& rays)
    {
        updateOccupancyGrid(data, rays, config.cellSizePixels, config.columns, config.rows);
    }
    void reset() { std::fill(data.begin(), data.end(), OccupancyCell{}); }
    const std::vector<OccupancyCell>& cells() const { return data; }
    GridConfig config;
    std::vector<OccupancyCell> data;
};
}

TEST(GridIndex, BoundariesAndInvalidInput)
{
    EXPECT_EQ(worldToGridIndex({0,0},20,50,35), 0u);
    EXPECT_EQ(worldToGridIndex({110,70},20,50,35), 155u);
    EXPECT_EQ(worldToGridIndex({999,699},20,50,35), 1749u);
    EXPECT_FALSE(worldToGridIndex({-1,50},20,50,35));
    EXPECT_FALSE(worldToGridIndex({1000,50},20,50,35));
    EXPECT_FALSE(worldToGridIndex({50,700},20,50,35));
    EXPECT_FALSE(worldToGridIndex({0,0},0,50,35));
    EXPECT_FALSE(worldToGridIndex({std::numeric_limits<float>::quiet_NaN(),0},20,50,35));
}

TEST(GridTraversal, AxisAlignedAndReversed)
{
    EXPECT_EQ(traceGridCells({{10,10},{70,10},false},20,5,5),
              (std::vector<std::size_t>{0,1,2,3}));
    EXPECT_EQ(traceGridCells({{70,10},{10,10},false},20,5,5),
              (std::vector<std::size_t>{3,2,1,0}));
    EXPECT_EQ(traceGridCells({{10,10},{10,70},false},20,5,5),
              (std::vector<std::size_t>{0,5,10,15}));
    EXPECT_EQ(traceGridCells({{10,70},{10,10},false},20,5,5),
              (std::vector<std::size_t>{15,10,5,0}));
}

TEST(GridTraversal, DiagonalCornersAndExactBoundaries)
{
    EXPECT_EQ(traceGridCells({{10,10},{70,70},false},20,5,5),
              (std::vector<std::size_t>{0,6,12,18}));
    EXPECT_EQ(traceGridCells({{20,20},{10,10},false},20,5,5),
              (std::vector<std::size_t>{6,0}));
    EXPECT_EQ(traceGridCells({{10,10},{20,10},false},20,5,5),
              (std::vector<std::size_t>{0,1}));
    EXPECT_EQ(traceGridCells({{30,10},{20,10},false},20,5,5),
              (std::vector<std::size_t>{1}));
}

TEST(GridTraversal, ClipsAtMapExitAndHandlesZeroLength)
{
    EXPECT_EQ(traceGridCells({{10,10},{200,10},true},20,5,5),
              (std::vector<std::size_t>{0,1,2,3,4}));
    EXPECT_EQ(traceGridCells({{10,10},{10,10},true},20,5,5),
              (std::vector<std::size_t>{0}));
    EXPECT_TRUE(traceGridCells({{-10,10},{50,10},true},20,5,5).empty());
}

TEST(OccupancyEvidence, CountsOncePerScanAndPrioritizesHits)
{
    TestGrid grid({20,5,5});
    const MappingRay hit{{10,10},{50,10},true};
    const MappingRay miss{{10,10},{90,10},false};
    const std::vector<MappingRay> rays{hit,hit,miss,miss};
    grid.update(rays);
    EXPECT_FLOAT_EQ(grid.cells()[0].evidence, -0.4f);
    EXPECT_FLOAT_EQ(grid.cells()[2].evidence, 0.85f);
    EXPECT_TRUE(grid.cells()[0].observed);
    EXPECT_FALSE(grid.cells()[5].observed);
    auto reversed = rays;
    std::reverse(reversed.begin(), reversed.end());
    TestGrid other({20,5,5});
    other.update(reversed);
    for (std::size_t i=0; i<grid.cells().size(); ++i)
        EXPECT_FLOAT_EQ(grid.cells()[i].evidence, other.cells()[i].evidence);
}

TEST(OccupancyEvidence, ClampsClearsStaleEvidenceAndResets)
{
    TestGrid grid({20,5,5});
    const std::vector<MappingRay> hits{{{10,10},{50,10},true}};
    const std::vector<MappingRay> misses{{{10,10},{90,10},false}};
    for (int i=0; i<30; ++i) grid.update(hits);
    EXPECT_FLOAT_EQ(grid.cells()[2].evidence, 4.f);
    EXPECT_FLOAT_EQ(grid.cells()[0].evidence, -4.f);
    for (int i=0; i<30; ++i) grid.update(misses);
    EXPECT_EQ(classifyCell(grid.cells()[2]), CellState::Free);
    EXPECT_FLOAT_EQ(grid.cells()[2].evidence, -4.f);
    grid.reset();
    for (const auto& cell : grid.cells())
    {
        EXPECT_FALSE(cell.observed);
        EXPECT_FLOAT_EQ(cell.evidence, 0.f);
    }
}

TEST(OccupancyEvidence, EmptyScanAndInvalidOriginLeaveUnknown)
{
    TestGrid grid({20,5,5});
    grid.update({});
    const std::vector<MappingRay> rays{{{-10,10},{50,10},true}};
    grid.update(rays);
    for (const auto& cell : grid.cells()) EXPECT_FALSE(cell.observed);
    const auto before = grid.cells();
    updateOccupancyGrid(grid.data, rays, 0, 5, 5);
    for (std::size_t i=0; i<before.size(); ++i)
        EXPECT_EQ(grid.cells()[i].observed, before[i].observed);
}

TEST(OccupancyEvidence, ClassificationIncludesThresholds)
{
    EXPECT_EQ(classifyCell({0.7f,true}), CellState::Occupied);
    EXPECT_EQ(classifyCell({-0.7f,true}), CellState::Free);
    EXPECT_EQ(classifyCell({0.f,true}), CellState::Unknown);
    EXPECT_EQ(classifyCell({4.f,false}), CellState::Unknown);
}
