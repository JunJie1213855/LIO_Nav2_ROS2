#include "planner.h"

#include <cmath>
#include <gtest/gtest.h>

namespace
{
using hgvd::Cell;
using hgvd::Planner;

TEST(Planner, ContinuesExploringWithoutVoronoiSamples)
{
  constexpr int width = 11, height = 6;
  std::vector<int8_t> grid(width * height, -1);
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      if (x < 4 || x >= 8) {grid[y * width + x] = 0;}
    }
  }
  Planner planner({});
  planner.update_map(width, height, 0.2, grid);
  const Cell robot{1, 2};
  ASSERT_TRUE(planner.update(robot));
  EXPECT_TRUE(planner.samples().empty());
  EXPECT_FALSE(planner.reachable({8, 2}));
  EXPECT_TRUE(planner.has_frontiers());
  auto targets = planner.viewpoints(robot, 1.0, 2.0, 0.35, {});
  ASSERT_FALSE(targets.empty());
  for (const auto & [target, score] : planner.scores(robot, 0, targets)) {
    EXPECT_EQ(target.x, 3);
    EXPECT_TRUE(std::isfinite(score));
  }
  EXPECT_TRUE(planner.viewpoints(robot, 1.0, 2.0, 100.0, {}).empty());
  EXPECT_TRUE(planner.has_frontiers());
}

TEST(Planner, FiltersUnknownRegionsByCellCountAndRechecksAfterMapUpdates)
{
  constexpr int width = 14, height = 8;
  std::vector<int8_t> grid(width * height, 0);
  // Two small patches touch diagonally. The separate four-cell patch meets the threshold.
  for (const Cell cell : {Cell{2, 1}, Cell{2, 2}, Cell{3, 3}, Cell{3, 4},
                          Cell{9, 2}, Cell{10, 2}, Cell{9, 3}, Cell{10, 3}}) {
    grid[cell.y * width + cell.x] = -1;
  }
  hgvd::Config config;
  config.min_unknown_region_cells = 4;
  Planner planner(config);
  const Cell robot{0, 0}, small_frontier{1, 1}, large_frontier{8, 2};
  planner.update_map(width, height, 0.2, grid);
  ASSERT_TRUE(planner.update(robot));
  EXPECT_EQ(planner.grid(), grid);
  EXPECT_TRUE(planner.reachable(small_frontier));
  EXPECT_FALSE(planner.valid_exploration_goal(small_frontier));
  EXPECT_TRUE(planner.valid_exploration_goal(large_frontier));
  const auto targets = planner.viewpoints(robot, 0.0, 0.0, 0.0, {});
  ASSERT_FALSE(targets.empty());
  for (const auto target : targets) {EXPECT_GE(target.x, 8);}

  grid[3 * width + 10] = 0;
  planner.update_map(width, height, 0.2, grid);
  ASSERT_TRUE(planner.update(robot));
  EXPECT_FALSE(planner.valid_exploration_goal(large_frontier));
  EXPECT_FALSE(planner.has_frontiers());
  EXPECT_TRUE(planner.viewpoints(robot, 0.0, 0.0, 0.0, {}).empty());

  config.min_unknown_region_cells = 0;
  Planner unfiltered(config);
  unfiltered.update_map(width, height, 0.2, grid);
  ASSERT_TRUE(unfiltered.update(robot));
  EXPECT_TRUE(unfiltered.has_frontiers());
}

TEST(Planner, RejectsSingleCellWallGapWithObstacleClearance)
{
  constexpr int width = 16, height = 12;
  std::vector<int8_t> grid(width * height, 0);
  for (int y = 0; y < height; ++y) {
    grid[y * width + 6] = y < 7 && y != 2 ? 100 : 0;
    for (int x = 7; x < width; ++x) {grid[y * width + x] = -1;}
  }
  const Cell robot{2, 4}, narrow_gap{6, 2}, wide_frontier{6, 9};
  Planner unfiltered({});
  unfiltered.update_map(width, height, 0.1, grid);
  ASSERT_TRUE(unfiltered.update(robot));
  EXPECT_TRUE(unfiltered.valid_exploration_goal(narrow_gap));

  hgvd::Config config;
  config.clearance = 0.25;
  Planner planner(config);
  planner.update_map(width, height, 0.1, grid);
  ASSERT_TRUE(planner.update(robot));
  EXPECT_FALSE(planner.valid_exploration_goal(narrow_gap));
  EXPECT_TRUE(planner.valid_exploration_goal(wide_frontier));
  EXPECT_EQ(planner.grid(), grid);
}

TEST(Planner, SamplesAndRebuildsAgainstChangedRectangularMap)
{
  constexpr int width = 24, height = 11;
  std::vector<int8_t> grid(width * height, 0);
  for (int x = 0; x < width; ++x) {
    grid[x] = grid[(height - 1) * width + x] = 100;
  }
  Planner planner({});
  planner.update_map(width, height, 0.2, grid);
  ASSERT_TRUE(planner.update({2, 5}));
  ASSERT_FALSE(planner.samples().empty());
  const auto before = planner.topology_revision();
  ASSERT_TRUE(planner.update({3, 5}));
  EXPECT_EQ(planner.topology_revision(), before);
  ASSERT_TRUE(planner.update({21, 5}));
  EXPECT_GT(planner.topology_revision(), before);
  for (const auto & sample : planner.samples()) {
    EXPECT_TRUE(planner.reachable(sample.cell));
    EXPECT_GE(sample.radius, 2.0);
  }
  for (int y = 0; y < height; ++y) {grid[y * width + 16] = 100;}
  planner.update_map(width, height, 0.2, grid);
  ASSERT_TRUE(planner.update({21, 5}));
  EXPECT_FALSE(planner.reachable({2, 5}));
  for (const auto & sample : planner.samples()) {EXPECT_GT(sample.cell.x, 16);}
}

TEST(Planner, FindsAReachableRouteAroundAnOccludingWall)
{
  constexpr int width = 15, height = 11;
  std::vector<int8_t> grid(width * height, 0);
  for (int y = 0; y < height - 1; ++y) {grid[y * width + 7] = 100;}
  Planner planner({});
  planner.update_map(width, height, 1.0, grid);
  const Cell robot{2, 2}, target{12, 2};
  ASSERT_TRUE(planner.update(robot));
  EXPECT_TRUE(planner.reachable(target));
  EXPECT_GT(planner.scores(robot, 0, {target}).at(target), 10);
  grid[(height - 1) * width + 7] = 100;
  planner.update_map(width, height, 1.0, grid);
  ASSERT_TRUE(planner.update(robot));
  EXPECT_FALSE(planner.reachable(target));
  EXPECT_EQ(planner.scores(robot, 0, {target}).at(target), INFINITY);
}

TEST(Planner, RecoversAnUnknownRobotCellWithinRadiusWithoutCrossingWalls)
{
  Planner planner({});
  std::vector<int8_t> grid{0, 100, -1, -1, 0, 0};
  planner.update_map(6, 1, 0.05, grid);
  const Cell pose{2, 0}, expected{4, 0};
  EXPECT_FALSE(planner.start_cell(pose, 2, 0, 0.09));
  EXPECT_FALSE(planner.start_cell({1, 0}, 1, 0, 0.25));
  EXPECT_FALSE(planner.start_cell({-1, 0}, -1, 0, 0.25));
  const auto anchor = planner.start_cell(pose, 2, 0, 0.25);
  ASSERT_TRUE(anchor);
  EXPECT_EQ(*anchor, expected);
  ASSERT_TRUE(planner.update(*anchor));
  EXPECT_FALSE(planner.reachable({0, 0}));
  EXPECT_FALSE(planner.reachable(pose));
}
}  // namespace
