#include <gtest/gtest.h>
#include "coroutine/collectors.h"
#include "driving_corridor/DrivingCorridorExtractor.h"
#include "geometry/geometry.h"
#include "utils.h"

namespace test::test_driving_corridor {
namespace coroutine = fub_reachability_based_planner::coroutine;
namespace geometry = fub_reachability_based_planner::geometry;

TEST(DCExtraction, OnlySingleDCFromConnectedDrivableArea) {
    auto analysis = givenReachabilityAnalysis(givenChildWithTwoConnectedParents);
    auto dc_generator = driving_corridor::DrivingCorridorExtractor::extractLongitudinal(analysis);
    auto driving_corridors = coroutine::Collectors::list(dc_generator);

    EXPECT_EQ(driving_corridors.size(), 1);
}

TEST(DCExtraction, DCsWithLargestDrivableAreaAreExtractedFirst) {
    auto analysis = givenReachabilityAnalysis(givenChildWithTwoDisconnectedParents);
    auto dc_generator = driving_corridor::DrivingCorridorExtractor::extractLongitudinal(analysis);

    auto driving_corridors = coroutine::Collectors::list(dc_generator);

    EXPECT_EQ(driving_corridors.size(), 2);

    // Expect corridors to be retrieved in largest-first order.
    auto first_corridor_parent_cc = driving_corridors.at(0).at(0);
    auto second_corridor_parent_cc = driving_corridors.at(1).at(0);
    EXPECT_GE(geometry::getArea(first_corridor_parent_cc), geometry::getArea(second_corridor_parent_cc));
}
}  // namespace test::test_driving_corridor
