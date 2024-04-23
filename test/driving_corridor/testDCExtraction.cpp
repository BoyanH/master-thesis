#include <gtest/gtest.h>
#include "coroutine/collectors.h"
#include "driving_corridor/DrivingCorridorExtractor.h"
#include "geometry/geometry.h"
#include "mocks.h"

namespace fub_reachability_based_planner::test::test_driving_corridor {
const int THRESHOLD_PRE_DFS = 1000;

TEST(DCExtraction, OnlySingleDCFromConnectedDrivableArea) {
    auto child = givenChildWithTwoConnectedParents();
    auto analysis = givenCorrespondingReachabilityAnalysis(child);

    auto dc_generator = driving_corridor::DrivingCorridorExtractor::extractLongitudinal(analysis, THRESHOLD_PRE_DFS);
    auto driving_corridors = coroutine::Collectors::list(dc_generator);

    EXPECT_EQ(driving_corridors.size(), 1);
}

TEST(DCExtraction, DCsWithLargestDrivableAreaAreExtractedFirst) {
    auto child = givenChildWithTwoDisconnectedParents();
    auto analysis = givenCorrespondingReachabilityAnalysis(child);

    auto dc_generator = driving_corridor::DrivingCorridorExtractor::extractLongitudinal(analysis, THRESHOLD_PRE_DFS);
    auto driving_corridors = coroutine::Collectors::list(dc_generator);

    EXPECT_EQ(driving_corridors.size(), 2);

    // Expect corridors to be retrieved in largest-first order.
    auto first_corridor_parent_cc = driving_corridors.at(0).at(0);
    auto second_corridor_parent_cc = driving_corridors.at(1).at(0);
    EXPECT_GE(geometry::getArea(first_corridor_parent_cc), geometry::getArea(second_corridor_parent_cc));
}

TEST(DCExtraction, LatCorridorsHaveUniquePassingSide) {
    auto child = givenChildOfDiamondShapeReachGraph();
    auto analysis = givenCorrespondingReachabilityAnalysis(child);

    auto lon_dc_generator = driving_corridor::DrivingCorridorExtractor::extractLongitudinal(analysis, THRESHOLD_PRE_DFS);
    auto lon_dcs = coroutine::Collectors::list(lon_dc_generator);

    EXPECT_EQ(lon_dcs.size(), 1);

    std::vector<double> plan {0.5, 1.5, 2.5};
    auto lon_dc = lon_dcs.at(0);

    auto lat_dc_generator = driving_corridor::DrivingCorridorExtractor::extractLateral(lon_dc, plan, THRESHOLD_PRE_DFS);
    auto lat_dcs = coroutine::Collectors::list(lat_dc_generator);

    EXPECT_EQ(lat_dcs.size(), 2);
}

TEST(DCExtraction, PassingSideOfLateralCorridorsIsIrrelevantWhenNotInLongitudinalPlan) {
    // Same scenario as above, but note that the plan is now {0, 1, 2}
    // The hole is not in the plan, hence only one lateral DC.
    auto child = givenChildOfDiamondShapeReachGraph();
    auto analysis = givenCorrespondingReachabilityAnalysis(child);

    auto lon_dc_generator = driving_corridor::DrivingCorridorExtractor::extractLongitudinal(analysis, THRESHOLD_PRE_DFS);
    auto lon_dcs = coroutine::Collectors::list(lon_dc_generator);

    EXPECT_EQ(lon_dcs.size(), 1);

    std::vector<double> plan {0, 1, 2};
    auto lon_dc = lon_dcs.at(0);

    auto lat_dc_generator = driving_corridor::DrivingCorridorExtractor::extractLateral(lon_dc, plan, THRESHOLD_PRE_DFS);
    auto lat_dcs = coroutine::Collectors::list(lat_dc_generator);

    EXPECT_EQ(lat_dcs.size(), 1);
}
}  // namespace test::test_driving_corridor
