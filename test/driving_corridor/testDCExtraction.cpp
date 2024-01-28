#include <gtest/gtest.h>
#include "utils.h"
#include "driving_corridor/DrivingCorridorExtractor.h"
#include "coroutine/collectors.h"
#include "geometry/geometry.h"

namespace test::driving_corridor {
using namespace fub_reachability_based_planner::driving_corridor;
using namespace fub_reachability_based_planner::coroutine;
using namespace fub_reachability_based_planner::geometry;

TEST(DrivingCorridorExtract, Dummy) {
    auto analysis = givenReachabilityAnalysis();
    auto dc_generator = DrivingCorridorExtractor::extract(analysis);

    auto driving_corridors = Collectors::list(dc_generator);

    EXPECT_EQ(driving_corridors.size(), 2);

    // Expect corridors to be retrieved in largest-first order.
    auto first_corridor_parent_cc = driving_corridors.at(0).at(0);
    auto second_corridor_parent_cc = driving_corridors.at(1).at(0);
    EXPECT_GE(getArea(first_corridor_parent_cc), getArea(second_corridor_parent_cc));
}
}  // namespace fub_reachability_based_planner::driving_corridor
