#include <gtest/gtest.h>
#include "utils.h"
#include "driving_corridor/DrivingCorridorExtractor.h"

namespace test::driving_corridor {
using namespace fub_reachability_based_planner::driving_corridor;

TEST(DrivingCorridorExtract, Dummy) {
    auto child = givenChildWithTwoDisconnectedParents();
    auto final_nodes = std::vector<reach::ReachNodePtr>({child});
    auto dc_generator = DrivingCorridorExtractor::extract(final_nodes);

    int n = 0;
    for (auto & dc : dc_generator) {
        n++;
    }

    EXPECT_EQ(n, 2);
}
}  // namespace fub_reachability_based_planner::driving_corridor
