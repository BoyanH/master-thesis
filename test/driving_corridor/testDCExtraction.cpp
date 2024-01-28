#include <gtest/gtest.h>
#include "utils.h"
#include "driving_corridor/DrivingCorridorExtractor.h"
#include "coroutine/collectors.h"

namespace test::driving_corridor {
using namespace fub_reachability_based_planner::driving_corridor;
using namespace fub_reachability_based_planner::coroutine;

TEST(DrivingCorridorExtract, Dummy) {
    const auto [child, child_graph_node] = givenChildWithTwoConnectedParents();
    auto final_nodes = std::vector<reach::ReachNodePtr>({child});
    // TODO: The DrivingCorridorExtractor would now probably work on the reachable sets?
    auto dc_generator = DrivingCorridorExtractor::extract(final_nodes);

    auto driving_corridors = Collectors::list(dc_generator);

    // TODO: fails, not implemented properly yet
    EXPECT_EQ(driving_corridors.size(), 2);
}
}  // namespace fub_reachability_based_planner::driving_corridor
