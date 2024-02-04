#include <gtest/gtest.h>
#include <reachset/data_structure/reach/reach_node.hpp>
#include "fwd/creach.h"
#include "geometry/geometry.h"
#include "mocks.h"

namespace fub_reachability_based_planner::test::test_driving_corridor {
TEST(LoncCCGraph, EdgeWeightsAreDrivableAreaLost) {
    // This metric allows us to use Dijkstra.
    // If we were looking for paths that maximize the drivable area (not lost) instead,
    // we would be looking for the longest, not shortest, path. This problem is NP-complete for general graphs.
    // The fact that our graph is an m-ary tree and each vertex of depth N represents a subset of the drivable area
    // at the discrete time step MAX_STEP - N allows us to "cheat" the problem.

    auto child = givenChildWithTwoConnectedParents();
    auto drivable_area = givenCorrespondingDrivableArea(child);
    auto child_graph_node = givenCorrespondingLonCCGraphNode(child, drivable_area);

    auto total_area_at_parent_step = drivable_area->at(0);
    auto edges = child_graph_node->getOutgoingEdges();

    for (auto & edge : edges) {
        double successor_area = fub_reachability_based_planner::geometry::getArea(edge.target->getReachableNodes());
        EXPECT_EQ(edge.weight, total_area_at_parent_step - successor_area);
    }
}
}  // namespace test::test_driving_corridor
