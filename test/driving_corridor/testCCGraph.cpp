#include <gtest/gtest.h>
#include <reachset/data_structure/reach/reach_node.hpp>
#include "fwd/creach.h"
#include "geometry/geometry.h"
#include "mocks.h"

namespace fub_reachability_based_planner::test::test_driving_corridor {
TEST(CCGraph, MetaTest_ParentNodesOfGivenChildCanBeRetrieved) {
    // Meta test of test utilities
    // Shows parent nodes of given child can be retrieved with child->vec_nodes_parent()
    const auto [child, child_graph_node] = givenChildWithTwoConnectedParents();
    EXPECT_EQ(child->vec_nodes_parent().size(), 2);
}

TEST(CCGraph, ParentReachableSetsAreChildConnectedComponents) {
    // The connected component graph is the reverse of the reachable set graph
    // in terms of parent-child relationships.

    const auto [child, child_graph_node] = givenChildWithTwoConnectedParents();

    EXPECT_TRUE(child_graph_node->isRoot());
    EXPECT_FALSE(child_graph_node->isLeaf());

    for (auto & edge : child_graph_node->getOutgoingEdges()) {
        auto child_in_graph = edge.target;

        EXPECT_TRUE(child_in_graph->isLeaf());
        EXPECT_FALSE(child_in_graph->isRoot());
    }
}

TEST(CCGraph, ChildWithTwoConnectedParentsHasSingleOutgoingEdge) {
    const auto [child, child_graph_node] = givenChildWithTwoConnectedParents();

    auto edges = child_graph_node->getOutgoingEdges();
    ASSERT_EQ(edges.size(), 1);

    auto graph_successor = edges.at(0).target;

    EXPECT_TRUE(graph_successor->isLeaf());
    EXPECT_FALSE(graph_successor->isRoot());
    EXPECT_EQ(graph_successor->getReachableNodes(), child->vec_nodes_parent());
}

TEST(CCGraph, ChildWithTwoDisconnectedParentsHasTwoOutgoingEdges) {
    const auto [child, child_graph_node] = givenChildWithTwoDisconnectedParents();
    auto edges = child_graph_node->getOutgoingEdges();

    ASSERT_EQ(edges.size(), 2);

    auto first_successor = edges.at(0).target;
    auto first_parent_node_vec = reach::ReachNodeList({child->vec_nodes_parent().at(0)});
    EXPECT_EQ(first_successor->getReachableNodes(), first_parent_node_vec);

    auto second_successor = edges.at(1).target;
    auto second_parent_node_vec = reach::ReachNodeList({child->vec_nodes_parent().at(1)});
    EXPECT_EQ(second_successor->getReachableNodes(), second_parent_node_vec);
}

TEST(CCGraph, ParentNodesAvailableAfterDestructionFromTheirChildren) {
    // This is because all children collectively own their parent.
    // Makes the Dijkstra implementation a lot easier, as backtracking
    // is as simple as following the parent pointers until the root is reached.

    reach::ReachNodeList child_reach_nodes;
    driving_corridor::CCGraphNodePtr graph_successor;

    // Make a scope so that child_grap_node is destroyed
    do {
        const auto [child, child_graph_node] = givenChildWithTwoConnectedParents();
        child_reach_nodes.emplace_back(child);

        auto edges = child_graph_node->getOutgoingEdges();
        graph_successor = edges.at(0).target;

        // parent relationship is correct
        ASSERT_EQ(graph_successor->getParentNode(), child_graph_node);
    } while (false);

    // Ensure child_graph_node can be retrieved from node's parent relationship
    auto child_graph_node = graph_successor->getParentNode();
    ASSERT_TRUE(child_graph_node);
    ASSERT_EQ(child_graph_node->getReachableNodes(), child_reach_nodes);
}

TEST(CCGraph, EdgeWeightsAreDrivableAreaLost) {
    // This metric allows us to use Dijkstra.
    // If we were looking for paths that maximize the drivable area (not lost) instead,
    // we would be looking for the longest, not shortest, path. This problem is NP-complete for general graphs.
    // The fact that our graph is an m-ary tree and each vertex of depth N represents a subset of the drivable area
    // at the discrete time step MAX_STEP - N allows us to "cheat" the problem.

    const auto [child, child_graph_node] = givenChildWithTwoDisconnectedParents();
    auto total_area_at_parent_step = givenCorrespondingDrivableArea()->at(0);
    auto edges = child_graph_node->getOutgoingEdges();

    for (auto & edge : edges) {
        double successor_area = fub_reachability_based_planner::geometry::getArea(edge.target->getReachableNodes());
        EXPECT_EQ(edge.weight, total_area_at_parent_step - successor_area);
    }
}
}  // namespace test::test_driving_corridor
