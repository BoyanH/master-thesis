#include <gtest/gtest.h>
#include "driving_corridor/LonCCGraphNode.h"
#include "geometry/geometry.h"
#include "utils.h"

namespace test::driving_corridor {

// TODO: is this ok in tests?
using namespace fub_reachability_based_planner::driving_corridor;

TEST(DCGraph, MetaTest_ParentNodesCanBeRetrieved) {
    const auto [child, child_graph_node] = givenChildWithTwoConnectedParents();
    EXPECT_EQ(child->vec_nodes_parent().size(), 2);
}

TEST(DCGraph, ChildWithTwoConnectedParentsHasSingleOutgoingEdge) {
    const auto [child, child_graph_node] = givenChildWithTwoConnectedParents();

    EXPECT_TRUE(child_graph_node->isRoot());
    EXPECT_FALSE(child_graph_node->isLeaf());

    auto edges = child_graph_node->getOutgoingEdges();

    ASSERT_EQ(edges.size(), 1);

    auto graph_successor = edges.at(0).target;
    EXPECT_TRUE(graph_successor->isLeaf());
    EXPECT_FALSE(graph_successor->isRoot());
    EXPECT_EQ(graph_successor->getReachableNodes(), child->vec_nodes_parent());
}

TEST(DCGraph, ChildWithTwoDisconnectedParentsHasTwoOutgoingEdges) {
    const auto [child, child_graph_node] = givenChildWithTwoDisconnectedParents();
    auto edges = child_graph_node->getOutgoingEdges();

    ASSERT_EQ(edges.size(), 2);

    auto first_successor = edges.at(0).target;
    auto first_parent_node_vec = std::vector<reach::ReachNodePtr>({child->vec_nodes_parent().at(0)});
    EXPECT_EQ(first_successor->getReachableNodes(), first_parent_node_vec);

    auto second_successor = edges.at(1).target;
    auto second_parent_node_vec = std::vector<reach::ReachNodePtr>({child->vec_nodes_parent().at(1)});
    EXPECT_EQ(second_successor->getReachableNodes(), second_parent_node_vec);
}

TEST(DCGraph, ParentNodesAvailableAfterDestruction) {
    std::vector<reach::ReachNodePtr> child_reach_nodes;
    std::shared_ptr<CCGraphNode> graph_successor;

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

TEST(DCGraph, EdgeWeightsAreDrivableAreaLost) {
    const auto [child, child_graph_node] = givenChildWithTwoDisconnectedParents();
    auto total_area_at_parent_step = givenCorrespondingDrivableArea()->at(0);
    auto edges = child_graph_node->getOutgoingEdges();

    for (auto & edge : edges) {
        double successor_area = fub_reachability_based_planner::geometry::getArea(edge.target->getReachableNodes());
        EXPECT_EQ(edge.weight, total_area_at_parent_step - successor_area);
    }
}
}  // namespace test::driving_corridor
