#include <gtest/gtest.h>
#include <reachset/data_structure/reach/reach_node.hpp>
#include "driving_corridor/LonCCGraphNode.h"

namespace fub_reachability_based_planner::driving_corridor {
reach::ReachNodePtr createReachableNode(double xl, double yl, double xh, double yh) {
    // ReachPolygon is defined in position-velocity domain. We don't care about velocities here, hence 0s.
    auto reach_polygon_lon = std::make_shared<reach::ReachPolygon>(xl, 0, xh, 0);
    auto reach_polygon_lat = std::make_shared<reach::ReachPolygon>(yl, 0, yh, 0);

    return std::make_shared<reach::ReachNode>(0, reach_polygon_lon, reach_polygon_lat);
}

void addChild(const reach::ReachNodePtr & parent, const reach::ReachNodePtr & child) {
    // A child of a ReachNode parent is a node that is accessible from the parent
    // in a later timestep.
    child->step = parent->step + 1;

    // Add both links, as this isn't done by CommonRoad-Reach
    parent->add_child_node(child);
    child->add_parent_node(parent);
}

reach::ReachNodePtr givenChildWithTwoConnectedParents() {
    auto parent_one = createReachableNode(0, 0, 2, 2);
    auto parent_two = createReachableNode(0, 1, 2, 3);
    auto child = createReachableNode(0, 0, 0, 0);

    addChild(parent_one, child);
    addChild(parent_two, child);

    return child;
}

reach::ReachNodePtr givenChildWithTwoDisconnectedParents() {
    auto parent_one = createReachableNode(0, 0, 2, 2);
    auto parent_two = createReachableNode(0, 3, 2, 5);
    auto child = createReachableNode(0, 0, 0, 0);

    addChild(parent_one, child);
    addChild(parent_two, child);

    return child;
}

TEST(DCGraph, MetaTest_ParentNodesCanBeRetrieved) {
    auto child = givenChildWithTwoConnectedParents();
    EXPECT_EQ(child->vec_nodes_parent().size(), 2);
}

TEST(DCGraph, ChildWithTwoConnectedParentsHasSingleOutgoingEdge) {
    auto child = givenChildWithTwoConnectedParents();
    auto child_graph_node = LonCCGraphNode::root(std::vector<reach::ReachNodePtr>({child}));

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
    auto child = givenChildWithTwoDisconnectedParents();
    auto child_graph_node = LonCCGraphNode::root(std::vector<reach::ReachNodePtr>({child}));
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
    auto child = givenChildWithTwoConnectedParents();
    auto child_reach_nodes = std::vector<reach::ReachNodePtr>({child});
    std::shared_ptr<CCGraphNode> graph_successor;

    // Make a scope so that child_grap_node is destroyed
    do {
        auto child_graph_node = LonCCGraphNode::root(child_reach_nodes);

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
}  // namespace fub_reachability_based_planner::driving_corridor
