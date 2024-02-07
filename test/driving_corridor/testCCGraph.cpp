#include <gtest/gtest.h>
#include <reachset/data_structure/reach/reach_node.hpp>
#include "fwd/creach.h"
#include "mocks.h"

namespace fub_reachability_based_planner::test::test_driving_corridor {
TEST(CCGraph, MetaTest_ParentNodesOfGivenChildCanBeRetrieved) {
    // Meta test of test utilities
    // Shows parent nodes of given child can be retrieved with child->vec_nodes_parent()

    auto child = givenChildWithTwoConnectedParents();

    EXPECT_EQ(child->vec_nodes_parent().size(), 2);
}

TEST(CCGraph, ParentReachableSetsAreChildConnectedComponents) {
    // The connected component graph is the reverse of the reachable set graph
    // in terms of parent-child relationships.

    auto child = givenChildWithTwoConnectedParents();
    auto parents = child->vec_nodes_parent();
    auto child_graph_node = givenCorrespondingLonCCGraphNode(child);

    // Outgoing edges are edges to children in the CCGraph
    auto parent_graph_node = child_graph_node->getOutgoingEdges().front().target;

    EXPECT_EQ(parent_graph_node->getParentNode(), child_graph_node);
    EXPECT_EQ(parent_graph_node->getReachableNodes(), parents);
}

TEST(CCGraph, GraphRootRepresentsAFakeReachNodeWithEdgesToAllFinalNodes) {
    auto child = givenChildWithTwoDisconnectedParents();
    auto child_graph_root = givenCorrespondingLonCCGraphNodeRoot({child});

    // The root's nodes are not the given ones
    EXPECT_NE(child_graph_root->getReachableNodes(), reach::ReachNodeList{child});
    // But their parents are
    EXPECT_EQ(child_graph_root->getReachableNodes().front()->vec_nodes_parent(), reach::ReachNodeList{child});
}

TEST(CCGraph, GraphRootHasEdgesToConnectedComponents) {
    // A child as final nodes is one connected component of itself
    auto child = givenChildWithTwoDisconnectedParents();
    auto child_graph_root = givenCorrespondingLonCCGraphNodeRoot({child});
    auto child_root_edges = child_graph_root->getOutgoingEdges();

    ASSERT_EQ(child_root_edges.size(), 1);
    EXPECT_EQ(child_root_edges.front().target->getReachableNodes(), reach::ReachNodeList{child});

    // Its disconnected parents are two connected components available from the graph root
    auto parents = child->vec_nodes_parent();
    auto parents_graph_root = givenCorrespondingLonCCGraphNodeRoot(parents);
    auto parents_root_edges = parents_graph_root->getOutgoingEdges();

    ASSERT_EQ(parents_root_edges.size(), 2);
    ASSERT_EQ(parents_root_edges.at(0).target->getReachableNodes(), reach::ReachNodeList{parents.at(0)});
    ASSERT_EQ(parents_root_edges.at(1).target->getReachableNodes(), reach::ReachNodeList{parents.at(1)});
}

TEST(CCGraph, Meta_ChildNodeAvailableForConvenienceInTheseTests) {
    auto child = givenChildWithTwoDisconnectedParents();
    // The root node in the graph
    auto child_graph_root = givenCorrespondingLonCCGraphNodeRoot({child});
    // The node corresponding to `child` reachable node in the graph, i.e. the first and only connected component.
    auto child_graph_node = givenCorrespondingLonCCGraphNode(child);

    EXPECT_TRUE(child_graph_root->isRoot());
    EXPECT_FALSE(child_graph_node->isRoot());

    // The first neighbour of the root node is essentially the child node
    auto root_edges = child_graph_root->getOutgoingEdges();
    ASSERT_EQ(root_edges.size(), 1);
    auto first_root_neighbour = root_edges.front().target;
    EXPECT_EQ(first_root_neighbour->getReachableNodes(), child_graph_node->getReachableNodes());

    // BUT, as helper methods are different, it's not the same instance.
    EXPECT_NE(first_root_neighbour, child_graph_node);
}

TEST(CCGraph, ChildWithTwoConnectedParentsHasSingleOutgoingEdge) {
    auto child = givenChildWithTwoConnectedParents();
    auto child_graph_node = givenCorrespondingLonCCGraphNode(child);

    auto edges = child_graph_node->getOutgoingEdges();
    ASSERT_EQ(edges.size(), 1);

    auto graph_successor = edges.at(0).target;

    EXPECT_TRUE(graph_successor->isLeaf());
    EXPECT_FALSE(graph_successor->isRoot());
    EXPECT_EQ(graph_successor->getReachableNodes(), child->vec_nodes_parent());
}

TEST(CCGraph, ChildWithTwoDisconnectedParentsHasTwoOutgoingEdges) {
    auto child = givenChildWithTwoDisconnectedParents();
    auto child_graph_node = givenCorrespondingLonCCGraphNode(child);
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

    auto child = givenChildWithTwoConnectedParents();
    driving_corridor::CCGraphNodePtr graph_successor;

    // Make a scope so that child_grap_node is destroyed
    do {
        const auto child_graph_node = givenCorrespondingLonCCGraphNode(child);

        auto edges = child_graph_node->getOutgoingEdges();
        graph_successor = edges.at(0).target;

        // parent relationship is correct
        ASSERT_EQ(graph_successor->getParentNode(), child_graph_node);
    } while (false);

    // Ensure child_graph_node can be retrieved from node's parent relationship
    auto child_graph_node = graph_successor->getParentNode();
    ASSERT_TRUE(child_graph_node);
    ASSERT_EQ(child_graph_node->getReachableNodes(), reach::ReachNodeList{child});
}

TEST(CCGraph, CCGraphChildrenAreUnique) {
    // Both children lead to the same parent and both are in the same connected component.
    // The graph should handle this case and use only one reference to the parent.

    auto children = givenTwoConnectedChildrenWithSameParent();
    auto children_graph_root = givenCorrespondingLonCCGraphNodeRoot(children);

    ASSERT_EQ(children_graph_root->getOutgoingEdges().size(), 1);

    auto child_graph_node = children_graph_root->getOutgoingEdges().front().target;

    ASSERT_EQ(child_graph_node->getOutgoingEdges().size(), 1);

    auto parent_graph_node = child_graph_node->getOutgoingEdges().front().target;

    ASSERT_TRUE(parent_graph_node->isLeaf());

    // THAT is the main case we're testing! Assertions above just help with readability, I hope.
    EXPECT_EQ(parent_graph_node->getReachableNodes().size(), 1);
}
}  // namespace test::test_driving_corridor
