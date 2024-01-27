#include <gtest/gtest.h>
#include <reachset/data_structure/reach/reach_node.hpp>
#include "geometry/geometry.h"

namespace fub_reachability_based_planner::geometry {
reach::ReachNodePtr createReachableNode(double xl, double yl, double xh, double yh) {
    // ReachPolygon is defined in position-velocity domain. We don't care about velocities here, hence 0s.
    auto reach_polygon_lon = std::make_shared<reach::ReachPolygon>(xl, 0, xh, 0);
    auto reach_polygon_lat = std::make_shared<reach::ReachPolygon>(yl, 0, yh, 0);

    return std::make_shared<reach::ReachNode>(0, reach_polygon_lon, reach_polygon_lat);
}

TEST(GeometryOverlap, TwoOverlappingNodesOverlap) {
    std::vector<reach::ReachNodePtr> reachable_nodes;
    reachable_nodes.emplace_back(createReachableNode(0, 0, 2, 2));
    reachable_nodes.emplace_back(createReachableNode(0, 1, 2, 3));

    std::map<int, std::set<int>> overlap = geometry::getNodeOverlap(reachable_nodes);

    ASSERT_EQ(overlap.size(), 2);

    EXPECT_EQ(overlap.at(0), std::set{1});
    EXPECT_EQ(overlap.at(1), std::set{0});
}

TEST(GeometryOverlap, TwoTouchingNodesOverlap) {
    std::vector<reach::ReachNodePtr> reachable_nodes;
    reachable_nodes.emplace_back(createReachableNode(0, 0, 2, 2));
    reachable_nodes.emplace_back(createReachableNode(0, 2, 2, 4));

    std::map<int, std::set<int>> overlap = geometry::getNodeOverlap(reachable_nodes);

    ASSERT_EQ(overlap.size(), 2);

    EXPECT_EQ(overlap.at(0), std::set{1});
    EXPECT_EQ(overlap.at(1), std::set{0});
}

TEST(GeometryOverlap, TwoNonOverlappingNodesDoNotOverlap) {
    std::vector<reach::ReachNodePtr> reachable_nodes;
    reachable_nodes.emplace_back(createReachableNode(0, 0, 2, 2));
    reachable_nodes.emplace_back(createReachableNode(0, 3, 2, 5));

    std::map<int, std::set<int>> overlap = geometry::getNodeOverlap(reachable_nodes);

    // Note also that we don't receive an empty set when no overlaps are available,
    // the corresponding map key is entirely missing instead
    ASSERT_EQ(overlap.size(), 0);
}

TEST(GeometryOverlap, ThreeNodesWithOverlappingPair) {
    std::vector<reach::ReachNodePtr> reachable_nodes;
    reachable_nodes.emplace_back(createReachableNode(0, 0, 2, 2));
    reachable_nodes.emplace_back(createReachableNode(0, 1, 2, 3));
    reachable_nodes.emplace_back(createReachableNode(0, 4, 2, 5));

    std::map<int, std::set<int>> overlap = geometry::getNodeOverlap(reachable_nodes);

    ASSERT_EQ(overlap.size(), 2);

    EXPECT_EQ(overlap.at(0), std::set{1});
    EXPECT_EQ(overlap.at(1), std::set{0});
}

TEST(GeometryOverlap, TwoHorizontallyOverlappingNodesOverlap) {
    std::vector<reach::ReachNodePtr> reachable_nodes;
    reachable_nodes.emplace_back(createReachableNode(0, 0, 2, 2));
    reachable_nodes.emplace_back(createReachableNode(2, 0, 4, 2));

    std::map<int, std::set<int>> overlap = geometry::getNodeOverlap(reachable_nodes);

    ASSERT_EQ(overlap.size(), 2);

    EXPECT_EQ(overlap.at(0), std::set{1});
    EXPECT_EQ(overlap.at(1), std::set{0});
}

TEST(GeometryConnectedComponents, TwoOverlappingNodesFormOneConnectedComponent) {
    std::vector<reach::ReachNodePtr> reachable_nodes;
    reachable_nodes.emplace_back(createReachableNode(0, 0, 2, 2));
    reachable_nodes.emplace_back(createReachableNode(0, 1, 2, 3));

    std::vector<std::vector<int>> connected_components = geometry::getConnectedComponents(reachable_nodes);

    ASSERT_EQ(connected_components.size(), 1);
    EXPECT_EQ(connected_components.at(0), std::vector<int>({0, 1}));
}

TEST(GeometryConnectedComponents, TwoNonOverllappingNodesFormTwoConnectedComponents) {
    std::vector<reach::ReachNodePtr> reachable_nodes;
    reachable_nodes.emplace_back(createReachableNode(0, 0, 2, 2));
    reachable_nodes.emplace_back(createReachableNode(0, 3, 2, 5));

    std::vector<std::vector<int>> connected_components = geometry::getConnectedComponents(reachable_nodes);

    ASSERT_EQ(connected_components.size(), 2);
    EXPECT_EQ(connected_components.at(0), std::vector<int>({0}));
    EXPECT_EQ(connected_components.at(1), std::vector<int>({1}));
}

TEST(GeometryConnectedComponents, ThreeNodesWithTwoOverlapsFormASingleConnectedComponent) {
    std::vector<reach::ReachNodePtr> reachable_nodes;
    reachable_nodes.emplace_back(createReachableNode(0, 0, 2, 2));
    reachable_nodes.emplace_back(createReachableNode(0, 2, 2, 4));
    reachable_nodes.emplace_back(createReachableNode(0, 4, 2, 6));

    std::vector<std::vector<int>> connected_components = geometry::getConnectedComponents(reachable_nodes);

    ASSERT_EQ(connected_components.size(), 1);
    EXPECT_EQ(connected_components.at(0), std::vector<int>({0, 1, 2}));
}

TEST(GeometryGetArea, AreaIsDeterminedFromExtrema) {
    auto node = createReachableNode(0, 0, 2, 3);
    double area = getArea(std::vector<reach::ReachNodePtr>({node}));

    EXPECT_EQ(area, 6);
}

TEST(GeometryArea, AreaIsSumOfIndividualAreas) {
    std::vector<reach::ReachNodePtr> reachable_nodes;
    // Note that these sets are equal
    reachable_nodes.emplace_back(createReachableNode(0, 0, 2, 3));
    reachable_nodes.emplace_back(createReachableNode(0, 0, 2, 3));

    // The area is simply the sum of the individual areas!
    double area = getArea(reachable_nodes);
    EXPECT_EQ(area, 12);
}
}  // namespace fub_reachability_based_planner::geometry
