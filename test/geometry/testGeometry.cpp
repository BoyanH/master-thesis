#include <gtest/gtest.h>
#include <reachset/data_structure/reach/reach_node.hpp>
#include "geometry/geometry.h"

namespace fub_reachability_based_planner::test::test_geometry {
reach::ReachNodePtr createReachableNode(double xl, double yl, double xh, double yh) {
    // ReachPolygon is defined in position-velocity domain. We don't care about velocities here, hence 0s.
    auto reach_polygon_lon = std::make_shared<reach::ReachPolygon>(xl, 0, xh, 0);
    auto reach_polygon_lat = std::make_shared<reach::ReachPolygon>(yl, 0, yh, 0);

    return std::make_shared<reach::ReachNode>(0, reach_polygon_lon, reach_polygon_lat);
}

TEST(GeometryOverlap, TwoOverlappingNodesOverlap) {
    reach::ReachNodeList reachable_nodes;
    reachable_nodes.emplace_back(createReachableNode(0, 0, 2, 2));
    reachable_nodes.emplace_back(createReachableNode(0, 1, 2, 3));

    auto overlap = geometry::getNodeOverlap(reachable_nodes);

    ASSERT_EQ(overlap.size(), 2);

    EXPECT_EQ(overlap.at(0), std::set<size_t>{1});
    EXPECT_EQ(overlap.at(1), std::set<size_t>{0});
}

TEST(GeometryOverlap, TwoTouchingNodesOverlap) {
    reach::ReachNodeList reachable_nodes;
    reachable_nodes.emplace_back(createReachableNode(0, 0, 2, 2));
    reachable_nodes.emplace_back(createReachableNode(0, 2, 2, 4));

    auto overlap = geometry::getNodeOverlap(reachable_nodes);

    ASSERT_EQ(overlap.size(), 2);

    EXPECT_EQ(overlap.at(0), std::set<size_t>{1});
    EXPECT_EQ(overlap.at(1), std::set<size_t>{0});
}

TEST(GeometryOverlap, TwoNonOverlappingNodesDoNotOverlap) {
    reach::ReachNodeList reachable_nodes;
    reachable_nodes.emplace_back(createReachableNode(0, 0, 2, 2));
    reachable_nodes.emplace_back(createReachableNode(0, 3, 2, 5));

    auto overlap = geometry::getNodeOverlap(reachable_nodes);

    // Note also that we don't receive an empty set when no overlaps are available,
    // the corresponding map key is entirely missing instead
    ASSERT_EQ(overlap.size(), 0);
}

TEST(GeometryOverlap, ThreeNodesWithOverlappingPair) {
    reach::ReachNodeList reachable_nodes;
    reachable_nodes.emplace_back(createReachableNode(0, 0, 2, 2));
    reachable_nodes.emplace_back(createReachableNode(0, 1, 2, 3));
    reachable_nodes.emplace_back(createReachableNode(0, 4, 2, 5));

    auto overlap = geometry::getNodeOverlap(reachable_nodes);

    ASSERT_EQ(overlap.size(), 2);

    EXPECT_EQ(overlap.at(0), std::set<size_t>{1});
    EXPECT_EQ(overlap.at(1), std::set<size_t>{0});
}

TEST(GeometryOverlap, TwoHorizontallyOverlappingNodesOverlap) {
    reach::ReachNodeList reachable_nodes;
    reachable_nodes.emplace_back(createReachableNode(0, 0, 2, 2));
    reachable_nodes.emplace_back(createReachableNode(2, 0, 4, 2));

    auto overlap = geometry::getNodeOverlap(reachable_nodes);

    ASSERT_EQ(overlap.size(), 2);

    EXPECT_EQ(overlap.at(0), std::set<size_t>{1});
    EXPECT_EQ(overlap.at(1), std::set<size_t>{0});
}

TEST(GeometryConnectedComponents, TwoOverlappingNodesFormOneConnectedComponent) {
    reach::ReachNodeList reachable_nodes;
    reachable_nodes.emplace_back(createReachableNode(0, 0, 2, 2));
    reachable_nodes.emplace_back(createReachableNode(0, 1, 2, 3));

    auto connected_components = geometry::getConnectedComponents(reachable_nodes);

    ASSERT_EQ(connected_components.size(), 1);
    EXPECT_EQ(connected_components.at(0), reachable_nodes);
}

TEST(GeometryConnectedComponents, TwoNonOverllappingNodesFormTwoConnectedComponents) {
    reach::ReachNodeList reachable_nodes;
    reachable_nodes.emplace_back(createReachableNode(0, 0, 2, 2));
    reachable_nodes.emplace_back(createReachableNode(0, 3, 2, 5));

    auto connected_components = geometry::getConnectedComponents(reachable_nodes);

    ASSERT_EQ(connected_components.size(), 2);
    EXPECT_EQ(connected_components.at(0), std::vector({reachable_nodes.at(0)}));
    EXPECT_EQ(connected_components.at(1), std::vector({reachable_nodes.at(1)}));
}

TEST(GeometryConnectedComponents, ThreeNodesWithTwoOverlapsFormASingleConnectedComponent) {
    reach::ReachNodeList reachable_nodes;
    reachable_nodes.emplace_back(createReachableNode(0, 0, 2, 2));
    reachable_nodes.emplace_back(createReachableNode(0, 2, 2, 4));
    reachable_nodes.emplace_back(createReachableNode(0, 4, 2, 6));

    auto connected_components = geometry::getConnectedComponents(reachable_nodes);

    ASSERT_EQ(connected_components.size(), 1);
    EXPECT_EQ(connected_components.at(0), reachable_nodes);
}

TEST(GeometryConnectedComponents, EmptyNodesAreNotConnected) {
    // That *might* cause problems! But definition is probably correct...
    reach::ReachNodeList reachable_nodes;
    reachable_nodes.emplace_back(createReachableNode(0, 0, 0, 0));
    reachable_nodes.emplace_back(createReachableNode(0, 0, 0, 0));

    auto connected_components = geometry::getConnectedComponents(reachable_nodes);

    ASSERT_EQ(connected_components.size(), 2);
}

TEST(GeometryGetArea, AreaIsDeterminedFromExtrema) {
    // I.e. not from any vertices of the polygons within a reachable node,
    // but from p_lon_min(), ...
    auto node = createReachableNode(0, 0, 2, 3);
    double area = geometry::getArea(reach::ReachNodeList({node}));

    EXPECT_EQ(area, 6);
}

TEST(GeometryArea, AreaIsSumOfIndividualAreas) {
    reach::ReachNodeList reachable_nodes;
    // Note that these sets are equal
    reachable_nodes.emplace_back(createReachableNode(0, 0, 2, 3));
    reachable_nodes.emplace_back(createReachableNode(0, 0, 2, 3));

    // The area is simply the sum of the individual areas!
    double area = geometry::getArea(reachable_nodes);
    EXPECT_EQ(area, 12);
}

TEST(GeometryArea, LateralLengthIsSumOfIndividualLengths) {
    reach::ReachNodeList reachable_nodes;
    // Note that these sets are equal
    reachable_nodes.emplace_back(createReachableNode(0, 0, 2, 3));
    reachable_nodes.emplace_back(createReachableNode(0, 0, 2, 3));

    // The length is simply the sum of the individual lengths!
    double length = geometry::getLateralLength(reachable_nodes);
    EXPECT_EQ(length, 6);
}
}  // namespace fub_reachability_based_planner::test::test_geometry
