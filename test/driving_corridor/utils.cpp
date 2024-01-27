#include "utils.h"

namespace test::driving_corridor {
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
}  // namespace test::driving_corridor
