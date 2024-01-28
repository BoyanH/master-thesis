#include "utils.h"
#include "geometry/geometry.h"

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

std::tuple<reach::ReachNodePtr, std::shared_ptr<fub_reachability_based_planner::driving_corridor::LonCCGraphNode>>
givenChildWithTwoConnectedParents() {
    auto parent_one = createReachableNode(0, 0, 2, 2);
    auto parent_two = createReachableNode(0, 2, 2, 3);
    auto child = createReachableNode(0, 0, 0, 0);

    addChild(parent_one, child);
    addChild(parent_two, child);

    auto dc = givenCorrespondingDrivableArea();
    auto cc_graph_node = fub_reachability_based_planner::driving_corridor::LonCCGraphNode::root({child}, dc);

    return {child, cc_graph_node};
}

std::tuple<reach::ReachNodePtr, std::shared_ptr<fub_reachability_based_planner::driving_corridor::LonCCGraphNode>>
givenChildWithTwoDisconnectedParents() {
    auto parent_one = createReachableNode(0, 0, 2, 2);
    auto parent_two = createReachableNode(0, 3, 2, 4);
    auto child = createReachableNode(0, 0, 0, 0);

    addChild(parent_one, child);
    addChild(parent_two, child);

    auto dc = givenCorrespondingDrivableArea();
    auto cc_graph_node = fub_reachability_based_planner::driving_corridor::LonCCGraphNode::root({child}, dc);

    return {child, cc_graph_node};
}

std::shared_ptr<std::vector<double>> givenCorrespondingDrivableArea() {
    // TODO: this can actually compute the are or use a function that does
    // True for both cases above
    std::vector<double> dc{6, 0};
    return std::make_shared<std::vector<double>>(dc);
}

std::map<int, std::vector<reach::ReachNodePtr>> givenReachabilityAnalysis() {
    // TODO: this function can specifiy which of the two givens above to use and convert to reachability analysis
    const auto [child, child_graph_node] = givenChildWithTwoDisconnectedParents();

    std::map<int, std::vector<reach::ReachNodePtr>> analysis;
    analysis.emplace(0, child->vec_nodes_parent());
    analysis.emplace(1, child_graph_node->getReachableNodes());
    return analysis;
}
}  // namespace test::driving_corridor
