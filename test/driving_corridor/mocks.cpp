#include "mocks.h"
#include <reachset/data_structure/reach/reach_node.hpp>
#include "geometry/geometry.h"

namespace fub_reachability_based_planner::test::test_driving_corridor {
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
    auto parent_two = createReachableNode(0, 2, 2, 3);
    auto child = createReachableNode(0, 0, 0, 0);

    addChild(parent_one, child);
    addChild(parent_two, child);

    return child;
}

reach::ReachNodePtr givenChildWithTwoDisconnectedParents() {
    auto parent_one = createReachableNode(0, 0, 2, 2);
    auto parent_two = createReachableNode(0, 3, 2, 4);
    auto child = createReachableNode(0, 0, 0, 0);

    addChild(parent_one, child);
    addChild(parent_two, child);

    return child;
}

std::shared_ptr<driving_corridor::LonCCGraphNode> givenCorrespondingLonCCGraphNode(const reach::ReachNodePtr & child) {
    return givenCorrespondingLonCCGraphNode(child, givenCorrespondingDrivableArea(child));
}

std::shared_ptr<driving_corridor::LonCCGraphNode> givenCorrespondingLonCCGraphNode(const reach::ReachNodePtr & child, std::shared_ptr<std::vector<double>> drivable_area) {
    return driving_corridor::LonCCGraphNode::root({child}, std::move(drivable_area));
}

std::shared_ptr<std::vector<double>> givenCorrespondingDrivableArea(const reach::ReachAnalysis & analysis) {
    // TODO: reuse existing functionality
    std::vector<double> drivable_area;

    for (auto & step : analysis) {
        double area = geometry::getArea(step.second);
        drivable_area.emplace_back(area);
    }

    return std::make_shared<std::vector<double>>(drivable_area);
}

std::shared_ptr<std::vector<double>> givenCorrespondingDrivableArea(const reach::ReachNodePtr & child) {
    return givenCorrespondingDrivableArea(givenCorrespondingReachabilityAnalysis(child));
}

reach::ReachAnalysis givenCorrespondingReachabilityAnalysis( const reach::ReachNodePtr & child) {
    reach::ReachAnalysis analysis;
    analysis.emplace(child->step, reach::ReachNodeList{child});

    std::stack<reach::ReachNodePtr> nodes;
    nodes.push(child);

    while (!nodes.empty()) {
        auto node = nodes.top();
        nodes.pop();

        for (auto & parent : node->vec_nodes_parent()) {
            analysis.emplace(parent->step, reach::ReachNodeList{});
            analysis.at(parent->step).emplace_back(parent);
            nodes.push(parent);
        }
    }

    return analysis;
}
}  // namespace test::test_driving_corridor
