#include "mocks.h"
#include <reachset/data_structure/reach/reach_node.hpp>
#include <utility>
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
    auto child = createReachableNode(0, 0, 2, 3);

    addChild(parent_one, child);
    addChild(parent_two, child);

    return child;
}

reach::ReachNodePtr givenChildWithTwoDisconnectedParents() {
    auto parent_one = createReachableNode(0, 0, 2, 2);
    auto parent_two = createReachableNode(0, 3, 2, 4);
    auto child = createReachableNode(0, 0, 2, 4);

    addChild(parent_one, child);
    addChild(parent_two, child);

    return child;
}

reach::ReachNodeList givenTwoConnectedChildrenWithSameParent() {
    auto child_one = createReachableNode(0, 0, 2, 2);
    auto child_two = createReachableNode(0, 0, 2, 2);
    auto parent = createReachableNode(0, 0, 2, 2);

    addChild(parent, child_one);
    addChild(parent, child_two);

    return {child_one, child_two};
}

reach::ReachNodePtr givenChildOfDiamondShapeReachGraph() {
    /*
     * Looks somewhat like this:
     *
     * Timeline (sets propagate to the right on each DT):
     * 1. DT
     * ---
     *   2. DT
     *    -------
     *   3. DT
     *           ---
     *
     * Reachable sets:
     *    [][ ][]
     * [ ][]   [][ ]
     *    [][ ][]
     *       ^
     *       |
     *  This thingy in the middle is the set composed of all parents. It's connected, but
     *  it has a hole in the middle. Hence, one longitudinal driving corridor, but if we plan
     *  to be in the hole longitudinally, then two lateral driving corridors.
     *
     *  So if the plan is e.g. {0.5, 1.5, 2.5}, there would be 2 lateral DCs.
     *  However, note that for a plan of {0, 1, 2}, there would be just a single lateral DC.
     *  If the discrete time step is small enough, this shouldn't be a problem.
     */
    auto grand_parent = createReachableNode(0, 0, 1, 1);

    auto parent_connector_left = createReachableNode(1, -1, 1.2, 2);
    auto parent_upper = createReachableNode(1, 1, 2, 2);
    auto parent_lower = createReachableNode(1, -1, 2, 0);
    auto parent_connector_right = createReachableNode(1.8, -1, 2, 2);

    auto child = createReachableNode(2, 0, 3, 1);

    for (auto & parent : {parent_connector_left, parent_upper, parent_lower, parent_connector_right}) {
        addChild(grand_parent, parent);
        addChild(parent, child);
    }

    return child;
}

std::shared_ptr<driving_corridor::CCGraphNode> givenCorrespondingLonCCGraphNodeRoot(const reach::ReachNodeList & nodes) {
    return givenCorrespondingLonCCGraphNodeRoot(nodes, givenCorrespondingDrivableArea(nodes));
}

std::shared_ptr<driving_corridor::CCGraphNode> givenCorrespondingLonCCGraphNodeRoot(const reach::ReachNodeList & nodes, std::shared_ptr<std::vector<double>> drivable_area) {
    return driving_corridor::LonCCGraphNode::root(nodes, std::move(drivable_area));
}

std::shared_ptr<driving_corridor::CCGraphNode> givenCorrespondingLonCCGraphNode(const reach::ReachNodePtr & child) {
    return givenCorrespondingLonCCGraphNode(child, givenCorrespondingDrivableArea(child));
}

std::shared_ptr<driving_corridor::CCGraphNode> givenCorrespondingLonCCGraphNode(const reach::ReachNodePtr & child, std::shared_ptr<std::vector<double>> drivable_area) {
    auto root = givenCorrespondingLonCCGraphNodeRoot({child}, std::move(drivable_area));
    auto child_node = root->getOutgoingEdges().front().target;
    return child_node;
}

std::shared_ptr<std::vector<double>> givenCorrespondingDrivableArea(const reach::ReachAnalysis & analysis) {
    return std::make_shared<std::vector<double>>(geometry::computeDrivableArea(analysis));
}

std::shared_ptr<std::vector<double>> givenCorrespondingDrivableArea(const reach::ReachNodePtr & child) {
    return givenCorrespondingDrivableArea(givenCorrespondingReachabilityAnalysis(child));
}

std::shared_ptr<std::vector<double>> givenCorrespondingDrivableArea(const reach::ReachNodeList & nodes) {
    return givenCorrespondingDrivableArea(givenCorrespondingReachabilityAnalysis(nodes));
}

reach::ReachAnalysis givenCorrespondingReachabilityAnalysis( const reach::ReachNodeList & final_nodes) {
    reach::ReachAnalysis analysis;
    analysis.emplace(final_nodes.front()->step, final_nodes);

    std::stack<reach::ReachNodePtr> nodes(std::deque<reach::ReachNodePtr>(final_nodes.begin(), final_nodes.end()));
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

reach::ReachAnalysis givenCorrespondingReachabilityAnalysis( const reach::ReachNodePtr & child) {
    return givenCorrespondingReachabilityAnalysis(reach::ReachNodeList{child});
}
}  // namespace test::test_driving_corridor
