#pragma once
#include <functional>
#include "driving_corridor/LonCCGraphNode.h"
#include "fwd/creach.h"

namespace fub_reachability_based_planner::test::test_driving_corridor {
reach::ReachNodePtr createReachableNode(double xl, double yl, double xh, double yh);

void addChild(const reach::ReachNodePtr & parent, const reach::ReachNodePtr & child);

reach::ReachNodePtr givenChildWithTwoConnectedParents();
reach::ReachNodePtr givenChildWithTwoDisconnectedParents();
reach::ReachNodePtr givenChildOfDiamondShapeReachGraph();
reach::ReachNodeList givenTwoConnectedChildrenWithSameParent();

std::shared_ptr<driving_corridor::CCGraphNode> givenCorrespondingLonCCGraphNodeRoot(const reach::ReachNodeList & nodes);
std::shared_ptr<driving_corridor::CCGraphNode> givenCorrespondingLonCCGraphNodeRoot(
    const reach::ReachNodeList & nodes, std::shared_ptr<std::vector<double>> drivable_area);

std::shared_ptr<driving_corridor::CCGraphNode> givenCorrespondingLonCCGraphNode(const reach::ReachNodePtr & child);
std::shared_ptr<driving_corridor::CCGraphNode> givenCorrespondingLonCCGraphNode(
    const reach::ReachNodePtr & child, std::shared_ptr<std::vector<double>> drivable_area);

std::shared_ptr<std::vector<double>> givenCorrespondingDrivableArea(const reach::ReachAnalysis & analysis);
std::shared_ptr<std::vector<double>> givenCorrespondingDrivableArea(const reach::ReachNodePtr & child);
std::shared_ptr<std::vector<double>> givenCorrespondingDrivableArea(const reach::ReachNodeList & nodes);

reach::ReachAnalysis givenCorrespondingReachabilityAnalysis(const reach::ReachNodeList & final_nodes);
reach::ReachAnalysis givenCorrespondingReachabilityAnalysis(const reach::ReachNodePtr & child);
}  // namespace fub_reachability_based_planner::test::test_driving_corridor
