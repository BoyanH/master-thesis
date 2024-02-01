#pragma once
#include "driving_corridor/LonCCGraphNode.h"
#include "fwd/creach.h"

namespace test::test_driving_corridor {
namespace driving_corridor = fub_reachability_based_planner::driving_corridor;

reach::ReachNodePtr createReachableNode(double xl, double yl, double xh, double yh);

void addChild(const reach::ReachNodePtr & parent, const reach::ReachNodePtr & child);

std::tuple<reach::ReachNodePtr, std::shared_ptr<driving_corridor::LonCCGraphNode>> givenChildWithTwoConnectedParents();

std::tuple<reach::ReachNodePtr, std::shared_ptr<driving_corridor::LonCCGraphNode>>
givenChildWithTwoDisconnectedParents();

std::shared_ptr<std::vector<double>> givenCorrespondingDrivableArea();

reach::ReachAnalysis givenReachabilityAnalysis();
}  // namespace test::test_driving_corridor
