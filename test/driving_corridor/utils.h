#pragma once
#include "fwd/creach.h"
#include "driving_corridor/LonCCGraphNode.h"

namespace test::driving_corridor {
namespace dc = fub_reachability_based_planner::driving_corridor;

reach::ReachNodePtr createReachableNode(double xl, double yl, double xh, double yh);

void addChild(const reach::ReachNodePtr & parent, const reach::ReachNodePtr & child);

std::tuple<reach::ReachNodePtr, std::shared_ptr<dc::LonCCGraphNode>>
givenChildWithTwoConnectedParents();

std::tuple<reach::ReachNodePtr, std::shared_ptr<dc::LonCCGraphNode>>
givenChildWithTwoDisconnectedParents();

std::shared_ptr<std::vector<double>> givenCorrespondingDrivableArea();

reach::ReachAnalysis givenReachabilityAnalysis();
}  // namespace test::driving_corridor
