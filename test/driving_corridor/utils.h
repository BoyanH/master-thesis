#pragma once
#include <reachset/data_structure/reach/reach_node.hpp>
#include "driving_corridor/LonCCGraphNode.h"

namespace test::driving_corridor {

reach::ReachNodePtr createReachableNode(double xl, double yl, double xh, double yh);

void addChild(const reach::ReachNodePtr & parent, const reach::ReachNodePtr & child);

std::tuple<reach::ReachNodePtr, std::shared_ptr<fub_reachability_based_planner::driving_corridor::LonCCGraphNode>>
givenChildWithTwoConnectedParents();

std::tuple<reach::ReachNodePtr, std::shared_ptr<fub_reachability_based_planner::driving_corridor::LonCCGraphNode>>
givenChildWithTwoDisconnectedParents();

std::shared_ptr<std::vector<double>> givenCorrespondingDrivableArea();

std::map<int, std::vector<reach::ReachNodePtr>> givenReachabilityAnalysis();
}  // namespace test::driving_corridor
