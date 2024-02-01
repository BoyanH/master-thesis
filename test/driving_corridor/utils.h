#pragma once
#include <functional>
#include "driving_corridor/LonCCGraphNode.h"
#include "fwd/creach.h"

namespace test::test_driving_corridor {
namespace driving_corridor = fub_reachability_based_planner::driving_corridor;

using ReachNode_CCGraphNode = std::tuple<reach::ReachNodePtr, std::shared_ptr<driving_corridor::LonCCGraphNode>>;
using TestScenarioProvider = std::function<ReachNode_CCGraphNode(void)>;

reach::ReachNodePtr createReachableNode(double xl, double yl, double xh, double yh);

void addChild(const reach::ReachNodePtr & parent, const reach::ReachNodePtr & child);

ReachNode_CCGraphNode givenChildWithTwoConnectedParents();

ReachNode_CCGraphNode givenChildWithTwoDisconnectedParents();

std::shared_ptr<std::vector<double>> givenCorrespondingDrivableArea();

reach::ReachAnalysis givenReachabilityAnalysis(const TestScenarioProvider & scenario_provider);
}  // namespace test::test_driving_corridor
