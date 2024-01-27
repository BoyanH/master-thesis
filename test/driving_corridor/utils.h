#pragma once

#include <reachset/data_structure/reach/reach_node.hpp>

namespace test::driving_corridor {

reach::ReachNodePtr createReachableNode(double xl, double yl, double xh, double yh);

void addChild(const reach::ReachNodePtr & parent, const reach::ReachNodePtr & child);

reach::ReachNodePtr givenChildWithTwoConnectedParents();

reach::ReachNodePtr givenChildWithTwoDisconnectedParents();
}  // namespace test::driving_corridor
