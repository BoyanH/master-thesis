#pragma once

#include <memory>

namespace fub_reachability_based_planner {

/** Forward declaration of the ReachabilityBasedPlanner class with type aliases.
 **
 ** If the ReachabilityBasedPlanner class is pointed from another class without using its methods,
 ** then only this forward declaration is needed (saves compile time).
 **
 */
class ReachabilityBasedPlanner;

using ReachabilityBasedPlannerPtr = std::shared_ptr<ReachabilityBasedPlanner>;
using ConstReachabilityBasedPlannerPtr = std::shared_ptr<const ReachabilityBasedPlanner>;
}
