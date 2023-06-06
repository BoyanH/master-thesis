#include <fub_reachability_based_planner/ReachabilityBasedPlanner.h>

using namespace fub_reachability_based_planner;

ReachabilityBasedPlanner::ReachabilityBasedPlanner() {}

ReachabilityBasedPlanner::~ReachabilityBasedPlanner() {}

void ReachabilityBasedPlanner::setConfig(fub_reachability_based_planner::ReachabilityBasedPlannerConfig & config) { config_ = config; }
