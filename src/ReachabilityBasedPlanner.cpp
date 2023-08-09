#include <fub_reachability_based_planner/ReachabilityBasedPlanner.h>

using namespace fub_reachability_based_planner;

ReachabilityBasedPlanner::ReachabilityBasedPlanner() {}

ReachabilityBasedPlanner::~ReachabilityBasedPlanner() {}

void ReachabilityBasedPlanner::setConfig(fub_reachability_based_planner::ReachabilityBasedPlannerConfig & config) { config_ = config; }

bool ReachabilityBasedPlanner::check(const fub_trajectory_planner::TrajectoryPlannerParameters & parameters) {
    // TODO
    return true;
}

void ReachabilityBasedPlanner::update(const fub_trajectory_planner::TrajectoryPlannerParameters & parameters) {
    // TODO
}

fub_trajectory_msgs::TrajectoryPtr ReachabilityBasedPlanner::plan(
    // TODO
    const fub_trajectory_planner::TrajectoryPlannerParameters & parameters) {
    return fub_trajectory_msgs::TrajectoryPtr();
}
