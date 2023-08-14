#include <fub_reachability_based_planner/ReachabilityBasedPlanner.h>

using namespace fub_reachability_based_planner;

ReachabilityBasedPlanner::ReachabilityBasedPlanner() {}

ReachabilityBasedPlanner::~ReachabilityBasedPlanner() {}

void ReachabilityBasedPlanner::setConfig(
    fub_reachability_based_planner::ReachabilityBasedPlannerConfig & config
) {
    config_ = config;
}

bool ReachabilityBasedPlanner::check(const fub_trajectory_planner::TrajectoryPlannerParameters & parameters) {
    if (parameters.map == nullptr) {
        ROS_ERROR_THROTTLE(1, "ReachabilityBasedPlanner::check: Got no map!");
        return false;
    }

    if (parameters.start == nullptr) {
        ROS_ERROR_THROTTLE(1, "ReachabilityBasedPlanner::check: Got no start!");
        return false;
    }

    bool noGlobalRoute = parameters.laneroute == nullptr
                         || parameters.laneroute->segments.empty()
                         || parameters.laneroute->segments.front().lanes.empty();
    if (noGlobalRoute) {
        ROS_ERROR_THROTTLE(1, "ReachabilityBasedPlanner::check: Got no global route!");
        return false;
    }

    if (parameters.predicted_obstacles == nullptr) {
        // NOTE: it is okay if the message contains no obstacles,
        // but a missing message is a red flag!
        ROS_ERROR_THROTTLE(1, "ReachabilityBasedPlanner::check: Got no obstacles!");
        return false;
    }

    return true;
}

void ReachabilityBasedPlanner::update(const fub_trajectory_planner::TrajectoryPlannerParameters & parameters) {
    // This is part of the interface, but I don't see why we need it.
}

fub_trajectory_msgs::TrajectoryPtr ReachabilityBasedPlanner::plan(
    const fub_trajectory_planner::TrajectoryPlannerParameters & parameters
) {
    // TODO
    return {};
}
