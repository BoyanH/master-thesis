#include <ros/package.h>

#include <autonomos_atlas_lib/Lane.h>
#include <autonomos_atlas_lib/LaneId.h>
#include <autonomos_atlas_lib/Lanes.h>
#include <autonomos_atlas_lib/RoadSection.h>
#include <autonomos_atlas_lib/RoadSections.h>
#include <autonomos_atlas_lib/Spline.h>
#include <fub_reachability_based_planner/ReachabilityBasedPlanner.h>
#include <visualization_msgs/MarkerArray.h>

#include <reachset/utility/collision_checker.hpp>

#include "reachability/ReachabilityAnalyser.h"
#include "reachability/ReachabilityAnalysis.h"
#include "reachability/ReachabilityVisualiser.h"

using namespace fub_reachability_based_planner;

ReachabilityBasedPlanner::ReachabilityBasedPlanner() : ReachabilityBasedPlanner(nullptr) {}

ReachabilityBasedPlanner::ReachabilityBasedPlanner(reachability::ReachabilityVisualiser * reachability_visualizer_)
    : reachability_analyser(std::make_unique<reachability::ReachabilityAnalyser>()),
      reachability_visualizer(reachability_visualizer_)
{ }

ReachabilityBasedPlanner::~ReachabilityBasedPlanner() {}

void ReachabilityBasedPlanner::setConfig(fub_reachability_based_planner::ReachabilityBasedPlannerConfig & config) {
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

    bool noGlobalRoute = parameters.laneroute == nullptr || parameters.laneroute->segments.empty() ||
                         parameters.laneroute->segments.front().lanes.empty();
    if (noGlobalRoute) {
        ROS_ERROR_THROTTLE(1, "ReachabilityBasedPlanner::check: Got no global route!");
        return false;
    }

    // TODO: The simulation does not publish empty obstacle messages.
    //       This should be resolved with #9
    // if (parameters.predicted_obstacles == nullptr) {
    //     // NOTE: it is okay if the message contains no obstacles,
    //     // but a missing message is a red flag!
    //     ROS_ERROR_THROTTLE(1, "ReachabilityBasedPlanner::check: Got no obstacles!");
    //     return false;
    // }

    return true;
}

void ReachabilityBasedPlanner::update(const fub_trajectory_planner::TrajectoryPlannerParameters & parameters) {
    // This is part of the interface, but I don't see why we need it.
}

fub_trajectory_msgs::TrajectoryPtr ReachabilityBasedPlanner::plan(
    const fub_trajectory_planner::TrajectoryPlannerParameters & parameters) {
    reachability::ReachabilityAnalysis analysis = reachability_analyser->compute(parameters);
    // TODO: who should own the analysis? We might need it later,
    //       e.g. for re-plotting reachable sets with new configs...

    visualizeReachabilityAnalysis(analysis);

    return {};
}

void ReachabilityBasedPlanner::visualizeReachabilityAnalysis(const reachability::ReachabilityAnalysis & analysis) {
    if (reachability_visualizer != nullptr) {
        reachability_visualizer->visualise(analysis);
    }
}
