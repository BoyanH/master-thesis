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

ReachabilityBasedPlanner::~ReachabilityBasedPlanner() = default;

void ReachabilityBasedPlanner::initialize(ros::NodeHandle &node_handle, ros::NodeHandle &private_node_handle) {
    // call same method of base class to initialize base config server
    fub_trajectory_planner::TrajectoryPlanner::initialize(node_handle, private_node_handle);

    pnh_ = ros::NodeHandle(private_node_handle, "reachability_based_planner");

    // TODO: See AtlasRoadFollower.cpp for further useful things to retrieve

    // init dynamic config
    config_server_ =
        boost::make_shared<dynamic_reconfigure::Server<fub_reachability_based_planner::ReachabilityBasedPlannerConfig>>(pnh_);
    dynamic_reconfigure::Server<fub_reachability_based_planner::ReachabilityBasedPlannerConfig>::CallbackType cb;
    cb = [this](auto &&PH1, auto &&PH2) { onNewConfig(PH1, PH2); };
    config_server_->setCallback(cb);
}

/**
 * Set new configuration when planner is started as nodelet.
 * @param config
 */
void ReachabilityBasedPlanner::setConfig(fub_reachability_based_planner::ReachabilityBasedPlannerConfig & config) {
    config_ = config;

    if (reachability_visualizer != nullptr) {
        // TODO: That will be pretty nasty going forward like that.
        //       It would be better to use a null-object pattern than null pointer like that.
        //       That's also the only reason we have the visualizeReachabilityAnalysis method.
        reachability_visualizer->setConfig(config);

        // TODO: not a fan of that either...
        if (reachability_analysis) {
            visualizeReachabilityAnalysis(*reachability_analysis);
        }
    }
}

/**
 * Dynamic reconfigure callback. Used when planner is started as a fub_navigation plugin.
 */
void ReachabilityBasedPlanner::onNewConfig(fub_reachability_based_planner::ReachabilityBasedPlannerConfig &config, uint32_t level) {
    setConfig(config);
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
    reachability_analysis = std::make_unique<reachability::ReachabilityAnalysis>(reachability_analyser->compute(parameters));

    visualizeReachabilityAnalysis(*reachability_analysis);

    return {};
}

void ReachabilityBasedPlanner::visualizeReachabilityAnalysis(const reachability::ReachabilityAnalysis & analysis) {
    if (reachability_visualizer != nullptr) {
        reachability_visualizer->visualise(analysis);
    }
}
