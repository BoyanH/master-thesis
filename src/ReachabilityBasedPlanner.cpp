#include <fub_reachability_based_planner/ReachabilityBasedPlanner.h>
#include <ros/package.h>
#include "coroutine/collectors.h"
#include "driving_corridor/DrivingCorridorExtractor.h"
#include "reachability/NullReachabilityVisualiser.h"
#include "reachability/ReachabilityAnalyser.h"
#include "reachability/ReachabilityAnalysis.h"
#include "reachability/ReachabilityVisualiser.h"

namespace fub_reachability_based_planner {

ReachabilityBasedPlanner::ReachabilityBasedPlanner()
    : ReachabilityBasedPlanner(std::make_shared<reachability::NullReachabilityVisualiser>()) {}

ReachabilityBasedPlanner::ReachabilityBasedPlanner(
    std::shared_ptr<reachability::ReachabilityVisualiser> reachability_visualizer_)
    : reachability_analyser(std::make_unique<reachability::ReachabilityAnalyser>()),
      planner(std::make_unique<planning::LQOptimizationPlanner>()),
      reachability_visualizer(std::move(reachability_visualizer_)) {}

ReachabilityBasedPlanner::~ReachabilityBasedPlanner() = default;

void ReachabilityBasedPlanner::initialize(ros::NodeHandle & node_handle, ros::NodeHandle & private_node_handle) {
    // call same method of base class to initialize base config server
    fub_trajectory_planner::TrajectoryPlanner::initialize(node_handle, private_node_handle);

    pnh_ = ros::NodeHandle(private_node_handle, "reachability_based_planner");

    // TODO: See AtlasRoadFollower.cpp for further useful things to retrieve

    // init dynamic config
    config_server_ =
        boost::make_shared<dynamic_reconfigure::Server<fub_reachability_based_planner::ReachabilityBasedPlannerConfig>>(
            pnh_);
    dynamic_reconfigure::Server<fub_reachability_based_planner::ReachabilityBasedPlannerConfig>::CallbackType cb;
    cb = [this](auto && PH1, auto && PH2) { onNewConfig(PH1, PH2); };
    config_server_->setCallback(cb);

    // initialize planner
    planner->initialize(node_handle, private_node_handle);
}

/**
 * Set new configuration when planner is started as nodelet.
 * @param config
 */
void ReachabilityBasedPlanner::setConfig(fub_reachability_based_planner::ReachabilityBasedPlannerConfig & config) {
    config_ = config;
    reachability_analyser->setConfig(config);
}

/**
 * Dynamic reconfigure callback. Used when planner is started as a fub_navigation plugin.
 */
void ReachabilityBasedPlanner::onNewConfig(fub_reachability_based_planner::ReachabilityBasedPlannerConfig & config,
                                           uint32_t /*level*/) {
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

    if (parameters.predicted_obstacles == nullptr) {
        // NOTE: it is okay if the message contains no obstacles,
        // but a missing message is a red flag!
        ROS_ERROR_THROTTLE(1, "ReachabilityBasedPlanner::check: Got no obstacles!");
        return false;
    }

    return true;
}

void ReachabilityBasedPlanner::update(const fub_trajectory_planner::TrajectoryPlannerParameters & /* parameters */) {
    // This is part of the interface, but I don't see why we need it.
}

fub_trajectory_msgs::TrajectoryPtr ReachabilityBasedPlanner::plan(
    const fub_trajectory_planner::TrajectoryPlannerParameters & parameters) {
    try {
        reachability_analysis = std::make_unique<reachability::ReachabilityAnalysis>(
            reachability_analyser->compute(parameters, base_config_));
        LongitudinalPlanResponse lon_plan;
        LateralPlanResponse  lat_plan;

        auto lon_dc_generator =
            driving_corridor::DrivingCorridorExtractor::extractLongitudinal(*reachability_analysis->reachable_set);

        for (auto & lon_corridor : lon_dc_generator) {
            reachability_analysis->lon_corridor = std::make_unique<driving_corridor::DrivingCorridor>(lon_corridor);
            lon_plan = planner->planLongitudinally(parameters, base_config_, *reachability_analysis);

            if (!lon_plan.success) {
                continue;
            }

            auto lat_dc_generator =
                driving_corridor::DrivingCorridorExtractor::extractLateral(lon_corridor, lon_plan.positions);
            for (auto & lat_corridor : lat_dc_generator) {
                reachability_analysis->lat_corridor = std::make_unique<driving_corridor::DrivingCorridor>(lat_corridor);

                lat_plan = planner->planLaterally(lon_plan, parameters, config_, *reachability_analysis);
                if (lat_plan.success) {
                    break;
                }
            }
            break;
        }

        if (lat_plan.success) {
            // TODO
            ROS_WARN("Nice, we got a planned path!");
        }
    } catch (std::exception & ex) {
        ROS_ERROR("Path planning failed: %s", ex.what());
    }

    reachability_visualizer->visualize(reachability_analysis);

    return {};
}
}  // namespace fub_reachability_based_planner
