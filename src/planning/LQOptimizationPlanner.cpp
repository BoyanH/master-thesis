#include "LQOptimizationPlanner.h"
#include <autonomos_atlas_lib/Atlas.h>
#include <fub_atlas_tools/HelperFunctions.h>
#include <fub_trajectory_planner/TrajectoryPlannerConfig.h>
#include <fub_trajectory_planner/TrajectoryPlannerParameters.h>
#include <numeric>
#include <reachset/data_structure/configuration.hpp>
#include <reachset/data_structure/reach/reach_node.hpp>
#include "fub_reachability_based_planner/LongitudinalPlan.h"
#include "fub_reachability_based_planner/RangeConstraint.h"

namespace fub_reachability_based_planner::planning {
LongitudinalPlan::Response LQOptimizationPlanner::planLongitudinally(
    const fub_trajectory_planner::TrajectoryPlannerParameters & parameters,
    const fub_trajectory_planner::TrajectoryPlannerConfig & base_config,
    const reachability::ReachabilityAnalysis & analysis) {
    if (!longitudinal_planner_client) {
        throw std::runtime_error(
            "LQOptimizationPlanner is not initialized! Did you forget to call its initialize method?");
    }

    LongitudinalPlan longitudinal_plan;
    auto & request = longitudinal_plan.request;
    auto & config_planning = analysis.reach_config->planning();
    request.dt = config_planning.dt;
    request.v_initial = config_planning.v_lon_initial;

    auto & vehicle_config = analysis.reach_config->vehicle().ego;
    request.v.min = vehicle_config.v_lon_min;
    request.v.max = vehicle_config.v_lon_max;
    request.a.min = vehicle_config.a_lon_min;
    request.a.max = vehicle_config.a_lon_max;

    for (auto & step : *analysis.lon_corridor) {
        RangeConstraint position;
        position.min = getMinReachNodeValueByKey(step, &reach::ReachNode::p_lon_min);
        position.max = getMaxReachNodeValueByKey(step, &reach::ReachNode::p_lon_max);
        request.s.emplace_back(position);
    }

    // initial positions as first s constraint
    auto & s_0 = request.s.at(0);
    s_0.min = config_planning.p_lon_initial;
    s_0.max = s_0.min;

    // reference velocity
    auto route_v_ref =
        determineReferenceVelocity(parameters.laneroute->segments, parameters.map, parameters.map_annotations);
    request.v_ref = std::min(route_v_ref, vehicle_config.v_lon_max);
    // jerk
    request.j = base_config.jerk;

    longitudinal_planner_client->call(longitudinal_plan);
    return longitudinal_plan.response;
}

LateralPlan::Response LQOptimizationPlanner::planLaterally(const reachability::ReachabilityAnalysis & /*analysis*/,
                                                           const LongitudinalPlanResponse & /*longitudinal_plan*/) {
    if (!longitudinal_planner_client) {
        throw std::runtime_error(
            "LQOptimizationPlanner is not initialized! Did you forget to call its initialize method?");
    }

    LateralPlan lateral_plan;
    // TODO: set request parameters

    lateral_planner_client->call(lateral_plan);
    return lateral_plan.response;
}

void LQOptimizationPlanner::initialize(ros::NodeHandle & node_handle, ros::NodeHandle & /*private_node_handle */) {
    ros::ServiceClient python_longitudinal_planner_client =
        node_handle.serviceClient<LongitudinalPlan>("/path_plan/longitudinal");
    longitudinal_planner_client = std::make_unique<ros::ServiceClient>(std::move(python_longitudinal_planner_client));

    ros::ServiceClient python_lateral_planner_client = node_handle.serviceClient<LateralPlan>("/path_plan/lateral");
    lateral_planner_client = std::make_unique<ros::ServiceClient>(std::move(python_lateral_planner_client));
}

double LQOptimizationPlanner::determineReferenceVelocity(
    const vector<autonomos_navigation_msgs::RouteSegment> & segments,
    const shared_ptr<const autonomos::atlas::Atlas> & map,
    const shared_ptr<autonomos::atlas::annotation::Annotations> & annotations) {
    double v_ref = std::numeric_limits<double>::infinity();

    for (auto & segment : segments) {
        for (auto & weighted_lane : segment.lanes) {
            auto lane = map->lane(weighted_lane.lane_id.data);
            auto lane_speed_limit = fub_atlas_tools::getCurrentSpeedLimit(lane, annotations);

            if (lane_speed_limit > 0) {
                v_ref = std::min(v_ref, lane_speed_limit);
            }
        }
    }

    return v_ref;
}

double LQOptimizationPlanner::getMinReachNodeValueByKey(
    reach::ReachNodeList nodes, const std::function<double(const reach::ReachNodePtr &)> & key) {
    // TODO: can probably extract this as a general utility method; maybe there's something similar already in std?
    return std::accumulate(nodes.begin(), nodes.end(), std::numeric_limits<double>::infinity(),
                           [key](double min, const reach::ReachNodePtr & node) { return std::min(min, key(node)); });
}
double LQOptimizationPlanner::getMaxReachNodeValueByKey(
    reach::ReachNodeList nodes, const std::function<double(const reach::ReachNodePtr &)> & key) {
    return std::accumulate(nodes.begin(), nodes.end(), -std::numeric_limits<double>::infinity(),
                           [key](double max, const reach::ReachNodePtr & node) { return std::max(max, key(node)); });
}
}  // namespace fub_reachability_based_planner::planning
