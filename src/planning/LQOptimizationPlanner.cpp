#include "LQOptimizationPlanner.h"
#include <autonomos_atlas_lib/Atlas.h>
#include <fub_atlas_tools/HelperFunctions.h>
#include <fub_trajectory_planner/TrajectoryPlannerConfig.h>
#include <fub_trajectory_planner/TrajectoryPlannerParameters.h>
#include <tf2/utils.h>
#include <numeric>
#include <reachset/data_structure/configuration.hpp>
#include <reachset/data_structure/reach/reach_node.hpp>
#include "fub_reachability_based_planner/LongitudinalPlan.h"
#include "fub_reachability_based_planner/RangeConstraint.h"
#include "fub_reachability_based_planner/ReachabilityBasedPlannerConfig.h"
#include "geometry_utils/geometry_utils.h"

namespace fub_reachability_based_planner::planning {
LongitudinalPlan LQOptimizationPlanner::planLongitudinally(
    const fub_trajectory_planner::TrajectoryPlannerParameters & parameters,
    const fub_trajectory_planner::TrajectoryPlannerConfig & base_config,
    const fub_reachability_based_planner::ReachabilityBasedPlannerConfig & config,
    const reachability::ReachabilityAnalysis & analysis) {
    if (!longitudinal_planner_client) {
        throw std::runtime_error(
            "LQOptimizationPlanner is not initialized! Did you forget to call its initialize method?");
    }

    LongitudinalPlan longitudinal_plan;
    auto & req = longitudinal_plan.request.payload;
    auto & config_planning = analysis.reach_config->planning();
    req.T = config_planning.steps_computation;
    req.dt = config_planning.dt;
    req.v_initial = config_planning.v_lon_initial;

    // Compute rear axle acceleration, assuming v_lon_initial is the readily computed rear axle velocity
    // and can be used to provide the ratio between front and rear axle curvatures
    if (!config.ignore_initial_acceleration) {
        auto linear_twist = parameters.start->twist.twist.linear;
        auto front_axle_center_point_velocity = geometry_utils::getGeometryVectorNorm(linear_twist);
        double velocity_ratio = 1;
        if (front_axle_center_point_velocity > 0) {
            velocity_ratio = config_planning.v_lon_initial / front_axle_center_point_velocity;
        }
        req.a_initial = velocity_ratio * parameters.accel;
    }

    auto & vehicle_config = analysis.reach_config->vehicle().ego;
    req.v.min = vehicle_config.v_lon_min;
    req.v.max = vehicle_config.v_lon_max;
    req.a.min = vehicle_config.a_lon_min;
    req.a.max = vehicle_config.a_lon_max;

    double s_min = 0;
    double s_max = 0;
    for (auto & step : *analysis.lon_corridor) {
        RangeConstraint position;
        position.min = getMinReachNodeValueByKey(step, &reach::ReachNode::p_lon_min);
        position.max = getMaxReachNodeValueByKey(step, &reach::ReachNode::p_lon_max);
        req.s.emplace_back(position);

        s_min = std::min(s_min, position.min);
        s_max = std::max(s_max, position.max);
    }

    // Compute max velocity constraint based on reference path curvature,
    // corresponding centripetal acceleration and max configured lateral acceleration.
    // Alternatively, this can be done via max total acceleration (friction circle).
    // The value is used in the reference velocity, so that the problem isn't suddenly
    // infeasible when a new road section with tighter corners is entered. This would
    // otherwise be the case, since we are using **one hard velocity constraint** for all time steps.
    double max_velocity_for_curvature = std::numeric_limits<double>::infinity();
    if (config.consider_curvature_in_lon_plan) {
        auto [min_signed_curvature, max_signed_curvature] =
            analysis.coordinate_system->curvatureRange(std::clamp(s_min, 0.0, analysis.coordinate_system->length()),
                                                       std::clamp(s_max, 0.0, analysis.coordinate_system->length()));
        auto max_curvature = std::max(std::abs(min_signed_curvature), std::abs(max_signed_curvature));
        max_velocity_for_curvature = std::sqrt(vehicle_config.a_lat_max / max_curvature);
    }

    // initial positions as first s constraint
    auto & s_0 = req.s.at(0);
    s_0.min = config_planning.p_lon_initial;
    s_0.max = s_0.min;

    // reference velocity
    auto route_v_ref =
        determineReferenceVelocity(parameters.laneroute->segments, parameters.map, parameters.map_annotations);
    // Plan for 90% of speed limit
    req.v_ref = 0.9 * std::min({route_v_ref, base_config.constant_speed_limit, max_velocity_for_curvature});
    // jerk
    req.j = config.max_jerk;

    req.stamp = ros::WallTime::now().toNSec();
    longitudinal_planner_client->call(longitudinal_plan);
    longitudinal_plan.response.payload.stamp = ros::WallTime::now().toNSec();
    return longitudinal_plan;
}

LateralPlan LQOptimizationPlanner::planLaterally(
    const LongitudinalPlanResponsePayload & longitudinal_plan,
    const fub_trajectory_planner::TrajectoryPlannerParameters & parameters,
    const fub_reachability_based_planner::ReachabilityBasedPlannerConfig & config,
    const reachability::ReachabilityAnalysis & analysis) {
    if (!longitudinal_planner_client) {
        throw std::runtime_error(
            "LQOptimizationPlanner is not initialized! Did you forget to call its initialize method?");
    }

    LateralPlan lateral_plan;
    auto & req = lateral_plan.request.payload;

    auto & config_planning = analysis.reach_config->planning();
    req.T = config_planning.steps_computation;
    req.dt = config_planning.dt;

    size_t max_elapsed_expected = 2;
    auto elapsed_steps = (parameters.start->header.stamp - last_plan_stamp).toSec() / req.dt;
    auto interpolation_factor = elapsed_steps / static_cast<double>(max_elapsed_expected);
    auto & last_positions = last_plan.response.payload.positions;
    for (size_t i = 0; i + max_elapsed_expected < last_positions.size(); i++) {
        auto position = last_positions.at(i) * (1 - interpolation_factor) +
                        last_positions.at(i + max_elapsed_expected) * interpolation_factor;
        req.d_prev.emplace_back(position);
    }

    auto & ego_config = analysis.reach_config->vehicle().ego;
    auto wheelbase_length = ego_config.wheelbase;
    auto a_lat_max = analysis.reach_config->vehicle().ego.a_lat_max;

    auto max_steering_angle = config.max_steering_angle;
    auto max_steering_velocity = config.max_steering_velocity;
    auto max_ego_curvature = std::tan(max_steering_angle) / wheelbase_length;
    // Linear approximation of maximum curvature rate.
    // It should take the same amount of seconds to reach max_steering_angle with
    // max_steering_velocity, as to reach max_ego_curvature with max_ego_curvature_rate.
    auto max_ego_curvature_rate = (max_steering_angle / max_steering_velocity) * max_ego_curvature;
    req.d_kappa.min = -max_ego_curvature_rate;
    req.d_kappa.max = max_ego_curvature_rate;

    auto & cvln_coordinate_system = analysis.coordinate_system;
    double ref_path_orientation = 0;
    bool reached_projection_domain_border = false;
    for (auto & s : longitudinal_plan.positions) {
        // reference path orientation -- theta_gamma
        if (!reached_projection_domain_border) {
            try {
                auto tangent = cvln_coordinate_system->tangent(s);
                ref_path_orientation = std::atan2(tangent.y(), tangent.x());
            } catch (std::invalid_argument & e) {
                // Outside of projection domain

                if (req.theta_gamma.empty()) {
                    // If no orientations were determined yet, it must be that the initial position
                    // in the longitudinal plan is outside the projection domain border.
                    // This should never happen if the longitudinal planning constraints are correct.
                    throw std::runtime_error(
                        "First position in longitudinal plan is outside the projection domain border!");
                }

                reached_projection_domain_border = true;
                ROS_WARN("Reached projection domain border. Assuming constant reference path orientation from now on.");
            }
        }

        req.theta_gamma.emplace_back(ref_path_orientation);
    }

    req.velocities = longitudinal_plan.velocities;
    req.accelerations = longitudinal_plan.accelerations;
    req.jerks = longitudinal_plan.jerks;
    req.jounces = longitudinal_plan.jounces;
    for (auto & v : longitudinal_plan.velocities) {
        // Compute maximum curvature based on centripetal acceleration and set a_lat_max value
        // TODO: Can alternatively use friction circle,
        //       i.e. compute from maximum total acceleration and centripetal acceleration.
        //       The current setting is easier to debug in the early stages of the planner's implementation.
        auto max_ego_curvature_at_v = std::min(a_lat_max / (std::pow(v + 0.001, 2)), max_ego_curvature);
        RangeConstraint curvature_constraint;
        curvature_constraint.min = -max_ego_curvature_at_v;
        curvature_constraint.max = max_ego_curvature_at_v;
        req.kappa.emplace_back(curvature_constraint);
    }

    for (auto & step : *analysis.lat_corridor) {
        RangeConstraint d;
        d.min = getMinReachNodeValueByKey(step, &reach::ReachNode::p_lat_min);
        d.max = getMaxReachNodeValueByKey(step, &reach::ReachNode::p_lat_max);
        req.d.emplace_back(d);
    }
    // initial positions as first s constraint
    auto & d_0 = req.d.at(0);
    d_0.min = config_planning.p_lat_initial;
    d_0.max = d_0.min;

    auto orientation = parameters.start->pose.pose.orientation;
    req.theta_initial = tf2::getYaw(orientation);

    // Compute curvature at rear axle center point,
    // assuming odometry at front axle and Ackermann model
    auto yaw_rate = parameters.start->twist.twist.angular.z;
    auto linear_twist = parameters.start->twist.twist.linear;
    auto front_axle_center_point_velocity = geometry_utils::getGeometryVectorNorm(linear_twist);
    double virtual_front_wheel_angle = 0;
    if (front_axle_center_point_velocity > 0.1) {
        virtual_front_wheel_angle = std::asin((wheelbase_length * yaw_rate) / front_axle_center_point_velocity);
    }
    auto rear_axle_center_curvature = std::tan(virtual_front_wheel_angle) / wheelbase_length;
    req.kappa_initial = rear_axle_center_curvature;

    req.stamp = ros::WallTime::now().toNSec();
    lateral_planner_client->call(lateral_plan);
    lateral_plan.response.payload.stamp = ros::WallTime::now().toNSec();

    if (!lateral_plan.response.success) {
        ROS_ERROR("Lateral plan infeasible");
    }

    last_plan = lateral_plan;
    last_plan_stamp = parameters.start->header.stamp;
    return lateral_plan;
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
