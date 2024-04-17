#include <fub_reachability_based_planner/ReachabilityBasedPlanner.h>
#include <fub_trajectory_msgs/Trajectory.h>
#include <geometry/curvilinear_coordinate_system.h>
#include <ros/package.h>
#include <reachset/data_structure/configuration.hpp>
#include "coroutine/collectors.h"
#include "driving_corridor/DrivingCorridorExtractor.h"
#include "planning/LQOptimizationPlanner.h"
#include "reachability/NullReachabilityVisualiser.h"
#include "reachability/ReachabilityAnalyser.h"
#include "reachability/ReachabilityAnalysis.h"
#include "reachability/ReachabilityVisualiser.h"
#include "fub_reachability_based_planner/PlanningStep.h"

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

    pub_planning_step_ = pnh_.advertise<PlanningStep>("/analytics/planning_step", 1);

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
    // Compute reachability analysis
    std::shared_ptr<reachability::ReachabilityAnalysis> analysis;
    try {
        ROS_INFO("Started reachability analysis...");
        analysis = std::make_shared<reachability::ReachabilityAnalysis>(
            reachability_analyser->compute(parameters, base_config_));
        ROS_INFO("Completed reachability analysis.");
    } catch (std::exception & ex) {
        ROS_ERROR("Reachability analysis failed: %s", ex.what());
        return {};
    }

    // Plan in computed reachable sets by extracting driving corridors
    // and using them as constraints in a convex optimization problem.
    fub_trajectory_msgs::TrajectoryPtr trajectory;
    try {
        trajectory = planViaReachabilityAnalysis(parameters, *analysis);
    } catch (std::exception & ex) {
        ROS_ERROR("Path planning via reachability analysis failed: %s", ex.what());
    }

    reachability_visualizer->visualize(analysis);

    return trajectory;
}

fub_trajectory_msgs::TrajectoryPtr ReachabilityBasedPlanner::planViaReachabilityAnalysis(
    const fub_trajectory_planner::TrajectoryPlannerParameters & parameters,
    reachability::ReachabilityAnalysis & analysis) {
    int remaining_corridors = config_.max_corridors;
    LongitudinalPlan lon_plan;
    LateralPlan lat_plan;
    auto lon_dc_generator = driving_corridor::DrivingCorridorExtractor::extractLongitudinal(*analysis.reachable_set,
                                                                                            config_.max_nodes_pre_dfs);
    for (auto & lon_corridor : lon_dc_generator) {
        analysis.lon_corridor = std::make_unique<driving_corridor::DrivingCorridor>(lon_corridor);
        remaining_corridors--;
        ROS_INFO("Found longitudinal corridor.");
        lon_plan = planner->planLongitudinally(parameters, base_config_, config_, analysis);
        ROS_INFO("Planned longitudinally.");

        if (!lon_plan.response.success) {
            continue;
        }
        auto & lon_plan_response = lon_plan.response.payload;

        auto lat_dc_generator = driving_corridor::DrivingCorridorExtractor::extractLateral(
            lon_corridor, lon_plan_response.positions, config_.max_nodes_pre_dfs);
        for (auto & lat_corridor : lat_dc_generator) {
            ROS_INFO("Found lateral corridor.");
            analysis.lat_corridor = std::make_unique<driving_corridor::DrivingCorridor>(lat_corridor);
            remaining_corridors--;

            lat_plan = planner->planLaterally(lon_plan_response, parameters, config_, analysis);
            ROS_INFO("Planned laterally.");
            if (lat_plan.response.success) {
                auto trajectory = createTrajectory(parameters, analysis, lon_plan, lat_plan);
                publishPlanningStep(*parameters.start, *trajectory, lon_plan, lat_plan);
                return trajectory;
            }

            if (remaining_corridors <= 0) {
                return {};
            }
        }
    }

    ROS_ERROR("Couldn't find a feasible plan.");
    publishPlanningStep(*parameters.start);
    return {};
}

fub_trajectory_msgs::TrajectoryPtr ReachabilityBasedPlanner::createTrajectory(
    const fub_trajectory_planner::TrajectoryPlannerParameters & parameters,
    const reachability::ReachabilityAnalysis & analysis, const LongitudinalPlan & lon_plan,
    const LateralPlan & lat_plan) {
    auto & lon_plan_response = lon_plan.response.payload;
    auto & lat_plan_response = lat_plan.response.payload;
    if (lon_plan_response.positions.size() != lat_plan_response.positions.size()) {
        throw std::invalid_argument("Longitudinal and lateral plan must have the same number of positions!");
    }

    auto dt = analysis.reach_config->planning().dt;
    fub_trajectory_msgs::TrajectoryPtr trajectory_msg = boost::make_shared<fub_trajectory_msgs::Trajectory>();
    trajectory_msg->header.frame_id = parameters.start->header.frame_id;
    trajectory_msg->child_frame_id = parameters.start->child_frame_id;

    fub_trajectory_msgs::TrajectoryPoint start_position;
    start_position.pose = parameters.start->pose.pose;
    start_position.velocity = parameters.start->twist.twist;
    start_position.acceleration.linear.x = parameters.accel;
    start_position.time_from_start = ros::Duration(0);
    trajectory_msg->trajectory.emplace_back(start_position);

    for (size_t idx = 1; idx < lon_plan_response.positions.size(); idx++) {
        auto lon_position = lon_plan_response.positions.at(idx);
        auto lat_position = lat_plan_response.positions.at(idx);

        fub_trajectory_msgs::TrajectoryPoint point;
        tf2::Vector3 rear_axle_position;
        try {
            auto position = analysis.coordinate_system->convertToCartesianCoords(lon_position, lat_position);
            rear_axle_position.setX(position.x());
            rear_axle_position.setY(position.y());
        } catch (std::invalid_argument & e) {
            if (trajectory_msg->trajectory.empty()) {
                ROS_WARN("Perhaps first points are outside of projection domain...");
                continue;
            } else {
                ROS_WARN("Reached coordinate system boundary. Skipping last trajectory positions. %s", e.what());
                break;
            }
        }

        tf2::Quaternion orientation;
        orientation.setRPY(0, 0, lat_plan_response.orientations.at(idx));
        // TODO: Ugly, but the version below didn't due to symbol lookup error
        // point.pose.orientation = tf2::toMsg<tf2::Quaternion, geometry_msgs::Quaternion>(orientation);
        point.pose.orientation.x = orientation.x();
        point.pose.orientation.y = orientation.y();
        point.pose.orientation.z = orientation.z();
        point.pose.orientation.w = orientation.w();

        // We planned only the longitudinal velocity. Laterally,
        // we assumed steering does not affect the longitudinal positions,
        // hence we added extra velocity (and acceleration) laterally. Find this missing bits.
        auto longitudinal_velocity = lon_plan_response.velocities.at(idx);
        auto longitudinal_acceleration = lon_plan_response.accelerations.at(idx);
        auto curvilinear_heading_angle = lat_plan_response.orientations.at(idx) - lat_plan.request.payload.theta_gamma.at(idx);
        if (curvilinear_heading_angle > M_PI) {
            curvilinear_heading_angle -= 2*M_PI;
        } else if (curvilinear_heading_angle < M_PI) {
            curvilinear_heading_angle += 2*M_PI;
        }
        auto rear_axle_velocity = longitudinal_velocity;
        auto rear_axle_acceleration = longitudinal_acceleration;
        if (curvilinear_heading_angle != 0) {
            rear_axle_velocity = std::sqrt(std::pow(longitudinal_velocity, 2) / (1 - std::pow(std::sin(curvilinear_heading_angle), 2)));
            rear_axle_acceleration = std::sqrt(std::pow(longitudinal_acceleration, 2) / (1 - std::pow(std::sin(curvilinear_heading_angle), 2)));
        }

        // TODO: extract this functionality in e.g. geometry/ackermann.h
        //       Done here, in ReachabilityAnalyser and in LQOptimizationPlanner
        auto front_axle_velocity = rear_axle_velocity;  // fallback
        auto front_axle_acceleration = rear_axle_acceleration;
        auto rear_axle_curvature = lat_plan_response.curvatures.at(idx);
        double virtual_front_wheel_angle = 0;
        double yaw_rate = 0;
        auto wheelbase = analysis.reach_config->config_vehicle.ego.wheelbase;
        if (rear_axle_curvature != 0) {
            virtual_front_wheel_angle = std::copysign(std::atan(wheelbase * rear_axle_curvature), rear_axle_curvature);
            auto front_axle_curvature = std::sin(virtual_front_wheel_angle) / wheelbase;
            front_axle_velocity = rear_axle_velocity * (rear_axle_curvature / front_axle_curvature);
            front_axle_acceleration = rear_axle_acceleration * (rear_axle_curvature / front_axle_curvature);
            yaw_rate = front_axle_curvature * front_axle_velocity;
        }

        auto vector_to_front_axle = tf2::quatRotate(orientation, {wheelbase, 0, 0});
        auto front_axle_position = rear_axle_position + vector_to_front_axle;
        point.pose.position.x = front_axle_position.x();
        point.pose.position.y = front_axle_position.y();

        point.velocity.linear.x = std::cos(virtual_front_wheel_angle) * front_axle_velocity;
        point.velocity.linear.y = std::sin(virtual_front_wheel_angle) * front_axle_velocity;
        point.velocity.angular.z = yaw_rate;

        point.acceleration.linear.x = std::cos(virtual_front_wheel_angle) * front_axle_acceleration;
        point.acceleration.linear.y = std::sin(virtual_front_wheel_angle) * front_axle_acceleration;

        point.time_from_start = ros::Duration(static_cast<double>(idx) * dt);

        trajectory_msg->trajectory.emplace_back(point);
    }

    ROS_INFO("Returning trajectory with size %zu", trajectory_msg->trajectory.size());
    return trajectory_msg;
}

void ReachabilityBasedPlanner::publishPlanningStep(const nav_msgs::Odometry & odometry,
                                                   const fub_trajectory_msgs::Trajectory & trajectory,
                                                   const LongitudinalPlan & longitudinal_plan,
                                                   const LateralPlan & lateral_plan) {
    if (!config_.publish_planning_step) {
        return;
    }

    PlanningStep msg;
    msg.odom = odometry;
    msg.trajectory = trajectory;
    msg.longitudinal_plan_request = longitudinal_plan.request.payload;
    msg.longitudinal_plan_response = longitudinal_plan.response.payload;
    msg.lateral_plan_request = lateral_plan.request.payload;
    msg.lateral_plan_response = lateral_plan.response.payload;
    pub_planning_step_.publish(msg);
}

void ReachabilityBasedPlanner::publishPlanningStep(const nav_msgs::Odometry & odometry) {
    publishPlanningStep(odometry, {}, {}, {});
}
}  // namespace fub_reachability_based_planner
