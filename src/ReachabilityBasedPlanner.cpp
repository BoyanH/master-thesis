#include <fub_reachability_based_planner/ReachabilityBasedPlanner.h>
#include <fub_trajectory_msgs/Trajectory.h>
#include <geometry/curvilinear_coordinate_system.h>
#include <ros/package.h>
#include <tf/transform_datatypes.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <reachset/data_structure/configuration.hpp>
#include "coroutine/collectors.h"
#include "driving_corridor/DrivingCorridorExtractor.h"
#include "fub_reachability_based_planner/PlanningStep.h"
#include "geometry_utils/geometry_utils.h"
#include "planning/LQOptimizationPlanner.h"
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
        auto analysis_start_stamp = ros::WallTime::now().toNSec();
        analysis = std::make_shared<reachability::ReachabilityAnalysis>(
            reachability_analyser->compute(parameters, base_config_));
        analysis->start_stamp = analysis_start_stamp;
        analysis->end_stamp = ros::WallTime::now().toNSec();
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
        publishPlanningStep(*parameters.start);
        ROS_ERROR("Path planning via reachability analysis failed: %s", ex.what());
    }

    reachability_visualizer->visualize(analysis);

    return trajectory;
}

fub_trajectory_msgs::TrajectoryPtr ReachabilityBasedPlanner::planViaReachabilityAnalysis(
    const fub_trajectory_planner::TrajectoryPlannerParameters & parameters,
    reachability::ReachabilityAnalysis & analysis) {
    int remaining_corridors = config_.max_corridors;
    int lon_corridors_to_skip = config_.skip_lon_corridors;
    LongitudinalPlan lon_plan;
    LateralPlan lat_plan;
    auto lon_dc_generator = driving_corridor::DrivingCorridorExtractor::extractLongitudinal(*analysis.reachable_set,
                                                                                            config_.max_nodes_pre_dfs);
    for (auto lon_dc_it = lon_dc_generator.begin(); lon_dc_it != lon_dc_generator.end();) {
        // Skip up to configured amount of corridors
        // Also increments iterator instead of within for loop to do so
        driving_corridor::DrivingCorridor lon_corridor = *lon_dc_it;
        do {
            remaining_corridors--;
            lon_corridor = *lon_dc_it;
            lon_dc_it++;
        }
        while (lon_corridors_to_skip-- > 0 && lon_dc_it != lon_dc_generator.end());

        analysis.lon_corridor = std::make_unique<driving_corridor::DrivingCorridor>(lon_corridor);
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

            lat_plan = planner->planLaterally(lon_plan_response, parameters, base_config_, config_, analysis);
            ROS_INFO("Planned laterally.");
            if (lat_plan.response.success) {
                auto trajectory = createTrajectory(parameters, analysis, lon_plan, lat_plan);
                publishPlanningStep(*parameters.start, analysis, *trajectory, lon_plan, lat_plan);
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
    // NOTE: Path follower expects the timestamp of the odometry used for planning.
    //       It then computes the delay in planning and chooses the point to follow
    //       based on that and configured lookup time.
    //       `time_from_start` is then really the planned time between points.
    trajectory_msg->header.stamp = parameters.start->header.stamp;

    // Set first position to be equal to given planning parameters;
    // Mandatory for trajectory freezing, expected by PathFollower.
    fub_trajectory_msgs::TrajectoryPoint start_position;
    start_position.pose = parameters.start->pose.pose;
    start_position.velocity = parameters.start->twist.twist;
    start_position.acceleration.linear.x = parameters.accel;
    start_position.time_from_start = ros::Duration(0);
    trajectory_msg->trajectory.emplace_back(start_position);
    fub_trajectory_msgs::TrajectoryPoint & last_point = start_position;

    for (size_t idx = 1; idx < lon_plan_response.positions.size(); idx++) {
        fub_trajectory_msgs::TrajectoryPoint point;

        // Set orientation from lateral plan
        tf2::Quaternion orientation;
        orientation.setRPY(0, 0, lat_plan_response.orientations.at(idx));
        point.pose.orientation = tf2::toMsg(orientation);

        // Retrieve planned rear axle position by converting planned
        // longitudinal and lateral positions from curvilinear to cartesian coordinates
        // Skip if first points are outside the projection domain, abort of projection domain border reached.
        auto lon_position = lon_plan_response.positions.at(idx);
        auto lat_position = lat_plan_response.positions.at(idx);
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

        // Determine the front axle position given the planned rear axle position.
        auto wheelbase = analysis.reach_config->config_vehicle.ego.wheelbase;
        auto vector_to_front_axle = tf2::quatRotate(orientation, {wheelbase, 0, 0});
        auto front_axle_position = rear_axle_position + vector_to_front_axle;
        point.pose.position.x = front_axle_position.x();
        point.pose.position.y = front_axle_position.y();

        // Compute and set velocity and acceleration by real travelled distance.
        point.velocity = getVelocity(last_point.pose, point.pose, ros::Duration(dt), wheelbase);
        // TODO: We can't publish the correct acceleration, as this breaks the trajectory freezing functionality.
        //       As the true linear acceleration (x/y) is not contained in the trajectory planner parameters,
        //       and neither is the angular acceleration, the first published trajectory point will never
        //       match the last maintained one. See fub_trajectory_tools::TrajectoryMaintainer::append
        auto acceleration_vector = geometry_utils::getScaledGeometryVector(
            geometry_utils::getGeometryVectorsDiff(point.velocity.linear, last_point.velocity.linear), 1 / dt);
        double acceleration_direction = acceleration_vector.x > 0 ? 1 : -1;
        point.acceleration.linear.x =
            acceleration_direction * geometry_utils::getGeometryVectorNorm(acceleration_vector);

        // Stamp and append
        point.time_from_start = last_point.time_from_start + ros::Duration(dt);
        trajectory_msg->trajectory.emplace_back(point);
        last_point = point;
    }

    if (trajectory_msg->trajectory.size() == 2) {
        ROS_WARN("Not returning trajectory of size 2, not handled properly by fub_navigation.");
        return {};
    }

    ROS_INFO("Returning trajectory with size %zu", trajectory_msg->trajectory.size());
    return trajectory_msg;
}

geometry_msgs::Twist ReachabilityBasedPlanner::getVelocity(const geometry_msgs::Pose & previous,
                                                           const geometry_msgs::Pose & current,
                                                           const ros::Duration & time_diff, double wheelbase_length) {
    double angle = tf::getYaw(current.orientation) - tf::getYaw(previous.orientation);

    // Normalize angle in [-M_PI, M_PI)
    if (angle < -M_PI) {
        angle += 2 * M_PI;
    } else if (angle >= M_PI) {
        angle -= 2 * M_PI;
    }

    // Compute the travelled distance based on circular segment,
    // or just straight line when orientations are equal.
    double euclidean = std::sqrt(std::pow(current.position.x - previous.position.x, 2) +
                                 std::pow(current.position.y - previous.position.y, 2));
    double dist = euclidean;
    if (angle != 0) {
        double radius = euclidean / (2 * std::sin(angle / 2.0));
        dist = std::abs(angle * radius);
    }

    // Compute the virtual front wheel angle.
    // Needed to set proper x and y components of velocity.
    auto front_axle_velocity = dist / time_diff.toSec();
    auto yaw_rate = angle / time_diff.toSec();
    double virtual_front_wheel_angle = 0;
    if (front_axle_velocity > 0.1) {
        virtual_front_wheel_angle = std::asin((wheelbase_length * yaw_rate) / front_axle_velocity);
    }

    // Set velocity components based on virtual front wheel angle and total velocity,
    // angular velocity based on yaw rate.
    geometry_msgs::Twist velocity;
    velocity.linear.x = std::cos(virtual_front_wheel_angle) * front_axle_velocity;
    velocity.linear.y = std::sin(virtual_front_wheel_angle) * front_axle_velocity;
    velocity.angular.z = yaw_rate;

    return velocity;
}

void ReachabilityBasedPlanner::publishPlanningStep(const nav_msgs::Odometry & odometry,
                                                   const reachability::ReachabilityAnalysis & analysis,
                                                   const fub_trajectory_msgs::Trajectory & trajectory,
                                                   const LongitudinalPlan & longitudinal_plan,
                                                   const LateralPlan & lateral_plan) {
    if (!config_.publish_planning_step) {
        return;
    }

    PlanningStep msg;
    msg.total_end_stamp = ros::WallTime::now().toNSec();
    msg.reach_analysis_start_stamp = analysis.start_stamp;
    msg.reach_analysis_end_stamp = analysis.end_stamp;
    msg.odom = odometry;
    msg.trajectory = trajectory;
    msg.longitudinal_plan_request = longitudinal_plan.request.payload;
    msg.longitudinal_plan_response = longitudinal_plan.response.payload;
    msg.lateral_plan_request = lateral_plan.request.payload;
    msg.lateral_plan_response = lateral_plan.response.payload;

    if (analysis.reference_path) {
        for (auto & point : *analysis.reference_path) {
            geometry_msgs::Point msg_point;
            msg_point.x = point.x();
            msg_point.y = point.y();
            msg.reference_path.emplace_back(msg_point);
        }
    }

    pub_planning_step_.publish(msg);
}

void ReachabilityBasedPlanner::publishPlanningStep(const nav_msgs::Odometry & odometry) {
    publishPlanningStep(odometry, {}, {}, {}, {});
}
}  // namespace fub_reachability_based_planner
