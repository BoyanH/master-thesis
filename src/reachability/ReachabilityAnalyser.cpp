#include "ReachabilityAnalyser.h"
#include "ReachabilityAnalysis.h"
#include <fub_trajectory_planner/TrajectoryPlannerParameters.h>
#include <ros/package.h>
#include <reachset/data_structure/configuration.hpp>
#include <reachset/utility/collision_checker.hpp>

#include <autonomos_atlas_lib/Lane.h>
#include <autonomos_atlas_lib/Lanes.h>
#include <autonomos_atlas_lib/RoadSection.h>
#include <autonomos_atlas_lib/Spline.h>
#include <fub_atlas_tools/HelperFunctions.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf/exceptions.h>
#include <tf2/LinearMath/Quaternion.h>

using namespace fub_reachability_based_planner::reachability;

ReachabilityAnalyser::ReachabilityAnalyser() : tfListener(tfBuffer) {
    std::string config_file_path = ros::package::getPath("fub_reachability_based_planner") + "/params/commonroad/config.yml";
    config = reach::Configuration::load_configuration(config_file_path);
}
ReachabilityAnalyser::~ReachabilityAnalyser() {}

ReachabilityAnalysis ReachabilityAnalyser::compute(const fub_trajectory_planner::TrajectoryPlannerParameters & parameters) {
    reachability::ReachabilityAnalysis analysis;

    analysis.reference_path = std::make_unique<geometry::EigenPolyline>(
        computeReferencePath(parameters)
    );
    analysis.coordinate_system = std::make_shared<geometry::CurvilinearCoordinateSystem>(
        *analysis.reference_path
    );
    auto collision_checker = reach::create_curvilinear_collision_checker(
        std::vector<reach::Polyline>(),  // static obstacles
        std::map<int, std::vector<reach::Polyline>>(),  // dynamic obstacles
        analysis.coordinate_system,
        config->vehicle().ego.radius_inflation,
        config->reachable_set().num_threads,
        config->reachable_set().rasterize_obstacles,
        config->reachable_set().rasterize_exclude_static
    );

    auto rear_axle_position = getRearAxlePosition(*parameters.start);

    analysis.reachable_set = std::make_unique<reach::ReachableSet>(config, collision_checker);

    analysis.reachable_set->compute(0, 30);

    return analysis;
}

geometry::EigenPolyline ReachabilityAnalyser::computeReferencePath(
    const fub_trajectory_planner::TrajectoryPlannerParameters & parameters) {
    geometry::EigenPolyline reference_path;
    auto lane_route = parameters.laneroute;
    auto map = parameters.map;

    // This always represents continuing to drive forward on the next lane
    // with no lane changes. Naturally, this is the initial lane the
    // ego vehicle is on at the beginning.
    autonomos::atlas::ConstLanePtr current_lane = getInitialLane(parameters);

    auto lane_route_segment_iterator = lane_route->segments.begin();
    while (lane_route_segment_iterator != lane_route->segments.end()) {
        // Retrieve the optimal lane for the current segment
        auto segment_lanes = lane_route_segment_iterator->lanes;
        auto optimal_weighted_lane = min_element(segment_lanes.begin(), segment_lanes.end(),
                                                 [](auto a, auto b) { return a.start_weight < b.start_weight; });
        autonomos::atlas::ConstLanePtr optimal_lane = map->lane(optimal_weighted_lane->lane_id.data);


        // Sample the spline of driving on the lane as suggested by the global planner
        auto optimal_spline = optimal_lane->drive();
        auto optimal_trajectory = optimal_spline->sample(0*meters, optimal_spline->length(), .1 * meters);

        // Sample an equally sized trajectory of continuing on the current lane
        auto current_spline = current_lane->drive();
        auto forward_trajectory =
            current_spline->sample(0*meters, current_spline->length(),
                                   current_spline->length() / optimal_trajectory.size());

        // Linearly interpolate between two trajectories, so that
        // the path is representing a lane change for the duration of the entire lane
        for (int i = 0; i < optimal_trajectory.size(); i++) {
            // we want to start on the current and end on the optimal trajectory, linearly
            double weight_of_optimal = (i + 1) / static_cast<double>(optimal_trajectory.size());
            autonomos::atlas::Position trajectory_position =
                (weight_of_optimal * optimal_trajectory[i] + (1 - weight_of_optimal) * forward_trajectory[i]);

            // Create and store trajectory point
            Eigen::Vector2d reference_path_point;
            reference_path_point[0] = trajectory_position[0].value();
            reference_path_point[1] = trajectory_position[1].value();
            reference_path.push_back(reference_path_point);
        }

        // If we didn't reach the last segment,
        // retrieve the successor of optimal_lane, now current_lane
        if (++lane_route_segment_iterator != lane_route->segments.end()) {
            auto current_weighted_lane =
                fub_atlas_tools::getSuccessor(*optimal_weighted_lane, *(lane_route_segment_iterator), map);
            current_lane = map->lane(current_weighted_lane->lane_id.data);
        }
    }

    return reference_path;
}

/**
 * @returns the closest lane to the start position in the planning problem
 * in the same road section as the first segment of the global route.
 */
fub_atlas_tools::ConstLanePtr ReachabilityAnalyser::getInitialLane(
    const fub_trajectory_planner::TrajectoryPlannerParameters & parameters) {
    auto initial_pose = parameters.start->pose.pose.position;
    autonomos::atlas::Position initial_position(initial_pose.x * meters, initial_pose.y * meters,
                                                initial_pose.z * meters);

    // We assume the initial lane is within the first road section
    auto initial_section = parameters.map->roadSection(parameters.laneroute->segments.begin()->roadsection_id.data);
    std::vector<fub_atlas_tools::ConstLanePtr> possible_initial_lanes;
    for (auto lane : *initial_section->lanes()) {
        possible_initial_lanes.push_back(lane);
    }

    return fub_atlas_tools::closestLane(initial_position, possible_initial_lanes, .1 * meters);
}

geometry_msgs::Point ReachabilityAnalyser::getRearAxlePosition(const nav_msgs::Odometry & odometry) {
    string source_frame = odometry.child_frame_id;
    string target_frame = "rear_base_link";

    geometry_msgs::TransformStamped target_to_source_transformation;
    try {
        target_to_source_transformation = tfBuffer.lookupTransform(source_frame, target_frame, ros::Time(0));
    }
    catch(tf::TransformException& ex){
        ROS_ERROR("Received an exception trying to retrieve transform from \"%s\" to \"%s\": %s", source_frame.data(), target_frame.data(), ex.what());
        // Assume no translation...
    }

    auto translation_to_target = target_to_source_transformation.transform.translation;
    tf2::Vector3 static_vector_to_target{translation_to_target.x, translation_to_target.y, translation_to_target.z};

    auto orientation = odometry.pose.pose.orientation;
    tf2::Quaternion orientation_quaternion = tf2::Quaternion(orientation.x, orientation.y, orientation.z, orientation.w);

    auto vector_to_target = tf2::quatRotate(orientation_quaternion, static_vector_to_target);

    auto odom_position = odometry.pose.pose.position;

    geometry_msgs::Point rear_axle_position;
    rear_axle_position.x = odom_position.x + vector_to_target.x();
    rear_axle_position.y = odom_position.y + vector_to_target.y();
    rear_axle_position.z = odom_position.z + vector_to_target.z();

    return rear_axle_position;
}
