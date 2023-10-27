#include "ReachabilityAnalyser.h"
#include <fub_reachability_based_planner/PlanningException.h>
#include <fub_trajectory_planner/TrajectoryPlannerParameters.h>
#include <ros/package.h>
#include <reachset/data_structure/configuration.hpp>
#include <reachset/utility/collision_checker.hpp>
#include "ReachabilityAnalysis.h"

#include <autonomos_atlas_lib/Lane.h>
#include <autonomos_atlas_lib/Lanes.h>
#include <autonomos_atlas_lib/RoadSection.h>
#include <autonomos_atlas_lib/Spline.h>
#include <fub_atlas_tools/HelperFunctions.h>
#include <fub_reachability_based_planner/ReachabilityBasedPlannerConfig.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf/exceptions.h>
#include <tf2/LinearMath/Quaternion.h>

using namespace fub_reachability_based_planner::reachability;

ReachabilityAnalyser::ReachabilityAnalyser() : tfListener(tfBuffer) {
    std::string config_file_path = ros::package::getPath("fub_reachability_based_planner") + "/params/commonroad/config.yml";
    reach_config = reach::Configuration::load_configuration(config_file_path);
    reach_config->config_planning.reference_point = reach::ReferencePoint::REAR;
}
ReachabilityAnalyser::~ReachabilityAnalyser() {}

void ReachabilityAnalyser::setConfig(ReachabilityBasedPlannerConfig & config) {
    config_ = config;
}

ReachabilityAnalysis ReachabilityAnalyser::compute(const fub_trajectory_planner::TrajectoryPlannerParameters & parameters) {
    reachability::ReachabilityAnalysis analysis;
    geometry_msgs::Point rear_axle_position = getRearAxlePosition(*parameters.start);
    // TODO: The computation of the reference path and coordinate system is expensive
    //       and can be done only once if no new lanes are found in the global route.
    analysis.reference_path = std::make_unique<geometry::EigenPolyline>(
        computeReferencePath(parameters, rear_axle_position)
    );
    analysis.coordinate_system = std::make_shared<geometry::CurvilinearCoordinateSystem>(
        *analysis.reference_path
    );
    auto collision_checker = reach::create_curvilinear_collision_checker(
        std::vector<reach::Polyline>(),  // static obstacles
        std::map<int, std::vector<reach::Polyline>>(),  // dynamic obstacles
        analysis.coordinate_system,
        reach_config->vehicle().ego.radius_inflation,
        reach_config->reachable_set().num_threads,
        reach_config->reachable_set().rasterize_obstacles,
        reach_config->reachable_set().rasterize_exclude_static
    );

    setInitialPosition(*parameters.start, rear_axle_position, *reach_config, *analysis.coordinate_system);
    // TODO: might set planning.dt as well

    analysis.reachable_set = std::make_unique<reach::ReachableSet>(reach_config, collision_checker);

    analysis.reachable_set->compute(0, 30);

    return analysis;
}

geometry::EigenPolyline ReachabilityAnalyser::computeReferencePath(
    const fub_trajectory_planner::TrajectoryPlannerParameters & parameters, const geometry_msgs::Point & rear_axle_position) const {
    geometry::EigenPolyline reference_path;
    auto lane_route = parameters.laneroute;
    auto map = parameters.map;

    // This always represents continuing to drive forward on the next lane
    // with no lane changes. Naturally, this is the initial lane the
    // ego vehicle is on at the beginning.
    autonomos::atlas::ConstLanePtr current_lane = getInitialLane(parameters, rear_axle_position);

    // The route segments to create a reference path for.
    auto segments = std::vector(lane_route->segments.begin(), lane_route->segments.end());

    // In case the current_lane, where the vehicle is positioned, is not in the route,
    // i.e. is the previous one, add a section for it.
    auto first_section = map->roadSection(segments.begin()->roadsection_id.data);
    if (first_section->uniqueId() != current_lane->roadSection()->uniqueId()) {
        autonomos_navigation_msgs::WeightedLane missingLane;
        missingLane.roadsection_id.data = current_lane->roadSection()->uniqueId();
        missingLane.lane_id.data = current_lane->uniqueId();

        autonomos_navigation_msgs::RouteSegment missingFirstSegment;
        missingFirstSegment.lanes.push_back(missingLane);
        segments.insert(segments.begin(), missingFirstSegment);
    }

    // Create reference path by iteratively interpolating
    // between the current and next optimal lane.
    auto segment_iterator = segments.begin();
    while (segment_iterator != segments.end()) {
        // Retrieve the optimal lane for the current segment
        auto segment_lanes = segment_iterator->lanes;
        auto optimal_weighted_lane = min_element(segment_lanes.begin(), segment_lanes.end(),
                                                 [](auto a, auto b) { return a.start_weight < b.start_weight; });
        autonomos::atlas::ConstLanePtr optimal_lane = map->lane(optimal_weighted_lane->lane_id.data);
        auto optimal_spline = optimal_lane->drive();

        // Ensure we sample at least two points per section
        auto effective_path_resolution = fmin(config_.reference_path_resolution * meters, optimal_spline->length() / 2);
        // Or even 3 if we got only one section. This ensures the reference path always has at least 3 points.
        if (segments.size() == 1) {
            effective_path_resolution = fmin(config_.reference_path_resolution * meters, optimal_spline->length() / 3);
        }

        // Sample the spline of driving on the lane as suggested by the global planner
        auto optimal_trajectory = optimal_spline->sample(0*meters, optimal_spline->length(), effective_path_resolution);

        // Sample an equally sized trajectory of continuing on the current lane
        auto current_spline = current_lane->drive();
        auto forward_trajectory =
            current_spline->sample(0*meters, current_spline->length(),
                                   current_spline->length() / optimal_trajectory.size());

        // The last point on the previous road section and the
        // first point on the current are essentially the same.
        // Having two points very close to one another
        // breaks the curvilinear system due to numerical issues, so don't.
        int first_trajectory_index = reference_path.empty() ? 0 : 1;

        // Linearly interpolate between two trajectories, so that
        // the path is representing a lane change for the duration of the entire lane
        for (int i = first_trajectory_index; i < optimal_trajectory.size(); i++) {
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
        if (++segment_iterator != segments.end()) {
            auto current_weighted_lane =
                fub_atlas_tools::getSuccessor(*optimal_weighted_lane, *(segment_iterator), map);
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
    const fub_trajectory_planner::TrajectoryPlannerParameters & parameters,
    const geometry_msgs::Point & rear_axle_position) {
    autonomos::atlas::Position initial_position(rear_axle_position.x * meters, rear_axle_position.y * meters,
                                                rear_axle_position.z * meters);

    // We assume the initial lane is within the first road section
    // or in one of its predecessor lanes
    auto initial_section = parameters.map->roadSection(parameters.laneroute->segments.begin()->roadsection_id.data);
    std::vector<fub_atlas_tools::ConstLanePtr> possible_initial_lanes;
    for (auto lane : *initial_section->lanes()) {
        possible_initial_lanes.push_back(lane);

        auto previous_lanes = lane->incomingConnections();
        possible_initial_lanes.insert(possible_initial_lanes.end(), previous_lanes->begin(), previous_lanes->end());
    }

    auto closest_lane = fub_atlas_tools::closestLane(initial_position, possible_initial_lanes, .1 * meters);

    // Ensure that the vehicle is on the closest lane.
    autonomos::atlas::Position rear_axle_atlas_position{rear_axle_position.x * meters, rear_axle_position.y * meters,
                                                        rear_axle_position.z * meters};
    auto distance_to_closest_lane = closest_lane->distance(rear_axle_atlas_position, 1 * meters);
    auto closest_lane_width = closest_lane->width(rear_axle_atlas_position, 1 * meters).width;
    if (distance_to_closest_lane > closest_lane_width) {
        throw PlanningException("The closest lane on the global route is nowhere near the ego vehicle!");
    }

    return closest_lane;
}

void ReachabilityAnalyser::setInitialPosition(const nav_msgs::Odometry & odometry,
                                              const geometry_msgs::Point & rear_axle_position,
                                              reach::Configuration & reach_config,
                                              const geometry::CurvilinearCoordinateSystem & coordinate_system) {
    // Set the position in curvilinear coordinates.
    Eigen::Vector2d position_in_cvln;
    position_in_cvln = coordinate_system.convertToCurvilinearCoords(rear_axle_position.x, rear_axle_position.y);

    reach_config.config_planning.p_lon_initial = position_in_cvln.x();
    reach_config.config_planning.p_lat_initial = position_in_cvln.y();

    // Compute the velocity in curvilinear coordinates.
    // We first need the tangent vector to the reference path and the
    // unit vector of direction of the vehicle. Then we can
    // use the angle between these vectors to compute the velocities
    // in the direction of the reference path.
    auto ref_path_2d_vector = coordinate_system.tangent(position_in_cvln.x());
    auto ref_path_vector = tf2::Vector3(ref_path_2d_vector.x(), ref_path_2d_vector.y(), 0);

    auto orientation = odometry.pose.pose.orientation;
    tf2::Quaternion orientation_quaternion = tf2::Quaternion(orientation.x, orientation.y, orientation.z, orientation.w);
    auto direction_vector = tf2::quatRotate(orientation_quaternion, {1, 0, 0});

    auto cos_cvln_orientation = tf2::tf2Dot(ref_path_vector, direction_vector);
    // We don't care about the sign here, the velocity shall always be positive!
    auto sin_cvln_orientation = sqrt(1 - pow(cos_cvln_orientation, 2));

    double velocity = odometry.twist.twist.linear.x;
    reach_config.config_planning.v_lon_initial = velocity * cos_cvln_orientation;
    reach_config.config_planning.v_lat_initial = velocity * sin_cvln_orientation;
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
        // Assume no translation. The distance between the front and rear axle is not that big to matter so much.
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
