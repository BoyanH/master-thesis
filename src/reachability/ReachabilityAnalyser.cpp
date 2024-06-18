#include "ReachabilityAnalyser.h"
#include <fub_reachability_based_planner/PlanningException.h>
#include <fub_trajectory_planner/TrajectoryPlannerParameters.h>
#include <ros/package.h>
#include <algorithm>
#include <reachset/data_structure/configuration.hpp>
#include "ReachabilityAnalysis.h"

#include <autonomos_atlas_lib/Atlas.h>
#include <autonomos_atlas_lib/Boundary.h>
#include <autonomos_atlas_lib/Lane.h>
#include <autonomos_atlas_lib/Lanes.h>
#include <autonomos_atlas_lib/Position.h>
#include <autonomos_atlas_lib/RoadSection.h>
#include <autonomos_atlas_lib/Vector.h>
#include <autonomos_obstacle_msgs/PredictedObstacle.h>
#include <fub_atlas_tools/HelperFunctions.h>
#include <fub_trajectory_planner/TrajectoryPlannerConfig.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf/exceptions.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_eigen/tf2_eigen.h>
#include <reachset/data_structure/reach/reach_set.hpp>
#include <reachset/utility/collision_checker.hpp>

namespace fub_reachability_based_planner::reachability {

ReachabilityAnalyser::ReachabilityAnalyser() : tfListener(tfBuffer) {
    std::string config_file_path = ros::package::getPath("fub_reachability_based_planner") + "/params/commonroad/config.yml";
    reach_config = reach::Configuration::load_configuration(config_file_path);
}
ReachabilityAnalyser::~ReachabilityAnalyser() = default;

void ReachabilityAnalyser::setConfig(ReachabilityBasedPlannerConfig & config) {
    config_ = config;
}

ReachabilityAnalysis ReachabilityAnalyser::compute(
    const fub_trajectory_planner::TrajectoryPlannerParameters & parameters,
    const fub_trajectory_planner::TrajectoryPlannerConfig & base_config,
    const std::vector<tf2::Vector3> & last_trajectory) {
    reachability::ReachabilityAnalysis analysis;

    setCommonRoadReachConfig(base_config, parameters.start, parameters.accel);

    geometry_msgs::Point rear_axle_position = getRearAxlePosition(*parameters.start);
    auto initial_lane = getInitialLane(parameters, rear_axle_position);
    auto route_segments = getRouteSegmentsIncludingInitialLane(parameters, initial_lane);

    if (config_.freeze_reference_path && last_reference_path_) {
        analysis.reference_path = last_reference_path_;
    }
    else if (config_.feed_back_trajectory_as_reference && !last_trajectory.empty()) {
        last_reference_path_ = std::make_shared<geometry::EigenPolyline>(
            createReferencePath(last_trajectory, config_.reference_path_resolution));
        analysis.reference_path = last_reference_path_;
    }
    else {
        last_reference_path_ = std::make_shared<geometry::EigenPolyline>(
            createReferencePath(initial_lane, route_segments, parameters.map, config_.reference_path_resolution));
        analysis.reference_path = last_reference_path_;
    }

    analysis.coordinate_system = std::make_shared<geometry::CurvilinearCoordinateSystem>(
        *analysis.reference_path
    );
    // Needed for longitudinal enlargement
    analysis.coordinate_system->computeAndSetCurvature();
    reach_config->planning().CLCS = analysis.coordinate_system;

    setInitialPosition(*parameters.start, rear_axle_position, *reach_config, *analysis.coordinate_system);

    auto static_obstacles = createStaticObstacles(*parameters.predicted_obstacles, *reach_config, config_);

    auto road_boundaries = createRoadBoundaries(parameters, route_segments, config_);
    // road_boundaries are treated as static obstacles. Move them!
    static_obstacles.reserve(static_obstacles.size() + road_boundaries.size());
    std::move(road_boundaries.begin(), road_boundaries.end(), std::back_inserter(static_obstacles));

    auto dynamic_obstacles = createDynamicObstacles(*parameters.predicted_obstacles, *reach_config, config_);

    auto collision_checker = reach::create_curvilinear_collision_checker(
        static_obstacles,
        dynamic_obstacles,
        analysis.coordinate_system,
        reach_config->vehicle().ego.radius_inflation,
        reach_config->reachable_set().num_threads,
        reach_config->reachable_set().rasterize_obstacles,
        reach_config->reachable_set().rasterize_exclude_static
    );

    analysis.reach_config = reach_config;

    analysis.reachable_set = std::make_unique<reach::ReachableSet>(reach_config, collision_checker);

    // TODO: Clean up as proper constraint
    //       Currently, the planned longitudinal velocity can exceed the one of the reachability analysis.
    //       Crashes badly, i.e. we can't catch the exception, hence throw a "nice" one here.
    if (reach_config->vehicle().ego.v_lon_max < reach_config->planning().v_lon_initial ||
        std::abs(reach_config->vehicle().ego.v_lat_max) < std::abs(reach_config->planning().v_lat_initial)) {
        throw std::invalid_argument("Initial velocity is not within constraints!");
    }

    analysis.reachable_set->compute(reach_config->planning().step_start, reach_config->planning().steps_computation);

    return analysis;
}

void ReachabilityAnalyser::setCommonRoadReachConfig(const fub_trajectory_planner::TrajectoryPlannerConfig & base_config,
                                                    const nav_msgs::OdometryConstPtr & initial_odometry, double accel) {
    auto & planning = reach_config->planning();
    planning.dt = base_config.trajectory_step_duratition;
    planning.steps_computation =
        static_cast<int>(std::ceil(base_config.trajectory_duration / base_config.trajectory_step_duratition));

    auto & ego = reach_config->vehicle().ego;
    auto linear_twist = initial_odometry->twist.twist.linear;
    auto initial_velocity = tf2::Vector3(linear_twist.x, linear_twist.y, linear_twist.z).length();
    // Allow for 10% higher speed (than wanted or current) in reachability analysis.
    ego.v_lon_max = 1.1 * std::max(base_config.constant_speed_limit, initial_velocity);
    ego.a_lon_max = 1.1 * std::max(base_config.max_longitudinal_acceleration, accel);
    ego.a_lon_min = 1.1 * std::min(-base_config.soft_brake_acc_const, accel);
    ego.a_lat_max = base_config.max_centrifugal_acceleration;
    ego.a_lat_min = -base_config.max_centrifugal_acceleration;
}

geometry::EigenPolyline ReachabilityAnalyser::createReferencePath(
    const autonomos::atlas::ConstLanePtr & initial_lane,
    const std::vector<autonomos_navigation_msgs::RouteSegment> & segments,
    const std::shared_ptr<autonomos::atlas::Atlas const> & map, double resolution) {
    geometry::EigenPolyline reference_path;

    // This always represents continuing to drive forward on the next lane
    // with no lane changes. Naturally, this is the initial lane the
    // ego vehicle is on at the beginning.
    autonomos::atlas::ConstLanePtr current_lane = initial_lane;

    // Create reference path by iteratively interpolating
    // between the current and next optimal lane.
    auto segment_iterator = segments.begin();
    while (segment_iterator != segments.end()) {
        // Retrieve the optimal lane for the current segment and its spline
        auto segment_lanes = segment_iterator->lanes;
        auto optimal_weighted_lane = std::min_element(segment_lanes.begin(), segment_lanes.end(),
                                                 [](auto a, auto b) { return a.start_weight < b.start_weight; });
        autonomos::atlas::ConstLanePtr optimal_lane = map->lane(optimal_weighted_lane->lane_id.data);
        auto optimal_spline = optimal_lane->drive();

        // Ensure we sample at least two points per section and 3 in total
        int points_to_sample = segments.size() == 1 ? 3 : 2;
        vector<autonomos::atlas::Position> optimal_trajectory = sampleAtLeastNPointsWithResolutionFrom(
            points_to_sample, resolution * meters, optimal_spline);

        // Sample an equally sized trajectory of continuing on the current lane
        auto current_spline = current_lane->drive();
        auto forward_trajectory =
            current_spline->sample(0*meters, current_spline->length(),
                                   current_spline->length() / optimal_trajectory.size());

        // The last point on the previous road section and the
        // first point on the current are essentially the same.
        // Having two points very close to one another
        // breaks the curvilinear system due to numerical issues, so don't.
        unsigned int first_trajectory_index = reference_path.empty() ? 0 : 1;

        // Linearly interpolate between two trajectories, so that
        // the path is representing a lane change for the duration of the entire lane
        for (unsigned int i = first_trajectory_index; i < optimal_trajectory.size(); i++) {
            // we want to start on the current and end on the optimal trajectory, linearly
            double weight_of_optimal = (i + 1) / static_cast<double>(optimal_trajectory.size());
            autonomos::atlas::Position trajectory_position =
                (weight_of_optimal * optimal_trajectory[i] + (1 - weight_of_optimal) * forward_trajectory[i]);

            // Create and store trajectory point
            Eigen::Vector2d reference_path_point;
            reference_path_point[0] = trajectory_position[0].value();
            reference_path_point[1] = trajectory_position[1].value();
            reference_path.emplace_back(reference_path_point);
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

geometry::EigenPolyline ReachabilityAnalyser::createReferencePath(const std::vector<tf2::Vector3> & last_trajectory,
                                                                  double resolution) {
    geometry::EigenPolyline reference_path;

    auto back_gradient = (last_trajectory.at(0) - last_trajectory.at(1)).normalized();
    auto first_point = last_trajectory.at(0) + 10 * back_gradient;
    reference_path.emplace_back(toEigen(first_point));


    for (auto & point : last_trajectory) {
        Eigen::Vector2d reference_path_point = toEigen(point);

        if (reference_path.empty() || point == last_trajectory.back() ||
            (reference_path.back() - reference_path_point).norm() >= resolution) {
            reference_path.emplace_back(reference_path_point);
        }
    }

    auto front_gradient =
        (last_trajectory.at(last_trajectory.size() - 1) - last_trajectory.at(last_trajectory.size() - 2)).normalized();
    auto last_point = last_trajectory.at(last_trajectory.size() - 1) + 10 * front_gradient;
    reference_path.emplace_back(toEigen(last_point));

    return reference_path;
}

Eigen::Vector2d ReachabilityAnalyser::toEigen(const tf2::Vector3 & vector) {
    Eigen::Vector2d eigen;

    eigen[0] = vector.x();
    eigen[1] = vector.y();

    return eigen;
}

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
        possible_initial_lanes.emplace_back(lane);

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
    // 1. Compute velocity at rear axle center point
    // 2. Create a velocity vector based on vehicle orientation
    // 3. Use scalar projections of that vector onto the reference path's
    // tangential and normal vectors to compute longitudinal and lateral velocity respectively.

    // 1. rear axle center point velocity
    auto & linear_twist = odometry.twist.twist.linear;
    auto yaw_rate = odometry.twist.twist.angular.z;
    auto wheelbase_length = reach_config.vehicle().ego.wheelbase;
    double front_axle_center_point_velocity = std::sqrt(std::pow(linear_twist.x, 2) + std::pow(linear_twist.y, 2));
    double virtual_front_wheel_angle = 0;
    if (front_axle_center_point_velocity > 0.1) {
        virtual_front_wheel_angle = std::asin((wheelbase_length * yaw_rate)/front_axle_center_point_velocity);
    }
    double rear_axle_center_point_velocity = front_axle_center_point_velocity * cos(virtual_front_wheel_angle);

    // 2. velocity vector
    auto orientation = odometry.pose.pose.orientation;
    tf2::Quaternion orientation_quaternion = tf2::Quaternion(orientation.x, orientation.y, orientation.z, orientation.w);
    auto velocity_vector = tf2::quatRotate(orientation_quaternion, {rear_axle_center_point_velocity, 0, 0});

    // 3. tangential and normal vector
    auto ref_path_2d_normal = coordinate_system.normal(position_in_cvln.x());
    auto ref_path_normal = tf2::Vector3(ref_path_2d_normal.x(), ref_path_2d_normal.y(), 0);
    auto ref_path_2d_tangent = coordinate_system.tangent(position_in_cvln.x());
    auto ref_path_tangent = tf2::Vector3(ref_path_2d_tangent.x(), ref_path_2d_tangent.y(), 0);

    // Finally, longitudinal and lateral velocity via scalar projections
    reach_config.config_planning.v_lon_initial = velocity_vector.dot(ref_path_tangent);
    reach_config.config_planning.v_lat_initial = velocity_vector.dot(ref_path_normal);
}

geometry_msgs::Point ReachabilityAnalyser::getRearAxlePosition(const nav_msgs::Odometry & odometry) {
    // TODO: We're using wheelbase length and assuming odometry of front axle in setInitialPosition() anyways,
    //       should this method be simplified not to use transforms?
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

autonomos::atlas::ConstLanePtr ReachabilityAnalyser::getLeftmostLaneInSection(
    const autonomos::atlas::ConstRoadSectionPtr & section) {
    // Atlas lanes are always ordered right to left.
    // Therefore, just take the last one.
    return *(--section->lanes()->end());
}

autonomos::atlas::ConstLanePtr ReachabilityAnalyser::getRightmostLaneInSection(
    const autonomos::atlas::ConstRoadSectionPtr & section) {
    // Atlas lanes are always ordered right to left.
    // Therefore, just take the first one.
    return *section->lanes()->begin();
}

fub_atlas_tools::ConstLanePtr ReachabilityAnalyser::getLeftNeighbourBeyondSection(
    const fub_atlas_tools::ConstLanePtr & lane, const std::shared_ptr<autonomos::atlas::Atlas const> & map) {
    return getNeighbourBeyondBoundary(lane->leftBoundary()->spline(), true, map);
}

fub_atlas_tools::ConstLanePtr ReachabilityAnalyser::getRightNeighbourBeyondSection(
    const fub_atlas_tools::ConstLanePtr & lane, const std::shared_ptr<autonomos::atlas::Atlas const> & map) {
    return getNeighbourBeyondBoundary(lane->rightBoundary()->spline(), false, map);
}

autonomos::atlas::ConstLanePtr ReachabilityAnalyser::getNeighbourBeyondBoundary(
    const autonomos::atlas::ConstSplinePtr & boundary, bool is_left,
    const shared_ptr<const autonomos::atlas::Atlas> & map) {
    auto center = boundary->length() / 2;
    auto rear_position = boundary->interpolate(center);
    auto front_position = boundary->interpolate(center + 0.1 * meters);
    auto [rear, front, left] = getRearFrontLeftVectors(rear_position, front_position);

    auto search_direction = is_left ? 1 : -1;
    auto search_point = rear + search_direction * left;
    autonomos::atlas::Position search_position;
    search_position[0] = search_point.x() * meters;
    search_position[1] = search_point.y() * meters;
    search_position[1] = rear_position[1];

    return map->closestLane(search_position, 0.1 * meters);
}

std::tuple<Eigen::Vector2d, Eigen::Vector2d, Eigen::Vector2d> ReachabilityAnalyser::getRearFrontLeftVectors(
    const autonomos::atlas::Position & rear_position, const autonomos::atlas::Position & front_position) {
    auto vector_rear = convertPositionToVector(rear_position);
    auto vector_front = convertPositionToVector(front_position);

    auto vector_forwards = vector_front - vector_rear;
    auto vector_left = Eigen::Vector2d(-vector_forwards.y(), vector_forwards.x()).normalized();

    return {vector_rear, vector_front, vector_left};
}

std::tuple<autonomos::atlas::ConstSplinePtr, autonomos::atlas::ConstSplinePtr>
ReachabilityAnalyser::getLeftRightBoundary(const autonomos_navigation_msgs::RouteSegment & segment,
                                           const std::shared_ptr<autonomos::atlas::Atlas const> & map,
                                           bool beyond_section) {
    auto road_section = map->roadSection(segment.roadsection_id.data);
    auto rightmost_lane = getRightmostLaneInSection(road_section);
    auto leftmost_lane = getLeftmostLaneInSection(road_section);

    // Neighbouring Atlas lanes must always share a boundary!
    // Therefore, in certain situations, there is a left/right neighbouring
    // lane, which is unfortunately not in the same section.
    // If configured, search for these with the added computational effort.
    if (beyond_section) {
        // NOTE: That's a HACK to be able to solve the 04-merge scenario.
        //       A proper boundary creation is much more complex,
        //       see https://git.imp.fu-berlin.de/autoauto/masterarbeit-boyan-hristov/-/issues/14#note_120254
        //       In CommonRoad, the boundaries are created from the edges of the union of all lanes as polygons.
        //       This is unfortunately out of scope for this thesis.

        // Find a new section to the left of the leftmost lane.
        auto leftmost_lane_beyond_section = getLeftNeighbourBeyondSection(leftmost_lane, map);
        if (leftmost_lane_beyond_section != nullptr) {
            auto new_left_section = leftmost_lane_beyond_section->roadSection();

            // If this is a new section, retrieve its leftmost lane as the new leftmost lane
            if (new_left_section->uniqueId() != road_section->uniqueId()) {
                leftmost_lane = getLeftmostLaneInSection(new_left_section);
            }
        }

        // Find a new section to the right of the rightmost lane.
        auto rightmost_lane_beyond_section = getRightNeighbourBeyondSection(rightmost_lane, map);
        if (rightmost_lane_beyond_section != nullptr) {
            auto new_right_section = rightmost_lane_beyond_section->roadSection();

            // If this is a new section, retrieve its rightmost lane as the new rightmost lane
            if (new_right_section->uniqueId() != road_section->uniqueId()) {
                rightmost_lane = getRightmostLaneInSection(new_right_section);
            }
        }
    }

    return {leftmost_lane->leftBoundary()->spline(), rightmost_lane->rightBoundary()->spline()};
}

std::vector<reach::Polyline> ReachabilityAnalyser::createStaticObstacles(
    const autonomos_obstacle_msgs::PredictedObstacles & obstacles_msg, const reach::Configuration & reach_config,
    const ReachabilityBasedPlannerConfig & planner_config) {
    std::vector<reach::Polyline> obstacles;

    for (const auto & autonomos_obstacle : obstacles_msg.obstacles) {
        // We are only interested in static obstacles
        if (autonomos_obstacle.obstacle.motion_type != autonomos_obstacle_msgs::Obstacle::MT_STATIONARY) {
            continue;
        }

        const auto & bounding_box = autonomos_obstacle.obstacle.bounding_box;
        auto obstacle = createObstacle(bounding_box, bounding_box.center_pose, reach_config, planner_config);
        obstacles.emplace_back(obstacle);
    }

    return obstacles;
}

std::map<int, std::vector<reach::Polyline>> ReachabilityAnalyser::createDynamicObstacles(
    const autonomos_obstacle_msgs::PredictedObstacles & obstacles_msg, const reach::Configuration & reach_config,
    const ReachabilityBasedPlannerConfig & planner_config) {
    auto step_size = reach_config.config_planning.dt;
    auto steps_amount = reach_config.config_planning.steps_computation;

    std::map<int, std::vector<reach::Polyline>> dynamic_obstacles;

    for (const auto & autonomos_obstacle : obstacles_msg.obstacles) {
        // We are only interested in non-static obstacles
        if (autonomos_obstacle.obstacle.motion_type == autonomos_obstacle_msgs::Obstacle::MT_STATIONARY) {
            continue;
        }

        auto bounding_box = autonomos_obstacle.obstacle.bounding_box;
        auto trajectory = resampleTrajectory(autonomos_obstacle.trajectories[0].trajectory, ros::Duration(step_size),
                                             ros::Duration(step_size * steps_amount));

        for (auto pose = trajectory.begin(); pose < trajectory.end(); pose++) {
            int index = static_cast<int>(pose - trajectory.begin());
            auto obstacle = createObstacle(bounding_box, *pose, reach_config, planner_config);
            dynamic_obstacles[index].emplace_back(obstacle);
        }
    }

    return dynamic_obstacles;
}

reach::Polyline ReachabilityAnalyser::createObstacle(const autonomos_obstacle_msgs::BoundingBox & bounding_box,
                                                     const geometry_msgs::Pose & pose,
                                                     const reach::Configuration & reach_config,
                                                     const ReachabilityBasedPlannerConfig & planner_config) {
    // just aliases for the main attributes
    const auto & size = bounding_box.size;
    const auto & position = pose.position;
    const auto & orientation = pose.orientation;

    auto size_x = size.x;
    auto size_y = size.y;

    if (planner_config.max_obstacle_inflation != 0) {
        // Inflate obstacles based on their time-to-reach (TTR) in seconds
        // and configured max inflation in meters. Inflation maps linearly
        // (0, max ttr) -> (0, max inflation).
        auto & planning_config = reach_config.config_planning;
        auto & coordinate_system = planning_config.CLCS;
        auto lon_position = coordinate_system->convertToCurvilinearCoords(position.x, position.y).x();
        // time to reach obstacle, in seconds
        auto ttr = std::abs(lon_position - planning_config.p_lon_initial) / planning_config.v_lon_initial;
        double max_inflation = planner_config.max_obstacle_inflation;
        double max_ttr = planner_config.max_obstacle_inflation_ttr;
        auto inflation_factor = std::clamp(ttr, 0.0, max_ttr) / max_ttr;
        auto inflation = inflation_factor * max_inflation;
        size_x += inflation;
        size_y += inflation;
    }

    // create vectors from center to full obstacle size in "x" and "y" directions,
    // rotated to match obstacle orientation. Note that we don't care about z-coordinates.
    tf2::Quaternion orientation_quaternion{orientation.x, orientation.y, orientation.z, orientation.w};
    auto vector_x_3d = tf2::quatRotate(orientation_quaternion, {size_x / 2, 0, 0});
    auto vector_y_3d = tf2::quatRotate(orientation_quaternion, {0, size_y / 2, 0});

    // create Eigen::Vector2d vectors from tf2::Vector3 instances
    Eigen::Vector2d vector_x{vector_x_3d.x(), vector_x_3d.y()};
    Eigen::Vector2d vector_y{vector_y_3d.x(), vector_y_3d.y()};
    Eigen::Vector2d center{position.x, position.y};

    // And finally the CommonRoad obstacle as polyline
    reach::Polyline obstacle;
    obstacle.emplace_back(center - vector_x - vector_y);
    obstacle.emplace_back(center + vector_x - vector_y);
    obstacle.emplace_back(center + vector_x + vector_y);
    obstacle.emplace_back(center - vector_x + vector_y);
    obstacle.emplace_back(center - vector_x - vector_y);

    return obstacle;
}

std::vector<geometry_msgs::Pose> ReachabilityAnalyser::resampleTrajectory(
    const std::vector<fub_trajectory_msgs::TrajectoryPoint> & trajectory, const ros::Duration & step_size,
    const ros::Duration & max_step) {
    std::vector<geometry_msgs::Pose> resampled_trajectory;
    auto current_time_step = ros::Duration(0);
    auto current_point = trajectory.begin();

    // Defines all side effects when a new interpolated trajectory point is computed
    auto addPoint = [&resampled_trajectory, &current_time_step, &current_point,
                     &step_size](const geometry_msgs::Pose & new_point) {
        // Naturally, it's added to the list
        resampled_trajectory.emplace_back(new_point);
        // There might be other resampled points in current boundary
        // Don't advance trajectory point pointer
        current_point--;
        // But advance time step
        current_time_step += step_size;
    };

    // Traverse all sampling intervals, i.e.
    // all pairs of trajectory points.
    // Interpolate between them to find resampled trajectory points.
    for (; current_point < trajectory.end() - 1; current_point++) {
        auto next_point = current_point + 1;

        if (current_point->time_from_start == current_time_step) {
            addPoint(current_point->pose);
        } else if (next_point->time_from_start == current_time_step) {
            addPoint(next_point->pose);
        } else if (current_point->time_from_start < current_time_step &&
                   current_time_step < next_point->time_from_start) {
            auto interpolated_pose = interpolatePose(*current_point, *next_point, current_time_step);
            addPoint(interpolated_pose);
        }

        if (current_time_step > max_step) {
            break;
        }
    }

    return resampled_trajectory;
}

geometry_msgs::Pose ReachabilityAnalyser::interpolatePose(const fub_trajectory_msgs::TrajectoryPoint & from,
                                                          const fub_trajectory_msgs::TrajectoryPoint & to,
                                                          const ros::Duration & at) {
    auto totalDuration = (to.time_from_start - from.time_from_start).toSec();
    auto desiredDuration = (at - from.time_from_start).toSec();
    auto durationFraction = desiredDuration / totalDuration;

    return interpolatePose(from.pose, to.pose, durationFraction);
}

geometry_msgs::Pose ReachabilityAnalyser::interpolatePose(const geometry_msgs::Pose & from,
                                                          const geometry_msgs::Pose & to, double alpha) {
    // See https://answers.ros.org/question/299691/interpolation-for-between-two-poses/

    // Transform poses to Eigen
    Eigen::Affine3d affine_from, affine_to;
    tf2::fromMsg(from, affine_from);
    tf2::fromMsg(to, affine_to);

    // Get rotation and translation components
    Eigen::Quaternion<double> rot_from(affine_from.linear());
    Eigen::Quaternion<double> rot_to(affine_to.linear());
    Eigen::Vector3d trans_from = affine_from.translation();
    Eigen::Vector3d trans_to = affine_to.translation();

    // Interpolate rotation and translation components separately
    Eigen::Affine3d result;
    result.translation() = (1.0 - alpha) * trans_from + alpha * trans_to;
    result.linear() = rot_from.slerp(alpha, rot_to).toRotationMatrix();

    return tf2::toMsg(result);
}

std::vector<reach::Polyline> ReachabilityAnalyser::createRoadBoundaries(
    const fub_trajectory_planner::TrajectoryPlannerParameters & parameters,
    const std::vector<autonomos_navigation_msgs::RouteSegment> & segments,
    const fub_reachability_based_planner::ReachabilityBasedPlannerConfig & config) {
    std::vector<reach::Polyline> boundary_obstacles;

    for (const auto & segment : segments) {
        auto [left_boundary, right_boundary] =
            getLeftRightBoundary(segment, parameters.map, config.search_for_boundaries_beyond_section);
        for (const auto & boundary : {left_boundary, right_boundary}) {
            auto boundary_points =
                sampleAtLeastNPointsWithResolutionFrom(2, config.road_boundary_resolution * meters, boundary);

            if (config.boundary_creation_method == ReachabilityBasedPlanner_commonroad_obb) {
                addBoundaryObstaclesCommonRoad(boundary_points, config.road_boundary_width, boundary_obstacles);
            } else if (config.boundary_creation_method == ReachabilityBasedPlanner_monolithic) {
                addBoundaryObstaclesMonolithic(boundary_points, config.road_boundary_width, boundary_obstacles);
            } else {
                throw PlanningException("Unknown boundary_creation_method provided.");
            }
        }
    }

    return boundary_obstacles;
}

void ReachabilityAnalyser::addBoundaryObstaclesCommonRoad(
    const std::vector<autonomos::atlas::Position> & boundary_points, double boundary_width,
    std::vector<reach::Polyline> & boundary_obstacles) {
    for (auto point = boundary_points.begin(); point < boundary_points.end() - 1; point++) {
        auto next_point = point + 1;
        auto [
            rear_point,
            front_point,
            normal_vector_left
        ] = getRearFrontLeftVectors(*point, *next_point);
        Eigen::Vector2d vector_left = normal_vector_left * boundary_width / 2;

        // CommonRoad expects obstacles' vertices in counter-clockwise order with first and last repeated.
        // For rectangles, this would be: lower-left, lower-right, upper-right, upper-left, lower-left
        reach::Polyline boundary_obstacle;
        boundary_obstacle.emplace_back(rear_point - vector_left);
        boundary_obstacle.emplace_back(rear_point + vector_left);
        boundary_obstacle.emplace_back(front_point + vector_left);
        boundary_obstacle.emplace_back(front_point - vector_left);
        boundary_obstacle.emplace_back(rear_point - vector_left);

        boundary_obstacles.emplace_back(boundary_obstacle);
    }
}

void ReachabilityAnalyser::addBoundaryObstaclesMonolithic(const std::vector<autonomos::atlas::Position> & boundary_points,
                                                          double boundary_width,
                                                          std::vector<reach::Polyline> & boundary_obstacles) {
    reach::Polyline left_border;
    reach::Polyline right_border;

    for (auto point = boundary_points.begin(); point < boundary_points.end() - 1; point++) {
        auto next_point = point + 1;
        auto [
            rear_point,
            front_point,
            normal_vector_left
        ] = getRearFrontLeftVectors(*point, *next_point);
        Eigen::Vector2d vector_left = normal_vector_left * boundary_width / 2;

        left_border.emplace_back(rear_point - vector_left);
        right_border.emplace_back(rear_point + vector_left);

        if (next_point + 1 == boundary_points.end()) {
            left_border.emplace_back(front_point - vector_left);
            right_border.emplace_back(front_point + vector_left);
        }
    }

    // CommonRoad expects obstacles' vertices in counter-clockwise order with first and last repeated.
    // See ReachabilityAnalyser::addBoundaryObstaclesCommonRoad
    reach::Polyline obstacle_border;
    obstacle_border.emplace_back(*left_border.begin());
    obstacle_border.insert(obstacle_border.end(), right_border.begin(), right_border.end());
    obstacle_border.insert(obstacle_border.end(), left_border.rbegin(), left_border.rend());

    boundary_obstacles.emplace_back(obstacle_border);
}

Eigen::Vector2d ReachabilityAnalyser::convertPositionToVector(const autonomos::atlas::Position & position) {
    return {position[0].value(), position[1].value()};
}

std::vector<autonomos_navigation_msgs::RouteSegment> ReachabilityAnalyser::getRouteSegmentsIncludingInitialLane(
    const fub_trajectory_planner::TrajectoryPlannerParameters & parameters,
    const autonomos::atlas::ConstLanePtr & initial_lane) {
    auto & map = parameters.map;
    auto & lane_route = parameters.laneroute;

    std::vector<autonomos_navigation_msgs::RouteSegment> segments = std::vector(lane_route->segments.begin(), lane_route->segments.end());

    // In case the current_lane, where the vehicle is positioned, is in the route,
    // there is nothing to be done.
    auto first_section = map->roadSection(segments.begin()->roadsection_id.data);
    if (first_section->uniqueId() == initial_lane->roadSection()->uniqueId()) {
        return segments;
    }

    // Otherwise, we need to add the missing section.
    // Beginning with the missing initial lane
    autonomos_navigation_msgs::WeightedLane missing_lane;
    missing_lane.roadsection_id.data = initial_lane->roadSection()->uniqueId();
    missing_lane.lane_id.data = initial_lane->uniqueId();

    // Ensuring its successor is in the next section
    auto & next_segment = *segments.begin();
    auto next_section = map->roadSection(next_segment.roadsection_id.data);
    // First find the initial lane's successor (next lane) in the next section
    autonomos::atlas::ConstLanePtr next_lane;
    for (const auto & lane : *initial_lane->outgoingConnections()) {
        if (lane->roadSection()->uniqueId() == next_section->uniqueId()) {
            next_lane = lane;
            break;
        }
    }
    // If that didn't work, then the lane the vehicle is initially on
    // is on another section not part of the global plan. That's bad!
    if (next_lane == nullptr) {
        // As a fallback, use any successor lane, we can't really do better.
        ROS_WARN("Initial lane's section is not in the global plan!");
        next_lane = *initial_lane->outgoingConnections()->begin();
    }
    // See if the next lane readily exists in the first section of the global plan.
    bool successor_lane_in_first_section = false;
    for (const auto & lane : next_segment.lanes) {
        if (next_lane->uniqueId() == lane.lane_id.data) {
            successor_lane_in_first_section = true;
            break;
        }
    }
    // If that's not the case, add it
    if (!successor_lane_in_first_section) {
        autonomos_navigation_msgs::WeightedLane missing_successor_lane;
        missing_successor_lane.roadsection_id.data = next_section->uniqueId();
        missing_successor_lane.lane_id.data = next_lane->uniqueId();
        next_segment.lanes.emplace_back(missing_successor_lane);
    }

    // And finally, add the new segment
    autonomos_navigation_msgs::RouteSegment missing_first_segment;
    missing_first_segment.roadsection_id.data = initial_lane->roadSection()->uniqueId();
    missing_first_segment.lanes.emplace_back(missing_lane);
    segments.insert(segments.begin(), missing_first_segment);

    return segments;
}

std::vector<autonomos::atlas::Position> ReachabilityAnalyser::sampleAtLeastNPointsWithResolutionFrom(
    int n, const Meter & resolution, const autonomos::atlas::ConstSplinePtr & optimal_spline) {
    auto effective_resolution = fmin(resolution, optimal_spline->length() / n);
    return optimal_spline->sample(0 * meters, optimal_spline->length(), effective_resolution);
}
}  // namespace fub_reachability_based_planner::reachability
