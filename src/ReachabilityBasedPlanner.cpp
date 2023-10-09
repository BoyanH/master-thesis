#include <ros/package.h>

#include <autonomos_atlas_lib/Lane.h>
#include <autonomos_atlas_lib/LaneId.h>
#include <autonomos_atlas_lib/Lanes.h>
#include <autonomos_atlas_lib/RoadSection.h>
#include <autonomos_atlas_lib/RoadSections.h>
#include <autonomos_atlas_lib/Spline.h>
#include <fub_atlas_tools/HelperFunctions.h>
#include <fub_reachability_based_planner/ReachabilityBasedPlanner.h>
#include <visualization_msgs/MarkerArray.h>

#include <collision/collision_checker.h>
#include <reachset/utility/collision_checker.hpp>
#include <reachset/data_structure/configuration.hpp>
#include <reachset/data_structure/reach/reach_set.hpp>

using namespace fub_reachability_based_planner;

ReachabilityBasedPlanner::ReachabilityBasedPlanner() {}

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
    // TODO: the config shall be loaded once initially, then only change relevant parts
    string config_file_path = ros::package::getPath("fub_reachability_based_planner") + "/params/commonroad/config.yml";
    auto config = reach::Configuration::load_configuration(config_file_path);
    last_reference_path_ = computeReferencePath(parameters);
    _last_coordinate_system = createCoordinateSystem(last_reference_path_);
    auto collision_checker = reach::create_curvilinear_collision_checker(
        std::vector<reach::Polyline>(),  // static obstacles
        std::map<int, std::vector<reach::Polyline>>(),  // dynamic obstacles
        _last_coordinate_system,
        config->vehicle().ego.radius_inflation,
        config->reachable_set().num_threads,
        config->reachable_set().rasterize_obstacles,
        config->reachable_set().rasterize_exclude_static
    );
    last_reach_set_ = std::make_shared<reach::ReachableSet>(config, collision_checker);

    // TODO: How many steps to compute shall also be configurable
    last_reach_set_->compute(0, 30);

    // TODO
    return {};
}

std::shared_ptr<geometry::CurvilinearCoordinateSystem> ReachabilityBasedPlanner::createCoordinateSystem(
    std::shared_ptr<geometry::EigenPolyline> referencePath) {
    // TODO: return generic type and allow for creating both CVLN and CART?
    return std::make_shared<geometry::CurvilinearCoordinateSystem>(*referencePath);
}

/**
 * @returns marker array for the visualization of the reference path
 */
std::shared_ptr<visualization_msgs::MarkerArray> ReachabilityBasedPlanner::getLastReferencePathVisualization() {
    auto markers = std::make_shared<visualization_msgs::MarkerArray>();

    if (last_reference_path_ == nullptr) {
        return markers;
    }

    // TODO: might need params for frame_id and co
    visualization_msgs::Marker line_strip;
    line_strip.id = 0;
    line_strip.header.frame_id = "map";
    line_strip.action = visualization_msgs::Marker::ADD;
    line_strip.pose.orientation.w = 1.0;
    line_strip.type = visualization_msgs::Marker::POINTS;
    line_strip.scale.x = 0.3;
    line_strip.scale.y = 0.3;
    line_strip.scale.z = 0.3;
    line_strip.color.r = 0;
    line_strip.color.g = 0;
    line_strip.color.b = 1;
    line_strip.color.a = 1;
    markers->markers.push_back(line_strip);

    for (auto& path_point : *last_reference_path_) {
        geometry_msgs::Point p;
        p.x = path_point[0];
        p.y = path_point[1];
        p.z = 0;
        line_strip.points.push_back(p);
    }

    markers->markers.push_back(line_strip);
    return markers;
}

std::shared_ptr<geometry::EigenPolyline> ReachabilityBasedPlanner::computeReferencePath(
    const fub_trajectory_planner::TrajectoryPlannerParameters & parameters) {
    auto reference_path(std::make_shared<geometry::EigenPolyline>());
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
        // TODO: optimal_lane can be null?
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
            reference_path->push_back(reference_path_point);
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
fub_atlas_tools::ConstLanePtr ReachabilityBasedPlanner::getInitialLane(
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
