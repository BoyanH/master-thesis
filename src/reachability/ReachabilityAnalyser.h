#pragma once

#include <autonomos_atlas_lib/LaneFwd.h>
#include <autonomos_atlas_lib/RoadSectionFwd.h>
#include <autonomos_atlas_lib/Spline.h>
#include <autonomos_atlas_lib/SplineFwd.h>
#include <autonomos_common_types/Units.h>
#include <autonomos_navigation_msgs/RouteSegment.h>
#include <autonomos_obstacle_msgs/PredictedObstacles.h>
#include <fub_reachability_based_planner/ReachabilityBasedPlannerConfig.h>
#include <nav_msgs/Odometry.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
// Common forward declarations
#include "fwd/crdcGeometry.h"
#include "fwd/creach.h"

// forward declarations
namespace autonomos::atlas {
class Atlas;
class Position;
namespace annotation {
class Annotations;
}
}  // namespace autonomos::atlas
namespace fub_trajectory_planner {
struct TrajectoryPlannerParameters;
class TrajectoryPlannerConfig;
}  // namespace fub_trajectory_planner
namespace fub_reachability_based_planner::reachability {
struct ReachabilityAnalysis;
}

namespace fub_reachability_based_planner::reachability {

class ReachabilityAnalyser {
   public:
    ReachabilityAnalyser();
    virtual ~ReachabilityAnalyser();

    ReachabilityAnalysis compute(const fub_trajectory_planner::TrajectoryPlannerParameters & parameters,
                                 const fub_trajectory_planner::TrajectoryPlannerConfig & base_config,
                                 const std::vector<tf2::Vector3> & last_trajectory);

    void setConfig(ReachabilityBasedPlannerConfig & config);

   private:
    /**
     * Use the base trajectory planner configuration to set certain reachability
     * analysis parameters such as discrete time step size, number of sets to compute
     * and vehicle dynamics.
     * Use the initial odometry to adjust velocity constraints based on initial velocity
     * to handle cases where the PID controller overshoot the desired maximum velocity.
     * Similarly, use current acceleration.
     */
    void setCommonRoadReachConfig(const fub_trajectory_planner::TrajectoryPlannerConfig & base_config,
                                  const nav_msgs::OdometryConstPtr & initial_odometry, double accel);

    /**
     * @return a reference path for the planning problem as expected by CommonRoad Reach
     *         created from lane route
     */
    static geometry::EigenPolyline createReferencePath(
        const autonomos::atlas::ConstLanePtr & initial_lane,
        const std::vector<autonomos_navigation_msgs::RouteSegment> & segments,
        const std::shared_ptr<autonomos::atlas::Atlas const> & map, double resolution);

    /**
     * @return a reference path for the planning problem as expected by CommonRoad Reach,
     *         created from last trajectory
     */
    static geometry::EigenPolyline createReferencePath(const std::vector<tf2::Vector3> & last_trajectory,
                                                       double resolution);

    static Eigen::Vector2d toEigen(const tf2::Vector3 & vector);

    /**
     * @return the closest lane to the start position in the planning problem
     * in the same road section as the first segment of the global route.
     */
    static autonomos::atlas::ConstLanePtr getInitialLane(
        const fub_trajectory_planner::TrajectoryPlannerParameters & parameters,
        const geometry_msgs::Point & rear_axle_position);

    /**
     * Sets the initial position of the ego vehicle in reach_config->planning, i.e. sets
     * p_lon_initial, p_lat_initial, v_lon_initial, v_lat_initial.
     * Does so by transforming the rear_axle_position and velocity from the odometry
     * to curvilinear coordinates in the given coordinate_system.
     */
    static void setInitialPosition(const nav_msgs::Odometry & odometry, const geometry_msgs::Point & rear_axle_position,
                                   reach::Configuration & reach_config,
                                   const geometry::CurvilinearCoordinateSystem & coordinate_system);

    /**
     * @return the pose of the rear_base_link frame
     */
    geometry_msgs::Point getRearAxlePosition(const nav_msgs::Odometry & odometry);

    /**
     * Expects initial ego position to be readily set in reach_config.
     *
     * @return the static obstacles as expected by CommonRoad, created from the given obstacles_msg
     */
    static std::vector<reach::Polyline> createStaticObstacles(
        const autonomos_obstacle_msgs::PredictedObstacles & obstacles_msg, const reach::Configuration & reach_config,
        const ReachabilityBasedPlannerConfig & planner_config);

    /**
     * Expects dt, steps_computation, and initial ego position to be readily set in reach_config.
     *
     * @return the dynamic obstacles as expected by CommonRoad, created from the given obstacles_msg
     */
    static std::map<int, std::vector<reach::Polyline>> createDynamicObstacles(
        const autonomos_obstacle_msgs::PredictedObstacles & obstacles_msg, const reach::Configuration & reach_config,
        const ReachabilityBasedPlannerConfig & planner_config);

    /**
     * If configured so, inflates the obstacle based on its time-to-reach, i.e. the amount
     * of time it would take the ego vehicle to reach the obstacle's longitudinal position
     * with its current velocity.
     *
     * @return an obstacle, as expected by CommonRoad, created from the given bounding_box and pose.
     */
    static reach::Polyline createObstacle(const autonomos_obstacle_msgs::BoundingBox & bounding_box,
                                          const geometry_msgs::Pose & pose, const reach::Configuration & reach_config,
                                          const ReachabilityBasedPlannerConfig & planner_config);

    /**
     *
     * @param trajectory
     * @param step_size
     * @param max_step
     * @return the poses of a new trajectory with discrete time step of step_size, from 0th up to max_step step.
     */
    static std::vector<geometry_msgs::Pose> resampleTrajectory(
        const std::vector<fub_trajectory_msgs::TrajectoryPoint> & trajectory, const ros::Duration & step_size,
        const ros::Duration & max_step);

    /**
     * @return a pose that is the result of linearly interpolating from from to to point.
     *         It uses the times of the two points and the desired duration at to compute the
     *         interpolation ratio in 0..1.
     */
    static geometry_msgs::Pose interpolatePose(const fub_trajectory_msgs::TrajectoryPoint & from,
                                               const fub_trajectory_msgs::TrajectoryPoint & to,
                                               const ros::Duration & at);

    /**
     * @return a pose that is the result of linearly interpolating from from to to,
     *         at ratio alpha. If alpha=0, the result is from, if alpha=1, the result is to.
     */
    static geometry_msgs::Pose interpolatePose(const geometry_msgs::Pose & from, const geometry_msgs::Pose & to,
                                               double alpha);

    /**
     * @param search_for_boundaries_beyond_section whether to search for road boundaries beyond each road section
     * corresponding to a route segment. This comes at an extra computational cost, but is required for some scenarios
     * such as 04-merge.
     * @return the road boundaries created from the given segments, in the
     *         format expected by CommonRoad, i.e. a vector of polylines.
     */
    static std::vector<reach::Polyline> createRoadBoundaries(
        const fub_trajectory_planner::TrajectoryPlannerParameters & parameters,
        const std::vector<autonomos_navigation_msgs::RouteSegment> & segments,
        const fub_reachability_based_planner::ReachabilityBasedPlannerConfig & config);

    /**
     * Creates road boundary obstacles from the given boundary,
     * **exactly** the way CommonRoad does (OBB (oriented bounding box) rectangles).
     * Specifically, it creates one obstacle for each two successive boundary_points
     * sampled. The so created obstacles are boundary_width wide and are appended to
     * the given boundary_obstacles vector.
     *
     * @see https://gitlab.lrz.de/tum-cps/commonroad-reach/-/blob/main/commonroad_reach/data_structure/collision_checker.py#L168
     * @see https://gitlab.lrz.de/tum-cps/commonroad-drivability-checker/-/blob/master/commonroad_dc/boundary/boundary.py#L52
     * @see https://gitlab.lrz.de/tum-cps/commonroad-drivability-checker/-/blob/master/commonroad_dc/boundary/construction.py#L355
     * @see https://gitlab.lrz.de/tum-cps/commonroad-drivability-checker/-/blob/master/commonroad_dc/boundary/construction.py#L255
     * @see https://gitlab.lrz.de/tum-cps/commonroad-drivability-checker/-/blob/master/cpp/python_binding/src/module_collision.cc#L547
     * @see https://gitlab.lrz.de/tum-cps/commonroad-drivability-checker/-/blob/master/cpp/collision/src/solvers/geometry_queries.cc#L283
     */
    static void addBoundaryObstaclesCommonRoad(const std::vector<autonomos::atlas::Position> & boundary_points,
                                               double boundary_width,
                                               std::vector<reach::Polyline> & boundary_obstacles);

    /**
     * Creates monolithic road boundary obstacles, i.e. two obstacles for each
     * road section, from the left and right road section boundary.
     * See addBoundaryObstaclesCommonRoad.
     *
     * @todo Investigate this w.r.t the CommonRoad approach.
     * @see https://git.imp.fu-berlin.de/autoauto/masterarbeit-boyan-hristov/-/issues/14#note_120995
     */
    static void addBoundaryObstaclesMonolithic(const std::vector<autonomos::atlas::Position> & boundary_points,
                                               double boundary_width,
                                               std::vector<reach::Polyline> & boundary_obstacles);

    /**
     * @param beyond_section whether to search for boundaries beyond the road section corresponding
     * to the given route segment. Comes at an extra computational cost but is required for some
     * scenarios such as 04-merge.
     * @returns the splines of the left and right boundaries corresponding to the given segment.
     */
    static std::tuple<autonomos::atlas::ConstSplinePtr, autonomos::atlas::ConstSplinePtr> getLeftRightBoundary(
        const autonomos_navigation_msgs::RouteSegment & segment,
        const std::shared_ptr<autonomos::atlas::Atlas const> & map, bool beyond_section);

    /**
     * @return a triple of <rear, front, left> vectors. These are vectors with the x and y coordinates of the
     * rear and front positions, as well as the normalized rotated vector from rear to front,
     * i.e. a vector facing left.
     */
    static std::tuple<Eigen::Vector2d, Eigen::Vector2d, Eigen::Vector2d> getRearFrontLeftVectors(
        const autonomos::atlas::Position & rear_position, const autonomos::atlas::Position & front_position);

    /**
     * @return the leftmost lane in the given Atlas road section
     */
    static autonomos::atlas::ConstLanePtr getLeftmostLaneInSection(
        const autonomos::atlas::ConstRoadSectionPtr & section);

    /**
     * @return the rightmost lane in the given Atlas road section
     */
    static autonomos::atlas::ConstLanePtr getRightmostLaneInSection(
        const autonomos::atlas::ConstRoadSectionPtr & section);

    /**
     * @return the closest lane left of the given lane in the map
     */
    static autonomos::atlas::ConstLanePtr getLeftNeighbourBeyondSection(
        const autonomos::atlas::ConstLanePtr & lane, const std::shared_ptr<autonomos::atlas::Atlas const> & map);

    /**
     * @return the closest lane right of the given lane in the map
     */
    static autonomos::atlas::ConstLanePtr getRightNeighbourBeyondSection(
        const autonomos::atlas::ConstLanePtr & lane, const std::shared_ptr<autonomos::atlas::Atlas const> & map);

    /**
     * Don't use directly, prefer using getLeftNeighbourBeyondSection
     * and getRightNeighbourBeyondSection respectively.
     *
     * @return a lane's neighbour beyond a given boundary, i.e. the closest
     * lane either left (when is_left) or right of the given boundary.
     */
    static autonomos::atlas::ConstLanePtr getNeighbourBeyondBoundary(
        const autonomos::atlas::ConstSplinePtr & spline, bool is_left,
        const std::shared_ptr<autonomos::atlas::Atlas const> & map);

    static Eigen::Vector2d convertPositionToVector(const autonomos::atlas::Position & position);

    /**
     * The global route starts from the next closest lane. It often does not include the lane the vehicle
     * is currently on. This is problematic, as the curvilinear coordinate system
     * created from such a reference path would not be able to represent the vehicles position,
     * it would be beyond its projection domain.
     * @return new segments containing the initial lane, as well as its successor.
     */
    static std::vector<autonomos_navigation_msgs::RouteSegment> getRouteSegmentsIncludingInitialLane(
        const fub_trajectory_planner::TrajectoryPlannerParameters & parameters,
        const autonomos::atlas::ConstLanePtr & initial_lane);

    static std::vector<autonomos::atlas::Position> sampleAtLeastNPointsWithResolutionFrom(
        int n, const Meter & resolution, const autonomos::atlas::ConstSplinePtr & optimal_spline);

    reach::ConfigurationPtr reach_config;

    /// last computed reference path when using reference path freezing
    std::shared_ptr<geometry::EigenPolyline> last_reference_path_;

    /// dynamic config attribute
    fub_reachability_based_planner::ReachabilityBasedPlannerConfig config_;

    /// Buffer for TransformListener
    tf2_ros::Buffer tfBuffer;
    /// Transform listener for computing position of different frames
    tf2_ros::TransformListener tfListener;
};
}  // namespace fub_reachability_based_planner::reachability
