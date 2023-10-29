#pragma once

#include <autonomos_atlas_lib/LaneFwd.h>
#include <autonomos_atlas_lib/Spline.h>
#include <autonomos_atlas_lib/SplineFwd.h>
#include <autonomos_navigation_msgs/RouteSegment.h>
#include <autonomos_common_types/Units.h>
#include <reachset/utility/collision_checker.hpp>
#include <fub_reachability_based_planner/ReachabilityBasedPlannerConfig.h>
#include <nav_msgs/Odometry.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <memory>
#include <reachset/data_structure/reach/reach_set.hpp>

// forward declarations
// TODO: Ask Stephan whether this is better than just including what I need...
namespace autonomos::atlas {
class Atlas;
class Position;
}
namespace geometry {
class CurvilinearCoordinateSystem;
}
namespace reach {
class Configuration;
}
namespace fub_trajectory_planner {
struct TrajectoryPlannerParameters;
}
// TODO
// Can't forward declare typedef like that...
//namespace geometry {
//typedef EigenPolyline;
//}

namespace fub_reachability_based_planner::reachability {

// forward declarations
struct ReachabilityAnalysis;

class ReachabilityAnalyser {
   public:
    ReachabilityAnalyser();
    virtual ~ReachabilityAnalyser();

    ReachabilityAnalysis compute(const fub_trajectory_planner::TrajectoryPlannerParameters & parameters);

    void setConfig(ReachabilityBasedPlannerConfig & config);

   private:
    /**
     * @return a reference path for the planning problem as expected by CommonRoad Reach
     */
    geometry::EigenPolyline computeReferencePath(
        const autonomos::atlas::ConstLanePtr& initial_lane,
        const std::vector<autonomos_navigation_msgs::RouteSegment> & segments,
        const std::shared_ptr<autonomos::atlas::Atlas const>& map)  const;

    /**
     * @return the closest lane to the start position in the planning problem
     * in the same road section as the first segment of the global route.
     */
    static autonomos::atlas::ConstLanePtr getInitialLane(
        const fub_trajectory_planner::TrajectoryPlannerParameters & parameters,
        const geometry_msgs::Point & rear_axle_position);

    static void setInitialPosition(const nav_msgs::Odometry & odometry, const geometry_msgs::Point & rear_axle_position,
                                   reach::Configuration & reach_config,
                                   const geometry::CurvilinearCoordinateSystem & coordinate_system);

    /**
     * @return the pose of the rear_base_link frame
     */
    geometry_msgs::Point getRearAxlePosition(const nav_msgs::Odometry & odometry);

    std::vector<reach::Polyline> createRoadBoundaries(
        const fub_trajectory_planner::TrajectoryPlannerParameters & parameters,
        const std::vector<autonomos_navigation_msgs::RouteSegment> & segments) const;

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

    static Eigen::Vector2d convertPositionToVector(const autonomos::atlas::Position & position);

    static std::vector<autonomos_navigation_msgs::RouteSegment> getRouteSegmentsIncludingInitialLane(
        const fub_trajectory_planner::TrajectoryPlannerParameters & parameters,
        const autonomos::atlas::ConstLanePtr & initial_lane);

    static std::vector<autonomos::atlas::Position> sampleAtLeastNPointsWithResolutionFrom(
        int n, const Meter & resolution, const autonomos::atlas::ConstSplinePtr & optimal_spline);

    std::shared_ptr<reach::Configuration> reach_config;

    /// dynamic config attribute
    fub_reachability_based_planner::ReachabilityBasedPlannerConfig config_;

    /// Buffer for TransformListener
    tf2_ros::Buffer tfBuffer;
    /// Transform listener for computing position of different frames
    tf2_ros::TransformListener tfListener;
};
}  // namespace fub_reachability_based_planner::reachability
