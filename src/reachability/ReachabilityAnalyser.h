#pragma once

#include <autonomos_atlas_lib/LaneFwd.h>
#include <fub_reachability_based_planner/ReachabilityBasedPlannerConfig.h>
#include <nav_msgs/Odometry.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <memory>
#include <reachset/data_structure/reach/reach_set.hpp>

// forward declarations
// TODO: Ask Stephan whether this is better than just including what I need...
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
        const fub_trajectory_planner::TrajectoryPlannerParameters & parameters,
        const geometry_msgs::Point & rear_axle_position) const;

    /**
     * @return the closest lane to the start position in the planning problem
     * in the same road section as the first segment of the global route.
     */
    static autonomos::atlas::ConstLanePtr getInitialLane(
        const fub_trajectory_planner::TrajectoryPlannerParameters & parameters,
        const geometry_msgs::Point & rear_axle_position);

    void setInitialPosition(const nav_msgs::Odometry & odometry, const geometry_msgs::Point & rear_axle_position,
                            reach::Configuration & reach_config,
                            const geometry::CurvilinearCoordinateSystem & coordinate_system);

    /**
     * @return the pose of the rear_base_link frame
     */
    geometry_msgs::Point getRearAxlePosition(const nav_msgs::Odometry & odometry);

    std::shared_ptr<reach::Configuration> reach_config;

    /// dynamic config attribute
    fub_reachability_based_planner::ReachabilityBasedPlannerConfig config_;

    /// Buffer for TransformListener
    tf2_ros::Buffer tfBuffer;
    /// Transform listener for computing position of different frames
    tf2_ros::TransformListener tfListener;
};
}  // namespace fub_reachability_based_planner::reachability
