#pragma once

#include <autonomos_atlas_lib/LaneFwd.h>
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

   private:
    /**
     * @return a reference path for the planning problem as expected by CommonRoad Reach
     */
    static geometry::EigenPolyline computeReferencePath(
        const fub_trajectory_planner::TrajectoryPlannerParameters & parameters,
        const geometry_msgs::Point & rear_axle_position);

    /**
     * @return the closest lane to the start position in the planning problem
     * in the same road section as the first segment of the global route.
     */
    static autonomos::atlas::ConstLanePtr getInitialLane(
        const fub_trajectory_planner::TrajectoryPlannerParameters & parameters,
        const geometry_msgs::Point & rear_axle_position);

    void setInitialPosition(const nav_msgs::Odometry & odometry, const geometry_msgs::Point & rear_axle_position,
                            reach::Configuration & config,
                            const geometry::CurvilinearCoordinateSystem & coordinate_system);

    /**
     * @return the pose of the rear_base_link frame
     */
    geometry_msgs::Point getRearAxlePosition(const nav_msgs::Odometry & odometry);

    std::shared_ptr<reach::Configuration> config;

    /// Buffer for TransformListener
    tf2_ros::Buffer tfBuffer;
    /// Transform listener for computing position of different frames
    tf2_ros::TransformListener tfListener;
};
}  // namespace fub_reachability_based_planner::reachability
