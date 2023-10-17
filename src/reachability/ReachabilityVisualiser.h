#pragma once

#include <fub_reachability_based_planner/ReachabilityBasedPlannerConfig.h>
#include <geometry/util.h>
#include <geometry_msgs/PolygonStamped.h>
#include <ros/publisher.h>

// forward declarations
namespace ros {
class NodeHandle;
}
namespace reach {
class ReachNode;
}
namespace geometry {
class CurvilinearCoordinateSystem;
}

namespace fub_reachability_based_planner::reachability {
// forward declarations
struct ReachabilityAnalysis;

class ReachabilityVisualiser {
   public:
    ReachabilityVisualiser(ros::NodeHandle & nh);

    virtual ~ReachabilityVisualiser();

    void visualise(const ReachabilityAnalysis & analysis);

    /** Sets the current dynamic configuration.
     **
     ** @param config
     */
    void setConfig(ReachabilityBasedPlannerConfig & config);

   private:
    void visualizeReachableSets(const ReachabilityAnalysis & analysis);

    std::vector<int> getReachableStepsToVisualize(int amount_available);

    void visualiseReferencePath(const geometry::EigenPolyline & reference_path);

    static geometry_msgs::PolygonStamped convertReachableSetInCoordinateSystemToPolygon(
        const reach::ReachNode & node, const geometry::CurvilinearCoordinateSystem & coordinate_system);

    /// Publishers
    ros::Publisher pub_ref_path_;
    ros::Publisher pub_reach_sets_;

    /// dynamic config attribute
    fub_reachability_based_planner::ReachabilityBasedPlannerConfig config_;
};
}  // namespace fub_reachability_based_planner::reachability
