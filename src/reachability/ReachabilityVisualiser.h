#pragma once

#include <ros/publisher.h>
#include <geometry_msgs/PolygonStamped.h>
#include <geometry/util.h>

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
namespace fub_reachability_based_planner {
class ReachabilityBasedPlannerConfig;
}

namespace fub_reachability_based_planner::reachability {
// forward declarations
struct ReachabilityAnalysis;

class ReachabilityVisualiser {
   public:
    ReachabilityVisualiser(ros::NodeHandle& nh);

    virtual ~ReachabilityVisualiser();

    void visualise(const ReachabilityAnalysis & analysis);

    /** Sets the current dynamic configuration.
     **
     ** @param config
     */
    void setConfig(ReachabilityBasedPlannerConfig & config);

   private:
    void visualizeReachableSets(const ReachabilityAnalysis & analysis);

    void visualiseReferencePath(const geometry::EigenPolyline& reference_path);

    static geometry_msgs::PolygonStamped convertReachableSetInCoordinateSystemToPolygon(
        const reach::ReachNode & node, const geometry::CurvilinearCoordinateSystem & coordinate_system);

    /// Publishers
    ros::Publisher pub_ref_path_;
    ros::Publisher pub_reach_sets_;

    /// Configuration
    uint compaction_factor = 1;
};
}  // namespace fub_reachability_based_planner::reachability
