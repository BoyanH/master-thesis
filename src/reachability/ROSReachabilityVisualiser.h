#pragma once

#include <fub_reachability_based_planner/ReachabilityBasedPlannerConfig.h>
#include <geometry_msgs/PolygonStamped.h>
#include <jsk_recognition_msgs/PolygonArray.h>
#include <ros/publisher.h>
#include <visualization_msgs/MarkerArray.h>
#include <vector>
#include "ReachabilityVisualiser.h"
// Common forward declarations
#include "fwd/crdcGeometry.h"
#include "fwd/creach.h"

// forward declarations
namespace ros {
class NodeHandle;
}
namespace fub_reachability_based_planner::reachability {
struct ReachabilityAnalysis;
}

namespace fub_reachability_based_planner::reachability {

/**
 * Visualizes the reachability analysis in ROS (rviz)
 */
class ROSReachabilityVisualiser : public ReachabilityVisualiser {
   public:
    explicit ROSReachabilityVisualiser(ros::NodeHandle & nh);
    ~ROSReachabilityVisualiser() override;

    void visualise(const ReachabilityAnalysis & analysis) override;

    void clear() override;

    /** Sets the current dynamic configuration.
     **
     ** @param config
     */
    void setConfig(ReachabilityBasedPlannerConfig & config) override;

   private:
    /**
     * Visualizes the reachable sets at the configured steps.
     */
    void visualizeReachableSets(const ReachabilityAnalysis & analysis);

    /**
     * @return the indices of the reachability analysis steps to be visualized
     */
    std::vector<int> getReachableStepsToVisualize(int amount_available) const;

    /**
     * Visualizes the reachable sets at the given steps.
     * We currently assume a curvilinear coordinate system.
     * If that ever changes, this method and
     * visualizeReachableSetsInCoordinateSystem need to be overloaded.
     */
    void visualizeReachableSetsAtSteps(const ReachabilityAnalysis & analysis,
                                       const std::vector<int> & steps_to_visualize);

    /**
     * Based on configuration, retrieves either all reachable sets at the given steps
     * or those from the longitudinal/lateral driving corridor.
     *
     * @param analysis
     * @param steps_to_visualize the steps at which the sets should be retrieved
     * @return a vector of the configured reachable sets at the given configured steps
     */
    std::vector<reach::ReachNodeList> getReachableSetsAtSteps(const ReachabilityAnalysis & analysis,
                                                              const std::vector<int> & steps_to_visualize);

    /**
     * When converting a reachable set rectangle from curvilinear to cartesian coordinates,
     * two vertices are created for each segment in the reference path. This level of
     * detail might not be needed for many (straight) scenarios. A subsampled
     * coordinate system is hence used for visualization.
     */
    static std::shared_ptr<geometry::CurvilinearCoordinateSystem> createVisualizationCoordinateSystem(
        const ReachabilityAnalysis & analysis, int compaction_factor);

    /**
     * Visualizes the given reachable sets using
     * the provided coordinate system to convert them
     * to polygons in the cartesian coordinate system.
     */
    void visualizeReachableSetsInCoordinateSystem(const std::vector<reach::ReachNodeList> & reachable_sets_at_steps,
                                                  const geometry::CurvilinearCoordinateSystem & coordinate_system);

    void visualiseReferencePath(const geometry::EigenPolyline & reference_path);

    static geometry_msgs::PolygonStamped convertReachableSetInCoordinateSystemToPolygon(
        const reach::ReachNode & node, const geometry::CurvilinearCoordinateSystem & coordinate_system);

    static visualization_msgs::MarkerArray createReferencePathMessage();
    static jsk_recognition_msgs::PolygonArray createReachableSetsMessage();

    /// Publishers
    ros::Publisher pub_ref_path_;
    ros::Publisher pub_reach_sets_;

    /// dynamic config attribute
    fub_reachability_based_planner::ReachabilityBasedPlannerConfig config_;

    bool has_visualization_ = false;
};
}  // namespace fub_reachability_based_planner::reachability
