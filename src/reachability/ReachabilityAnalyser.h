#pragma once

#include <memory>
#include <autonomos_atlas_lib/LaneFwd.h>
#include <reachset/data_structure/reach/reach_set.hpp>

// forward declarations
// TODO: Ask Stephan whether this is better than just including what I need...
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
class ReachabilityVisualiser;

class ReachabilityAnalyser {
   public:
    ReachabilityAnalyser();
    virtual ~ReachabilityAnalyser();

    ReachabilityAnalysis compute(const fub_trajectory_planner::TrajectoryPlannerParameters & parameters);

   private:
    /**
     * @return a reference path for the planning problem as expected by CommonRoad Reach
     */
    static geometry::EigenPolyline computeReferencePath(const fub_trajectory_planner::TrajectoryPlannerParameters & parameters);

    /**
     * @return the closest lane to the start position in the planning problem
     * in the same road section as the first segment of the global route.
     */
    static autonomos::atlas::ConstLanePtr getInitialLane(const fub_trajectory_planner::TrajectoryPlannerParameters & parameters);

    std::shared_ptr<reach::Configuration> config;

};
}  // namespace fub_reachability_based_planner::reachability
