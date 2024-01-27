#pragma once
#include <memory>
#include "coroutine/Generator.h"
#include "coroutine/GeneratorFunction.h"
#include "reachability/fwd/creach.h"

namespace fub_reachability_based_planner::driving_corridor {
class DrivingCorridorExtractor {
   protected:
    using ReachNodePtr = std::shared_ptr<reach::ReachNode>;
    using ReachNodeList = std::vector<ReachNodePtr>;
    using DrivingCorridor = std::vector<ReachNodeList>;

   public:
    static fub_reachability_based_planner::coroutine::Generator<DrivingCorridor> extract(ReachNodeList final_nodes);

   private:
    static void extractImplementation(fub_reachability_based_planner::coroutine::Yield<DrivingCorridor> yield,
                               ReachNodeList final_nodes);
};
}  // namespace fub_reachability_based_planner::driving_corridor
