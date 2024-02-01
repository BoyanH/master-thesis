#pragma once
#include <map>
#include <memory>
#include <utility>
#include "CCGraphNode.h"
#include "coroutine/Generator.h"
#include "coroutine/GeneratorFunction.h"
#include "fwd/creach.h"

namespace fub_reachability_based_planner::driving_corridor {
class DrivingCorridorExtractor {
   protected:
    using DrivingCorridor = std::vector<reach::ReachNodeList>;

   public:
    static fub_reachability_based_planner::coroutine::Generator<DrivingCorridor> extract(
        const reach::ReachAnalysis & analysis);

   private:
    static void extractImplementation(fub_reachability_based_planner::coroutine::Yield<DrivingCorridor> yield,
                                      const reach::ReachAnalysis & analysis);

    static DrivingCorridor constructFromLeaf(CCGraphNodePtr leaf);

    class Path {
       public:
        CCGraphNodePtr end;
        double weight;

        Path(CCGraphNodePtr _end, double _weight) : end(std::move(_end)), weight(_weight) {}
    };

    class PathComparer {
       public:
        bool operator()(const Path & worse, const Path & better) {
            // read operator as isValidWorseIsWorseThanBetter(worse, better) or so

            // TODO: Written weirdly like this on purpose.
            //       Can I not compose this of std::greater and Path::weight somehow,
            //       so I can entirely ditch this class?
            auto op = std::greater<>();
            return op.operator()(worse.weight, better.weight);
        }
    };
};
}  // namespace fub_reachability_based_planner::driving_corridor
