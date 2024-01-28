#pragma once
#include <memory>
#include <map>
#include <utility>
#include "coroutine/Generator.h"
#include "coroutine/GeneratorFunction.h"
#include "reachability/fwd/creach.h"
#include "CCGraphNode.h"

namespace fub_reachability_based_planner::driving_corridor {
class DrivingCorridorExtractor {
   protected:
    using ReachNodePtr = std::shared_ptr<reach::ReachNode>;
    using ReachNodeList = std::vector<ReachNodePtr>;
    using ReachAnalysis = std::map<int, ReachNodeList>;
    using DrivingCorridor = std::vector<ReachNodeList>;

   public:
    static fub_reachability_based_planner::coroutine::Generator<DrivingCorridor> extract(const ReachAnalysis & analysis);

   private:
    static void extractImplementation(fub_reachability_based_planner::coroutine::Yield<DrivingCorridor> yield,
                                      const ReachAnalysis & analysis);

    static DrivingCorridor constructFromLeaf(std::shared_ptr<CCGraphNode> leaf);

    class Path {
       public:
        std::shared_ptr<CCGraphNode> end;
        double weight;

        Path(std::shared_ptr<CCGraphNode> _end, double _weight) : end(std::move(_end)), weight(_weight) {}
    };

    class PathComparer{
       public:
        bool operator()(const Path& worse, const Path& better){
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
