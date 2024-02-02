#pragma once
#include <map>
#include <memory>
#include <queue>
#include <utility>
#include "CCGraphNode.h"
#include "LonCCGraphNode.h"
#include "coroutine/Generator.h"
#include "coroutine/GeneratorFunction.h"
#include "fwd/creach.h"
#include "types.h"

namespace fub_reachability_based_planner::driving_corridor {
/**
 * Extracts driving corridors from reach::ReachAnalysis, both longitudinal and lateral.
 * Heavily relies on CCGraphNode (works on graphs represented by LonCCGraphNode or LatCCGraphNode).
 * Make sure you understand its structure before investigating this class in any greater depth.
 */
class DrivingCorridorExtractor {
   public:
    /**
     * Yields longitudinal driving corridors, better ones first.
     * The returned object can (and should) be simply iterated using `for (auto & dc : result) {...}`.
     * Uses lazy evaluation, i.e. the next driving corridor will only be computed when the iterator is advanced.
     */
    static coroutine::Generator<DrivingCorridor> extractLongitudinal(const reach::ReachAnalysis & analysis);

    /**
     * Similarly to extractLongitudinal, yields lateral driving corridors based on
     * a previously extracted longitudinal driving corridor and a plan for driving on it.
     */
    static coroutine::Generator<DrivingCorridor> extractLateral(const DrivingCorridor & corridor,
                                                                const LongitudinalPlan & plan);

   private:
    using CCGraphRoots = std::vector<CCGraphNodePtr>;

    /**
     * Yields progressively worse sets of root nodes (LonCCGraphNode) to be used
     * to search for longitudinal driving corridors.
     */
    // TODO: Currently, there is only one such set. This method is designed with the
    //      addition of "soft" obstacles in mind. Then we would prefer to extract driving
    //      corridors which include less "soft" collisions first.
    static coroutine::Generator<CCGraphRoots> yieldLongitudinalCCGraphRoots(const reach::ReachAnalysis & analysis);

    /**
     * Yields progressively worse sets of root nodes (LatCCGraphNode) to be used
     * to search for lateral driving corridors.
     */
    // TODO: Currently, there is only one such set. Similarly to yieldLongitudinalCCGraphRoots,
    //       it's possible for this to change once "soft" obstacles are added.
    static coroutine::Generator<CCGraphRoots> yieldLateralCCGraphRoots(const DrivingCorridor & corridor,
                                                                       const LongitudinalPlan & plan);

    /**
     * Yields the paths, shortest first, from a root node in `roots` to a leaf node.
     */
    static coroutine::Generator<DrivingCorridor> yieldShortestPaths(const CCGraphRoots & roots);

    /**
     * @return a vector with the i. element being the drivable area at the i. discrete time step
     */
    static DrivableAreaAtStep computeDrivableArea(const reach::ReachAnalysis & analysis);

    /**
     * @return a vector with the i. element being the drivable length available in the given
     * longitudinal driving corridor at the i. discrete time step
     */
    static LateralLengthAtStep computeDrivableLength(const DrivingCorridor & corridor);

    /**
     * Constructs a driving corridor from a leaf node by
     * following parent edges until the root is reached.
     */
    static DrivingCorridor constructFromLeaf(CCGraphNodePtr leaf);

    /**
     * Data structure for Dijkstra's priority queue,
     * storing the end node and weight of each path.
     */
    class Path {
       public:
        CCGraphNodePtr end;
        double weight;

        Path(CCGraphNodePtr _end, double _weight) : end(std::move(_end)), weight(_weight) {}

        class Comparer {
           public:
            bool operator()(const Path & worse, const Path & better) {
                // Read this as a validation method.
                // Is `worse` really worse than `better`?
                return worse.weight > better.weight;
            }
        };
    };

    // The remaining are all implementation methods for the generator methods above.
    // These are the real work horses, the methods above simply delegate to them.

    /**
     * Implementation of extractLongitudinal
     */
    static void extractLongitudinalImplementation(coroutine::YieldFrom<DrivingCorridor> yield_from,
                                                  const reach::ReachAnalysis & analysis);

    /**
     * Implementation of extractLateral
     */
    static void extractLateralImplementation(coroutine::YieldFrom<DrivingCorridor> yield_from,
                                                  const DrivingCorridor & corridor, const LongitudinalPlan & plan);

    /**
     * Implementation of yieldLongitudinalCCGraphRoots
     */
    static void yieldLongitudinalCCGraphRootsImplementation(coroutine::Yield<CCGraphRoots> yield,
                                                            const reach::ReachAnalysis & analysis);

    /**
     * Implementation of yieldLateralCCGraphRoots
     */
    static void yieldLateralCCGraphRootsImplementation(coroutine::Yield<CCGraphRoots> yield,
                                                       const DrivingCorridor & corridor, const LongitudinalPlan & plan);

    /**
     * Implementation of yieldShortestPaths
     */
    static void yieldShortestPathsImplementation(coroutine::Yield<DrivingCorridor> yield, const CCGraphRoots & roots);
};
}  // namespace fub_reachability_based_planner::driving_corridor
