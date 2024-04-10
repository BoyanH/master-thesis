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
     * Simply delegates to extractLongitudinal with the corresponding reach::ReachAnalysis
     */
    static coroutine::Generator<DrivingCorridor> extractLongitudinal(const reach::ReachableSet & reachable_set,
                                                                     int threshold_pre_dfs);

    /**
     * Yields longitudinal driving corridors, better ones first.
     * The returned object can (and should) be simply iterated using `for (auto & dc : result) {...}`.
     * Uses lazy evaluation, i.e. the next driving corridor will only be computed when the iterator is advanced.
     */
    static coroutine::Generator<DrivingCorridor> extractLongitudinal(const reach::ReachAnalysis & analysis,
                                                                     int threshold_pre_dfs);

    /**
     * Similarly to extractLongitudinal, yields lateral driving corridors based on
     * a previously extracted longitudinal driving corridor and a plan for driving on it.
     */
    static coroutine::Generator<DrivingCorridor> extractLateral(const DrivingCorridor & corridor,
                                                                const LongitudinalPlan & plan, int threshold_pre_dfs);

   private:
    /**
     * Yields progressively worse root nodes (LonCCGraphNode) to be used
     * to search for longitudinal driving corridors.
     */
    // TODO: Currently, there is only one such root. This method is designed with the
    //      addition of "soft" obstacles in mind. Then, we would prefer to extract driving
    //      corridors which include less "soft" collisions first.
    static coroutine::Generator<CCGraphNodePtr> yieldLongitudinalCCGraphRoots(const reach::ReachAnalysis & analysis);

    /**
     * Yields progressively worse root nodes (LatCCGraphNode) to be used
     * to search for lateral driving corridors.
     */
    // TODO: Currently, there is only one such root. Similarly to yieldLongitudinalCCGraphRoots,
    //       it's possible for this to change once "soft" obstacles are added.
    //       Even if it doesn't, this implementation is consistent with the longitudinal extraction.
    static coroutine::Generator<CCGraphNodePtr> yieldLateralCCGraphRoots(const DrivingCorridor & corridor,
                                                                         const LongitudinalPlan & plan);

    /**
     * Yields the paths, shortest first, from a root node in `roots` to a leaf node.
     */
    static coroutine::Generator<DrivingCorridor> yieldShortestPaths(const CCGraphNodePtr & root, int threshold_pre_dfs);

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

        /**
         * To be used as a comparator for creating the min heap for Dijkstra.
         * The operator must return true when the given two elements are
         * out-of-order. In the case of a min heap, this is when the
         * lhs is larger than the rhs.
         */
        class Comparator {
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
                                                  const reach::ReachAnalysis & analysis, int threshold_pre_dfs);

    /**
     * Implementation of extractLateral
     */
    static void extractLateralImplementation(coroutine::YieldFrom<DrivingCorridor> yield_from,
                                             const DrivingCorridor & corridor, const LongitudinalPlan & plan,
                                             int threshold_pre_dfs);

    /**
     * Implementation of yieldLongitudinalCCGraphRoots
     */
    static void yieldLongitudinalCCGraphRootsImplementation(coroutine::Yield<CCGraphNodePtr> yield,
                                                            const reach::ReachAnalysis & analysis);

    /**
     * Implementation of yieldLateralCCGraphRoots
     */
    static void yieldLateralCCGraphRootsImplementation(coroutine::Yield<CCGraphNodePtr> yield,
                                                       const DrivingCorridor & corridor, const LongitudinalPlan & plan);

    /**
     * Implementation of yieldShortestPaths
     */
    static void yieldShortestPathsImplementation(coroutine::Yield<DrivingCorridor> yield, const CCGraphNodePtr & root,
                                                 int threshold_pre_dfs);
};
}  // namespace fub_reachability_based_planner::driving_corridor
