#include "DrivingCorridorExtractor.h"
#include <queue>
#include <reachset/data_structure/reach/reach_set.hpp>
#include <utility>
#include "LatCCGraphNode.h"
#include "LonCCGraphNode.h"
#include "coroutine/GeneratorFunction.h"
#include "geometry_utils/geometry_utils.h"

namespace fub_reachability_based_planner::driving_corridor {
coroutine::Generator<DrivingCorridor> DrivingCorridorExtractor::extractLongitudinal(
    const reach::ReachableSet & reachable_set, int threshold_pre_dfs) {
    return extractLongitudinal(reachable_set.reachable_set(), threshold_pre_dfs);
}

void DrivingCorridorExtractor::extractLongitudinalImplementation(coroutine::YieldFrom<DrivingCorridor> yield_from,
                                                                 const reach::ReachAnalysis & analysis,
                                                                 int threshold_pre_dfs) {
    for (auto & root : yieldLongitudinalCCGraphRoots(analysis)) {
        yield_from(yieldShortestPaths(root, threshold_pre_dfs));
    }
}

void DrivingCorridorExtractor::extractLateralImplementation(coroutine::YieldFrom<DrivingCorridor> yield_from,
                                                            const DrivingCorridor & corridor,
                                                            const LongitudinalPlan & plan, int threshold_pre_dfs) {
    for (auto & root : yieldLateralCCGraphRoots(corridor, plan)) {
        yield_from(yieldShortestPaths(root, threshold_pre_dfs));
    }
}

void DrivingCorridorExtractor::yieldLongitudinalCCGraphRootsImplementation(coroutine::Yield<CCGraphNodePtr> yield,
                                                                           const reach::ReachAnalysis & analysis) {
    // Drivable area needs to be passed to LonCCGraphNodes
    auto drivable_area = std::make_shared<std::vector<double>>(geometry_utils::computeDrivableArea(analysis));

    // Determine final nodes
    int final_step = static_cast<int>(analysis.size() - 1);
    const auto & final_nodes = analysis.at(final_step);

    // And finally create the corresponding CCGraphNode root.
    auto cc_graph_root = LonCCGraphNode::root(final_nodes, drivable_area);
    yield(cc_graph_root);
}

void DrivingCorridorExtractor::yieldLateralCCGraphRootsImplementation(coroutine::Yield<CCGraphNodePtr> yield,
                                                                      const DrivingCorridor & corridor,
                                                                      const LongitudinalPlan & plan) {
    // Drivable length to be passed to LatCCGraphNodes
    auto lateral_length = std::make_shared<std::vector<double>>(geometry_utils::computeLateralLength(corridor));

    // Create background information
    auto background = std::make_shared<LatCCGraphNode::LonBackground>();
    background->corridor = std::make_shared<DrivingCorridor>(corridor);
    background->positions_at_step = std::make_shared<LongitudinalPlan>(plan);
    background->lat_length_at_step = lateral_length;

    // Determine final nodes
    size_t final_step = corridor.size() - 1;
    const auto & final_nodes = corridor.at(final_step);

    // And finally create the corresponding CCGraphNode root.
    auto cc_graph_root = LatCCGraphNode::root(final_nodes, background);
    yield(cc_graph_root);
}

void DrivingCorridorExtractor::yieldShortestPathsImplementation(coroutine::Yield<DrivingCorridor> yield,
                                                                const CCGraphNodePtr & root, int threshold_pre_dfs) {
    // Prepare priority queue for Dijkstra
    std::priority_queue<Path, std::vector<Path>, Path::Comparator> queue;
    queue.emplace(root, 0);
    int explored_nodes = 0;

    // And execute Dijkstra
    while (!queue.empty()) {
        auto path = queue.top();
        queue.pop();
        explored_nodes++;

        for (auto & edge : path.end->getOutgoingEdges()) {
            auto successor = edge.target;
            auto new_path = Path(successor, path.weight + edge.weight);
            queue.emplace(std::move(new_path));
        }

        // Due to the structure of our graph, reaching a leaf
        // is equivalent to finding the next shortest path.
        if (path.end->isLeaf()) {
            yield(constructFromLeaf(std::move(path.end)));
        }

        // If we have explored too many nodes,
        // use depth-first search to yield remaining corridors.
        if (explored_nodes > threshold_pre_dfs) {
            break;
        }
    }

    // Fallback to DFS if too many nodes were explored.
    // This part should be executed very rarely!
    if (queue.empty()) {
        return;
    }

    // Copy remaining nodes for DFS into a temporary stack
    std::stack<CCGraphNodePtr> remaining_nodes;
    while (!queue.empty()) {
        remaining_nodes.emplace(queue.top().end);
        queue.pop();
    }

    // Reverse them for correct order (smaller weights on top).
    std::stack<CCGraphNodePtr> stack;
    while (!remaining_nodes.empty()) {
        stack.emplace(remaining_nodes.top());
        remaining_nodes.pop();
    }

    // And apply DFS to extract further corridors.
    while (!stack.empty()) {
        auto node = stack.top();
        stack.pop();

        for (auto & edge : node->getOutgoingEdges()) {
            stack.emplace(edge.target);
        }

        if (node->isLeaf()) {
            yield(constructFromLeaf(std::move(node)));
        }
    }
}

DrivingCorridor DrivingCorridorExtractor::constructFromLeaf(CCGraphNodePtr leaf) {
    DrivingCorridor corridor;
    auto node = std::move(leaf);

    while (!node->isRoot()) {
        corridor.emplace_back(node->getReachableNodes());
        node = node->getParentNode();
    }

    // We assume the root of this graph is created from a fake reach::ReachNodePtr root.
    // Hence, don't add it!
    // corridor.emplace_back(node->getReachableNodes());

    return corridor;
}

// The following are all simple wrappers around the implementations above.

coroutine::Generator<DrivingCorridor> DrivingCorridorExtractor::extractLongitudinal(
    const reach::ReachAnalysis & analysis, int threshold_pre_dfs) {
    coroutine::GeneratorFunction<DrivingCorridor, const reach::ReachAnalysis &, int> generator_function(
        extractLongitudinalImplementation);
    return generator_function(analysis, threshold_pre_dfs);
}

coroutine::Generator<DrivingCorridor> DrivingCorridorExtractor::extractLateral(const DrivingCorridor & corridor,
                                                                               const LongitudinalPlan & plan,
                                                                               int threshold_pre_dfs) {
    coroutine::GeneratorFunction<DrivingCorridor, const DrivingCorridor &, const LongitudinalPlan &, int>
        generator_function(extractLateralImplementation);
    return generator_function(corridor, plan, threshold_pre_dfs);
}

coroutine::Generator<CCGraphNodePtr> DrivingCorridorExtractor::yieldLongitudinalCCGraphRoots(
    const reach::ReachAnalysis & analysis) {
    coroutine::GeneratorFunction<CCGraphNodePtr, const reach::ReachAnalysis &> generator_function(
        yieldLongitudinalCCGraphRootsImplementation);
    return generator_function(analysis);
}

coroutine::Generator<CCGraphNodePtr> DrivingCorridorExtractor::yieldLateralCCGraphRoots(
    const DrivingCorridor & corridor, const LongitudinalPlan & plan) {
    coroutine::GeneratorFunction<CCGraphNodePtr, const DrivingCorridor &, const LongitudinalPlan &> generator_function(
        yieldLateralCCGraphRootsImplementation);
    return generator_function(corridor, plan);
}

coroutine::Generator<DrivingCorridor> DrivingCorridorExtractor::yieldShortestPaths(const CCGraphNodePtr & root,
                                                                                   int threshold_pre_dfs) {
    coroutine::GeneratorFunction<DrivingCorridor, const CCGraphNodePtr &, int> generator_function(
        yieldShortestPathsImplementation);
    return generator_function(root, threshold_pre_dfs);
}
}  // namespace fub_reachability_based_planner::driving_corridor
