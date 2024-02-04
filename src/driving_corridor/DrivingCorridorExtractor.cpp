#include "DrivingCorridorExtractor.h"
#include <queue>
#include <reachset/data_structure/reach/reach_node.hpp>
#include <utility>
#include "LatCCGraphNode.h"
#include "LonCCGraphNode.h"
#include "coroutine/GeneratorFunction.h"
#include "geometry/geometry.h"

namespace fub_reachability_based_planner::driving_corridor {
void DrivingCorridorExtractor::extractLongitudinalImplementation(coroutine::YieldFrom<DrivingCorridor> yield_from,
                                                                 const reach::ReachAnalysis & analysis) {
    for (auto & root : yieldLongitudinalCCGraphRoots(analysis)) {
        yield_from(yieldShortestPaths(root));
    }
}

void DrivingCorridorExtractor::extractLateralImplementation(coroutine::YieldFrom<DrivingCorridor> yield_from,
                                                            const DrivingCorridor & corridor,
                                                            const LongitudinalPlan & plan) {
    for (auto & root : yieldLateralCCGraphRoots(corridor, plan)) {
        yield_from(yieldShortestPaths(root));
    }
}

void DrivingCorridorExtractor::yieldLongitudinalCCGraphRootsImplementation(coroutine::Yield<CCGraphNodePtr> yield,
                                                                           const reach::ReachAnalysis & analysis) {
    // Drivable area needs to be passed to LonCCGraphNodes
    auto drivable_area = std::make_shared<std::vector<double>>(geometry::computeDrivableArea(analysis));

    // Determine final nodes
    int final_step = static_cast<int>(analysis.size() - 1);
    const auto & final_nodes = analysis.at(final_step);

    // Create the fake final node
    auto fake_final_node = createFakeFinalNode(final_nodes);

    // And finally create the corresponding CCGraphNode root.
    auto cc_graph_root = LonCCGraphNode::root(std::move(fake_final_node), drivable_area);
    yield(cc_graph_root);
}

void DrivingCorridorExtractor::yieldLateralCCGraphRootsImplementation(coroutine::Yield<CCGraphNodePtr> yield,
                                                                      const DrivingCorridor & corridor,
                                                                      const LongitudinalPlan & plan) {
    // Drivable length to be passed to LatCCGraphNodes
    auto lateral_length = std::make_shared<std::vector<double>>(geometry::computeLateralLength(corridor));

    // Create background information
    auto background = std::make_shared<LatCCGraphNode::LonBackground>();
    background->corridor = std::make_shared<DrivingCorridor>(corridor);
    background->positions_at_step = std::make_shared<LongitudinalPlan>(plan);
    background->lat_length_at_step = lateral_length;

    // Determine final nodes
    size_t final_step = corridor.size() - 1;
    const auto & final_nodes = corridor.at(final_step);

    // Create the fake final node
    auto fake_final_node = createFakeFinalNode(final_nodes);

    // And finally create the corresponding CCGraphNode root.
    auto cc_graph_root = LatCCGraphNode::root(std::move(fake_final_node), background);
    yield(cc_graph_root);
}

void DrivingCorridorExtractor::yieldShortestPathsImplementation(coroutine::Yield<DrivingCorridor> yield,
                                                                const CCGraphNodePtr & root) {
    // Prepare priority queue for Dijkstra
    std::priority_queue<Path, std::vector<Path>, Path::Comparer> queue;
    queue.emplace(root, 0);

    // And execute Dijkstra
    while (!queue.empty()) {
        auto path = queue.top();
        queue.pop();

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

reach::ReachNodeList DrivingCorridorExtractor::createFakeFinalNode(const reach::ReachNodeList & final_nodes) {
    if (final_nodes.empty()) {
        throw std::runtime_error("Driving corridor extractor expects a non-empty list of final nodes.");
    }

    auto fake_root = std::make_shared<reach::ReachNode>();
    fake_root->step = final_nodes.front()->step + 1;

    for (auto & node : final_nodes) {
        fake_root->add_parent_node(node);
    }

    return {fake_root};
}

// The following are all simple wrappers around the implementations above.

coroutine::Generator<DrivingCorridor> DrivingCorridorExtractor::extractLongitudinal(
    const reach::ReachAnalysis & analysis) {
    coroutine::GeneratorFunction<DrivingCorridor, const reach::ReachAnalysis &> generator_function(
        extractLongitudinalImplementation);
    return generator_function(analysis);
}

coroutine::Generator<DrivingCorridor> DrivingCorridorExtractor::extractLateral(const DrivingCorridor & corridor,
                                                                               const LongitudinalPlan & plan) {
    coroutine::GeneratorFunction<DrivingCorridor, const DrivingCorridor &, const LongitudinalPlan &> generator_function(
        extractLateralImplementation);
    return generator_function(corridor, plan);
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

coroutine::Generator<DrivingCorridor> DrivingCorridorExtractor::yieldShortestPaths(const CCGraphNodePtr & root) {
    coroutine::GeneratorFunction<DrivingCorridor, const CCGraphNodePtr &> generator_function(
        yieldShortestPathsImplementation);
    return generator_function(root);
}
}  // namespace fub_reachability_based_planner::driving_corridor
