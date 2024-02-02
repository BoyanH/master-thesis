#include "DrivingCorridorExtractor.h"
#include <queue>
#include <reachset/data_structure/reach/reach_node.hpp>
#include <utility>
#include "LonCCGraphNode.h"
#include "coroutine/GeneratorFunction.h"
#include "geometry/geometry.h"

namespace fub_reachability_based_planner::driving_corridor {
void DrivingCorridorExtractor::extractLongitudinalImplementation(coroutine::YieldFrom<DrivingCorridor> yield_from,
                                                                 const reach::ReachAnalysis & analysis) {
    for (auto & roots : yieldLongitudinalCCGraphRoots(analysis)) {
        yield_from(yieldShortestPaths(roots));
    }
}

void DrivingCorridorExtractor::yieldLongitudinalCCGraphRootsImplementation(coroutine::Yield<CCGraphRoots> yield,
                                                                           const reach::ReachAnalysis & analysis) {
    // Drivable area needs to be passed to LonCCGraphNodes
    auto drivable_area = std::make_shared<std::vector<double>>(computeDrivableArea(analysis));

    // Retrieve final nodes and convert to LonCCGraphNodes
    CCGraphRoots roots;
    int final_step = static_cast<int>(analysis.size() - 1);
    const auto & final_nodes = analysis.at(final_step);
    auto connected_components = geometry::getConnectedComponents(final_nodes);
    for (auto & component : connected_components) {
        auto component_root = LonCCGraphNode::root(std::move(component), drivable_area);
        roots.emplace_back(std::move(component_root));
    }

    yield(roots);
}

void DrivingCorridorExtractor::yieldShortestPathsImplementation(coroutine::Yield<DrivingCorridor> yield,
                                                                const DrivingCorridorExtractor::CCGraphRoots & roots) {
    // Prepare priority queue for Dijkstra
    std::priority_queue<Path, std::vector<Path>, Path::Comparer> queue;
    for (auto & root : roots) {
        queue.emplace(root, 0);
    }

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
            continue;
        }
    }
}

std::vector<double> DrivingCorridorExtractor::computeDrivableArea(const reach::ReachAnalysis & analysis) {
    std::vector<double> drivable_area;

    for (auto & step : analysis) {
        double area = geometry::getArea(step.second);
        drivable_area.emplace_back(area);
    }

    return drivable_area;
}

DrivingCorridorExtractor::DrivingCorridor DrivingCorridorExtractor::constructFromLeaf(CCGraphNodePtr leaf) {
    DrivingCorridor corridor;
    auto node = std::move(leaf);

    while (!node->isRoot()) {
        corridor.emplace_back(node->getReachableNodes());
        node = node->getParentNode();
    }
    corridor.emplace_back(node->getReachableNodes());

    return corridor;
}

// The following are all simple wrappers around the implementations above.

coroutine::Generator<DrivingCorridorExtractor::DrivingCorridor> DrivingCorridorExtractor::extractLongitudinal(
    const reach::ReachAnalysis & analysis) {
    coroutine::GeneratorFunction<DrivingCorridor, const reach::ReachAnalysis &> extractGeneratorFunction(
        extractLongitudinalImplementation);
    return extractGeneratorFunction(analysis);
}

coroutine::Generator<DrivingCorridorExtractor::CCGraphRoots> DrivingCorridorExtractor::yieldLongitudinalCCGraphRoots(
    const reach::ReachAnalysis & analysis) {
    coroutine::GeneratorFunction<DrivingCorridorExtractor::CCGraphRoots, const reach::ReachAnalysis &>
        generator_function(yieldLongitudinalCCGraphRootsImplementation);
    return generator_function(analysis);
}

coroutine::Generator<DrivingCorridorExtractor::DrivingCorridor> DrivingCorridorExtractor::yieldShortestPaths(
    const CCGraphRoots & roots) {
    coroutine::GeneratorFunction<DrivingCorridor, const CCGraphRoots &> generator_function(
        yieldShortestPathsImplementation);
    return generator_function(roots);
}
}  // namespace fub_reachability_based_planner::driving_corridor
