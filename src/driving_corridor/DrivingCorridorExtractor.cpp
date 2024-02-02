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
    for (auto & roots : yieldLongitudinalCCGraphRoots(analysis)) {
        yield_from(yieldShortestPaths(roots));
    }
}

void DrivingCorridorExtractor::extractLateralImplementation(coroutine::YieldFrom<DrivingCorridor> yield_from,
                                                            const DrivingCorridor & corridor,
                                                            const LongitudinalPlan & plan) {
    for (auto & roots : yieldLateralCCGraphRoots(corridor, plan)) {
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

void DrivingCorridorExtractor::yieldLateralCCGraphRootsImplementation(
    const std::function<void(const DrivingCorridorExtractor::CCGraphRoots &)> & yield, const DrivingCorridor & corridor,
    const LongitudinalPlan & plan) {
    // Drivable length to be passed to LatCCGraphNodes
    auto drivable_length = std::make_shared<std::vector<double>>(computeDrivableLength(corridor));

    // Create background information
    std::shared_ptr<LatCCGraphNode::LonBackground> background;
    background->corridor = std::make_shared<DrivingCorridor>(corridor);
    background->positions_at_step = std::make_shared<LongitudinalPlan>(plan);
    background->lat_length_at_step = drivable_length;

    // Retrieve final nodes and convert to LatCCGraphNodes
    // TODO: This functionality is somewhat a duplicate of LatCCGraphNode::getPredecessorReachNodes.
    //       Similarly, yieldLongitudinalCCGraphRootsImplementation contains duplicate functionality of
    //       LonCCGraphNode::getPredecessorReachNodes. Consider adding a fake reach::ReachNode root
    //       and initializing both graphs with it.
    size_t final_step = corridor.size() - 1;
    const auto & final_nodes = corridor.at(final_step);
    reach::ReachNodeList final_nodes_in_plan;
    std::copy_if(final_nodes.begin(), final_nodes.end(), std::back_inserter(final_nodes_in_plan),
                 LatCCGraphNode::getIsInLongitudinalPlanFunctor(*background->positions_at_step, corridor.size()));

    CCGraphRoots roots;
    auto connected_components = geometry::getConnectedComponents(final_nodes_in_plan);
    for (auto & component : connected_components) {
        auto component_root = LatCCGraphNode::root(std::move(component), background);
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

std::vector<double> DrivingCorridorExtractor::computeDrivableLength(const DrivingCorridor & corridor) {
    std::vector<double> drivable_length;

    for (auto & step : corridor) {
        double length = geometry::getLateralLength(step);
        drivable_length.emplace_back(length);
    }

    return drivable_length;
}

DrivingCorridor DrivingCorridorExtractor::constructFromLeaf(CCGraphNodePtr leaf) {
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

coroutine::Generator<DrivingCorridorExtractor::CCGraphRoots> DrivingCorridorExtractor::yieldLongitudinalCCGraphRoots(
    const reach::ReachAnalysis & analysis) {
    coroutine::GeneratorFunction<DrivingCorridorExtractor::CCGraphRoots, const reach::ReachAnalysis &>
        generator_function(yieldLongitudinalCCGraphRootsImplementation);
    return generator_function(analysis);
}

coroutine::Generator<DrivingCorridorExtractor::CCGraphRoots> DrivingCorridorExtractor::yieldLateralCCGraphRoots(
    const DrivingCorridor & corridor, const LongitudinalPlan & plan) {
    coroutine::GeneratorFunction<DrivingCorridorExtractor::CCGraphRoots, const DrivingCorridor &,
                                 const LongitudinalPlan &>
        generator_function(yieldLateralCCGraphRootsImplementation);
    return generator_function(corridor, plan);
}

coroutine::Generator<DrivingCorridor> DrivingCorridorExtractor::yieldShortestPaths(const CCGraphRoots & roots) {
    coroutine::GeneratorFunction<DrivingCorridor, const CCGraphRoots &> generator_function(
        yieldShortestPathsImplementation);
    return generator_function(roots);
}
}  // namespace fub_reachability_based_planner::driving_corridor
