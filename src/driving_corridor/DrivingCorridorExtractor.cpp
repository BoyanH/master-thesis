#include "DrivingCorridorExtractor.h"
#include <queue>
#include <reachset/data_structure/reach/reach_node.hpp>
#include <utility>
#include "LonCCGraphNode.h"
#include "coroutine/GeneratorFunction.h"
#include "geometry/geometry.h"

namespace fub_reachability_based_planner::driving_corridor {
fub_reachability_based_planner::coroutine::Generator<DrivingCorridorExtractor::DrivingCorridor>
DrivingCorridorExtractor::extract(const reach::ReachAnalysis & analysis) {
    coroutine::GeneratorFunction<DrivingCorridor, reach::ReachAnalysis> extractGeneratorFunction(extractImplementation);
    return extractGeneratorFunction(analysis);
}

void DrivingCorridorExtractor::extractImplementation(
    fub_reachability_based_planner::coroutine::Yield<DrivingCorridor> yield, const reach::ReachAnalysis & analysis) {
    // Compute drivable area at all steps
    auto drivable_area = std::make_shared<std::vector<double>>();
    for (auto & step : analysis) {
        double area = geometry::getArea(step.second);
        drivable_area->emplace_back(area);
    }

    // Prepare priority queue for Dijkstra
    std::priority_queue<Path, std::vector<Path>, PathComparer> queue;

    // Retrieve final nodes, convert to LonCCGraphNodes and push to queue
    int final_step = static_cast<int>(analysis.size() - 1);
    auto final_nodes = analysis.at(final_step);
    auto connected_components_indices = geometry::getConnectedComponents(final_nodes);
    for (auto & component : connected_components_indices) {
        reach::ReachNodeList component_nodes;
        for (auto & node_idx : component) {
            component_nodes.emplace_back(final_nodes.at(static_cast<unsigned long>(node_idx)));
        }

        // TODO: That bit can be extracted in a separate method. We can then provide
        //       extractLon and extractLat, which just have a slightly different setup
        //       but both use same small Dijkstra implementation below
        auto component_root = LonCCGraphNode::root(component_nodes, drivable_area);
        queue.emplace(component_root, 0);
    }

    // Perform Dijkstra, using constructFromLeaf to create corridor once an initial set is reached
    while (!queue.empty()) {
        auto path = queue.top();
        queue.pop();

        for (auto & edge : path.end->getOutgoingEdges()) {
            auto successor = edge.target;
            auto new_path = Path(successor, path.weight + edge.weight);
            queue.emplace(new_path);
        }

        if (path.end->isLeaf()) {
            yield(constructFromLeaf(path.end));
            continue;
        }
    }
}

DrivingCorridorExtractor::DrivingCorridor DrivingCorridorExtractor::constructFromLeaf(CCGraphNodePtr leaf) {
    DrivingCorridor corridor;
    std::shared_ptr<CCGraphNode> node = std::move(leaf);

    while (!node->isRoot()) {
        corridor.emplace_back(node->getReachableNodes());
        node = node->getParentNode();
    }
    corridor.emplace_back(node->getReachableNodes());

    return corridor;
}
}  // namespace fub_reachability_based_planner::driving_corridor
