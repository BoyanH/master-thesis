#include "CCGraphNode.h"
#include <reachset/data_structure/reach/reach_node.hpp>
#include <set>
#include <utility>
#include "geometry_utils/geometry_utils.h"

namespace fub_reachability_based_planner::driving_corridor {
CCGraphNode::CCGraphNode(reach::ReachNodeList nodes, Private) : _nodes(std::move(nodes)) {
    if (_nodes.empty()) {
        throw std::runtime_error("CCGraphNode expects a non-empty connected component of reachable nodes");
    }

    _step = static_cast<size_t>(_nodes.at(0)->step);
}

CCGraphNode::CCGraphNode(reach::ReachNodeList nodes, CCGraphNodePtr parent, Private a_private)
    : CCGraphNode(std::move(nodes), a_private) {
    _parent = std::move(parent);
}

reach::ReachNodeList CCGraphNode::createFakeFinalNode(const reach::ReachNodeList & final_nodes) {
    if (final_nodes.empty()) {
        throw std::runtime_error("Driving corridor extractor expects a non-empty list of final nodes.");
    }

    auto fake_final_node = std::make_shared<reach::ReachNode>();
    fake_final_node->step = final_nodes.front()->step + 1;

    for (auto & node : final_nodes) {
        fake_final_node->add_parent_node(node);
    }

    return {fake_final_node};
}

std::vector<CCGraphNode::Edge> CCGraphNode::getOutgoingEdges() {
    if (isLeaf()) {
        return {};
    }

    reach::ReachNodeList all_parents_nodes = getPredecessorReachNodes();

    auto parent_connected_components = geometry_utils::getConnectedComponents(all_parents_nodes);
    std::vector<CCGraphNode::Edge> edges;

    for (auto & component : parent_connected_components) {
        double edgeWeight = getCCWeight(component);
        CCGraphNode::Edge edge = makeEdge(std::move(component), edgeWeight);
        edges.emplace_back(std::move(edge));
    }

    return edges;
}

CCGraphNodePtr CCGraphNode::getParentNode() { return _parent; }

reach::ReachNodeList CCGraphNode::getReachableNodes() { return _nodes; }

bool CCGraphNode::isRoot() const { return !_parent; }

bool CCGraphNode::isLeaf() const { return _step == 0; }

reach::ReachNodeList CCGraphNode::getPredecessorReachNodes() {
    std::set<reach::ReachNodePtr> unique_parent_nodes;
    // TODO: The only reason we're using a set and not unordered_set is to make testing easier.
    //       If performance is an issue, consider refactoring.
    for (auto & node : _nodes) {
        auto parent_nodes = node->vec_nodes_parent();
        std::copy(parent_nodes.begin(), parent_nodes.end(),
                  std::inserter(unique_parent_nodes, unique_parent_nodes.end()));
    }

    reach::ReachNodeList parent_nodes(unique_parent_nodes.begin(), unique_parent_nodes.end());
    return parent_nodes;
}
}  // namespace fub_reachability_based_planner::driving_corridor
