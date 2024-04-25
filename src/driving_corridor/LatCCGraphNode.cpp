#include "LatCCGraphNode.h"
#include <reachset/data_structure/reach/reach_node.hpp>
#include <utility>
#include "geometry_utils/geometry_utils.h"
#include "types.h"

namespace fub_reachability_based_planner::driving_corridor {
LatCCGraphNode::LatCCGraphNode(reach::ReachNodeList nodes, std::shared_ptr<LonBackground> lon_background,
                               CCGraphNode::Private a_private)
    : CCGraphNode(std::move(nodes), a_private) {
    _lon_background = std::move(lon_background);
}

LatCCGraphNode::LatCCGraphNode(reach::ReachNodeList nodes, CCGraphNodePtr parent,
                               std::shared_ptr<LonBackground> lon_background, CCGraphNode::Private a_private)
    : CCGraphNode(std::move(nodes), std::move(parent), a_private) {
    _lon_background = std::move(lon_background);
}

std::shared_ptr<LatCCGraphNode> LatCCGraphNode::root(const reach::ReachNodeList & nodes,
                                                     std::shared_ptr<LonBackground> lon_background) {
    return std::make_shared<LatCCGraphNode>(createFakeFinalNode(nodes), std::move(lon_background), Private());
}

reach::ReachNodeList LatCCGraphNode::getPredecessorReachNodes() {
    auto all_parent_nodes = CCGraphNode::getPredecessorReachNodes();

    // Retrieve parent nodes compatible with longitudinal plan
    reach::ReachNodeList parent_nodes_in_longitudinal_plan;
    std::copy_if(all_parent_nodes.begin(), all_parent_nodes.end(),
                 std::back_inserter(parent_nodes_in_longitudinal_plan),
                 getIsInLongitudinalPlanFunctor(*_lon_background->positions_at_step, _step - 1));

    // Retrieve parent nodes in longitudinal corridor
    auto & parent_nodes_in_lon_corridor = _lon_background->corridor->at(_step - 1);

    // Return the intersection
    reach::ReachNodeList parent_nodes;
    std::set_intersection(parent_nodes_in_longitudinal_plan.begin(), parent_nodes_in_longitudinal_plan.end(),
                          parent_nodes_in_lon_corridor.begin(), parent_nodes_in_lon_corridor.end(),
                          back_inserter(parent_nodes));

    return parent_nodes;
}

CCGraphNode::Edge LatCCGraphNode::makeEdge(reach::ReachNodeList component, double weight) {
    Edge edge;
    edge.target =
        std::make_shared<LatCCGraphNode>(std::move(component), shared_from_this(), _lon_background, Private());
    edge.weight = weight;

    return edge;
}

double LatCCGraphNode::getCCWeight(const reach::ReachNodeList & component) {
    double total_length_at_successor_step = _lon_background->lat_length_at_step->at(_step - 1);
    double component_length = geometry_utils::getLateralLength(component);
    double length_lost = total_length_at_successor_step - component_length;
    return length_lost;
}

std::function<bool(const reach::ReachNodePtr &)> LatCCGraphNode::getIsInLongitudinalPlanFunctor(
    const LongitudinalPlan & plan, size_t step) {
    auto lon_position_at_next_step = plan.at(step);
    return [lon_position_at_next_step](auto && PH1) {
        return isInLongitudinalPlan(std::forward<decltype(PH1)>(PH1), lon_position_at_next_step, 0.01);
    };
}

bool LatCCGraphNode::isInLongitudinalPlan(const reach::ReachNodePtr & node, double longitudinal_position_at_step, double epsilon) {
    return node->p_lon_min() - epsilon <= longitudinal_position_at_step && longitudinal_position_at_step <= node->p_lon_max() + epsilon;
}
}  // namespace fub_reachability_based_planner::driving_corridor
