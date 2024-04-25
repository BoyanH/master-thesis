#include "LonCCGraphNode.h"
#include <reachset/data_structure/reach/reach_node.hpp>
#include <utility>
#include "geometry_utils/geometry_utils.h"

namespace fub_reachability_based_planner::driving_corridor {
LonCCGraphNode::LonCCGraphNode(reach::ReachNodeList nodes,
                               std::shared_ptr<std::vector<double>> total_drivable_area_at_step,
                               CCGraphNode::Private a_private)
    : CCGraphNode(std::move(nodes), a_private) {
    _total_drivable_area_at_step = std::move(total_drivable_area_at_step);
}

LonCCGraphNode::LonCCGraphNode(reach::ReachNodeList nodes, CCGraphNodePtr parent,
                               std::shared_ptr<std::vector<double>> total_drivable_area_at_step,
                               CCGraphNode::Private a_private)
    : CCGraphNode(std::move(nodes), std::move(parent), a_private) {
    _total_drivable_area_at_step = std::move(total_drivable_area_at_step);
}

std::shared_ptr<LonCCGraphNode> LonCCGraphNode::root(
    const reach::ReachNodeList& nodes, std::shared_ptr<std::vector<double>> total_drivable_area_at_step) {
    return std::make_shared<LonCCGraphNode>(createFakeFinalNode(nodes), std::move(total_drivable_area_at_step), Private());
}

CCGraphNode::Edge LonCCGraphNode::makeEdge(reach::ReachNodeList component, double weight) {
    Edge edge;
    edge.target =
        std::make_shared<LonCCGraphNode>(std::move(component), shared_from_this(), _total_drivable_area_at_step, Private());
    edge.weight = weight;

    return edge;
}

double LonCCGraphNode::getCCWeight(const reach::ReachNodeList & component) {
    double total_area_at_successor_step = _total_drivable_area_at_step->at(static_cast<unsigned long>(_step - 1));
    double component_area = geometry_utils::getArea(component);
    double area_lost = total_area_at_successor_step - component_area;
    return area_lost;
}
}  // namespace fub_reachability_based_planner::driving_corridor
