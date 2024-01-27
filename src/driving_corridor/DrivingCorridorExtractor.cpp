#include "DrivingCorridorExtractor.h"
#include <reachset/data_structure/reach/reach_node.hpp>
#include <utility>
#include "coroutine/GeneratorFunction.h"

namespace fub_reachability_based_planner::driving_corridor {
fub_reachability_based_planner::coroutine::Generator<DrivingCorridorExtractor::DrivingCorridor>
DrivingCorridorExtractor::extract(
    fub_reachability_based_planner::driving_corridor::DrivingCorridorExtractor::ReachNodeList final_nodes) {
    coroutine::GeneratorFunction<DrivingCorridor, ReachNodeList> extractGeneratorFunction(extractImplementation);
    return extractGeneratorFunction(std::move(final_nodes));
}

void DrivingCorridorExtractor::extractImplementation(
    fub_reachability_based_planner::coroutine::Yield<DrivingCorridor> yield,
    fub_reachability_based_planner::driving_corridor::DrivingCorridorExtractor::ReachNodeList final_nodes) {
    // TODO
    yield(std::vector<ReachNodeList>({std::move(final_nodes)}));
}
}  // namespace fub_reachability_based_planner::driving_corridor
