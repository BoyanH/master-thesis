#include "ROSReachabilityVisualiser.h"
#include <geometry/curvilinear_coordinate_system.h>
#include <ros/node_handle.h>
#include <reachset/data_structure/reach/reach_set.hpp>
#include "ReachabilityAnalysis.h"
#include "reachset/data_structure/reach/reach_node.hpp"

namespace fub_reachability_based_planner::reachability {

ROSReachabilityVisualiser::ROSReachabilityVisualiser(ros::NodeHandle & nh, ros::NodeHandle & pnh) {
    ros::NodeHandle visualizer_nh{pnh, "reachability_visualizer"};

    // Publishers
    pub_reach_sets_ = nh.advertise<jsk_recognition_msgs::PolygonArray>("/reachable_sets", 1);
    pub_ref_path_ = nh.advertise<visualization_msgs::MarkerArray>("/reference_path", 1);

    // Dynamic reconfigure
    config_server_ =
        boost::make_shared<dynamic_reconfigure::Server<fub_reachability_based_planner::ReachabilityVisualizerConfig>>(
            visualizer_nh);
    dynamic_reconfigure::Server<fub_reachability_based_planner::ReachabilityVisualizerConfig>::CallbackType cb;
    cb = [this](auto && PH1, auto && PH2) { onNewConfig(PH1, PH2); };
    config_server_->setCallback(cb);
}

ROSReachabilityVisualiser::~ROSReachabilityVisualiser() = default;

void ROSReachabilityVisualiser::visualize(std::shared_ptr<ReachabilityAnalysis> analysis) {
    last_reachability_analysis_ = analysis;
    doVisualize(*last_reachability_analysis_);
}

void ROSReachabilityVisualiser::onNewConfig(ReachabilityVisualizerConfig & config, uint32_t /* level */) {
    config_ = config;

    if (last_reachability_analysis_) {
        doVisualize(*last_reachability_analysis_);
    }
}

void ROSReachabilityVisualiser::doVisualize(
    const fub_reachability_based_planner::reachability::ReachabilityAnalysis & analysis) {
    visualiseReferencePath(*analysis.reference_path);
    visualizeReachableSets(analysis);

    has_visualization_ = true;
}

void ROSReachabilityVisualiser::clear() {
    // Avoid spamming empty messages.
    if (!has_visualization_) {
        return;
    }
    has_visualization_ = false;

    auto empty_set = createReachableSetsMessage();
    pub_reach_sets_.publish(empty_set);

    auto empty_path = createReferencePathMessage();
    pub_ref_path_.publish(empty_path);
}

void ROSReachabilityVisualiser::visualiseReferencePath(const geometry::EigenPolyline & reference_path) {
    auto msg = ROSReachabilityVisualiser::createReferencePathMessage();
    auto & path = msg.markers.back();

    for (const auto & path_point : reference_path) {
        geometry_msgs::Point p;
        p.x = path_point[0];
        p.y = path_point[1];
        p.z = 0;
        path.points.emplace_back(p);
    }

    pub_ref_path_.publish(msg);
}

void ROSReachabilityVisualiser::visualizeReachableSets(const ReachabilityAnalysis & analysis) {
    auto reachable_sets_at_step = analysis.reachable_set->reachable_set();
    int steps_amount_available = static_cast<int>(reachable_sets_at_step.size());
    auto steps_to_visualize = getReachableStepsToVisualize(steps_amount_available);
    visualizeReachableSetsAtSteps(analysis, steps_to_visualize);
}

std::vector<int> ROSReachabilityVisualiser::getReachableStepsToVisualize(int amount_available) const {
    int first_reach_step = std::min(config_.first_reach_step, config_.last_reach_step);
    int last_reach_step = std::max(config_.first_reach_step, config_.last_reach_step);

    int first_step_index = std::min(first_reach_step, amount_available) - 1;
    int last_step_index = std::min(last_reach_step, amount_available) - 1;

    if (config_.reach_step_amount == 1) {
        return {last_step_index};
    }

    // #steps between first and last
    int steps_in_range_amount = last_step_index - first_step_index + 1;
    // #steps to visualize
    int reach_step_amount = std::min(config_.reach_step_amount, steps_in_range_amount);

    if (reach_step_amount == 1) {
        return {first_step_index};
    }

    // #steps between each two visualized steps
    int intermediate_steps = (steps_in_range_amount - 1) / (reach_step_amount - 1);

    std::vector<int> steps;
    for (int i = 0; i < reach_step_amount - 1; i++) {
        int step_index = first_step_index + i * intermediate_steps;
        steps.push_back(step_index);
    }
    // last step is handled separately to handle cases where
    // intermediate_steps is floored
    steps.push_back(last_step_index);

    return steps;
}

void ROSReachabilityVisualiser::visualizeReachableSetsAtSteps(const ReachabilityAnalysis & analysis,
                                                              const std::vector<int> & steps_to_visualize) {
    auto visualization_coordinate_system =
        createVisualizationCoordinateSystem(analysis, config_.visualization_compaction_factor);
    auto reachable_sets_at_steps = getReachableSetsAtSteps(analysis, steps_to_visualize);
    visualizeReachableSetsInCoordinateSystem(reachable_sets_at_steps, *visualization_coordinate_system);
}

std::vector<reach::ReachNodeList> ROSReachabilityVisualiser::getReachableSetsAtSteps(
    const ReachabilityAnalysis & analysis, const vector<int> & steps_to_visualize) const {
    std::function<reach::ReachNodeList(int)> set_getter = [](int /*idx*/) {
        return reach::ReachNodeList();
    };
    switch (config_.reachable_sets_to_visualize) {
        case ReachabilityVisualizer_all: {
            set_getter = [&analysis](int idx) {
                return analysis.reachable_set->reachable_set_at_step(idx);
            };
            break;
        }
        case ReachabilityVisualizer_lon_corridor: {
            if (analysis.lon_corridor) {
                set_getter = [&analysis](int idx) { return analysis.lon_corridor->at(static_cast<size_t>(idx)); };
            }
            break;
        }
        case ReachabilityVisualizer_lat_corridor: {
            if (analysis.lat_corridor) {
                set_getter = [&analysis](int idx) { return analysis.lat_corridor->at(static_cast<size_t>(idx)); };
            }
            break;
        }
        default: {
            throw std::runtime_error("Unrecognized value for config parameter reachable_sets_to_visualize");
        }
    }

    std::vector<reach::ReachNodeList> reachable_sets_at_steps;
    for (auto step : steps_to_visualize) {
        reachable_sets_at_steps.emplace_back(set_getter(step));
    }

    return reachable_sets_at_steps;
}

std::shared_ptr<geometry::CurvilinearCoordinateSystem> ROSReachabilityVisualiser::createVisualizationCoordinateSystem(
    const ReachabilityAnalysis & analysis, int compaction_factor) {
    if (compaction_factor == 1) {
        return analysis.coordinate_system;
    }

    const geometry::EigenPolyline & reference_path = *analysis.reference_path;
    geometry::EigenPolyline visualization_reference_path;

    // Ensure the subsampled reference path has at least 3 points
    auto effective_compaction_factor = static_cast<size_t>(std::fmin(compaction_factor, reference_path.size() / 3));

    // Subsample the reference path
    for (size_t i = 0; i < reference_path.size() - 1; i += effective_compaction_factor) {
        visualization_reference_path.emplace_back(reference_path.at(i));
    }
    // Ensuring the last (and first) points are always sampled
    visualization_reference_path.emplace_back(reference_path.back());

    try {
        return std::make_shared<geometry::CurvilinearCoordinateSystem>(visualization_reference_path);
    } catch (std::exception & ex) {
        ROS_WARN("Couldn't create subsampled visualization coordinate system: %s", ex.what());
        ROS_WARN("Using the path planning coordinate system for visualization.");

        return analysis.coordinate_system;
    }
}

void ROSReachabilityVisualiser::visualizeReachableSetsInCoordinateSystem(
    const std::vector<reach::ReachNodeList> & reachable_sets_at_steps,
    const geometry::CurvilinearCoordinateSystem & coordinate_system) {
    // Create visualization message to be published,
    // i.e. the polygons of the reachable sets
    jsk_recognition_msgs::PolygonArray reach_set_polygons = createReachableSetsMessage();

    // Transform reachable sets to polygons and
    // add them to the visualization message
    uint32_t nth = 0;
    for (auto & reachable_sets : reachable_sets_at_steps) {
        for (const auto & reachable_set : reachable_sets) {
            auto polygon = convertReachableSetInCoordinateSystemToPolygon(*reachable_set, coordinate_system);
            reach_set_polygons.polygons.emplace_back(polygon);

            // for visualization
            // label=step
            // TODO: likelihood dependent on collision with soft obstacles, to be added later
            reach_set_polygons.labels.push_back(nth);
        }

        nth++;
    }

    pub_reach_sets_.publish(reach_set_polygons);
}

geometry_msgs::PolygonStamped ROSReachabilityVisualiser::convertReachableSetInCoordinateSystemToPolygon(
    const reach::ReachNode & node, const geometry::CurvilinearCoordinateSystem & coordinate_system) {
    geometry_msgs::PolygonStamped polygon;
    polygon.header.frame_id = "map";

    std::vector<geometry::EigenPolyline> triangle_mesh;
    auto polyline_rect = coordinate_system.convertRectangleToCartesianCoords(
        std::clamp(node.p_lon_min(), 0.0, coordinate_system.length()),
        std::clamp(node.p_lon_max(), 0.0, coordinate_system.length()), node.p_lat_min(), node.p_lat_max(),
        triangle_mesh);
    // The first point is also contained as last.
    // jsk_visualization doesn't expect this, remove it.
    polyline_rect.pop_back();

    for (auto & polyline_point : polyline_rect) {
        geometry_msgs::Point32 point;
        point.x = (float)polyline_point.x();
        point.y = (float)polyline_point.y();
        point.z = 0.;
        polygon.polygon.points.emplace_back(point);
    }

    return polygon;
}

visualization_msgs::MarkerArray ROSReachabilityVisualiser::createReferencePathMessage() {
    auto msg = visualization_msgs::MarkerArray();

    // TODO: might need params for frame_id and co
    visualization_msgs::Marker line_strip;
    line_strip.id = 0;
    line_strip.header.frame_id = "map";
    line_strip.action = visualization_msgs::Marker::ADD;
    line_strip.pose.orientation.w = 1.0;
    line_strip.type = visualization_msgs::Marker::POINTS;
    line_strip.scale.x = 0.3;
    line_strip.scale.y = 0.3;
    line_strip.scale.z = 0.3;
    line_strip.color.r = 0;
    line_strip.color.g = 0;
    line_strip.color.b = 1;
    line_strip.color.a = 1;

    msg.markers.emplace_back(line_strip);

    return msg;
}

jsk_recognition_msgs::PolygonArray ROSReachabilityVisualiser::createReachableSetsMessage() {
    jsk_recognition_msgs::PolygonArray msg;
    // TODO: don't hard-code frame
    msg.header.frame_id = "map";
    msg.header.stamp = ros::Time::now();

    return msg;
}
}  // namespace fub_reachability_based_planner::reachability
