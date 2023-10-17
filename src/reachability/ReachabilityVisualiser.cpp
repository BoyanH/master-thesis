#include "ReachabilityVisualiser.h"
#include <fub_reachability_based_planner/ReachabilityBasedPlannerConfig.h>
#include <geometry/curvilinear_coordinate_system.h>
#include <geometry_msgs/PolygonStamped.h>
#include <jsk_recognition_msgs/PolygonArray.h>
#include <ros/node_handle.h>
#include <visualization_msgs/MarkerArray.h>
#include <reachset/data_structure/reach/reach_set.hpp>
#include "ReachabilityAnalysis.h"

using namespace fub_reachability_based_planner::reachability;

ReachabilityVisualiser::ReachabilityVisualiser(ros::NodeHandle& nh) {
    pub_reach_sets_ = nh.advertise<jsk_recognition_msgs::PolygonArray>("reachable_sets", 1);
    pub_ref_path_ = nh.advertise<visualization_msgs::MarkerArray>("reference_path", 1);
}

ReachabilityVisualiser::~ReachabilityVisualiser() {}
void ReachabilityVisualiser::visualise(const ReachabilityAnalysis & analysis) {

    visualiseReferencePath(*analysis.reference_path);
    visualizeReachableSets(analysis);
}

void ReachabilityVisualiser::setConfig(ReachabilityBasedPlannerConfig & config) {
    compaction_factor = config.visualization_compaction_factor;
}

void ReachabilityVisualiser::visualiseReferencePath(const geometry::EigenPolyline& reference_path) {
    auto markers = visualization_msgs::MarkerArray();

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

    for (const auto& path_point : reference_path) {
        geometry_msgs::Point p;
        p.x = path_point[0];
        p.y = path_point[1];
        p.z = 0;
        line_strip.points.push_back(p);
    }

    markers.markers.push_back(line_strip);

    pub_ref_path_.publish(markers);
}


void ReachabilityVisualiser::visualizeReachableSets(const ReachabilityAnalysis & analysis) {
    auto reach_set = analysis.reachable_set.get();
    auto reference_path = analysis.reference_path.get();

    // Subsample reference path in order to
    // create a less detailed coordinate system
    // for more computationally efficient visualization
    geometry::EigenPolyline visualization_reference_path;
    for (int i = 0; i < reference_path->size() - 1; i+=compaction_factor) {
        visualization_reference_path.push_back(reference_path->at(i));
    }
    visualization_reference_path.push_back(reference_path->back());

    // Do create the less detailed coordinate system
    auto visualization_coordinate_system = geometry::CurvilinearCoordinateSystem(
        visualization_reference_path,
        // defaults...
        20., 0.1,
        // eps2
        // Adds additional tiny segments in the beginning and end of the coordinate system.
        // These result in visualization glitches, so don't.
        0
    );

    // Create visualization message to be published,
    // i.e. the polygons of the reachable sets
    jsk_recognition_msgs::PolygonArray reach_set_polygons;
    // TODO: don't hard-code like that
    reach_set_polygons.header.frame_id = "map";

    // By transforming each reachable set from curvilinear coordinate system
    // to a polygon in the cartesian coordinate system
    int nth = 0;
    for (const auto & reachableSetsAtStep : reach_set->reachable_set()) {
        int step = reachableSetsAtStep.first;
        auto reachableSets = reachableSetsAtStep.second;

        // TODO: plot just these now, should be configurable
        if (step != 5 && step != 10 && step != 20 && step != 30) {
            continue;
        }

        for (const auto & reachable_set : reachableSets) {
            auto polygon = convertReachableSetInCoordinateSystemToPolygon(*reachable_set, visualization_coordinate_system);
            reach_set_polygons.polygons.push_back(
                polygon
            );

            // for visualization
            // label=step
            // TODO: likelihood dependent on collision with soft obstacles, to be added later
            reach_set_polygons.labels.push_back(nth);
        }

        nth++;
    }

    // Visualize such created polygons
    pub_reach_sets_.publish(reach_set_polygons);
}

geometry_msgs::PolygonStamped ReachabilityVisualiser::convertReachableSetInCoordinateSystemToPolygon(
    const reach::ReachNode & node, const geometry::CurvilinearCoordinateSystem & coordinate_system) {
    geometry_msgs::PolygonStamped polygon;
    polygon.header.frame_id = "map";
    std::vector<geometry::EigenPolyline> triangle_mesh;
    auto polyline_rect = coordinate_system.convertRectangleToCartesianCoords(
        fmax(node.p_lon_min(), 0.0),
        fmin(node.p_lon_max(), coordinate_system.length()),
        node.p_lat_min(),
        node.p_lat_max(),
        triangle_mesh
    );
    // The first point is also contained as last.
    // jsk_visualization doesn't expect this, remove it.
    polyline_rect.pop_back();

    // TODO: If weird folds of reachable sets bother us too much in visualization,
    //       I can apply an algorithm to retrieve only necessary polygon vertices.

    for (auto& polyline_point : polyline_rect) {
        geometry_msgs::Point32 point;
        point.x = (float) polyline_point.x();
        point.y = (float) polyline_point.y();
        point.z = 0.;
        polygon.polygon.points.push_back(point);
    }

    return polygon;
}
