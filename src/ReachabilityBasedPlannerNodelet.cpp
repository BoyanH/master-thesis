#include <nodelet/nodelet.h>
#include <ros/ros.h>

#include <autonomos_atlas_ros/AtlasReceiver.h>
#include <autonomos_navigation_msgs/Route.h>
#include <autonomos_obstacle_msgs/PredictedObstacles.h>
#include <dynamic_reconfigure/server.h>
#include <fub_obstacle_tools/TfTransformation.h>
#include <fub_reachability_based_planner/ReachabilityBasedPlanner.h>
#include <fub_reachability_based_planner/ReachabilityBasedPlannerConfig.h>
#include <fub_reachability_based_planner/ReachabilityBasedPlannerFwd.h>
#include <visualization_msgs/MarkerArray.h>
#include <jsk_recognition_msgs/PolygonArray.h>
#include <rviz_visual_tools/rviz_visual_tools.h>

namespace fub_reachability_based_planner {

class ReachabilityBasedPlannerNodelet : public nodelet::Nodelet {
   public:
    void onInit() override {
        ros::NodeHandle nh = getNodeHandle();
        // TODO: what do we need the private handle for?
        //       Does this not allow other nodes to subscribe to so published topics?
        ros::NodeHandle pnh = getPrivateNodeHandle();

        planner_ptr_ = std::make_shared<ReachabilityBasedPlanner>();

        /// Publisher
        pub_trajectory_ = getNodeHandle().advertise<fub_trajectory_msgs::Trajectory>("planned_path", 1);
        pub_ref_path_ = nh.advertise<visualization_msgs::MarkerArray>("reference_path_markers", 1);
        pub_reach_sets_ = nh.advertise<jsk_recognition_msgs::PolygonArray>("jsk_reachable_sets", 1);
        visual_tools_.reset(new rviz_visual_tools::RvizVisualTools("map","rvt_reachable_sets"));

        /// Subscribers
        subscriber_route_planned = nh.subscribe(
            "/planning/lane_route",
            10,
            &ReachabilityBasedPlannerNodelet::onRoutePlanned,
            this
        );
        subscriber_obstacles_predicted_ = nh.subscribe(
            "predicted_obstacles",
            1,
            &ReachabilityBasedPlannerNodelet::onObstaclesPredicted,
            this
        );
        subscriber_odometry_ = nh.subscribe(
            "odom",
            1,
            &ReachabilityBasedPlannerNodelet::onOdometryMessage,
            this
        );
        /// Subscribing to Atlas is a bit different
        atlas_receiver_.setup(
            getNodeHandle(),
            std::bind(&ReachabilityBasedPlannerNodelet::onNewMap, this, std::placeholders::_1,
            std::placeholders::_2)
        );

        /// init dynamic config (this will start the timer)
        config_server_ = boost::make_shared<dynamic_reconfigure::Server<fub_reachability_based_planner::ReachabilityBasedPlannerConfig> >(pnh);
        dynamic_reconfigure::Server<fub_reachability_based_planner::ReachabilityBasedPlannerConfig>::CallbackType
            reconfigure_callback;
        reconfigure_callback = boost::bind(&ReachabilityBasedPlannerNodelet::onNewConfig, this, _1, _2);
        config_server_->setCallback(reconfigure_callback);
    }

   private:

    /**
     * Callback for Timer
     */
    void onTimerTick(const ros::TimerEvent &) {
        std::unique_lock<std::mutex> lock(mutex_);

        fub_trajectory_planner::TrajectoryPlannerParameters params;

        params.start = odometry_;

        if (predicted_obstacles_msg_) {
            tf_transformer_.transformToFrame(predicted_obstacles_msg_, odometry_->header.frame_id);
            params.predicted_obstacles = predicted_obstacles_msg_;
        }

        params.map = atlas_;
        params.map_annotations = annotations_;
        params.laneroute = planned_route_;

        // call planner
        fub_trajectory_msgs::TrajectoryPtr trajectory_ptr = nullptr;
        if (planner_ptr_->check(params)) {
            trajectory_ptr = planner_ptr_->plan(params);
        }

        if (trajectory_ptr && trajectory_ptr->trajectory.size() > 1) {
            pub_trajectory_.publish(trajectory_ptr);
        }

        // Debug / Test visualizations
        // TODO: visualization shall be done in a separate module,
        //       neither here, nor along the main algorithm
        pub_ref_path_.publish(*planner_ptr_->getLastReferencePathVisualization());

        if (planner_ptr_->last_reach_set_ != nullptr) {
            visualizeReachableSets();
        }
    }

    void visualizeReachableSets() {
        // TODO: Move to a visualization module, with separate update and visualize methods
        auto reach_set = planner_ptr_->last_reach_set_;

        geometry::EigenPolyline visualization_reference_path;
        // TODO: compaction factor shall be configurable
        for (int i = 0; i < planner_ptr_->last_reference_path_->size() - 1; i+=1) {
            visualization_reference_path.push_back(planner_ptr_->last_reference_path_->at(i));
        }
        visualization_reference_path.push_back(planner_ptr_->last_reference_path_->back());

        visualization_coordinate_system_ = std::make_unique<geometry::CurvilinearCoordinateSystem>(
            visualization_reference_path,
            // defaults...
            20., 0.1,
            // eps2
            // Adds additional tiny segments in the beginning and end of the coordinate system.
            // These result in visualization glitches, so don't.
            0
        );

        jsk_recognition_msgs::PolygonArray reach_set_polygons;
        reach_set_polygons.header.frame_id = "map";

        visual_tools_->deleteAllMarkers();

        int nth = 0;
        for (const auto & reachableSetsAtStep : reach_set->reachable_set()) {
            int step = reachableSetsAtStep.first;
            auto reachableSets = reachableSetsAtStep.second;

            // TODO: plot just these now, should be configurable
            if (step != 5 && step != 10 && step != 20 && step != 30) {
                continue;
            }

            for (const auto & reachable_set : reachableSets) {
                auto polygon = convertReachableSetAtStepToPolygon(*reachable_set);
                reach_set_polygons.polygons.push_back(
                    polygon
                );

                // for visualization
                // label=step
                // TODO: likelihood dependent on collision with soft obstacles, to be added later
                reach_set_polygons.labels.push_back(nth);

                visual_tools_->publishPolygon(polygon.polygon);
            }

            nth++;
        }

        visual_tools_->trigger();
        pub_reach_sets_.publish(reach_set_polygons);
    }

    geometry_msgs::PolygonStamped convertReachableSetAtStepToPolygon(const reach::ReachNode & node) {
        geometry_msgs::PolygonStamped polygon;
        polygon.header.frame_id = "map";
        std::vector<geometry::EigenPolyline> triangle_mesh;
        auto polyline_rect = visualization_coordinate_system_->convertRectangleToCartesianCoords(
            fmax(node.p_lon_min(), 0.0),
            fmin(node.p_lon_max(), visualization_coordinate_system_->length()),
            node.p_lat_min(),
            node.p_lat_max(),
            triangle_mesh
        );

        // TODO: If weird folds of reachable sets bother us too much in visualization,
        //       I can apply an algorithm to retrieve only necessary polygon vertices.

        for (auto& polyline_point : polyline_rect) {
            geometry_msgs::Point32 point;
            point.x = (float) polyline_point.x();
            point.y = (float) polyline_point.y();
            point.z = 0.;
            polygon.polygon.points.push_back(point);
        }

        // The first point is also contained as last.
        // jsk_visualization doesn't expect this, remove it.
        polygon.polygon.points.pop_back();

        return polygon;
    }

    /**
     * Callback for dynamic_reconfigure
     */
    void onNewConfig(fub_reachability_based_planner::ReachabilityBasedPlannerConfig & config, uint32_t level) {
        planner_ptr_->setConfig(config);

        // create / update timer
        auto timerPeriod = ros::Duration(1.0 / config.execution_frequency);
        if (not timer_.isValid()) {
            timer_ = getMTNodeHandle().createTimer(
                timerPeriod, &ReachabilityBasedPlannerNodelet::onTimerTick, this);
        } else {
            timer_.setPeriod(timerPeriod);
        }
    }

    /**
     * Callback for Odometry messages
     */
    void onOdometryMessage(nav_msgs::OdometryConstPtr const & msg) {
        std::unique_lock<std::mutex> lock(mutex_);
        odometry_ = msg;
    }

    /**
     * Callback for predicted obstacle messages
     */
    void onObstaclesPredicted(autonomos_obstacle_msgs::PredictedObstaclesPtr const & msg) {
        std::unique_lock<std::mutex> lock(mutex_);
        // TODO: should I make another pointer like in AtlasRoadFollowerNodelet? Why?!?
        predicted_obstacles_msg_ = msg;
    }

    void onRoutePlanned(autonomos_navigation_msgs::RouteConstPtr const & msg) {
        std::unique_lock<std::mutex> lock(mutex_);
        planned_route_ = msg;
    }

    /**
     * Callback for Atlas map
     */
    void onNewMap(
        std::shared_ptr<autonomos::atlas::Atlas> map,
        std::shared_ptr<autonomos::atlas::annotation::Annotations> annotations
    ) {
        std::unique_lock<std::mutex> lock(mutex_);
        atlas_ = std::move(map);
        annotations_ = std::move(annotations);
    }

    /// timer triggering our execution
    ros::Timer timer_;

    /// subscribers
    ros::Subscriber subscriber_route_planned;
    ros::Subscriber subscriber_obstacles_predicted_;
    ros::Subscriber subscriber_odometry_;
    autonomos::atlas::rosloader::AtlasReceiver atlas_receiver_;

    /// publisher
    ros::Publisher pub_trajectory_;
    ros::Publisher pub_ref_path_;
    ros::Publisher pub_reach_sets_;
    rviz_visual_tools::RvizVisualToolsPtr visual_tools_;

    /// pointer to dynamic reconfigure service
    boost::shared_ptr<dynamic_reconfigure::Server<fub_reachability_based_planner::ReachabilityBasedPlannerConfig> > config_server_;

    /// dyn params
    autonomos_obstacle_msgs::PredictedObstaclesPtr predicted_obstacles_msg_;
    autonomos_navigation_msgs::RouteConstPtr planned_route_;
    nav_msgs::OdometryConstPtr odometry_;
    std::shared_ptr<autonomos::atlas::Atlas> atlas_;
    std::shared_ptr<autonomos::atlas::annotation::Annotations> annotations_;
    // TODO: do we care about the driving mode? I don't see why we should. See autonomos_vehicle_msgs/DrivingMode

    /// pointer to the functionality class
    ReachabilityBasedPlannerPtr planner_ptr_;

    /// frame transformer for predicted obstacles
    fub_obstacle_tools::ObstacleTfTransformer tf_transformer_;

    /// TODO: move to separate module
    std::unique_ptr<geometry::CurvilinearCoordinateSystem> visualization_coordinate_system_;

    std::mutex mutex_;
};
}

#include <pluginlib/class_list_macros.h>
PLUGINLIB_EXPORT_CLASS(fub_reachability_based_planner::ReachabilityBasedPlannerNodelet, nodelet::Nodelet);
// nodelet_plugins.xml refers to the parameters as "type" and "base_class_type"
