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

        visualizeReachableSets();
    }

    void visualizeReachableSets() {
        // TODO: proper visualization, just testing both tools now

        // Construct demo polygon
        jsk_recognition_msgs::PolygonArray reach_sets;

        reach_sets.header.frame_id = "map";

        geometry_msgs::PolygonStamped polygon;
        polygon.header.frame_id = "map";

        geometry_msgs::Point32 point;

        // bottom-right
        point.x = counter;
        point.y = 1;
        point.z = 0;
        polygon.polygon.points.push_back(point);

        // top-right
        point.x += 1;
        polygon.polygon.points.push_back(point);

        // top-left
        point.y -= 1;
        polygon.polygon.points.push_back(point);

        // bottom-left
        point.x -= 1;
        polygon.polygon.points.push_back(point);

        reach_sets.polygons.push_back(polygon);
        // used to move polygon forwards
        // to see whether old polygons are properly cleaned
        counter++;

        // plot with jsk_visualization
        pub_reach_sets_.publish(reach_sets);

        // plot with rviz_visual_tools
        visual_tools_->deleteAllMarkers();
        visual_tools_->publishPolygon(polygon.polygon);
        visual_tools_->trigger();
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
        atlas_ = map;
        annotations_ = annotations;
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
    int counter = 0;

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

    std::mutex mutex_;
};
}

#include <pluginlib/class_list_macros.h>
PLUGINLIB_EXPORT_CLASS(fub_reachability_based_planner::ReachabilityBasedPlannerNodelet, nodelet::Nodelet);
// nodelet_plugins.xml refers to the parameters as "type" and "base_class_type"
