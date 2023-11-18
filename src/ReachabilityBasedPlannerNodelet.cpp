#include <nodelet/nodelet.h>
#include <ros/ros.h>

#include <autonomos_atlas_ros/AtlasReceiver.h>
#include <autonomos_obstacle_msgs/PredictedObstacles.h>
#include <dynamic_reconfigure/server.h>
#include <fub_obstacle_tools/TfTransformation.h>
#include <fub_reachability_based_planner/ReachabilityBasedPlanner.h>
#include <fub_reachability_based_planner/ReachabilityBasedPlannerConfig.h>
#include <fub_reachability_based_planner/ReachabilityBasedPlannerFwd.h>
#include "reachability/ROSReachabilityVisualiser.h"

namespace fub_reachability_based_planner {

class ReachabilityBasedPlannerNodelet : public nodelet::Nodelet {
   public:
    void onInit() override {
        ros::NodeHandle nh = getNodeHandle();
        // TODO: what do we need the private handle for?
        //       Does this not allow other nodes to subscribe to so published topics?
        ros::NodeHandle pnh = getPrivateNodeHandle();
        reachability_visualizer_ = std::make_shared<reachability::ROSReachabilityVisualiser>(nh);
        planner_ptr_ = std::make_shared<ReachabilityBasedPlanner>(reachability_visualizer_);

        /// Publisher
        pub_trajectory_ = getNodeHandle().advertise<fub_trajectory_msgs::Trajectory>("planned_path", 1);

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

        // Have already copied everything required,
        // allow for new messages to be received while planning
        lock.unlock();

        // call planner
        fub_trajectory_msgs::TrajectoryPtr trajectory_ptr = nullptr;
        if (planner_ptr_->check(params)) {
            trajectory_ptr = planner_ptr_->plan(params);
        } else {
            reachability_visualizer_->clear();
        }

        if (trajectory_ptr && trajectory_ptr->trajectory.size() > 1) {
            pub_trajectory_.publish(trajectory_ptr);
        }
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

    std::shared_ptr<reachability::ReachabilityVisualiser> reachability_visualizer_;

    std::mutex mutex_;
};
}  // namespace fub_reachability_based_planner

#include <pluginlib/class_list_macros.h>
PLUGINLIB_EXPORT_CLASS(fub_reachability_based_planner::ReachabilityBasedPlannerNodelet, nodelet::Nodelet);
// nodelet_plugins.xml refers to the parameters as "type" and "base_class_type"
