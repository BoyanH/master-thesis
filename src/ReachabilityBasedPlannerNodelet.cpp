#include <nodelet/nodelet.h>
#include <ros/ros.h>

#include <dynamic_reconfigure/server.h>
#include <autonomos_navigation_msgs/Route.h>
#include <autonomos_obstacle_msgs/PredictedObstacles.h>
#include <fub_reachability_based_planner/ReachabilityBasedPlanner.h>
#include <fub_reachability_based_planner/ReachabilityBasedPlannerConfig.h>
#include <fub_reachability_based_planner/ReachabilityBasedPlannerFwd.h>
#include <std_msgs/String.h>

namespace fub_reachability_based_planner {

class ReachabilityBasedPlannerNodelet : public nodelet::Nodelet {
   public:
    void onInit() override {
        ros::NodeHandle nh = getNodeHandle();
        // TODO: what do we need the private handle for?
        //       Does this not allow other nodes to subscribe to so published topics?
        ros::NodeHandle pnh = getPrivateNodeHandle();

        planner_ptr_ = std::make_shared<ReachabilityBasedPlanner>();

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
        // TODO: implement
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
    void onObstaclesPredicted(autonomos_obstacle_msgs::PredictedObstaclesConstPtr const & msg) {
        std::unique_lock<std::mutex> lock(mutex_);
        predicted_obstacles_msg_ = msg;
    }

    void onRoutePlanned(autonomos_navigation_msgs::RouteConstPtr const & msg) {
        std::unique_lock<std::mutex> lock(mutex_);
        planned_route_ = msg;
    }

    /// timer triggering our execution
    ros::Timer timer_;

    /// subscribers
    ros::Subscriber subscriber_route_planned;
    ros::Subscriber subscriber_obstacles_predicted_;
    ros::Subscriber subscriber_odometry_;

    /// publisher
    ros::Publisher publisher_;

    /// pointer to dynamic reconfigure service
    boost::shared_ptr<dynamic_reconfigure::Server<fub_reachability_based_planner::ReachabilityBasedPlannerConfig> > config_server_;

    /// dyn params
    autonomos_obstacle_msgs::PredictedObstaclesConstPtr predicted_obstacles_msg_;
    autonomos_navigation_msgs::RouteConstPtr planned_route_;
    nav_msgs::OdometryConstPtr odometry_;
    // TODO: do we care about the driving mode? I don't see why we should. See autonomos_vehicle_msgs/DrivingMode

    /// pointer to the functionality class
    ReachabilityBasedPlannerPtr planner_ptr_;

    std::mutex mutex_;
};
}

#include <pluginlib/class_list_macros.h>
PLUGINLIB_EXPORT_CLASS(fub_reachability_based_planner::ReachabilityBasedPlannerNodelet, nodelet::Nodelet);
// nodelet_plugins.xml refers to the parameters as "type" and "base_class_type"
