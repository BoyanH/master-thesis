#include <nodelet/nodelet.h>
#include <ros/ros.h>

#include <autonomos_atlas_ros/AtlasReceiver.h>
#include <autonomos_obstacle_msgs/PredictedObstacles.h>
#include <dynamic_reconfigure/server.h>
#include <fub_obstacle_tools/TfTransformation.h>
#include <fub_reachability_based_planner/ReachabilityBasedPlanner.h>
#include <fub_reachability_based_planner/ReachabilityBasedPlannerFwd.h>
#include <fub_reachability_based_planner/ReachabilityBasedPlannerNodeConfig.h>
#include "reachability/ROSReachabilityVisualiser.h"
#include "geometry_msgs/Accel.h"
#include "fub_applanix_msgs/NavigationSolution.h"
#include "fub_simulator_cpp/AccelStamped.h"

namespace fub_reachability_based_planner {

class ReachabilityBasedPlannerNodelet : public nodelet::Nodelet {
   public:
    void onInit() override {
        ros::NodeHandle nh = getNodeHandle();
        // private handle used so that config is specific to this nodelet's namespace
        ros::NodeHandle pnh = getPrivateNodeHandle();
        ros::NodeHandle nh_planner = ros::NodeHandle(getPrivateNodeHandle().getNamespace() + "/planner");

        /// Initialize pImpls
        reachability_visualizer_ = std::make_shared<reachability::ROSReachabilityVisualiser>(nh, pnh);
        planner_ptr_ = std::make_shared<ReachabilityBasedPlanner>(reachability_visualizer_);
        planner_ptr_->initialize(nh_planner, pnh);

        /// Publisher
        pub_trajectory_ = getNodeHandle().advertise<fub_trajectory_msgs::Trajectory>("planned_path", 1);

        /// Subscribers
        subscriber_route_planned =
            nh.subscribe("/planning/lane_route", 10, &ReachabilityBasedPlannerNodelet::onRoutePlanned, this);
        subscriber_obstacles_predicted_ =
            nh.subscribe("/predicted_obstacles", 1, &ReachabilityBasedPlannerNodelet::onObstaclesPredicted, this);
        subscriber_odometry_ = nh.subscribe("/odom", 1, &ReachabilityBasedPlannerNodelet::onOdometryMessage, this);
        subscriber_accel_sim_ = nh.subscribe("/accel", 1, &ReachabilityBasedPlannerNodelet::onSimulatorAccelMessage, this);
        subscriber_accel_applanix_ = nh.subscribe("/sensors/applanix/nav", 1, &ReachabilityBasedPlannerNodelet::onApplanixMessage, this);
        /// Subscribing to Atlas is a bit different
        atlas_receiver_.setup(getNodeHandle(), std::bind(&ReachabilityBasedPlannerNodelet::onNewMap, this,
                                                         std::placeholders::_1, std::placeholders::_2));

        /// init dynamic config (this will start the timer)
        config_server_ = boost::make_shared<
            dynamic_reconfigure::Server<fub_reachability_based_planner::ReachabilityBasedPlannerNodeConfig> >(pnh);
        dynamic_reconfigure::Server<fub_reachability_based_planner::ReachabilityBasedPlannerNodeConfig>::CallbackType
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
        params.accel = last_accel_;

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
    void onNewConfig(fub_reachability_based_planner::ReachabilityBasedPlannerNodeConfig & config, uint32_t level) {
        std::unique_lock<std::mutex> lock(mutex_);

        // create / update timer
        auto timerPeriod = ros::Duration(1.0 / config.execution_frequency);
        if (not timer_.isValid()) {
            timer_ = getMTNodeHandle().createTimer(timerPeriod, &ReachabilityBasedPlannerNodelet::onTimerTick, this);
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

    /** Callback for start acceleration (usually current ego vehicle acceleration).
     **
     ** @param msg
     */
    //simulation
    void onSimulatorAccelMessage(fub_simulator_cpp::AccelStampedConstPtr const & msg) {
        last_accel_ = msg->accel.linear.x;;
    }
    //reading from applanix
    void onApplanixMessage(fub_applanix_msgs::NavigationSolutionConstPtr const & msg) { last_accel_ = (1.00-0.03)*last_accel_+0.03*msg->long_accel; }

    /**
     * Callback for predicted obstacle messages
     */
    void onObstaclesPredicted(autonomos_obstacle_msgs::PredictedObstaclesPtr const & msg) {
        std::unique_lock<std::mutex> lock(mutex_);
        predicted_obstacles_msg_ = msg;
    }

    void onRoutePlanned(autonomos_navigation_msgs::RouteConstPtr const & msg) {
        std::unique_lock<std::mutex> lock(mutex_);
        planned_route_ = msg;
    }

    /**
     * Callback for Atlas map
     */
    void onNewMap(std::shared_ptr<autonomos::atlas::Atlas> map,
                  std::shared_ptr<autonomos::atlas::annotation::Annotations> annotations) {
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
    ros::Subscriber subscriber_accel_sim_;
    ros::Subscriber subscriber_accel_applanix_;
    autonomos::atlas::rosloader::AtlasReceiver atlas_receiver_;

    /// publisher
    ros::Publisher pub_trajectory_;

    /// pointer to dynamic reconfigure service
    boost::shared_ptr<dynamic_reconfigure::Server<fub_reachability_based_planner::ReachabilityBasedPlannerNodeConfig> >
        config_server_;

    /// dyn params
    autonomos_obstacle_msgs::PredictedObstaclesPtr predicted_obstacles_msg_;
    autonomos_navigation_msgs::RouteConstPtr planned_route_;
    nav_msgs::OdometryConstPtr odometry_;
    double last_accel_ = 0;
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
