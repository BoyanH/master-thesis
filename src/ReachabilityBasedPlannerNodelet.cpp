#include <nodelet/nodelet.h>
#include <ros/ros.h>

#include <dynamic_reconfigure/server.h>
#include <fub_reachability_based_planner/ReachabilityBasedPlanner.h>
#include <fub_reachability_based_planner/ReachabilityBasedPlannerConfig.h>
#include <fub_reachability_based_planner/ReachabilityBasedPlannerFwd.h>
#include <std_msgs/String.h>

namespace fub_reachability_based_planner {

/** ReachabilityBasedPlanner nodelet. Does nothing. You can break
 ** lines like this.
 **
 ** @ingroup @@
 */
class ReachabilityBasedPlannerNodelet : public nodelet::Nodelet {
   public:
    /** Constructor.
     */
    ReachabilityBasedPlannerNodelet() { param1_ = false; }

    /** Destructor.
     */
    virtual ~ReachabilityBasedPlannerNodelet() {}

    /** Nodelet initialization. Called by nodelet manager on initialization,
     ** can be used to e.g. subscribe to topics and define publishers.
     */
    virtual void onInit() override {
        ros::NodeHandle nh = getNodeHandle();
        ros::NodeHandle pnh = getPrivateNodeHandle();
        param1_ = pnh.param<bool>("param1", true);

        dummy_ = std::make_shared<ReachabilityBasedPlanner>();

        //    subscriber_ = nh.subscribe("my_sub_topic", 10, &ReachabilityBasedPlannerNodelet::callback, this);
        publisher_ = nh.advertise<std_msgs::String>("hello_cpp", 1);

        config_server_ = boost::make_shared<dynamic_reconfigure::Server<fub_reachability_based_planner::ReachabilityBasedPlannerConfig> >(pnh);
        dynamic_reconfigure::Server<fub_reachability_based_planner::ReachabilityBasedPlannerConfig>::CallbackType f;
        f = boost::bind(&ReachabilityBasedPlannerNodelet::callbackReconfigure, this, _1, _2);
        config_server_->setCallback(f);

        publishGreetings();
    }

   private:
    /** Callback for messages of some type.
     **
     ** @param msg
     */
    //    void callback(my_msgs::MyMsgConstPtr const & msg);

    /** Callback for dynamic_reconfigure.
     **
     ** @param msg
     */
    void callbackReconfigure(fub_reachability_based_planner::ReachabilityBasedPlannerConfig & config, uint32_t level) {
        ROS_INFO("Reconfigure Request: %d %f %s %s %d", config.int_param, config.double_param, config.str_param.c_str(),
                 config.bool_param ? "True" : "False", config.size);

        dummy_->setConfig(config);
    }

    void publishGreetings() {
        ros::Rate publish_rate(10);

        while (ros::ok()) {
            std_msgs::String greetingMessage;
            greetingMessage.data = "Hello, ROS! I am a C++ nodelet.";
            publisher_.publish(greetingMessage);
            publish_rate.sleep();
        }
    }

    /// subscriber
    ros::Subscriber subscriber_;

    /// publisher
    ros::Publisher publisher_;

    /// pointer to dynamic reconfigure service
    boost::shared_ptr<dynamic_reconfigure::Server<fub_reachability_based_planner::ReachabilityBasedPlannerConfig> > config_server_;

    /// pointer to the functionality class
    ReachabilityBasedPlannerPtr dummy_;

    /// some param
    bool param1_;
};
}

#include <pluginlib/class_list_macros.h>
PLUGINLIB_EXPORT_CLASS(fub_reachability_based_planner::ReachabilityBasedPlannerNodelet, nodelet::Nodelet);
// nodelet_plugins.xml refers to the parameters as "type" and "base_class_type"
