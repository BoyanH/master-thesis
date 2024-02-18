import rospy
from fub_reachability_based_planner.srv import LongitudinalPlan, LongitudinalPlanResponse
from dynamic_reconfigure.server import Server
from fub_reachability_based_planner.cfg import LQOptimizationConfig
from fub_reachability_based_planner.planning.longitudinal import LongitudinalPlanner


class PathPlanner:
    def __init__(self):
        # initialize planners
        self.longitudinal_planner = LongitudinalPlanner()

        # advertise services
        rospy.Service('/path_plan/longitudinal', LongitudinalPlan, self.plan_longitudinally)

        # register for dynamic_reconfigure
        Server(LQOptimizationConfig, self.on_new_config)

    def on_new_config(self, config, level):
        self.longitudinal_planner.w_v = config['lon_w_v']
        self.longitudinal_planner.w_a = config['lon_w_a']
        self.longitudinal_planner.w_j = config['lon_w_j']
        self.longitudinal_planner.w_u = config['lon_w_u']

        return config

    def plan_longitudinally(self, req):
        return self.longitudinal_planner.plan(req)


if __name__ == '__main__':
    try:
        rospy.init_node('path_planner')
        PathPlanner()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
