import rospy
from dynamic_reconfigure.server import Server
from fub_reachability_based_planner.cfg import LQOptimizationConfig
from fub_reachability_based_planner.srv import LongitudinalPlan
from fub_reachability_based_planner.srv import LongitudinalPlanRequest, LongitudinalPlanResponse
from fub_reachability_based_planner.srv import LateralPlan
from fub_reachability_based_planner.srv import LateralPlanRequest, LateralPlanResponse
from fub_reachability_based_planner.planning.longitudinal import LongitudinalPlanner
from fub_reachability_based_planner.planning.lateral import LateralPlanner


class PathPlanner:
    """
    A simple ROS node that allows the planners in fub_reachability_based_planner/planning
    to be configured and delegates planning services to them.
    """

    def __init__(self):
        # initialize planners
        self.longitudinal_planner = LongitudinalPlanner()
        self.lateral_planner = LateralPlanner()

        # advertise services
        rospy.Service('/path_plan/longitudinal', LongitudinalPlan, self.plan_longitudinally)
        rospy.Service('/path_plan/lateral', LateralPlan, self.plan_laterally)

        # register for dynamic_reconfigure
        Server(LQOptimizationConfig, self.on_new_config)

    def on_new_config(self, config, level):
        # Configure longitudinal planner
        self.longitudinal_planner.w_v = config['lon_w_v']
        self.longitudinal_planner.w_a = config['lon_w_a']
        self.longitudinal_planner.w_j = config['lon_w_j']
        self.longitudinal_planner.w_u = config['lon_w_u']

        # Configure lateral planner
        self.lateral_planner.w_d = config['lat_w_d']
        self.lateral_planner.w_theta = config['lat_w_theta']
        self.lateral_planner.w_kappa = config['lat_w_kappa']
        self.lateral_planner.w_d_kappa = config['lat_w_d_kappa']

        return config

    def plan_longitudinally(self, req: LongitudinalPlanRequest) -> LongitudinalPlanResponse:
        return self.longitudinal_planner.plan(req)

    def plan_laterally(self, req: LateralPlanRequest) -> LateralPlanResponse:
        return self.lateral_planner.plan(req)


if __name__ == '__main__':
    try:
        rospy.init_node('path_planner')
        PathPlanner()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
