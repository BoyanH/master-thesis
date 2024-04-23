import rospy
from functools import lru_cache
from dynamic_reconfigure.server import Server
from fub_reachability_based_planner.cfg import LQOptimizationConfig
from fub_reachability_based_planner.srv import LongitudinalPlan
from fub_reachability_based_planner.srv import LongitudinalPlanRequest, LongitudinalPlanResponse
from fub_reachability_based_planner.srv import LateralPlan
from fub_reachability_based_planner.srv import LateralPlanRequest, LateralPlanResponse
from fub_reachability_based_planner.planning.longitudinal import LongitudinalPlanner, LongitudinalPlannerCosts
from fub_reachability_based_planner.planning.lateral import LateralPlanner, LateralPlannerCosts


class PathPlanner:
    """
    A simple ROS node that allows the planners in fub_reachability_based_planner/planning
    to be configured and delegates planning services to them.
    """

    def __init__(self):
        # initialize planners
        self.longitudinal_costs = LongitudinalPlannerCosts()
        self.lateral_costs = LateralPlannerCosts()
        self.lateral_slack_duration = 0

        # advertise services
        rospy.Service('/path_plan/longitudinal', LongitudinalPlan, self.plan_longitudinally)
        rospy.Service('/path_plan/lateral', LateralPlan, self.plan_laterally)

        # register for dynamic_reconfigure
        Server(LQOptimizationConfig, self.on_new_config)

    def on_new_config(self, config, level):
        """
        Stores the configured parameters, which will be used
        the next time the path_plan service is used.
        """

        # Configure longitudinal planner
        self.longitudinal_costs = LongitudinalPlannerCosts(
            w_v=config['lon_w_v'],
            w_a=config['lon_w_a'],
            w_j=config['lon_w_j'],
            w_u=config['lon_w_u'],
        )

        # Configure lateral planner
        self.lateral_costs = LateralPlannerCosts(
            w_d=config['lat_w_d'],
            w_theta=config['lat_w_theta'],
            w_kappa=config['lat_w_kappa'],
            w_d_kappa=config['lat_w_d_kappa'],
            fw_d=config['lat_fw_d'],
            fw_theta=config['lat_fw_theta'],
            fw_kappa=config['lat_fw_kappa'],
            fw_d_kappa=config['lat_fw_d_kappa'],
            w_u=config['lat_w_u'],
            w_slack=config['lat_w_slack'],
        )
        self.lateral_slack_duration = config['lat_slack_duration']

        return config

    def plan_longitudinally(self, service_request: LongitudinalPlanRequest) -> LongitudinalPlanResponse:
        req = service_request.payload
        planner = self._get_longitudinal_planner(req.dt, req.T)
        planner.costs = self.longitudinal_costs
        response_payload = planner.plan(req)
        if response_payload:
            response_payload.stamp = rospy.Time.now()
        return LongitudinalPlanResponse(
            success=bool(response_payload),
            payload=response_payload,
        )

    def plan_laterally(self, service_request: LateralPlanRequest) -> LateralPlanResponse:
        req = service_request.payload
        planner = self._get_lateral_planner(req.dt, req.T, self.lateral_slack_duration)
        planner.costs = self.lateral_costs
        response_payload = planner.plan(req)
        if response_payload:
            response_payload.stamp = rospy.Time.now()
        return LateralPlanResponse(
            success=bool(response_payload),
            payload=response_payload,
        )

    @lru_cache(maxsize=1)
    def _get_longitudinal_planner(self, dt: float, T: int) -> LongitudinalPlanner:
        """
        Caches planners based on dt and T, so optimization problem is not always recompiled.

        Returns
        -------
        LongitudinalPlanner
            the longitudinal planner for the given discrete time step and planning horizon.
        """
        return LongitudinalPlanner(dt, T, self.longitudinal_costs)

    @lru_cache(maxsize=1)
    def _get_lateral_planner(self, dt: float, T: int, Ts: int) -> LateralPlanner:
        """
        Caches planners based on dt, T and Ts, so optimization problem is not always recompiled.

        Returns
        -------
        LateralPlanner
            the lateral planner for the given discrete time step and planning horizon.
        """
        return LateralPlanner(dt, T, Ts, self.lateral_costs)


if __name__ == '__main__':
    try:
        rospy.init_node('path_planner')
        PathPlanner()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
