import rospy
from fub_reachability_based_planner.srv import LateralPlanRequest, LateralPlanResponse


class LateralPlanner:
    def __init__(self):
        self.w_d = 1
        self.w_theta = 1
        self.w_kappa = 1
        self.w_d_kappa = 1

    def plan(self, req: 'LateralPlanRequest') -> 'LateralPlanResponse':
        rospy.logerr('Lateral planning is not implemented yet!')
        return LateralPlanResponse(
            success=False,
        )
