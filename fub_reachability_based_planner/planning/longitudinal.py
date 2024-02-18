import cvxpy as cp
import rospy
from fub_reachability_based_planner.srv import LongitudinalPlanRequest, LongitudinalPlanResponse


class LongitudinalPlanner:
    def __init__(self):
        # Weights for velocity, acceleration and jerk
        self.w_v = 0
        self.w_a = 0
        self.w_j = 0

    def plan(self, req: 'LongitudinalPlanRequest') -> 'LongitudinalPlanResponse':
        rospy.logwarn(f'Planning ...; w_v={self.w_v}')
        return LongitudinalPlanResponse(
            positions=[],
            velocities=[],
        )
