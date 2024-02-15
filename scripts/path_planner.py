import rospy
import cvxpy as cp
from fub_reachability_based_planner.srv import LongitudinalPlan, LongitudinalPlanResponse


class PathPlanner:
    def __init__(self):
        rospy.logwarn('Launched path_planner node')
        rospy.logwarn(f'cvxpy.__version__: {cp.__version__}')
        rospy.logwarn(f'{LongitudinalPlan()}\t{LongitudinalPlanResponse()}')
        rospy.Service('/path_plan/longitudinal', LongitudinalPlan, self.plan_longitudinally)

    def plan_longitudinally(self, req):
        rospy.loginfo('Planning...')
        return LongitudinalPlanResponse()


if __name__ == '__main__':
    try:
        rospy.init_node('path_planner')
        PathPlanner()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
