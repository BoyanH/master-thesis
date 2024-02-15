import rospy
import cvxpy as cp


class PathPlanner:
    def __init__(self):
        rospy.logwarn('Launched path_planner node')
        rospy.logwarn(f'cvxpy.__version__: {cp.__version__}')


if __name__ == '__main__':
    try:
        rospy.init_node('path_planner')
        PathPlanner()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
