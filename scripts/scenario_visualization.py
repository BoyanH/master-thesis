#!/usr/bin/env python

import rospy
from autonomos_atlas_msgs.msg import FullAtlasData
from fub_simulator_cpp.srv import InitialPose
from geometry_msgs.msg import PoseStamped
from fub_reachability_based_planner.scenario import load_simulation_scenario


class ScenarioVisualizer(rospy.SubscribeListener):
    def __init__(self):
        # TODO: configurable
        scenario_path = '/home/hristov/uni/commonroad/commonroad-scenarios/scenarios/recorded/NGSIM/Lankershim/USA_Lanker-1_1_T-1.xml'
        self.scenario = load_simulation_scenario(scenario_path)
        # TODO: would also be nice to be configurable...
        first_problem_id = self.scenario.planning_problem_set.problems[0]
        self.planning_problem = self.scenario.planning_problem_set[first_problem_id]

        rospy.wait_for_service('simulator/initial_pose')
        self.initial_pose_srv = rospy.ServiceProxy('simulator/initial_pose', InitialPose)

        # latch=True ensures all subscribers get the latest map data
        # See http://wiki.ros.org/rospy/Overview/Publishers%20and%20Subscribers
        self.map_publisher = rospy.Publisher('map/atlas_full', FullAtlasData, queue_size=1, latch=True)
        self.goal_publisher = rospy.Publisher(
            '/move_base_simple/goal',
            PoseStamped,
            queue_size=1,
            subscriber_listener=self
        )

    def peer_subscribe(self, topic_name, topic_publish, peer_publish):
        self.map_publisher.publish(self.scenario.atlas_map)
        self.initial_pose_srv(self.planning_problem.fub_initial_pose)

        for goal in self.planning_problem.fub_goals:
            self.goal_publisher.publish(goal)


if __name__ == '__main__':
    try:
        rospy.init_node('scenario_visualization')
        ScenarioVisualizer()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
