#!/usr/bin/env python

import rospy
from dynamic_reconfigure.server import Server
from fub_reachability_based_planner.cfg import ScenarioConfig
from autonomos_atlas_msgs.msg import FullAtlasData
from autonomos_obstacle_msgs.msg import Obstacles, Obstacle
from autonomos_traffic_light_msgs.msg import TrafficLightStates
from fub_simulator_cpp.srv import InitialPose
from fub_trajectory_msgs.msg import Trajectory
from std_srvs.srv import Empty, EmptyRequest, EmptyResponse
from geometry_msgs.msg import PoseStamped
from fub_reachability_based_planner.scenario import load_simulation_scenario


class ScenarioVisualizer(rospy.SubscribeListener):

    # TODO: not the best implementation, consider refactoring.
    #       Don't like how the simulation step is called needed or not
    #       and how it advances time based on a flag.
    #       reset_scenario and on_scenario_reset methods are also confusing.
    #       The whole class was implemented a bit quick&dirty to test everything,
    #       it's time for this to change.

    def __init__(self):
        self.scenario = None
        self.planning_problem = None
        self.scenario_started = False
        self.auto_start = False
        self.initialized = False
        self.simulation_step = 0
        self.simulation_timer = None

        # use dynamic reconfigure
        # note: this shall be placed after the initialization above
        Server(ScenarioConfig, self.reconfigure)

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
        self.obstacle_publisher = rospy.Publisher('/obstacles', Obstacles, queue_size=10)
        self.traffic_light_state_publisher = rospy.Publisher('/trafficlight_states', TrafficLightStates, queue_size=10)

        # Needed for scenario resetting, see reset_scenario()
        self.path_publisher = rospy.Publisher('/planning/planned_path', Trajectory, queue_size=1)

        rospy.Service('/reset_scenario', Empty, self.reset_scenario)
        rospy.Service('/start_scenario', Empty, self.start_scenario)

    def reconfigure(self, config, level):
        scenario_file = config['scenario_file']
        planning_problem_id = config['problem_id']
        self.auto_start = config['auto_start']

        self.scenario = load_simulation_scenario(scenario_file)
        self.planning_problem = self.scenario.planning_problem_set[planning_problem_id]

        if self.initialized:
            self.on_scenario_reset()

        return config

    def peer_subscribe(self, topic_name, topic_publish, peer_publish):
        if not self.initialized:
            self.initialized = True
            self.on_scenario_reset()

            if self.auto_start:
                self.start_scenario(EmptyRequest())

    def reset_scenario(self, req):
        """
        Callback for ros service /reset_scenario
        """
        self.simulation_step = 0
        self.scenario_started = False
        if self.simulation_timer:
            self.simulation_timer.shutdown()

        # Reset goals and trajectory to ensure the car will stay still
        self.goal_publisher.publish(self.planning_problem.fub_initial_pose_as_goal)
        self.path_publisher.publish(Trajectory())

        self.on_scenario_reset()

        return EmptyResponse()

    def start_scenario(self, req):
        """
        Callback for ros service /start_scenario
        """
        if self.scenario_started:
            self.reset_scenario(req)

        for goal in self.planning_problem.fub_goals:
            self.goal_publisher.publish(goal)

        self.initial_pose_srv(self.planning_problem.fub_initial_pose)
        self.scenario_started = True

        return EmptyResponse()

    def on_scenario_reset(self):
        # Load map and a stationary initial pose, i.e. one without twist.
        # We can then explore the scenario prior to starting it.
        self.map_publisher.publish(self.scenario.atlas_map)
        self.initial_pose_srv(self.planning_problem.fub_stationary_initial_pose)
        self.simulation_timer = rospy.Timer(rospy.Duration.from_sec(self.scenario.dt), self.on_simulation_step)

    def on_simulation_step(self, event):
        """
        Compute and publish states of simulated entities, such as obstacles and traffic lights, for
        the current simulation step. Advance the simulation step if the scenario is started.
        """
        # TODO: would be pretty cool to use simulation time, so we're potentially able to start, stop and slow-mo
        # Maybe useful info: https://stackoverflow.com/questions/69084148/the-effect-of-use-sim-time-in-ros

        obstacles_at_step = self.scenario.obstacles_at(self.simulation_step)
        if obstacles_at_step.obstacles:
            self.obstacle_publisher.publish(obstacles_at_step)

        traffic_lights_states_at_step = self.scenario.traffic_light_states_at(self.simulation_step)
        if traffic_lights_states_at_step:
            self.traffic_light_state_publisher.publish(traffic_lights_states_at_step)

        if self.scenario_started:
            self.simulation_step += 1


if __name__ == '__main__':
    try:
        rospy.init_node('scenario_visualization')
        ScenarioVisualizer()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
