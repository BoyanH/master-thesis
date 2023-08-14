#!/usr/bin/env python

"""
Contains the scenario_simulator node.
See `ScenarioSimulator` class
"""

import rospy
from typing import Callable, Optional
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


class ScenarioSimulator(rospy.SubscribeListener):
    """
    A ROS node responsible for the simulation of a CommonRoad
    scenario in the simulator of FU Berlin.
    """

    def __init__(self):
        ################################
        # Initial config
        self.scenario = None
        self.planning_problem = None
        self.scenario_started = False
        self.auto_start = False
        self.initialized = False
        self.simulation_step = 0
        self.simulation_timer = None

        ################################
        # Configuration server
        # use dynamic reconfigure
        # note: this shall be placed after the initialization above
        Server(ScenarioConfig, self.reconfigure)

        ################################
        # Used services
        rospy.wait_for_service('simulator/initial_pose')
        self.initial_pose_srv = rospy.ServiceProxy('simulator/initial_pose', InitialPose)

        ################################
        # Publishers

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

        ################################
        # Provided services
        # start & restart
        rospy.Service('/reset_scenario', Empty, self.reset_scenario)
        rospy.Service('/start_scenario', Empty, self.start_scenario)

    def reconfigure(self, config, level):
        """
        Callback for dynamic reconfigure.
        """
        scenario_file = config['scenario_file']
        planning_problem_id = config['problem_id']
        self.auto_start = config['auto_start']

        try:
            self.scenario = load_simulation_scenario(scenario_file)
        except:
            rospy.logerr(
                f"Couldn't load scenario from path '{scenario_file}'."
            )

        try:
            self.planning_problem = self.scenario.planning_problem_set[planning_problem_id]
        except:
            rospy.logerr(
                f"No planning problem with id='{planning_problem_id}' "
                f"is configured in scenario file '{scenario_file}'."
            )

        if self.initialized:
            self.reset_scenario()

        return config

    def peer_subscribe(
            self,
            topic_name: str,
            topic_publish: Callable,
            peer_publish: Callable,
    ):
        """
        Callback for topic subscription.
        Assumes the main nodes are ready at this point and
        visualizes the scenario.
        Starts simulation if auto_start=True
        """
        # TODO: Never called when not using fub_navigation.
        #       Apparently Rviz does not count as a subscriber.
        if not self.initialized:
            self.initialized = True
            self.reset_scenario()

            if self.auto_start:
                self.start_scenario()

    def start_scenario(
            self,
            req: Optional['EmptyRequest'] = None,
    ) -> 'EmptyResponse':
        """
        Callback for ros service /start_scenario
        Starts the scenario,
        i.e. sets the initial and goal odometry of the ego vehicle,
        starts incrementing the simulation step
        and publishing time-sensitive scenario data
        (e.g. obstacles, traffic light states).
        """
        if not self.planning_problem:
            rospy.logwarn(
                "Can't start simulation without a "
                "scenario and a planning problem."
            )
            return EmptyResponse()

        if self.scenario_started:
            self.reset_scenario()

        for goal in self.planning_problem.fub_goals:
            self.goal_publisher.publish(goal)

        self.initial_pose_srv(self.planning_problem.fub_initial_pose)
        self.scenario_started = True

        return EmptyResponse()

    def reset_scenario(
            self,
            req: Optional['EmptyRequest'] = None,
    ) -> 'EmptyResponse':
        """
        Callback for ros service /reset_scenario
        Resets & initializes the scenario, ready for starting it.
        """
        self.simulation_step = 0
        self.scenario_started = False
        if self.simulation_timer:
            self.simulation_timer.shutdown()

        if not self.planning_problem:
            rospy.logwarn(
                "Can't (re)start simulation scenario without "
                " a scenario and a planning problem."
            )
            return EmptyResponse()

        # Reset goals and trajectory to ensure the car will stay still
        self.goal_publisher.publish(self.planning_problem.fub_initial_pose_as_goal)
        self.path_publisher.publish(Trajectory())

        self.map_publisher.publish(self.scenario.atlas_map)
        self.initial_pose_srv(self.planning_problem.fub_stationary_initial_pose)
        self.simulation_timer = rospy.Timer(rospy.Duration.from_sec(self.scenario.dt), self.on_simulation_timer_tick)

        return EmptyResponse()

    def on_simulation_timer_tick(self, event: 'rospy.timer.TimerEvent'):
        self.update_scenario_for_current_step()

        # TODO: Would be pretty cool to use simulation time, so we're potentially able to start, stop and slow-mo.
        #       Maybe useful info: https://stackoverflow.com/questions/69084148/the-effect-of-use-sim-time-in-ros
        #       And an issue on an Rviz time panel in ROS2 - https://github.com/ros2/rviz/issues/855
        #       Ask Stephan if this was done in any other FUB node.
        if self.scenario_started:
            self.simulation_step += 1

    def update_scenario_for_current_step(self):
        """
        Compute and publish states of simulated entities,
        such as obstacles and traffic lights,
        for the current simulation step.
        """

        obstacles_at_step = self.scenario.obstacles_at(self.simulation_step)
        if obstacles_at_step.obstacles:
            self.obstacle_publisher.publish(obstacles_at_step)

        traffic_lights_states_at_step = self.scenario.traffic_light_states_at(self.simulation_step)
        if traffic_lights_states_at_step:
            self.traffic_light_state_publisher.publish(traffic_lights_states_at_step)


if __name__ == '__main__':
    try:
        rospy.init_node('scenario_simulator')
        ScenarioSimulator()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
