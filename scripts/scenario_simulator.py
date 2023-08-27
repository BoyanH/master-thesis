#!/usr/bin/env python

"""
Contains the scenario_simulator node.
See `ScenarioSimulator` class
"""

import sys
import rospy
import roslaunch
from typing import Callable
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

    Notes
    -----
    The implementation is not exactly straightforward, as one can't simply
    start/stop the simulation time and expect everything to work correctly.
    Indeed, many nodes use the pattern of solely updating their internal state
    on receiving messages and service calls and propagating that state only
    on a timer callback. This makes drawing the initial state impossible
    without a running clock. With a running clock, the vehicle would otherwise start
    planning towards the goal right away, which is why we set a fake initial goal
    and odometry. Once everything is up and running, we are then able to "simply"
    freeze the simulation time.
    Furthermore, we assume we are the only ones operating
    (starting, stopping and stepping) the simulation clock.
    """

    def __init__(self, launch_file: str):
        ################################
        # Initial config
        self.scenario = None
        self.planning_problem = None
        self.scenario_started = False
        self.auto_start = False
        self.initialized = False
        self.simulation_step = 0
        self.simulation_timer = None
        self.clock_running = True
        # TODO: The launch_file shall also be dynamically configurable.
        #       Create one file with most of the common stuff to be (re)launched,
        #       one with the common stuff only launched initially and
        #       3 files for old, new or no planner.
        self.launch_file = launch_file

        ################################
        # Configuration server
        # use dynamic reconfigure
        # note: this shall be placed after the initialization above
        Server(ScenarioConfig, self.reconfigure)

        # TODO: refactor
        uuid = roslaunch.rlutil.get_or_generate_uuid(None, False)
        roslaunch.configure_logging(uuid)
        self.launch = roslaunch.parent.ROSLaunchParent(uuid, [self.launch_file])
        self.launch.start()

        ################################
        # Used services
        # TODO: does this service need to be retrieved on each node restart?
        self.initial_pose_srv = self.retrieve_service('simulator/initial_pose', InitialPose)
        self.clock_start_stop_srv = self.retrieve_service('/clock/start_stop', Empty)
        self.clock_step_srv = self.retrieve_service('/clock/step', Empty)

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
        rospy.Service('/scenario/reset', Empty, self.on_reset)
        rospy.Service('/scenario/start_stop', Empty, self.on_start_stop)
        rospy.Service('/scenario/step', Empty, self.on_step)

    def reconfigure(self, config, level):
        """
        Callback for dynamic reconfigure.
        """
        # TODO: refactor, this is just POC
        if hasattr(self, 'launch') and self.initialized:
            self.launch.shutdown()

            uuid = roslaunch.rlutil.get_or_generate_uuid(None, False)
            roslaunch.configure_logging(uuid)
            self.launch = roslaunch.parent.ROSLaunchParent(uuid, [self.launch_file])
            self.launch.start()
            self.initialized = False

        self.auto_start = config['auto_start']

        try:
            planning_problem_id, scenario_file = config['planning_problem'].split(',')
            rospy.logwarn(f'pp_id: {planning_problem_id}')
            rospy.logwarn(f'scenario: {scenario_file}')
        except Exception as e:
            raise RuntimeError(
                f'Invalid configuration for `planning_problem` provided. '
                f'Configuration - "{config.get("planning_problem")}"'
            ) from e

        # TODO: If scenario changed, we are gonna have to restart everything
        #       to load the new map. See
        #       http://wiki.ros.org/roslaunch/API%20Usage
        #       Simply publishing a new atlas map doesn't seem to do anything.
        #       I should ask Stephan whether there is a cleaner way,
        #       but should be able to hack this with launch files as well.
        try:
            self.scenario = load_simulation_scenario(scenario_file)
        except Exception as e:
            raise RuntimeError(
                f"Couldn't load scenario from path '{scenario_file}'."
            ) from e

        try:
            self.planning_problem = self.scenario.planning_problem_set[planning_problem_id]
        except Exception as e:
            raise RuntimeError(
                f"No planning problem with id='{planning_problem_id}' "
                f"is configured in scenario file '{scenario_file}'."
            ) from e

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
        #       I haven't found a better way to wait for
        #       other nodes to be initialized.
        if self.initialized:
            # Already initialized, nothing to be done.
            return

        try:
            self.reset_scenario()
        finally:
            # Don't try to initialize more than once,
            # we never will succeed if we didn't the first time.
            # However, this would flood the logs with warnings,
            # as this is called on every subscription.
            self.initialized = True

    def on_start_stop(
            self,
            req: 'EmptyRequest',
    ) -> 'EmptyResponse':
        """
        Callback for ros service /scenario/start.
        Starts the scenario if it yet hasn't been,
        otherwise pauses/resumes simulation.
        """
        self.assert_scenario_initialized()

        if self.scenario_started:
            self.toggle_clock_running()
        else:
            self.start_scenario()

        return EmptyResponse()

    def on_reset(self, req: 'EmptyRequest') -> 'EmptyResponse':
        self.reset_scenario()
        return EmptyResponse()

    def on_step(self, req: 'EmptyRequest') -> 'EmptyResponse':
        self.assert_scenario_initialized()

        if not self.scenario_started:
            self.start_scenario()

        # We want to always allow stepping,
        # but then the clock shall not be running.
        self.enforce_clock_not_running()

        current_time = rospy.get_rostime()
        target_time_to_skip_to = current_time + rospy.Duration(secs=self.scenario.dt)

        while current_time < target_time_to_skip_to:
            self.clock_step_srv()
            current_time = rospy.get_rostime()

        return EmptyResponse()

    def start_scenario(self):
        """
        Starts the scenario,
        i.e. sets the initial and goal odometry of the ego vehicle,
        starts incrementing the simulation step
        and publishing time-sensitive scenario data
        (e.g. obstacles, traffic light states).
        """
        for goal in self.planning_problem.fub_goals:
            self.goal_publisher.publish(goal)

        self.initial_pose_srv(self.planning_problem.fub_initial_pose)
        self.scenario_started = True

    def reset_scenario(self):
        """
        Resets & initializes the scenario, ready for starting it.
        """
        self.assert_scenario_has_been_loaded()

        self.simulation_step = 0

        # Reset goals and trajectory to ensure the car will stay still
        self.goal_publisher.publish(self.planning_problem.fub_initial_pose_as_goal)
        self.path_publisher.publish(Trajectory())
        # TODO: Map shall be published only **before** the simulation is reset
        #       Otherwise there is a slim chance the old map is used in some components.
        self.map_publisher.publish(self.scenario.atlas_map)
        self.initial_pose_srv(self.planning_problem.fub_stationary_initial_pose)

        # Recreate simulation timer, as the discrete time step could have changed
        if self.simulation_timer:
            self.simulation_timer.shutdown()
        self.simulation_timer = rospy.Timer(rospy.Duration.from_sec(self.scenario.dt), self.on_simulation_timer_tick)
        # Timer without a running clock is useless
        self.enforce_clock_running()

        # Start scenario if needed, mark status.
        self.scenario_started = False
        if self.auto_start:
            self.start_scenario()

    def on_simulation_timer_tick(self, event: 'rospy.timer.TimerEvent'):
        """
        Callback for simulation timer.
        Updates the simulation for the next discrete time step if running,
        otherwise just republishes simulation entities for current step.
        """
        if self.scenario_started:
            self.simulation_step += 1

        self.update_scenario_for_step(self.simulation_step)

    def update_scenario_for_step(self, step: int):
        """
        Compute and publish states of simulated entities,
        such as obstacles and traffic lights,
        for the current simulation step.
        """
        obstacles_at_step = self.scenario.obstacles_at(step)
        if obstacles_at_step.obstacles:
            self.obstacle_publisher.publish(obstacles_at_step)

        traffic_lights_states_at_step = self.scenario.traffic_light_states_at(step)
        if traffic_lights_states_at_step:
            self.traffic_light_state_publisher.publish(traffic_lights_states_at_step)

    def enforce_clock_running(self):
        """
        Makes sure the simulation clock is running.
        """
        if not self.clock_running:
            self.toggle_clock_running()

    def enforce_clock_not_running(self):
        """
        Makes sure the simulation clock is not running.
        """
        if self.clock_running:
            self.toggle_clock_running()

    def toggle_clock_running(self):
        """
        Starts/stops the simulation clock.
        """
        self.clock_running = not self.clock_running
        self.clock_start_stop_srv()

    def assert_scenario_initialized(self):
        if not self.initialized:
            raise RuntimeError(
                "Can't start/stop/step scenario, "
                "as it hasn't been initialized yet. "
                "Initialization usually happens automatically,"
                "check whether the peer_subscribe method is being called."
            )

    def assert_scenario_has_been_loaded(self):
        if not (self.scenario and self.planning_problem):
            raise RuntimeError(
                "Scenario hasn't been loaded. "
                "Check whether dynamic_reconfigure is properly set up."
            )

    @classmethod
    def retrieve_service(cls, name: str, service_class) -> 'rospy.ServiceProxy':
        """
        Waits for and retrieves the requested service
        with given name and service class.
        """
        rospy.wait_for_service(name)
        return rospy.ServiceProxy(name, service_class)


if __name__ == '__main__':
    try:
        rospy.init_node('scenario_simulator')
        ScenarioSimulator(sys.argv[1])
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
