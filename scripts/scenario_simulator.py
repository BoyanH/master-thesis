#!/usr/bin/env python

"""
Contains the scenario_simulator node.
See `ScenarioSimulator` class
"""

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

    This gets even more complicated as we want to be able to switch
    between scenarios (maps) and path planning implementations.
    This requires nodes to be reloaded (see reset_simulation).
    Therefore, this node is also responsible for launching
    _FubSimulation.launch with the correct planner argument.
    This is done by launching a specific file, e.g. __FollowerPlanner.launch,
    as provided by dynamic_reconfigure.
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
        self.clock_running = True

        self.scenario_file = None
        self.launcher = None
        self.planner = None

        ################################
        # Used services
        self.initial_pose_srv = None  # Needs to be retrieved when simulation is started (launch file)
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

        ################################
        # Configuration server
        # use dynamic reconfigure
        # note: This shall be executed after everything else is initialized, i.e. here at the bottom.
        Server(ScenarioConfig, self.reconfigure)

    def reconfigure(self, config, level):
        """
        Callback for dynamic reconfigure.
        """
        self.auto_start = config['auto_start']

        try:
            planning_problem_id, scenario_file = config['planning_problem'].split(',')
        except Exception as e:
            raise RuntimeError(
                f'Invalid configuration for `planning_problem` provided. '
                f'Configuration - "{config.get("planning_problem")}"'
            ) from e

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

        # Determine whether simulation shall be reset,
        # update corresponding state
        should_restart_simulation = self.planner != config['planner'] or self.scenario_file != scenario_file
        self.planner = config['planner']
        self.scenario_file = scenario_file
        if should_restart_simulation:
            self.reset_simulation()

        # Initialize scenario on first run for simulation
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
        Callback for ros service /scenario/start_stop.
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
        """
        Callback for ros service /scenario/reset.
        Restarts the scenario.
        """
        self.reset_scenario()
        return EmptyResponse()

    def on_step(self, req: 'EmptyRequest') -> 'EmptyResponse':
        """
        Callback for ros service /scenario/step.
        Advances the scenario one discrete time step forwards.
        Scenario is always stopped after execution,
        can be further advanced or started (resumed).
        """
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

    def reset_simulation(self):
        """
        Restarts the simulation.

        Notes
        -----
        It's impossible to update the Atlas map consistently
        for all components that use it without restarting them.
        This method relaunches all nodes required for the simulation.
        This also allows switching between path planner implementations.
        """
        self.initialized = False
        # Map shall be published right before starting the nodes
        # to ensure they use the new map if it changed.
        self.map_publisher.publish(self.scenario.atlas_map)
        self.start_launch_file(self.planner)
        self.initial_pose_srv = self.retrieve_service('simulator/initial_pose', InitialPose)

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

        self.simulation_step = self.planning_problem.initial_time_step

        # Reset goals and trajectory to ensure the car will stay still
        self.goal_publisher.publish(self.planning_problem.fub_initial_pose_as_goal)
        self.path_publisher.publish(self.empty_trajectory())
        self.initial_pose_srv(self.planning_problem.fub_stationary_initial_pose)

        # Recreate simulation timer, as the discrete time step could have changed
        if self.simulation_timer:
            self.simulation_timer.shutdown()
        self.simulation_timer = rospy.Timer(rospy.Duration.from_sec(self.scenario.dt), self.on_simulation_timer_tick)
        # Without a running clock, vehicle is not visualized properly.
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

    def start_launch_file(self, launch_file):
        """
        Starts the given launch file.
        If another launch file was previously started
        with this method, it will be shut down prior
        to starting the new file.

        Parameters
        ----------
        file
            launch file to start
        Notes
        -----

        See Also
        --------
        https://wiki.ros.org/roslaunch/API%20Usage
        """
        if self.launcher:
            self.launcher.shutdown()

        # create new launcher as described in the documentation
        uuid = roslaunch.rlutil.get_or_generate_uuid(None, False)
        roslaunch.configure_logging(uuid)
        self.launcher = roslaunch.parent.ROSLaunchParent(uuid, [launch_file])

        self.launcher.start()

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

    @classmethod
    def empty_trajectory(cls):
        trajectory = Trajectory()
        trajectory.header.frame_id = 'map'
        trajectory.child_frame_id = 'base_link'
        return trajectory


if __name__ == '__main__':
    try:
        rospy.init_node('scenario_simulator')
        ScenarioSimulator()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
