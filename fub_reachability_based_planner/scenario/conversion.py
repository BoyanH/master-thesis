"""
Implements the conversion between CommonRoad scenarios
and the ROS messages expected by the simulator of FU Berlin.

Use function `load_simulation_scenario`.

Also defines the interface of a simulation scenario,
see `Scenario` class.

Notes
-----
Essentially just ties all adaptors together.
For more detailed technical documentation,
see the documentation of the `adaptors` module.
"""

from typing import List
from .adaptors import atlas, commonroad, fub
from .adaptors import autonomos_obstacle, autonomos_traffic_light


def load_simulation_scenario(scenario_path: str) -> 'Scenario':
    """
    Parameters
    ----------
    scenario_path : str
        path to a CommonRoad scenario file
    Returns
    -------
    Scenario
        the converted scenario, ready for simulation
    """
    scenario, planning_problem_set = commonroad.CommonRoadFileReader(
        scenario_path,
    ).open()
    return Scenario(scenario, planning_problem_set)


class Scenario:
    """
    A CommonRoad scenario, read (converted) for simulation.

    Attributes
    ----------
    dt : float
        Discrete time step of simulation scenario, in seconds.
    atlas_map : atlas.FullAtlasData
        The Atlas map ROS message. See autonomos_atlas_msgs.msg.FullAtlasData
    planning_problem_set : PlanningProblemSet
        The planning problem set of a CommonRoad scenario

    Methods
    -------
    obstacles_at
        The obstacles at a given time step, ready for publication,
        i.e. as autonomos_obstacle_msgs.msg.Obstacles
    traffic_light_states_at
        The traffic light states at a given time step,
        ready for publication, i.e. as
        autonomos_traffic_light_msgs.msg.TrafficLightStates
    """
    def __init__(
            self,
            scenario: commonroad.Scenario,
            planning_problem_set: commonroad.PlanningProblemSet,
    ):
        self._scenario = scenario
        self.dt = scenario.dt
        self.atlas_map = atlas.FullAtlasData(scenario)
        self.planning_problem_set = PlanningProblemSet(planning_problem_set)

    def obstacles_at(self, time_step: int) -> 'autonomos_obstacle.Obstacles':
        """
        Parameters
        ----------
        time_step : int
            The discrete time step to retrieve obstacles at. See `dt`.
        Returns
        -------
        autonomos_obstacle.Obstacles
            The obstacles at a given time step, ready for publication,
            i.e. as autonomos_obstacle_msgs.msg.Obstacles
        """
        return autonomos_obstacle.Obstacles(
            self._scenario.obstacles_at_time_step(time_step),
        )

    def traffic_light_states_at(self, time_step: int) -> 'autonomos_traffic_light.TrafficLightStates':
        """
        Parameters
        ----------
        time_step : int
            The discrete time step to retrieve
            traffic light states at. See `dt`.
        time_step

        Returns
        -------

        """
        lights = list(self._scenario.lanelet_network.traffic_lights)
        states = [
            light.state_at_time(time_step)
            for light in lights
        ]
        return autonomos_traffic_light.TrafficLightStates(lights, states)


class PlanningProblemSet:
    """
    The CommonRoad planning problem set, ready for publication,
    i.e. with each problem exposing ROS messages.

    Attributes
    ----------
    problems : List[str]
        Retrieves the IDs of the planning problems in the set.
    """

    def __init__(self, planning_problem_set: commonroad.PlanningProblemSet):
        self._planning_problem_set = planning_problem_set

    @property
    def problems(self) -> List[str]:
        """
        Returns
        -------
        List[str]
            The IDs of the planning problems in the set.
        """
        return self._planning_problem_set.problems

    def __getitem__(self, id_: str):
        """

        Parameters
        ----------
        id_
            ID of planning problem to retrieve

        Returns
        -------
        PlanningProblem
            The planning problem with the corresponding ID.

        Raises
        ------
        KeyError
            If no problem with the given ID exists.
        """
        return PlanningProblem(self._planning_problem_set[id_])


class PlanningProblem:
    def __init__(self, problem: commonroad.PlanningProblem):
        self._fub_initial_pose = fub.InitialPose(
            problem.initial_state,
        )
        self._fub_stationary_initial_pose = fub.StationaryInitialPose(
            problem.initial_state,
        )
        self._fub_initial_pose_as_goal = fub.InitialStateGoal(
            problem.initial_state,
        )
        self._fub_goals = [
            fub.Goal(goal_state)
            for goal_state in problem.goal.state_list
        ]
        self._initial_time_step = problem.initial_state.time

    @property
    def fub_initial_pose(self) -> fub.InitialPose:
        """
        Returns
        -------
        fub.InitialPose
            the initial pose of the ego vehicle in the
            planning problem, including the full odometry,
            i.e. with velocity and acceleration.
        """
        return self._fub_initial_pose

    @property
    def fub_stationary_initial_pose(self) -> fub.StationaryInitialPose:
        """
        Returns
        -------
        fub.StationaryInitialPose
            the **stationary** initial pose of the ego vehicle,
            i.e. without velocity and acceleration set.
        """
        return self._fub_stationary_initial_pose

    @property
    def fub_initial_pose_as_goal(self) -> fub.InitialStateGoal:
        """
        Returns
        -------
        fub.InitialStateGoal
            the initial position of the ego vehicle
            as goal.
            Useful for keeping the ego vehicle stationary
            at the beginning of the simulation,
            as the path planner would not create any trajectory.
        """
        return self._fub_initial_pose_as_goal

    @property
    def fub_goals(self) -> List[fub.Goal]:
        """
        Returns
        -------
        List[fub.Goal]
            The goals in the planning problem,
            in the form of ROS messages
            as expected by the navigation module.
        """
        return self._fub_goals

    @property
    def initial_time_step(self) -> int:
        return self._initial_time_step
