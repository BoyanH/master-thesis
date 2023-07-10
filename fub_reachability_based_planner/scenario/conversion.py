"""
TODO: comment
      Generally ties everything together and defines the Scenario interface.
"""

from typing import List
from .adaptors import atlas, commonroad, fub
from .adaptors import autonomos_obstacle, autonomos_traffic_light


def load_simulation_scenario(scenario_path: str) -> 'Scenario':
    scenario, planning_problem_set = commonroad.CommonRoadFileReader(
        scenario_path,
    ).open()
    return Scenario(scenario, planning_problem_set)


class Scenario:
    def __init__(
            self,
            scenario: commonroad.Scenario,
            planning_problem_set: commonroad.PlanningProblemSet,
    ):
        self._scenario = scenario
        self.dt = scenario.dt
        self.atlas_map = atlas.FullAtlasData(scenario)
        self.planning_problem_set = PlanningProblemSet(planning_problem_set)

    def obstacles_at(self, time_step: int):
        return autonomos_obstacle.Obstacles(
            self._scenario.obstacles_at_time_step(time_step),
        )

    def traffic_light_states_at(self, time_step: int):
        lights = list(self._scenario.lanelet_network.traffic_lights)
        states = [
            light.state_at_time(time_step)
            for light in lights
        ]
        return autonomos_traffic_light.TrafficLightStates(lights, states)


class PlanningProblemSet:
    def __init__(self, planning_problem_set: commonroad.PlanningProblemSet):
        self._planning_problem_set = planning_problem_set

    @property
    def problems(self) -> List[str]:
        return self._planning_problem_set.problems

    def __getitem__(self, item: str):
        return PlanningProblem(self._planning_problem_set[item])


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

    @property
    def fub_initial_pose(self) -> fub.InitialPose:
        return self._fub_initial_pose

    @property
    def fub_stationary_initial_pose(self) -> fub.StationaryInitialPose:
        return self._fub_stationary_initial_pose

    @property
    def fub_initial_pose_as_goal(self) -> fub.InitialStateGoal:
        return self._fub_initial_pose_as_goal

    @property
    def fub_goals(self) -> List[fub.Goal]:
        return self._fub_goals
