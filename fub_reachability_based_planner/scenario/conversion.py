from dataclasses import dataclass
from typing import List

# TODO: make relative
if __name__ == '__main__':
    from adaptors import atlas, commonroad, fub
else:
    from .adaptors import atlas, commonroad, fub


def load_simulation_scenario(scenario_path: str) -> 'Scenario':
    scenario, planning_problem_set = commonroad.CommonRoadFileReader(scenario_path).open()
    return Scenario(
        atlas_map=atlas.FullAtlasData(scenario),
        planning_problem_set=PlanningProblemSet(planning_problem_set)
    )


@dataclass
class Scenario:
    atlas_map: atlas.FullAtlasData
    planning_problem_set: 'PlanningProblemSet'


@dataclass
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
        self._fub_initial_pose = fub.InitialPose(problem.initial_state)
        self._fub_goals = [
            fub.Goal(goal_state)
            for goal_state in problem.goal.state_list
        ]

    @property
    def fub_initial_pose(self) -> fub.InitialPose:
        return self._fub_initial_pose

    @property
    def fub_goals(self) -> List[fub.Goal]:
        return self._fub_goals


if __name__ == '__main__':
    scenario_path = '/home/hristov/uni/commonroad/commonroad-scenarios/scenarios/recorded/NGSIM/Lankershim/USA_Lanker-1_1_T-1.xml'
    scenario = load_simulation_scenario(scenario_path)

    first_problem_id = scenario.planning_problem_set.problems[0]
    problem = scenario.planning_problem_set[first_problem_id]

    # print(problem.fub_initial_pose)
    print(problem.fub_goals)

