import numpy as np
import commonroad.scenario.lanelet as _lanelet
import commonroad.scenario.scenario as _scenario
import commonroad.planning.planning_problem as _planning_problem
import commonroad.common.file_reader as _file_reader


class CommonRoadFileReader(_file_reader.CommonRoadFileReader):
    def open(self, *args, **kwargs):
        scenario, planning_problem_set = super().open(*args, **kwargs)
        return Scenario(scenario), PlanningProblemSet(planning_problem_set)

    def open_lanelet_network(self, *args, **kwargs):
        lanelet_network = super().open_lanelet_network()
        return LaneletNetwork(lanelet_network)


class PlanningProblemSet:
    def __init__(self, planning_problem_set: _planning_problem.PlanningProblemSet):
        pass


class Scenario:
    def __init__(self, scenario: _scenario.Scenario):
        self._lanelet_network = LaneletNetwork(scenario.lanelet_network)

    @property
    def lanelet_network(self):
        return self._lanelet_network


class LaneletNetwork:
    def __init__(self, network: _lanelet.LaneletNetwork):
        self._nw = network
        self._lanelets = self._create_lanelets(network)

    @property
    def lanelets(self):
        return self._lanelets.values()

    @classmethod
    def _create_lanelets(cls, network: _lanelet.LaneletNetwork):
        lanelets = {}

        # Create em
        for lanelet in network.lanelets:
            lanelets[lanelet.lanelet_id] = Lanelet(lanelet)

        # Link em up
        for lanelet in network.lanelets:
            cr_lanelet = lanelets[lanelet.lanelet_id]

            if lanelet.adj_left:
                cr_lanelet.adj_left = lanelets[lanelet.adj_left]
            if lanelet.adj_right:
                cr_lanelet.adj_right = lanelets[lanelet.adj_right]

            for successor in lanelet.successor:
                cr_lanelet.successors.append(lanelets[successor])

        return lanelets


class Lanelet:
    def __init__(self, lanelet: _lanelet.Lanelet):
        self._lanelet = lanelet

        self.adj_left = None
        self.adj_right = None
        self.successors = []

    @property
    def id(self):
        return self._lanelet.lanelet_id

    @property
    def adj_left_same_direction(self):
        return self._lanelet.adj_left_same_direction

    @property
    def adj_right_same_direction(self):
        return self._lanelet.adj_right_same_direction

    @property
    def left_vertices(self):
        return self._lanelet.left_vertices

    @property
    def right_vertices(self):
        return self._lanelet.right_vertices

    @property
    def center_vertices(self):
        return self._lanelet.center_vertices

    # TODO: these properties can perhaps be cached

    @property
    def start_line(self):
        return self.right_vertices[0] - self.left_vertices[0]

    @property
    def finish_line(self):
        return self.right_vertices[-1] - self.left_vertices[-1]

    @property
    def is_rightmost_in_section(self, eps=1e-2):
        if not self.adj_right:
            return True

        # TODO: might need a better comparison here
        # TODO: also, a 1:1 comparison might also work...
        # np.mean(np.linalg.norm(crlane.left_boundary - crlane.right_boundary, axis=1))
        shares_boundary_with_right = np.mean(self.adj_right.left_vertices - self.right_vertices) < eps
        return not shares_boundary_with_right
