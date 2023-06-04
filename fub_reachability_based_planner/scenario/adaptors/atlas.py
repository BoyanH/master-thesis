"""
Adapts our own CommonRoad interface (.commonroad) to the one of Atlas.
More specifically, each class contained herein has the same interface
as an atlas class, but is given a CommonRoad type in its constructor.

Adaptee: .commonroad
Adptor: .
Target: autonomos_atlas_msgs
"""

import math
import numpy as np
import autonomos_atlas_msgs.msg as _atlas
from . import commonroad
from typing import List


class UniqueIdentifier(_atlas.UniqueIdentifier):
    def __init__(self, _id: int):
        """
        Encodes the given _id as an unsigned byte array in little endian.
        Truncates if it doesn't fit. Returns a UniqueIdentifier
        """
        super().__init__()

        id_len = len(self.data)
        needed_len = math.ceil(_id.bit_length() / 8)

        if needed_len > id_len:
            # TODO: logging
            print(f'WARNING: id="{_id}" is too big to encode in {id_len} bytes. Truncating!')

        encoded = _id.to_bytes(max(id_len, needed_len), byteorder='little', signed=False)
        self.data = encoded[:id_len]


class Position(_atlas.Position):
    def __init__(self, east, north, up=0.0):
        super().__init__(east, north, up)


class Gradient(Position):
    # TODO: rotation matrix needs to be 3d
    R = np.array([[0, -1], [1, 0]])

    def __init__(self, lane_ending: np.ndarray):
        gradient = self.R.dot(lane_ending)
        normalized_gradient = gradient / np.linalg.norm(gradient)
        super().__init__(*normalized_gradient)


class _Geometry(_atlas.Geometry):
    def __init__(self, lane: commonroad.Lanelet, vertices: np.ndarray):
        super().__init__()
        # TODO: These are Akima splines.
        #       Make sure we handle them correctly.
        self.back_gradient = Gradient(lane.start_line)
        self.front_gradient = Gradient(lane.finish_line)
        self.support_points = [Position(*v) for v in vertices]


class Lane(_atlas.Lane):
    def __init__(self, lane: commonroad.Lanelet):
        super().__init__()
        self.identifier = UniqueIdentifier(lane.id)
        self.drive = _Geometry(lane, lane.center_vertices)
        self.outgoing = [
            UniqueIdentifier(successor.id)
            for successor in lane.successors
        ]

        # TODO: proper mapping
        self.type = 2


class LeftBoundary(_atlas.Boundary):
    def __init__(self, lane: commonroad.Lanelet):
        super().__init__()
        self.geometry = _Geometry(lane, lane.left_vertices)


class RightBoundary(_atlas.Boundary):
    def __init__(self, lane: commonroad.Lanelet):
        super().__init__()
        self.geometry = _Geometry(lane, lane.right_vertices)


class FullAtlasData(_atlas.FullAtlasData):
    def __init__(
            self,
            scenario: commonroad.Scenario,
    ):
        super().__init__()
        self.map.map = Map(scenario)
        # TODO: annotations


class Map(_atlas.Map):
    def __init__(self, scenario: commonroad.Scenario):
        super().__init__()

        for section in self._yield_road_sections(scenario.lanelet_network):
            self.road_sections.append(RoadSection(section))

    @classmethod
    def _yield_road_sections(cls, network: commonroad.LaneletNetwork):
        for lane in network.lanelets:
            if lane.is_rightmost_in_section:
                # Create a section
                section_lanes = [lane]
                while (
                        lane.adj_left
                        and lane.adj_left_same_direction
                        and not lane.adj_left.is_rightmost_in_section
                ):
                    lane = lane.adj_left
                    section_lanes.append(lane)

                yield section_lanes


class RoadSection(_atlas.RoadSection):
    def __init__(self, lanes: List[commonroad.Lanelet]):
        super().__init__()
        assert lanes, 'At least one lane is needed for a road section'

        self.identifier = UniqueIdentifier(lanes[0].id)
        self.boundaries.append(RightBoundary(lanes[0]))

        for lane in lanes:
            self.boundaries.append(LeftBoundary(lane))
            self.lanes.append(Lane(lane))
