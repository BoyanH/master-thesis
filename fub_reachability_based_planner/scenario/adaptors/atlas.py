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
from . import _atlas_annotations
from typing import List, Iterator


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
    def __init__(self, lane: commonroad.Lanelet, index: int):
        super().__init__()
        self.identifier = UniqueIdentifier(lane.id)
        self.drive = _Geometry(lane, lane.center_vertices)
        self.outgoing = [
            UniqueIdentifier(successor.id)
            for successor in lane.successors
        ]

        # TODO: proper mapping
        # Use `lanelet_type`, `user_one_way` and `user_bidirectional`
        # These are not defined in our demo scenario,
        # so we're leaving this for future development,
        self.type = 2

        # Needed for annotations
        self.index = index
        self.length = lane.length


class _Boundary(_atlas.Boundary):
    # See autonomos_atlas_lib/lanemarking/LaneMarkingEnum.h
    # We can't import it in Python, but the would probably never change,
    # especially based on the comment not to change them ^^.
    # We are doing this whole conversion primarily for the simulator,
    # which only visualizes plain dashed and solid lines. Hence, the mapping below.
    _DASHED = 5
    _SOLID = 17
    _UNKNOWN = 20
    _NONE = 12
    MARKING_MAPPING = {
        commonroad.LineMarking.DASHED: _DASHED,
        commonroad.LineMarking.SOLID: _SOLID,
        commonroad.LineMarking.BROAD_DASHED: _DASHED,
        commonroad.LineMarking.BROAD_SOLID: _SOLID,
        commonroad.LineMarking.UNKNOWN: _UNKNOWN,
        commonroad.LineMarking.NO_MARKING: _NONE,
    }


class LeftBoundary(_Boundary):
    def __init__(self, lane: commonroad.Lanelet):
        super().__init__()
        self.geometry = _Geometry(lane, lane.left_vertices)
        self.marking.type = self.MARKING_MAPPING.get(lane.left_marking)


class RightBoundary(_Boundary):
    def __init__(self, lane: commonroad.Lanelet):
        super().__init__()
        self.geometry = _Geometry(lane, lane.right_vertices)
        self.marking.type = self.MARKING_MAPPING.get(lane.right_marking)


class FullAtlasData(_atlas.FullAtlasData):
    def __init__(
            self,
            scenario: commonroad.Scenario,
    ):
        super().__init__()
        atlas_map = Map(scenario)
        self.map.map = atlas_map
        self.annotations.annotation_format = 1
        self.annotations.annotation_data = _atlas_annotations.for_scenario_and_map(scenario, atlas_map)


class Map(_atlas.Map):
    def __init__(self, scenario: commonroad.Scenario):
        super().__init__()

        # Create road_sections and a mapping from lane id to section
        # The latter is needed for the creation of annotations.
        self._lane2section = {}
        for section_lanes in self._yield_road_section_lanes(scenario.lanelet_network):
            section = RoadSection(section_lanes)
            self.road_sections.append(section)

            for lane in section_lanes:
                self._lane2section[lane.id] = section

    def get_section_for_lane(self, lane_id: int) -> 'RoadSection':
        return self._lane2section[lane_id]

    @classmethod
    def _yield_road_section_lanes(
            cls,
            network: commonroad.LaneletNetwork
    ) -> Iterator[List[commonroad.Lanelet]]:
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

        self.id = lanes[0].id
        self.identifier = UniqueIdentifier(self.id)
        self.boundaries.append(RightBoundary(lanes[0]))

        self._lane_by_id = {}
        for i, lane in enumerate(lanes):
            atlas_lane = Lane(lane, i)
            self.lanes.append(atlas_lane)
            self._lane_by_id[lane.id] = atlas_lane

            self.boundaries.append(LeftBoundary(lane))

    def __getitem__(self, lane_id: int) -> 'Lane':
        """
        Retrieves the Atlas lane corresponding
        to a given CommonRoad lanelet id
        """
        return self._lane_by_id[lane_id]
