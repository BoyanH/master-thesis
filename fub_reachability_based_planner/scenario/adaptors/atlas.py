"""
Adapts our own CommonRoad interface (.commonroad) to the one of Atlas.

Notes
-----
* Adaptee: .commonroad
* Adptor: self
* Target: autonomos_atlas_msgs

More specifically, most classes contained herein have the same interface
as a corresponding Atlas class, but are given a CommonRoad
type in their constructor.
"""

import math
import numpy as np
import autonomos_atlas_msgs.msg as _atlas
import fub_reachability_based_planner.utils as utils
from . import commonroad
from . import _atlas_annotations as annotations
from typing import List, Iterator

# Used solely for logging, no ROS-related logic!
# A good package would use Python's built-in logging package,
# but ROS doesn't.
import rospy


class FullAtlasData(_atlas.FullAtlasData):
    def __init__(
            self,
            scenario: 'commonroad.Scenario',
    ):
        super().__init__()
        atlas_map = Map(scenario)
        self.map.map = atlas_map
        self.annotations.annotation_format = 1
        self.annotations.annotation_data = annotations.for_scenario_and_map(
            scenario,
            atlas_map,
        )


class Map(_atlas.Map):
    def __init__(self, scenario: 'commonroad.Scenario'):
        super().__init__()

        # Create road_sections and a mapping from lane id to section
        # The latter is needed for the creation of annotations.
        self._lane2section = {}
        for section_lanes in self._yield_road_section_lanes(
                scenario.lanelet_network,
        ):
            section = RoadSection(section_lanes)
            self.road_sections.append(section)

            for lane in section_lanes:
                self._lane2section[lane.id] = section

    def get_section_for_lane(self, lane_id: int) -> 'RoadSection':
        return self._lane2section[lane_id]

    @classmethod
    def _yield_road_section_lanes(
            cls,
            network: 'commonroad.LaneletNetwork',
    ) -> Iterator[List['commonroad.Lanelet']]:
        """
        Yields
        ------
        lanelets: List['commonroad.Lanelet']
            lanelets corresponding to lanes of a road section,
            as many per section as the definition of Atlas maps allows
        """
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
    def __init__(self, lanelets: List['commonroad.Lanelet']):
        super().__init__()
        assert lanelets, 'At least one lane is needed for a road section'

        self.id = lanelets[0].id
        self.identifier = UniqueIdentifier(self.id)
        # Boundaries are created, per Atlas definition,
        # from right to left, from the vertices and markings
        # of the corresponding CommonRoad lanelets
        self.boundaries.append(RightBoundary(lanelets[0]))

        # Create lanes and boundaries
        # Also store lane IDs, as they would later be needed for
        # the annotations.
        self._lane_by_id = {}
        for i, lanelet in enumerate(lanelets):
            atlas_lane = Lane(lanelet, i)
            self.lanes.append(atlas_lane)
            self._lane_by_id[lanelet.id] = atlas_lane

            self.boundaries.append(LeftBoundary(lanelet))

    def __getitem__(self, lanelet_id: int) -> 'Lane':
        """
        Returns
        -------
        Lane
            the Atlas lane corresponding
            to a given CommonRoad lanelet id
        """
        return self._lane_by_id[lanelet_id]


class Lane(_atlas.Lane):
    def __init__(self, lanelet: 'commonroad.Lanelet', index: int):
        super().__init__()
        self.identifier = UniqueIdentifier(lanelet.id)
        self.drive = _Geometry(lanelet, lanelet.center_vertices)
        self.outgoing = [
            UniqueIdentifier(successor.id)
            for successor in lanelet.successors
        ]

        # TODO: proper mapping
        #       Use `lanelet_type`, `user_one_way` and `user_bidirectional`
        #       These are not defined in our demo scenario,
        #       so we're leaving this for future development.
        self.type = 2

        # Needed for annotations
        self.index = index
        self.length = lanelet.length


class _Boundary(_atlas.Boundary):
    # See autonomos_atlas_lib/lanemarking/LaneMarkingEnum.h
    # We can't import it in Python, but it would probably never change,
    # especially based on the comment not to change it ^^.
    # We are doing this whole conversion primarily for the simulator,
    # which only visualizes plain dashed and solid lines.
    # Hence, the simplified mapping below.
    _DASHED = 5
    _SOLID = 17
    _UNKNOWN = 20
    _NONE = 12
    # Mapping from CommonRoad to atlas road boundaries
    MARKING_MAPPING = {
        commonroad.LineMarking.DASHED: _DASHED,
        commonroad.LineMarking.SOLID: _SOLID,
        commonroad.LineMarking.BROAD_DASHED: _DASHED,
        commonroad.LineMarking.BROAD_SOLID: _SOLID,
        commonroad.LineMarking.UNKNOWN: _UNKNOWN,
        commonroad.LineMarking.NO_MARKING: _NONE,
    }


class LeftBoundary(_Boundary):
    def __init__(self, lane: 'commonroad.Lanelet'):
        super().__init__()
        self.geometry = _Geometry(lane, lane.left_vertices)
        self.marking.type = self.MARKING_MAPPING.get(lane.left_marking)


class RightBoundary(_Boundary):
    def __init__(self, lane: 'commonroad.Lanelet'):
        super().__init__()
        self.geometry = _Geometry(lane, lane.right_vertices)
        self.marking.type = self.MARKING_MAPPING.get(lane.right_marking)


class _Geometry(_atlas.Geometry):
    def __init__(self, lane: 'commonroad.Lanelet', vertices: np.ndarray):
        super().__init__()
        # TODO: These are Akima splines.
        #       Make sure we handle them correctly.
        self.back_gradient = Gradient(lane.start_line)
        self.front_gradient = Gradient(lane.finish_line)
        self.support_points = [Position(*v) for v in vertices]


class Position(_atlas.Position):
    def __init__(self, east: float, north: float, up: float = 0.0):
        super().__init__(east, north, up)


class Gradient(Position):
    """
    Constructs a geometry gradient from a lane ending
    by rotating it 90deg counter-clockwise and normalizing.
    """
    # TODO: we can hard-code a better matrix for PI/2, does it matter?
    R = utils.get_rotation_matrix_around_z(np.pi / 2)

    def __init__(self, lane_ending: np.ndarray):
        lane_ending_3d = utils.as_3d_vector(lane_ending)
        gradient = self.R.dot(lane_ending_3d)
        normalized_gradient = gradient / np.linalg.norm(gradient)
        super().__init__(*normalized_gradient)


class UniqueIdentifier(_atlas.UniqueIdentifier):
    """
    Encodes a given integer ID as an unsigned byte array in little endian
    in order to create a UniqueIdentifier.
    Truncates if it doesn't fit.
    """
    def __init__(self, _id: int):
        super().__init__()

        id_len = len(self.data)
        needed_len = math.ceil(_id.bit_length() / 8)

        if needed_len > id_len:
            rospy.logwarn(
                f'WARNING: id="{_id}" is too big to encode in {id_len} bytes. '
                f'Truncating!'
            )

        # Encode in at least id_len bytes first,
        # truncate to id_len bytes later
        encoded = _id.to_bytes(
            max(id_len, needed_len),
            byteorder='little',
            signed=False,
        )
        self.data = encoded[:id_len]
