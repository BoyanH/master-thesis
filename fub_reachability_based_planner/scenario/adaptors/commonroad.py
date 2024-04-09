"""
Adapts the CommonRoad interface to a one we are more comfortable working with,
thereby also making the scenario implementation agnostic
to changes in the interface of CommonRoad.

Notes
-----
* Adaptee: CommonRoad
* Adptor: self
* Target: self

The classes defined herein both define the target
interface and perform the adaptation. Most of the classes are
boilerplate classes, simply ensuring the CommonRoad interface
isn't used directly. The interface of the classes listed below has
been changed. See their documentation for further details.
Classes don't expose the entire corresponding CommonRoad interface,
but only what's needed for our use-case. Extend as needed.

* PlanningProblemSet
    * Provides a more pythonic interface with `problems`, `__getitem__` methods.
* GoalRegion
    * Ensures state_list is a list of GoalState.
      The exact type of state is otherwise undefined in the CommonRoad interface.
* GoalState
    * Assumes the position is a GoalShape, no support for lanelets yet.
    * Unifies interface for various shapes.
* Scenario
    * obstacle_states_at_time_step returns an ObstacleInTime object.
      This new type combines an obstacle description (containing e.g. shape)
      and state at time step (containing e.g. position) into a single representation.
* LaneletNetwork
    * Its lanelets, traffic_lights and traffic_signs are changed
    * **This is perhaps one of the most notable changes to the interface!**
* Lanelet
    * Fixes adj_left and adj_right returning IDs and not instances
    * Adds some useful attributes, such as is_rightmost_in_section
* TrafficSign
    * Adds is_max_speed and max_speed attributes
* TrafficLight
    * Adds controlled_lanelets property
    * Changes position property, computed based on controlled_lanelets

The changes to the interface can be summarized in four main types.

The first includes technical changes resulting in a
more decoupled architecture, but no semantic difference in the interface.
A good example for such a change are the lanelets' attributes adj_left and adj_right,
which in our interface return an instance of the corresponding lanelet
and not its id, allowing for lanelets to be processed
independently of the lanelet network containing them.

The second type of change is of conceptual and or functional type. Perhaps the best
example for such a change are traffic light positions, which in CommonRoad are designed
for better 2-dimensional plots, but result in extremely unrealistic traffic light positions.

The third type of changes are purely syntactical ones, allowing for a more pythonic
and or object-oriented usage. A good example are goal state orientations, which
in CommonRoad can be either floats or ranges of angles. In our interface, only
ranges are used, as these can also represent constant values. This allows for
a polymorphic usage and thus cleaner code, but otherwise no change in functionality.

The fourth type contains additions to the interface, which aim to bridge the
conceptual gap between the simulator of FU Berlin and CommonRoad. A good example is the
lanelet's length attribute required in the simulator. CommonRoad only provides a distance
attribute, which is the cumulative distance from the first to each of the lanelets vertices.
This addition avoids unneeded context switches in the implementation of the adaptation, such as
computing the lane length from its vertices in the process of creating a speed limit annotation.
"""

import numpy as np
import commonroad.common.file_reader as _file_reader
import commonroad.scenario.scenario as _scenario
import commonroad.planning.planning_problem as _planning_problem
import commonroad.scenario.state as _state
import commonroad.scenario.lanelet as _lanelet
import commonroad.scenario.traffic_sign as _traffic_sign
from commonroad.scenario.traffic_sign import TrafficLightDirection as _tld
from commonroad.scenario.traffic_sign import TrafficLightState as _tls
import commonroad.scenario.obstacle as _obstacle
import commonroad.geometry.shape as _shape
from collections import defaultdict
from enum import Enum
from typing import Iterator, List, Union, Dict, get_args, Tuple


class CommonRoadFileReader(_file_reader.CommonRoadFileReader):
    """
    See CommonRoad's CommonRoadFileReader.
    Boilerplate class to ensure CommonRoad's interface is not used directly.
    """
    def open(self, *args, **kwargs):
        scenario, planning_problem_set = super().open(*args, **kwargs)
        return Scenario(scenario), PlanningProblemSet(planning_problem_set)

    def open_lanelet_network(self, *args, **kwargs):
        lanelet_network = super().open_lanelet_network()
        return LaneletNetwork(lanelet_network)


class PlanningProblemSet:
    """
    See CommonRoad's PlanningProblemSet.

    Replaces planning_problem_dict
    with problems property and itemgetter for retrieving
    a problem by ID, e.g. problem_set[1337].
    """
    def __init__(self, planning_problem_set: _planning_problem.PlanningProblemSet):
        self._problems = {
            str(id_): PlanningProblem(problem)
            for (id_, problem) in planning_problem_set.planning_problem_dict.items()
        }

    @property
    def problems(self) -> List[str]:
        return list(self._problems.keys())

    def __getitem__(self, id_: str):
        return self._problems[id_]


class PlanningProblem:
    """
    See CommonRoad's PlanningProblem.
    Boilerplate class to ensure CommonRoad's interface is not used directly.
    """
    def __init__(self, planning_problem: _planning_problem.PlanningProblem):
        self._initial_state = InitialState(planning_problem.initial_state)
        self._goal = GoalRegion(planning_problem.goal)

    @property
    def initial_state(self) -> 'InitialState':
        return self._initial_state

    @property
    def goal(self) -> 'GoalRegion':
        return self._goal


class InitialState:
    """
    See CommonRoad's InitialState.
    Boilerplate class to ensure CommonRoad's interface is not used directly.
    """
    def __init__(self, state: _state.InitialState):
        self._state = state

    @property
    def position(self) -> np.ndarray:
        return self._state.position

    @property
    def orientation(self) -> float:
        return self._state.orientation

    @property
    def velocity(self) -> float:
        return self._state.velocity

    @property
    def acceleration(self) -> float:
        return self._state.acceleration

    @property
    def yaw_rate(self) -> float:
        return self._state.yaw_rate

    @property
    def time(self) -> int:
        return self._state.time_step


class GoalRegion:
    """
    See CommonRoad's InitialState.
    Boilerplate class to ensure CommonRoad's interface is not used directly.
    """
    def __init__(self, goal: _planning_problem.GoalRegion):
        self._state_list = [GoalState(state) for state in goal.state_list]

    @property
    def state_list(self) -> List['GoalState']:
        return self._state_list


class GoalState:
    """
    See CommonRoad's TraceState.
    Unifies the interface of all such states in the context of goal region.
    Does not support goal lanelets yet.

    Attributes
    ----------
    position : GoalShape
        unifies CommonRoad's shapes' interfaces
    orientation : FloatInterval
        unifies interface across AngleExactOrInterval types
    velocity : FloatInterval
        unifies interface across FloatExactOrInterval types

    Notes
    -----
    See the XML specification of a CommonRoad scenario.
    https://gitlab.lrz.de/tum-cps/commonroad-scenarios/-/blob/master/documentation/XML_commonRoad_2020a.pdf
    Even though the interface formally provides us with just a _state.TraceState,
    which could be really anything, the specification clearly states the properties
    this class defines should be available.
    """
    def __init__(self, state: _state.TraceState):
        self._state = state

    @property
    def position(self) -> 'GoalShape':
        """
        The XML-specification states position contains [1..N] shapes
        OR [1..N] lanelets, but we seem to only get one.
        :return:
        """
        return GoalShape(self._state.position)

    @property
    def orientation(self) -> 'FloatInterval':
        return FloatInterval(self._state.orientation.start, self._state.orientation.end)

    @property
    def velocity(self) -> 'FloatInterval':
        return FloatInterval(self._state.velocity.start, self._state.velocity.end)


class GoalShape:
    """
    Unifies CommonRoad's goal shapes.
    """
    GOAL_SHAPE_TYPE = Union[_shape.Rectangle, _shape.Circle, _shape.Polygon]

    def __init__(self, shape: _shape.Shape):
        # TODO: The specification states the position might contain
        #  lanelets as well, but we don't support these yet.
        assert isinstance(shape, get_args(self.GOAL_SHAPE_TYPE)), 'Expected goal position to be a shape'
        self._shape = shape

    @property
    def center(self):
        return self._shape.center


class Scenario:
    """
    See CommonRoad's Scenario.
    New method obstacles_at_time_step combines obstacle description
    and state information, see ObstacleInTime.
    """

    def __init__(self, scenario: _scenario.Scenario):
        self.dt = scenario.dt
        self._lanelet_network = LaneletNetwork(scenario.lanelet_network)
        self._scenario = scenario
        self._obstacles = {
            obstacle.id: obstacle
            for obstacle in self._yield_obstacles(scenario)
        }

    @property
    def lanelet_network(self) -> 'LaneletNetwork':
        return self._lanelet_network

    def obstacles_at_time_step(self, time_step: int) -> Iterator['ObstacleInTime']:
        for obstacle_id, obstacle_state in self._scenario.obstacle_states_at_time_step(time_step).items():
            obstacle = self._obstacles[obstacle_id]
            yield ObstacleInTime(obstacle, obstacle_state)

    @classmethod
    def _yield_obstacles(cls, scenario: _scenario.Scenario) -> Iterator['_ObstacleDescriptor']:
        for obstacle in scenario.static_obstacles:
            yield _ObstacleDescriptor(obstacle, is_static=True)
        for obstacle in scenario.dynamic_obstacles:
            yield _ObstacleDescriptor(obstacle, is_static=False)


class LaneletNetwork:
    """
    See CommonRoad's LaneletNetwork.
    Changes lanelet, traffic lights and traffic signs, see corresponding classes.
    """
    def __init__(self, network: _lanelet.LaneletNetwork):
        self._nw = network
        self._traffic_signs = {
            sign.traffic_sign_id: TrafficSign(sign)
            for sign in network.traffic_signs
        }
        self._lanelets = self._create_lanelets(network, self._traffic_signs)
        self._traffic_lights = list(self._yield_traffic_lights(network, self._lanelets))

    @property
    def lanelets(self) -> Iterator['Lanelet']:
        yield from self._lanelets.values()

    @property
    def traffic_lights(self) -> Iterator['TrafficLight']:
        yield from self._traffic_lights

    @property
    def traffic_signs(self) -> Iterator['TrafficSign']:
        yield from self._traffic_signs.values()

    @classmethod
    def _create_lanelets(
            cls,
            network: _lanelet.LaneletNetwork,
            traffic_signs: Dict[int, 'TrafficSign'],
    ):
        """
        Creates lanelets and links them by assigning
        adj_left, adj_right and successors references.
        """
        lanelets = {}

        # Create em
        for lanelet in network.lanelets:
            lanelets[lanelet.lanelet_id] = Lanelet(
                lanelet,
                traffic_signs=[traffic_signs[sign_id] for sign_id in lanelet.traffic_signs],
            )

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

    @classmethod
    def _yield_traffic_lights(
            cls,
            network: _lanelet.LaneletNetwork,
            lanelets: Dict[int, 'Lanelet'],
    ):
        """
        Determines the controlled lanelets for each traffic light
        and yields traffic lights with these lanelets assigned.
        """
        lanelets2traffic_lights = defaultdict(list)
        traffic_lights2incoming = defaultdict(set)

        # Compute the mapping between lanelets and traffic lights connected to them
        for lanelet in network.lanelets:
            for traffic_light_id in lanelet.traffic_lights:
                lanelets2traffic_lights[lanelet.lanelet_id].append(traffic_light_id)

        # Compute the mapping between traffic lights and intersections,
        # Or why a traffic light should have e reference to an "intersection"
        for intersection in network.intersections:
            for incoming in intersection.incomings:
                for lanelet_id in incoming.incoming_lanelets:
                    for traffic_light_id in lanelets2traffic_lights[lanelet_id]:
                        traffic_lights2incoming[traffic_light_id].add(incoming)

        # Investigate each extracted intersection and the traffic lights found
        # on it, so that we can determine which lanes are controlled by each light.
        for traffic_light_id, incoming_set in traffic_lights2incoming.items():
            traffic_light = network.find_traffic_light_by_id(traffic_light_id)
            controlled_lanelets = []
            direction = TrafficLightDirection(traffic_light.direction)

            for incoming in incoming_set:
                # And that's why directions are better encoded as sets
                if direction in [
                    TrafficLightDirection.LEFT,
                    TrafficLightDirection.LEFT_STRAIGHT,
                    TrafficLightDirection.ALL
                ]:
                    controlled_lanelets.extend(incoming.successors_left)
                if direction in [
                    TrafficLightDirection.STRAIGHT,
                    TrafficLightDirection.LEFT_STRAIGHT,
                    TrafficLightDirection.STRAIGHT_RIGHT,
                    TrafficLightDirection.ALL,
                ]:
                    controlled_lanelets.extend(incoming.successors_straight)
                if direction in [
                    TrafficLightDirection.RIGHT,
                    TrafficLightDirection.STRAIGHT_RIGHT,
                    TrafficLightDirection.ALL,
                ]:
                    controlled_lanelets.extend(incoming.successors_right)

            yield TrafficLight(
                traffic_light,
                controlled_lanelets=[
                    lanelets[lanelet_id] for lanelet_id in controlled_lanelets
                ],
                direction=direction,
            )

        return []


class Lanelet:
    """
    See CommonRoad's Lanelet.
    Mostly delegates to (renamed) CommonRoad methods.
    Fixes adj_left, adj_right and successors to be pointers and not IDs.

    Adds the following attributes:
        * start_line and finish_line -- needed for the computation of Atlas lane gradients
        * is_rightmost_in_section -- helps with the creation of Atlas
        road sections by their definition, i.e. that they should share the same direction and boundaries
        * length -- needed for Atlas annotations
        * traffic_signs -- list of traffic signs referring to this lanelet. Needed for Atlas annotations.
    """
    def __init__(
            self,
            lanelet: _lanelet.Lanelet,
            traffic_signs: List['TrafficSign'],
    ):
        self._lanelet = lanelet

        self.adj_left = None
        self.adj_right = None
        self.successors = []
        self.traffic_signs = traffic_signs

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

    @property
    def start_line(self):
        return self.right_vertices[0] - self.left_vertices[0]

    @property
    def finish_line(self):
        return self.right_vertices[-1] - self.left_vertices[-1]

    @property
    def is_rightmost_in_section(self, eps=1e-2):
        """
        Returns
        -------
        bool
            true iff the lane is the rightmost in an Atlas section, by definition, i.e. there
            is no adjacent right lane which shares a boundary with this lane.
        """
        if not self.adj_right:
            return True

        # TODO: might need a better comparison here
        # TODO: also, a 1:1 comparison might also work...
        # np.mean(np.linalg.norm(crlane.left_boundary - crlane.right_boundary, axis=1))
        shares_boundary_with_right = np.mean(self.adj_right.left_vertices - self.right_vertices) < eps
        return not shares_boundary_with_right

    @property
    def length(self) -> float:
        """
        Returns
        -------
        float
            the distance to the last lanelet vertex
        """
        return self._lanelet.distance[-1]

    @property
    def left_marking(self) -> 'LineMarking':
        """
        See CommonRoad's line_marking_left_vertices
        """
        return LineMarking(self._lanelet.line_marking_left_vertices)

    @property
    def right_marking(self) -> 'LineMarking':
        """
        See CommonRoad's line_marking_right_vertices
        """
        return LineMarking(self._lanelet.line_marking_right_vertices)


class LineMarking(Enum):
    """
    See CommonRoad's LineMarking.
    Boilerplate class to ensure CommonRoad's interface is not used directly.
    """
    DASHED = _lanelet.LineMarking.DASHED
    SOLID = _lanelet.LineMarking.SOLID
    BROAD_DASHED = _lanelet.LineMarking.BROAD_DASHED
    BROAD_SOLID = _lanelet.LineMarking.BROAD_SOLID
    UNKNOWN = _lanelet.LineMarking.UNKNOWN
    NO_MARKING = _lanelet.LineMarking.NO_MARKING


class TrafficSign:
    """
    See CommonRoad's TrafficSign.
    Adds is_max_speed and max_speed attributes.
    """

    def __init__(self, sign: '_traffic_sign.TrafficSign'):
        self._sign = sign
        self._max_speed = self._extract_max_speed(sign)

    @property
    def max_speed(self) -> float:
        return self._max_speed

    @property
    def is_max_speed(self) -> bool:
        return self._max_speed is not None

    @classmethod
    def _extract_max_speed(cls, sign: '_traffic_sign.TrafficSign'):
        for element in sign.traffic_sign_elements:
            # CommonRoad interface isn't optimal, having a different enum for all countries with no common base.
            # We can, however, exploit that enums are just classes with instances and static attributes in Python.
            # Furthermore, MAX_SPEED exists in all of these CR enums, which makes for a really nice hack
            if element.traffic_sign_element_id is element.traffic_sign_element_id.MAX_SPEED:
                return float(element.additional_values[0])

        return None


class TrafficLight:
    """
    See CommonRoad's TrafficLight.
    Overwrites (adds) the following attributes:
        * position
        * heading angle
        * (controlled_lanelets)
    """

    def __init__(
            self,
            light: '_traffic_sign.TrafficLight',
            controlled_lanelets: List['Lanelet'],
            direction: 'TrafficLightDirection',
    ):
        self._light = light
        self.controlled_lanelets = controlled_lanelets
        self._position, self._heading_angle = self._determine_position_and_heading(controlled_lanelets)
        self._direction = direction

    @property
    def id(self) -> int:
        return self._light.traffic_light_id

    @property
    def position(self) -> 'np.ndarray':
        """
        Returns
        -------
        np.ndarray
            the 3-dimensional point 3 meters above
            the lanelets this traffic light controls.
        """
        return self._position

    @property
    def heading_angle(self) -> float:
        """
        Returns
        -------
        np.ndarray
            the mean heading angle of the lanelets
            this traffic light controls.
        """
        return self._heading_angle

    @property
    def direction(self) -> 'TrafficLightDirection':
        return self._direction

    @property
    def active(self) -> bool:
        return self._light.active

    def state_at_time(self, time_step: int) -> 'TrafficLightState':
        state = self._light.get_state_at_time_step(time_step)
        return TrafficLightState(state)

    @classmethod
    def _determine_position_and_heading(
            cls,
            controlled_lanelets: List['Lanelet'],
    ) -> Tuple[np.ndarray, float]:
        """
        Computes the position and heading_angle attributes,
        see their documentation.
        Notes
        -----
        Traffic lights are positioned way too far from the intersections they
        control in CommonRoad. The reason for this is perhaps that CommonRoad's plotting
        functionality is 2-dimensional and this looks better. In the simulator of FU Berlin
        this doesn't and makes it harder to tell which lanes the light controls.
        Hence, we are computing the position and heading angle based on the mean
        of the controlled lanelets.
        """
        mean_lanelet_xy_position = np.mean([
            lanelet.center_vertices[0][:2]
            for lanelet in controlled_lanelets
        ], axis=0)
        position = np.array([*mean_lanelet_xy_position, 3.0])

        heading = np.mean([
            np.arctan2(lanelet.start_line[1], lanelet.start_line[0])
            for lanelet in controlled_lanelets
        ])

        return position, heading


class TrafficLightState(Enum):
    """
    See CommonRoad's TrafficLightState.
    Boilerplate class to ensure CommonRoad's interface is not used directly.
    """
    RED = _tls.RED
    # NOTE: RED_YELLOW is not available in all scenarios
    RED_YELLOW = _tls.RED_YELLOW
    YELLOW = _tls.YELLOW
    GREEN = _tls.GREEN
    INACTIVE = _tls.INACTIVE


class TrafficLightDirection(Enum):
    """
    See CommonRoad's TrafficLightDirection.
    Boilerplate class to ensure CommonRoad's interface is not used directly.
    """
    RIGHT = _tld.RIGHT
    STRAIGHT = _tld.STRAIGHT
    LEFT = _tld.LEFT
    LEFT_STRAIGHT = _tld.LEFT_STRAIGHT
    STRAIGHT_RIGHT = _tld.STRAIGHT_RIGHT
    LEFT_RIGHT = _tld.LEFT_RIGHT
    ALL = _tld.ALL


class _ObstacleDescriptor:
    """
    Helper for ObstacleInTime, storing obstacles' description.
    """
    def __init__(self, obstacle: _obstacle.Obstacle, is_static: bool):
        self._obstacle = obstacle
        self._shape = ObstacleShape(obstacle.obstacle_shape, obstacle.obstacle_type)
        self._is_static = is_static

    @property
    def id(self) -> int:
        return self._obstacle.obstacle_id

    @property
    def type(self) -> 'ObstacleType':
        return ObstacleType(self._obstacle.obstacle_type)

    @property
    def shape(self) -> 'ObstacleShape':
        return self._shape

    @property
    def is_static(self) -> bool:
        return self._is_static


class ObstacleInTime:
    """
    Combines obstacle's description (shape, static/dynamic) and
    state at time step (odometry) into a single representation.
    See CommonRoad's Obstacle, ObstacleType and Shape.
    """
    def __init__(self, descriptor: '_ObstacleDescriptor', state: _state.State):
        self._descriptor = descriptor
        self._state = state

    @property
    def id(self) -> int:
        return self._descriptor.id

    @property
    def type(self) -> '_obstacle.ObstacleType':
        return self._descriptor.type

    @property
    def width(self) -> float:
        return self._descriptor.shape.width

    @property
    def length(self) -> float:
        return self._descriptor.shape.length

    @property
    def height(self) -> float:
        return self._descriptor.shape.height

    @property
    def position(self) -> np.ndarray:
        return self._get_state_attr_or_raise_not_supported('position')

    @property
    def orientation(self) -> float:
        return self._get_state_attr_or_raise_not_supported('orientation')

    @property
    def velocity(self) -> float:
        return self._get_state_attr_or_zero('velocity')

    @property
    def acceleration(self) -> float:
        return self._get_state_attr_or_zero('acceleration')

    @property
    def yaw_rate(self) -> float:
        return self._get_state_attr_or_zero('yaw_rate')

    @property
    def is_static(self) -> bool:
        return self._descriptor.is_static

    def _get_state_attr_or_raise_not_supported(self, attr: str):
        try:
            return self._state.__getattribute__(attr)
        except AttributeError:
            raise NotImplementedError(
                f'Obstacle state type "{self._state.__class__}" is not supported yet.'
            )

    def _get_state_attr_or_zero(self, attr: str):
        try:
            return self._state.__getattribute__(attr)
        except AttributeError:
            return 0


class ObstacleType(Enum):
    """
    See CommonRoad's ObstacleType.
    Boilerplate class to ensure CommonRoad's interface is not used directly.
    """
    UNKNOWN = _obstacle.ObstacleType.UNKNOWN
    CAR = _obstacle.ObstacleType.CAR
    TRUCK = _obstacle.ObstacleType.TRUCK
    BUS = _obstacle.ObstacleType.BUS
    BICYCLE = _obstacle.ObstacleType.BICYCLE
    PEDESTRIAN = _obstacle.ObstacleType.PEDESTRIAN
    PRIORITY_VEHICLE = _obstacle.ObstacleType.PRIORITY_VEHICLE
    PARKED_VEHICLE = _obstacle.ObstacleType.PARKED_VEHICLE
    CONSTRUCTION_ZONE = _obstacle.ObstacleType.CONSTRUCTION_ZONE
    TRAIN = _obstacle.ObstacleType.TRAIN
    ROAD_BOUNDARY = _obstacle.ObstacleType.ROAD_BOUNDARY
    MOTORCYCLE = _obstacle.ObstacleType.MOTORCYCLE
    TAXI = _obstacle.ObstacleType.TAXI
    BUILDING = _obstacle.ObstacleType.BUILDING
    PILLAR = _obstacle.ObstacleType.PILLAR
    MEDIAN_STRIP = _obstacle.ObstacleType.MEDIAN_STRIP


class ObstacleShape:
    """
    Unifies CommonRoad's obstacle shapes' interfaces to expose
    width, length and height attributes.
    """
    def __init__(self, shape: _shape.Shape, obstacle_type: _obstacle.ObstacleType):
        if isinstance(shape, _shape.Circle):
            diameter = shape.radius
            self._width, self._length = diameter, diameter
        elif isinstance(shape, _shape.Polygon):
            xmin, ymin, xmax, ymax = shape.shapely_object.bounds
            self._width = xmax - xmin
            self._length = ymax - ymin
        elif isinstance(shape, _shape.Rectangle):
            self._width = shape.width
            self._length = shape.length
        else:
            raise NotImplementedError(
                f'Obstacle shape "{shape.__class__}" is not supported yet.'
            )

        # TODO: a hacky idea to make obstacles more distinguishable,
        #       continue implementation if needed
        if obstacle_type is _obstacle.ObstacleType.PEDESTRIAN:
            self._height = 1.8
        else:
            self._height = 1

    @property
    def width(self) -> float:
        return self._width

    @property
    def length(self) -> float:
        return self._length

    @property
    def height(self) -> float:
        return self._height


class FloatInterval:
    """
    Unifies CommonRoad's AngleExactOrInterval and FloatExactOrInterval
    interfaces.
    """
    def __init__(self, start: float, end: float):
        self._start = start
        self._end = end

    @property
    def start(self):
        return self._start

    @property
    def end(self):
        return self._end

    @property
    def mean(self):
        return np.mean([self.start, self.end])
