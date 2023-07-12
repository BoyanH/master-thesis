"""
Adapts our own CommonRoad interface (.commonroad) to the one of
corresponding autonomos_traffic_light_msgs ROS messages.

Notes
-----
* Adaptee: .commonroad
* Adptor: self
* Target: autonomos_obstacle_msgs

More specifically, most classes contained herein have the same interface
as an autonomos_traffic_light_msgs class,
but are given a CommonRoad type in their constructor.
Exceptions are classes such as `TrafficLightSignal`, which
solely make the creation of certain message attributes easier.
"""

import autonomos_traffic_light_msgs.msg as _autonomos
from typing import List
from . import commonroad
from dataclasses import dataclass


class TrafficLightStates(_autonomos.TrafficLightStates):
    def __init__(
            self,
            traffic_lights: List[commonroad.TrafficLight],
            traffic_light_states: List[commonroad.TrafficLightState]
    ):
        super().__init__()
        self.states = [
            TrafficLightState(light, state)
            for light, state in zip(traffic_lights, traffic_light_states)
        ]


class TrafficLightState(_autonomos.TrafficLightState):
    # As of fub_traffic_light_detection/TrafficLightDetection.cpp,
    # it seems that bidirectional (?) traffic lights are not supported,
    # e.g. forward and right.
    # This means the mapping of direction to shape is 1:1.
    # Within, these are mapped to SHAPE_UNKNOWN,
    # so this is what we are doing here.
    SHAPE_MAPPING = {
        commonroad.TrafficLightDirection.RIGHT: _autonomos.TrafficLightSignal.SHAPE_ARROW_R,
        commonroad.TrafficLightDirection.STRAIGHT: _autonomos.TrafficLightSignal.SHAPE_ARROW_F,
        commonroad.TrafficLightDirection.LEFT: _autonomos.TrafficLightSignal.SHAPE_ARROW_L,
        commonroad.TrafficLightDirection.LEFT_STRAIGHT: _autonomos.TrafficLightSignal.SHAPE_UNKNOWN,
        commonroad.TrafficLightDirection.STRAIGHT_RIGHT: _autonomos.TrafficLightSignal.SHAPE_UNKNOWN,
        commonroad.TrafficLightDirection.LEFT_RIGHT: _autonomos.TrafficLightSignal.SHAPE_UNKNOWN,
        commonroad.TrafficLightDirection.ALL: _autonomos.TrafficLightSignal.SHAPE_ROUND,
    }

    def __init__(
            self,
            traffic_light: commonroad.TrafficLight,
            traffic_light_state: commonroad.TrafficLightState
    ):
        super().__init__()

        self.id = traffic_light.id
        self.signals = list(self._yield_signals(traffic_light, traffic_light_state))

    @classmethod
    def _yield_signals(
            cls,
            light: 'commonroad.TrafficLight',
            state: 'commonroad.TrafficLightState'
    ) -> List['_autonomos.TrafficLightSignal']:
        shape = cls.SHAPE_MAPPING.get(light.direction, _autonomos.TrafficLightSignal.SHAPE_UNKNOWN)

        if not light.active:
            yield TrafficLightSignal(
                color=_autonomos.TrafficLightSignal.COLOR_YELLOW,
                shape=shape,
                blinking=True,
            )
            return

        # Some traffic light states are mapped to multiple autonomos signals.
        # Hence, we can't use a simple mapping here
        # and have to rely on a somewhat uglier 'if' chain.
        common_signal_args = dict(shape=shape, blinking=False)
        if state == state.RED:
            yield TrafficLightSignal(
                color=_autonomos.TrafficLightSignal.COLOR_RED,
                **common_signal_args,
            )
        elif state == state.RED_YELLOW:
            yield TrafficLightSignal(
                color=_autonomos.TrafficLightSignal.COLOR_RED,
                **common_signal_args,
            )
            yield TrafficLightSignal(
                color=_autonomos.TrafficLightSignal.COLOR_YELLOW,
                **common_signal_args,
            )
        elif state == state.YELLOW:
            yield TrafficLightSignal(
                color=_autonomos.TrafficLightSignal.COLOR_YELLOW,
                **common_signal_args,
            )
        elif state == state.GREEN:
            yield TrafficLightSignal(
                color=_autonomos.TrafficLightSignal.COLOR_GREEN,
                **common_signal_args,
            )
        else:  # elif state.INACTIVE
            yield TrafficLightSignal(
                color=_autonomos.TrafficLightSignal.COLOR_UNKNOWN,
                **common_signal_args,
            )


@dataclass
class TrafficLightSignal(_autonomos.TrafficLightSignal):
    color: int
    shape: int
    blinking: bool
    confidence: float = 0.0
