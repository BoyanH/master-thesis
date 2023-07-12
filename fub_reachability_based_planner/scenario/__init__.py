"""
Contains functionality for working with CommonRoad
scenarios in the simulator of FU Berlin.
This primarily includes converting scenarios to Atlas maps with
annotations and simulating these, including, among others, obstacles
and traffic lights.

See Also
--------
load_simulation_scenario : loads the converted scenario, ready for simulation.
Scenario : Interface for working with the converted scenario.
"""

from .conversion import load_simulation_scenario
from .conversion import Scenario

__all__ = [
    'load_simulation_scenario',
    'Scenario',
]
