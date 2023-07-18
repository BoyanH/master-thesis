"""
Contains utility functions for
creating and visualizing CommonRoad scenarios.

Unfortunately, as of today, 17.07.2023,
it's impossible to define a planning problem
in CommonRoad Scenario Designer. Therefore, one
has to be added either by manually altering the XML file,
or programmatically by the `create_planning_problem` function.

Use `render_scenario` to render a CommonRoad
scenario contained in the given file using
CommonRoad's built-in functionality (Matplotlib).
"""

from pathlib import Path
from typing import Optional, Set, Union

from matplotlib import pyplot as plt
from commonroad.visualization.mp_renderer import MPRenderer

import numpy as np
from commonroad.scenario.lanelet import LaneletNetwork, Lanelet
from commonroad.planning.planning_problem import PlanningProblem, GoalRegion
from commonroad.scenario.state import InitialState
from commonroad.common.util import Interval, AngleInterval
from commonroad.geometry.shape import Rectangle

from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.common.file_writer import CommonRoadFileWriter
from commonroad.common.file_writer import OverwriteExistingFile
from commonroad.scenario.scenario import Tag


ORIENTATION_ERROR = np.deg2rad(5)


def create_planning_problem(
        input_scenario: Union[Path, str],
        output_file: Union[Path, str],
        initial_lanelet_id: Optional[int] = None,
        target_lanelet_id: Optional[int] = None,
        initial_velocity: int = 0,

        author: str = 'Boyan Hristov',
        affiliation: str = 'Freie Universitaet Berlin, Germany',
        tags: Optional[Set[Tag]] = None,
):
    """
    Create a planning problem for the given input_scenario,
    add it to its planning problem set and write the result
    to the specified output_file.

    Parameters
    ----------
    input_scenario
        Path to a CommonRoad scenario in XML format.
    output_file
        Path to output file. Creates directories if necessary.
    initial_lanelet_id
        ID of the lanelet the ego vehicle should be placed in
        the center of at the beginning of the planning problem. Uses first
        defined lanelet if omitted.
    target_lanelet_id
        ID of the lanelet the ego vehicle should reach the center of
        as a goal of the planning problem. Uses last defined
        lanelet if omitted.
    initial_velocity
        Initial velocity the ego vehicle should have at the
        beginning of the planning problem. 0 if omitted.
    author
        of the scenario.
    affiliation
        of the author.
    tags
        of the scenario.
    """
    ###
    # Parse and validate parameters
    if isinstance(input_scenario, str):
        input_scenario = Path(input_scenario)
    if isinstance(output_file, str):
        output_file = Path(output_file)

    if not (input_scenario.exists() and input_scenario.is_file()):
        raise TypeError(
            f'input_scenario={input_scenario} must be '
            f'a path to a CommonRoad scenario XML file.'
        )

    if output_file.is_dir():
        raise TypeError(
            f'output_file="{output_file}" is a directory!'
        )
    output_file.parent.mkdir(parents=True, exist_ok=True)

    ###
    # Parse and validate scenario
    scenario, planning_problem_set = CommonRoadFileReader(str(input_scenario)).open()
    network = scenario.lanelet_network

    if len(network.lanelets) < 2:
        raise TypeError(
            'Scenario must have at least two lanelets.',
        )

    try:
        initial_lanelet = _get_initial_lanelet(network, initial_lanelet_id)
    except KeyError:
        raise KeyError(
            f'Non-existent initial_lanelet_id={initial_lanelet_id} provided.',
        )

    try:
        target_lanelet = _get_target_lanelet(network, target_lanelet_id)
    except KeyError:
        raise KeyError(
            f'Non-existent target_lanelet_id={initial_lanelet_id} provided.',
        )

    ###
    # Create and add planning problem
    planning_problem = _create_planning_problem(
        initial_lanelet,
        target_lanelet,
        initial_velocity,
    )
    planning_problem_set.add_planning_problem(planning_problem)

    ###
    # Write new scenario
    fw = CommonRoadFileWriter(
        scenario=scenario,
        planning_problem_set=planning_problem_set,
        author=author,
        affiliation=affiliation,
        source=input_scenario.name,
        tags=tags,
    )
    fw.write_to_file(str(output_file), OverwriteExistingFile.ALWAYS)


def render_scenario(scenario_file: Union[Path, str], timestep: int = 0):
    """
    Renders the CommonRoad scenario and planning problem set
    contained in the provided `scenario_file`.

    Parameters
    ----------
    scenario_file
        path to CommonRoad scenario in XML format.
    timestep
        time step to render scenario at
    """
    scenario, planning_problem_set = CommonRoadFileReader(str(scenario_file)).open()

    plt.figure(figsize=(50, 50))

    rnd = MPRenderer()
    rnd.draw_params.time_begin = timestep

    scenario.draw(rnd)
    planning_problem_set.draw(rnd)

    rnd.render()
    plt.show()


def _create_planning_problem(
        initial_lanelet: Lanelet,
        target_lanelet: Lanelet,
        initial_velocity: int,
) -> PlanningProblem:
    """
    Create a planning problem based on the given lanelets
    and initial velocity.
    See `create_planning_problem`.
    """
    initial_position = _get_center_position(initial_lanelet)
    target_position = _get_center_position(target_lanelet)

    initial_orientation = initial_lanelet.orientation_by_position(initial_position)
    target_orientation = target_lanelet.orientation_by_position(target_position)

    initial_state = InitialState(
        time_step=0,
        position=initial_position,
        orientation=initial_orientation,
        velocity=initial_velocity,
        acceleration=0,
        yaw_rate=0,
        slip_angle=0,
    )

    goal_shape = Rectangle(
        length=6,
        width=3,
        center=target_position,
        orientation=target_orientation,
    )
    goal_state = InitialState(
        # No goal state class, so we are reusing the InitialState,
        # as it has all the required attributes defined.
        # No further constructor parameters are supported,
        # these are created as per specification
        time_step=Interval(0, 100),
        position=goal_shape,
        orientation=AngleInterval(
            target_orientation - ORIENTATION_ERROR,
            target_orientation + ORIENTATION_ERROR
        ),
        velocity=Interval(0, 1),
    )

    return PlanningProblem(
        planning_problem_id=1,
        initial_state=initial_state,
        goal_region=GoalRegion([goal_state]),
    )


def _get_initial_lanelet(
        lanelet_network: LaneletNetwork,
        lanelet_id: Optional[int],
) -> Lanelet:
    """
    Returns
    -------
    Lanelet
        the lanelet with the given ID if provided or the first defined.
    """
    if lanelet_id:
        return lanelet_network.find_lanelet_by_id(lanelet_id)

    return min(
        lanelet_network.lanelets,
        key=Lanelet.lanelet_id.__get__,
    )


def _get_target_lanelet(
        lanelet_network: LaneletNetwork,
        lanelet_id: Optional[int],
) -> Lanelet:
    """
    Returns
    -------
    Lanelet
        the lanelet with the given ID if provided or the last defined.
    """
    if lanelet_id:
        return lanelet_network.find_lanelet_by_id(lanelet_id)

    return max(
        lanelet_network.lanelets,
        key=Lanelet.lanelet_id.__get__,
    )


def _get_center_position(lanelet: Lanelet) -> np.ndarray:
    """
    Returns
    -------
    np.ndarray
        The coordinates of the middle vertex of the
        lanelet's center polyline.
    """
    center_vertices = lanelet.center_vertices
    return center_vertices[len(center_vertices) // 2]
