"""
Contains miscellaneous utility functions.
"""

import numpy as np
from typing import Union, List, Set


def rotate_around_z_by_angle(
        vector: Union[np.ndarray, List[float]],
        theta: float,
) -> np.ndarray:
    """
    Rotates a 3D vector around the z-axis (yaw) by the given angle theta.

    Parameters
    ----------
    vector
        a 3D vector
    theta
        angle to rotate by, in radians
    Returns
    -------
    the rotated 3D vector
    """
    R = get_rotation_matrix_around_z(theta)
    return R.dot(vector)


def get_rotation_matrix_around_z(theta: float) -> np.ndarray:
    """

    Parameters
    ----------
    theta
        angle in radians
    Returns
    -------
    A 3D matrix for rotating a vector around the z-axis (yaw)
    by the given angle theta.
    """
    c = np.cos(theta)
    s = np.sin(theta)
    return np.array([
        [c, -s, 0],
        [s, c, 0],
        [0, 0, 1],
    ])


def as_3d_vector(vector: Union[np.ndarray, List[float]]) -> np.ndarray:
    """
    Converts the given vector to a 3D vector.

    Parameters
    ----------
    vector
        a 2D or 3D vector

    Returns
    -------
    a 3D vector

    Raises
    ------
    ValueError
        if the input is not a 2D or 3D vector

    Notes
    -----
    Some maps support (and expose) both 2D and 3D euclidean space.
    Especially in CommonRoad, the 3rd (z / altitude) dimension
    is often omitted, whereas most autonomos APIs require it.
    This function appends a 0 to 2D vectors, leaves 3D vectors
    untouched and raises on all other input.
    """

    if len(vector) == 2:
        return np.array([*vector, 0.])
    elif len(vector) == 3:
        return np.array(vector)
    else:
        raise ValueError('Expected a 2/3d vector')


class SkippingCounter:
    """
    A counter starting from 0 that can skip
    a given set of numbers, as configured during construction.

    Notes
    -----
    A single Atlas map entity, such as a traffic light, often requires
    multiple annotation entities, such as position and controlled lanes.
    More specifically, one annotation defines the traffic light and its
    position, a separate annotation for each lane defines that this lane is
    being controlled by that particular traffic light.
    The latter annotations needs to refer to the prior by means of its ID.
    Furthermore, as a lane can have many other annotations,
    such as speed limits, stop line, etc., it's often impossible
    to compute a **unique** identifier for every single annotation.

    For many annotations, the exact ID is not important, as long as it's
    indeed unique. For others, such as traffic lights, however,
    the same ID needs to be used in other places,
    such as when simulating the states of a traffic light.

    This counter makes it possible to retrieve incremental IDs,
    but allow for some predetermined IDs to be reserved.
    """

    def __init__(self, skip: Set[int]):
        """
        Parameters
        ----------
        skip
            a set of numbers to be skipped in the counting process
        """
        self._next = 0
        self._skip = skip

    def next(self) -> int:
        """
        Returns
        -------
        int
            the next counter value, skipping any reserved values.
        """
        while self._next in self._skip:
            self._next += 1

        next_value = self._next
        self._next += 1
        return next_value
