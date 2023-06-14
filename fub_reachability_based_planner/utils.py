import numpy as np
from typing import Union, List, Set

"""
Contains miscellaneous utility functions.
"""


def rotate_around_z_by_angle(vector: Union[np.ndarray, List[float]], theta: float):
    c = np.cos(theta)
    s = np.sin(theta)
    R = np.array([
        [c, -s, 0],
        [s,  c, 0],
        [0,  0, 1],
    ])

    return R.dot(vector)


def as_3d_vector(vector: Union[np.ndarray, List[float]]):
    # TODO: better naming?
    if len(vector) == 2:
        return np.array([*vector, 0])
    elif len(vector) == 3:
        return vector
    else:
        raise ValueError('Expected a 2/3d vector')


class SkippingCounter:
    # TODO: document
    def __init__(self, skip: Set[int]):
        self._next = 0
        self._skip = skip

    def next(self):
        while self._next in self._skip:
            self._next += 1

        next_value = self._next
        self._next += 1
        return next_value

