"""
Notes
-----
Contains the business logic implemented in Python
for the thesis. This excludes ROS nodes and
any other small scripts, such as ones for evaluation or visualization.

Major components are separated in different modules. Whereas one would
usually create separate packages for each of them, we decided against
this in favor of more easily getting everything up and running.

See Also
--------
scenario : module for using CommonRoad scenarios with the simulator of FU Berlin
"""

from . import scenario

__all__ = [
    'scenario',
]
