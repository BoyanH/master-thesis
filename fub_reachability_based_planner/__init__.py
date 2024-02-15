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

# NOTE: In order to be able to call ROS services from the terminal,
#       ideally nothing should be imported in this file.
#       As this package uses a virtual environment for
#       its dependencies via catkin_virtualenv, a module might
#       try to import a dependency that is not available in the system's Python.
#       This might result in ROS not being able to resolve service and message files.
