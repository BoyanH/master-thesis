# Python Nodes

This directory contains all Python-based ROS nodes.

## Dependencies

* [catkin_virualenv](https://github.com/locusrobotics/catkin_virtualenv)
    ```shell
    $ apt install ros-noetic-catkin-virtualenv
    ```
    * TODO: document in main README.md
* [python3-testresources](https://pypi.org/project/testresources/)
    * needed by `launchpadlib`, which is perhaps used by catkin_virtualenv
      * or perhaps by [catkin-pip](http://docs.ros.org/en/lunar/api/catkin_pip/html/pip_package.html), judging by the link. Pip does not show any dependents (via pip show), though.
    * Without it, we get build errors - `ERROR: launchpadlib 1.10.13 requires testresources, which is not installed.` 
    ```shell
    $ apt install python3-testresources 
    ```
    * TODO: see if this can be listed in requirements.txt instead.
      This would be cleaner, but I doubt it will work if it's needed to create the venv.
