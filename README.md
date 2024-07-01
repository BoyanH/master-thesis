# Trajectory Planning for Automated Vehicles via Reachability Analysis

## Simulation

![Simulation demo](./demo.png)

After following the installation instructions, the simulation can be started via

```shell
$ roslaunch fub_reachability_based_planner CRScenario.launch
```

### Configuration
In the *rqt_reconfigure* configuration panel on the right, a
CommonRoad scenario and planning problem combination can be selected, as well as the used trajectory planner.
The `fub_reachability_based_planner/reachability_visualizer` can be used to interactively visualize reachable
sets and the planned for longitudinal and lateral driving corridors. The `path_planner` configuration contains
the cost function weights for the optimization problems. The remaining method specific values
can be set in `fub_reachability_based_planner/reachability_based_planner`, while general trajectory planner
configurations are handled by `fub_reachability_based_planner/base`.

### Control
The simulation can be controlled via keyboard shortcuts. Select the keyboard Rviz tool and use:
* S to start/stop the simulation
* R to reset it to the initial state
* N to simulate a single discrete time step, stepping through the simulation

## Evaluation

A [PlanningStep](./msg/PlanningStep.msg) message is published on every planning step with the default configuration.
Experiments were recorded as follows

```shell
$ cd ./evaluation
$ ./record.sh <EXPERIMENT_NAME>
```

After interrupting the script, a directory `./experiments/EXPERIMENT_NAME` is created,
containing the recorded ROS bag file, the used parameters and a README file that stores the current
git commit hash and can be optionally extended to describe the purpose of the experiment. The parameters
used for various experiments can be easily compared via

```shell
$ diff experiments/example-one/params-example-one.yml experiments/example-two/params-example-two.yml
```

The [evaluation.ipynb](./evaluation/evaluation.ipynb) was then used to load the ROS bag file and CommonRoad
scenario definition file, allowing the main plots to be created. It relies on [plot_utils.py](./evaluation/plot_utils.py).

## Dependencies & Installation

If not already done, first follow the [instructions on setting up the ROS workspace](https://git.imp.fu-berlin.de/autoauto/fub_roscar/-/wikis/getting_started).
Additionally, we are using `autonomos_rviz_obstacle` for obstacle visualization. It can be installed via:

```shell
$ sudo apt install ros-noetic-autonomos-rviz-obstacle
```

The other C++ and ROS dependencies are listed in [package.xml](./package.xml), and can be installed via [rosdep](https://wiki.ros.org/ROS/Tutorials/rosdep). Most notably, these are:

1. [CommonRoad-Reach dependencies](https://cps.pages.gitlab.lrz.de/commonroad/commonroad-reachable-set/getting_started.html#system-requirements)
    * libboost-all-dev
    * libeigen3-dev
    * libomp-dev
    * libyaml-cpp-dev
2. Python virtual environment dependencies
    * [catkin_virtualenv](http://wiki.ros.org/catkin_virtualenv)
    * [python3-testresources](https://pypi.org/project/testresources/)
        * Required by catkin_virtualenv
3. Dependencies for visualizing reachable sets
    * [jsk_visualization](http://wiki.ros.org/jsk_visualization)

The essential Python dependencies are listed in [requirements.in](./requirements.in),
with their concrete pinned versions in [requirements.txt](./requirements.txt).
No manual steps should be required to install these, `catkin_virtualenv` handles the process.

## Directory Structure

This project generally follows the usual ROS directory structure and [FU Berlin's coding guidelines](https://git.imp.fu-berlin.de/autoauto/fub_roscar/-/wikis/ROS_coding_guidelines).
However, a single package was used for the entire functionality, so everything can be found in one place.

* cfg
    * Definitions of all configurations, which are handled by the [dynamic_reconfigure](http://wiki.ros.org/dynamic_reconfigure) package
* evaluation
    * Plot utilities, evaluation notebook and recorded experiments in ROS bag files. Described in greater detail separately.
* external
    * CMake definitions of external projects, or CommonRoad-Reach
* fub_reachability_based_planner
    * Our Python code, **excluding** ROS nodes. Named after the common practice for Python projects, results in nicer imports.
    * [planning](./fub_reachability_based_planner/planning) implements the convex optimization problems (solvers)
    * [scenario](./fub_reachability_based_planner/scenario) converts CommonRoad scenarios to internal ROS messages and Atlas map annotations
* include
    * Our public C++ header files
* launch
    * Our ROS launch files. Only [CRScenario.launch](./launch/CRScenario.launch) is meant for direct usage, see [scenario_simulator.py](./scripts/scenario_simulator.py) for further details.
* msg
    * Our internal ROS message definitions. These are used to define the interface between our remaining C++
    implementation and the Python node responsible for solving convex optimization problems. The [PlanningStep.msg](./msg/PlanningStep.msg)
    is used to record our experiments, which explains why service request and response payloads are also stored in `msg`.
* params
    * Default configuration parameters used in our experiments, as well as the keyboard shortcuts used in Rviz.
    * [commonroad](./params/commonroad) contains CommonRoad-Reach configurations. Preferably, [config.yml](./params/commonroad/config.yml) should not be changed directly.
      Change [_custom.yml](./params/commonroad/_custom.yml) instead and use the [generate_config.py](./params/commonroad/_generation/generate_config.py) script, so that inferred configuration values are handled correctly.
* prototyping
    * Contains prototyping Jupyter notebooks. These helped me during the development process, but aren't necessarily meant for future reference.
* rviz
    * The Rviz configuration necessary to visualize everything
* scenarios
    * Our own CommonRoad scenarios, created via the [CommonRoad Scenario Designer](https://commonroad.in.tum.de/tools/scenario-designer).
      In earlier versions of the tool, it was impossible to create planning problems, i.e. define start & goal configurations.
      Thus, we created the scenarios in the [cr-designer](./scenarios/cr-designer) directory first, and used the [scenario_showroom.ipynb](./scenarios/scenario-showroom.ipynb) notebook to create planning problems and visualize
      the core set of scenarios. Under the final time pressure, some scenario XML files were later edited directly or with newer versions of the tool.
* scripts
    * Our two Python based ROS nodes
    * [path_planner.py](./scripts/path_planner.py) -- solves longitudinal and lateral optimization problems, thereby planning a trajectory
    * [scenario_simulator.py](./scripts/scenario_simulator.py) -- simulates CommonRoad scenarios
    * These are mainly responsible for the ROS-related functionality, with the remaining logic implemented in [fub_reachability_based_planner](./fub_reachability_based_planner).
* src
    * Contains C++ source code
    * [coroutine](./src/coroutine) is a Fascade around boost::coroutine2 and implements the generator functions needed for driving corridor extraction
    * [driving_corridor](./src/driving_corridor) implements the implicit connected components graph and driving corridor extraction via a shortest paths algorithm under our graph assumptions
    * [reachability](./src/reachability) implements the reachability analysis and its visualization, delegating functionality to CommonRoad-Reach
    * [planning](./src/planning) builds the inputs to the convex optimization problems from the extracted driving corridors
* srv
    * Slim definition of ROS services used to solve the convex optimization problems, mainly refers to definitions in [msg](./msg).
* test
    * GoogleTest unit tests for driving corridor extraction
* thesis
    * The written thesis
