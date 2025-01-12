---
marp: true
title: 'Trajectory Planning for Automated Vehicles <br> via Reachability Analysis'
author: Boyan Hristov
paginate: true
style: |
    section.uncentered {
      justify-content: start;
    }
    section.white * {
        color: white;
    }
    section.small {
        font-size: 18px;
    }
    section.flex-paragraph p {
        display: flex;
        justify-content: space-between;
        flex-wrap: wrap;
    }
    section.ghetto-2x2 p {
        display: flex;
        justify-content: center;
        align-items: center;
        flex-wrap: wrap;
        width: 80%;
    }
    video {
        background: black;
        height: 500px;
        margin: 0 auto;
        display: block;
    }
---

<!-- _paginate: skip -->

# Trajectory Planning for Automated Vehicles <br> via Reachability Analysis
## Master's Thesis Defense
### Boyan Hristov

---

<!-- _class: uncentered white -->

# Environment
## (The Givens)

![bg](./media/swerve-demo-environment.png)

---

<!-- _class: uncentered white -->

# A Planned Trajectory
## (The Goal)

![bg](./media/swerve-demo-with-trajectory.png)

---
<!-- _class: uncentered white -->

# Reachability Analysis
## (The Means)

![bg](./media/swerve-demo-with-reachsets.png)

---

# Starting Point - Existing Modular Architecture

![](./media/existing-architecture.png)

---
<!-- _class: uncentered white -->

# Challenges in Current Traffic Scenario Simulation

- Model a wide range of complex scenarios
  - Road networks
  - Static and dynamic obstacles
  - Traffic lights, signs, etc.
- Ensure experiment reproducibility and comparability against other methods

![bg](./media/mig-in-void.png)

---
<!-- _class: uncentered white -->

# CommonRoad Scenario Integration 

![bg](./media/commonroad-demo.png)

---

# CommonRoad Scenario Integration

- Integrated CommonRoad scenarios in existing simulator
  - Reverse-engineered existing map format
  - Intercepted and forged ROS messages
- My work might also aid the gradual future migration to another arbitrary map format 

<!-- _footer: Althoff, M., Koschi, M. and Manzinger, S., 2017, June. CommonRoad: Composable benchmarks for motion planning on roads. In 2017 IEEE Intelligent Vehicles Symposium (IV) (pp. 719-726). IEEE. -->
---

# Starting Point - Existing Modular Architecture

![](./media/existing-architecture.png)

[//]: # (---)

[//]: # ()
[//]: # (## Machine Learning Based)

[//]: # ()
[//]: # (<!-- _footer: 'Figure source: <br>Duan, J., Eben Li, S., Guan, Y., Sun, Q. and Cheng, B., 2020. Hierarchical reinforcement learning for self‐driving decision‐making without reliance on labelled driving data. IET Intelligent Transport Systems, 14&#40;5&#41;, pp.297-305.' -->)

[//]: # ()
[//]: # (![bg right 90%]&#40;./media/approaches/hierarchical-rl.jpg&#41;)

[//]: # ()
[//]: # (- Difficult to verify)

[//]: # (- Hard to enforce specific behaviour)

[//]: # (- I didn't want to go this way)

[//]: # ()
[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (## Discretization & Sampling Based)

[//]: # ()
[//]: # (- Example: Rapidly Exploring Random Trees &#40;RRT&#41;)

[//]: # (- *Might* require exhaustive search)

[//]: # (- *Might* produce jerky trajectories)

[//]: # (- The sampled space needs to be reduced)

[//]: # ()
[//]: # (<!-- _footer: Figure source: <br>LaValle, S., 1998. Rapidly-exploring random trees: A new tool for path planning. Research Report 9811. -->)

[//]: # ()
[//]: # (![bg right]&#40;./media/approaches/rrt.png&#41;)

---

# Continuous Optimization

## (Constrained) Linear Quadratic Optimal Control

- (Discrete-time) Linear (time-invariant) system
    - State $x_k \in \mathbb{R}^n$
      - E.g. vehicle's position, orientation, velocity
    - Input $u_k \in \mathbb{R}^m$
      - E.g. steering, throttle, brake
- Quadratic costs
    $$
    \begin{align}
    \text{minimize} \quad & x'_TPx_T + \sum_{k=0}^{T-1} x'_kQx + u'_kRu_k \\
    \text{subject to } \quad & x_{k+1} = Ax_k + Bu_k \\
    & (x_i \in \mathcal{X}, u_i \in \mathcal{U} \quad \forall i \in 1, \dots, T-1)
    \end{align}
    $$

<!-- We linearize a non-linear model locally, use costs that will keep it in this area -->
<!-- We'll next see how to find these **linear** constraints -->
<!-- I will probably not go back to this unless asked -->
<!-- In practice, we mostly just threw the problem at an optimizer. The code is interesting, but not for a presentation. -->

---

## Continuous Optimization - Convex?

- No - can get stuck in local minima
- Yes - hard to formulate
  - One way is by separating problem into longitudinal and lateral components
    - Hence the computation of *driving corridors*
    - That's what we do!

---

# Reachability Analysis

- Can provide convex optimization problem constraints
  - In the form of longitudinal and lateral positional constraints
- Can reduce search space of sampling and discretization based methods
- Can be extended to model *soft obstacles*
  - Avoid dangerous regions (potholes, safety distances) but not at all costs
- We reproduce the work of Manzinger et al. (2020) in the existing architecture of FU Berlin

<!-- _footer: 'Manzinger, S., Pek, C. and Althoff, M., 2020. Using reachable sets for trajectory planning of automated vehicles. IEEE Transactions on Intelligent Vehicles, 6&#40;2&#41;, pp.232-248.' -->

---

## Curvilinear (Frenet) Frame
<!-- _footer: 'Figure source: Würsching, G. and Althoff, M., 2021, September. Sampling-based optimal trajectory generation for autonomous vehicles using reachable sets. In 2021 IEEE International Intelligent Transportation Systems Conference (ITSC) (pp. 828-835). IEEE.' -->

![bg right:35% 80%](./media/curvilinear-frame.png)

- Reference path $\Gamma$
  - provides locality for linear approximation
- Arc length $\zeta$
  - $s$ in figure
- Lateral distance $\eta$
  - $d$ in figure
- Disentangles longitudinal and lateral motion as progressions along a single coordinate system axis

---

# Drivable Area

<!-- _footer: 'Plotted with CommonRoad-Reach <br>Liu, E.I., Würsching, G., Klischat, M. and Althoff, M., 2022, October. CommonRoad-Reach: A toolbox for reachability analysis of automated vehicles. In 2022 IEEE 25th International Conference on Intelligent Transportation Systems (ITSC) (pp. 2313-2320). IEEE.' -->

![](./media/reachsets-and-corridors/04-merge-follow/reachsets.gif)

* $\mathcal{D}_k$ - drivable area at discrete time step $k$
* $\mathcal{D}^{(i)}_k$ - axis-aligned rectangle, projection of reachable set $\mathcal{R}^{(i)}_k$ onto position domain 
* $\mathcal{R}^{(i)}_k = \mathcal{P}^{(i)}_{\zeta, k} \times \mathcal{P}^{(i)}_{\eta, k} \quad$  - reachable set
  - $\mathcal{P}$ is a convex polygon in curvilinear position and velocity domain
  - $\mathcal{R}$ is just the means of computing $\mathcal{D}$!

<!-- linear propagation, assuming vehicle orientation somewhat matches reference path -->
<!-- velocity info in reachset necessary for propagation -->
<!-- polygons allow correctly propagating large sets -->

---

## Computing Drivable Area - (1/5) Propagate

<!-- _class: uncentered -->

![bg 60%](./media/reachability-analysis/reachability-analysis-1.png)
![bg 60%](./media/reachability-analysis/reachability-analysis-2.png)

<!-- _footer: 'Figure source:<br>Manzinger, S., Pek, C. and Althoff, M., 2020. Using reachable sets for trajectory planning of automated vehicles. IEEE Transactions on Intelligent Vehicles, 6&#40;2&#41;, pp.232-248.' -->

---

## Computing Drivable Area - (2/5) Repartition

<!-- _class: uncentered -->

![bg 60%](./media/reachability-analysis/reachability-analysis-2.png)
![bg 60%](./media/reachability-analysis/reachability-analysis-3.png)

<!-- _footer: 'Figure source:<br>Manzinger, S., Pek, C. and Althoff, M., 2020. Using reachable sets for trajectory planning of automated vehicles. IEEE Transactions on Intelligent Vehicles, 6&#40;2&#41;, pp.232-248.' -->

---

## Computing Drivable Area - (3/5) Remove Forbidden States

<!-- _class: uncentered -->

![bg 60%](./media/reachability-analysis/reachability-analysis-3.png)
![bg 60%](./media/reachability-analysis/reachability-analysis-4.png)

<!-- _footer: 'Figure source:<br>Manzinger, S., Pek, C. and Althoff, M., 2020. Using reachable sets for trajectory planning of automated vehicles. IEEE Transactions on Intelligent Vehicles, 6&#40;2&#41;, pp.232-248.' -->

---

## Computing Drivable Area - (4/5) Create new Reachable Sets

<!-- _class: uncentered -->


![bg 60%](./media/reachability-analysis/reachability-analysis-2.png)
![bg 60%](./media/reachability-analysis/reachability-analysis-4.png)
![bg 60%](./media/reachability-analysis/reachability-analysis-5.png)

<!-- _footer: 'Figure source:<br>Manzinger, S., Pek, C. and Althoff, M., 2020. Using reachable sets for trajectory planning of automated vehicles. IEEE Transactions on Intelligent Vehicles, 6&#40;2&#41;, pp.232-248.' -->

---

## Computing Drivable Area - (5/5) Build Reachability Graph

<!-- _class: uncentered -->


![bg 60%](./media/reachability-analysis/reachability-analysis-2.png)
![bg 60%](./media/reachability-analysis/reachability-analysis-4.png)
![bg 60%](./media/reachability-analysis/reachability-analysis-6.png)

<!-- _footer: 'Figure source:<br>Manzinger, S., Pek, C. and Althoff, M., 2020. Using reachable sets for trajectory planning of automated vehicles. IEEE Transactions on Intelligent Vehicles, 6&#40;2&#41;, pp.232-248.' -->

---

## Reachable Set Propagation

<!-- _class: uncentered small -->

![bg right:50% 60%](./media/zero-state-polygon.png)

- Linear time-invariant system
$
\begin{equation}
                \begin{aligned}
                        \begin{pmatrix}
                                \dot{x} \\ \ddot{x}
                        \end{pmatrix} 
                        = &
                        \underbrace{
                            \begin{pmatrix}
                                    0 & 1 \\
                                    0 & 0
                            \end{pmatrix}
                            \begin{pmatrix}
                                    x \\ \dot{x}
                            \end{pmatrix}
                        }_{\text{zero-input response}}
                        +
                        \underbrace{
                            \begin{pmatrix}
                                    0 \\
                                    1
                            \end{pmatrix} u 
                        }_{\text{zero-state response}} \\
                        & \dot{x} \in [v_{min}, v_{max}] \\
                        & u \in [a_{min}, a_{max}]
                \end{aligned}
                \label{eq:reachability-lti}
        \end{equation}
$

* Bang-bang input with switching time $\gamma$ to over-approximate zero-state response
  - For upper bound:
  $
  \begin{align}
      x_{t}^{(h)}(\gamma) &= x_0 + \dot{x_0} t + \frac{1}{2}a_{max}t^2(1 - 2\gamma + \gamma^2) \\ & + \frac{1}{2}a_{min}t^2(2\gamma - \gamma^2) \\
      \dot{x}_{t}^{(h)}(\gamma) &= \dot{x}_0 + a_{max}t(1 - \gamma) + a_{min}t\gamma \label{eq:bang-bang-control-velocity}
  \end{align}
  $

<!-- _footer: 'Figure source: <br>Söntges, S. and Althoff, M., 2017. Computing the drivable area of autonomous road vehicles in dynamic road scenes. IEEE Transactions on Intelligent Transportation Systems, 19&#40;6&#41;, pp.1855-1866.' -->

---

## Reachability Analysis - Implementation & Contributions

- Used existing CommonRoad-Reach implementation
  - via lower-level APIs, integrated in our infrastructure 
- Resolved Numerical issues
  - Communicated with authors 

![bg right:33% 80%](./media/wrong-halfspace-intersection.png)

---

# Driving Corridor Extraction

---

## Longitudinal Driving Corridor

![](./media/reachsets-and-corridors/04-merge-follow/reachsets.gif)
![](./media/reachsets-and-corridors/04-merge-follow/lon-corridor-2.gif)

- A sequence of connected sets $\mathcal{C}_k \subseteq \mathcal{D}_k$
- Provides longitudinal planning constraints 
---

## Longitudinal Driving Corridor Extraction

<!-- _class: uncentered -->

![bg right:40% vertical height:5cm](./media/driving-corridor-extraction/manzinger-reachability-graph.png)
![bg right:40% height:8cm](./media/driving-corridor-extraction/manzinger-lon-corridor.png)

- Corridors are paths in the connected components graph
- To retrieve neighbors of a node: 
  - Identify *backwards*-reachable sets from reachability graph
  - Build connected components
- Goal: extract corridors with largest accumulated drivable area
- **Contribution**: *area lost* edge weight metric

---

## Lateral Driving Corridor Extraction

<!-- _class: uncentered flex-paragraph -->

![height:8cm](./media/driving-corridor-extraction/manzinger-lon-corridor.png)
![height:8cm](./media/driving-corridor-extraction/manzinger-lat-corridor.png)

- A sequence of connected sets
- A subset of the longitudinal corridor, derived from longitudinal plan
- Provides lateral planning constraints

---

## Summary

1. Added support for CommonRoad scenarios in the existing simulator
1. Integrated CommonRoad-Reach, a reachability analysis implementation
    - Adapted it as needed for our infrastructure and resolved numerical issues
1. Reformulated driving corridor extraction algorithm as k-shortest paths in an implicit graph
1. Provided an efficient implementation of a trajectory planning algorithm based on convex optimization - Pek and Althoff (2018)
    - Using CVXPY to formulate a disciplined parametrized programming (DPP) conform problem
---

# Evaluation & Key Observations

---

[//]: # (## Trajectory Following - Reduce Velocity to Target)

[//]: # ()
[//]: # (<!-- _class: uncentered flex-paragraph -->)

[//]: # ()
[//]: # (![height:7cm]&#40;./media/evaluation/reduce-velocity/velocity-profile-0.png&#41;)

[//]: # (![height:7cm]&#40;./media/evaluation/reduce-velocity/velocity-profile-10.png&#41;)

[//]: # (![height:7cm]&#40;./media/evaluation/reduce-velocity/velocity-profile-15.png&#41;)

[//]: # ()
[//]: # (---)

## A simple braking maneuver - (1/3)

![](./media/evaluation/brake-behind/plan-at-step-0.png)

---
## A simple braking maneuver - (2/3)

<!-- _class: uncentered flex-paragraph -->

![height:10cm](./media/evaluation/brake-behind/lon-position-0.png)
![height:10cm](./media/evaluation/brake-behind/velocity-profile-0.png)

---
## A simple braking maneuver - (3/3)

<!-- _class: uncentered flex-paragraph -->


![height:10cm](./media/evaluation/brake-behind/acceleration-profile-t3.png)
![height:10cm](./media/evaluation/brake-behind/acceleration-profile-t8.png)
- Acceleration profiles for a planning horizon size of 3s (left) and 8s (right)

---

## Swerve Around Parked Vehicles

<video width="100%" src="./media/rviz-simulations/03-swerve.mp4" controls></video>

---

## Swerve Around Parked Vehicles - Faster (1/4)

<!-- _class: small -->

- Increase initial velocity to $16m/s$
- Choose *conservative* lateral acceleration and velocity for reachability analysis

<video width="100%" height="100px" src="./media/rviz-simulations/03-swerve-fast.mp4" controls></video>


---

## Swerve Around Parked Vehicles - Faster (2/4)

<!-- _class: uncentered flex-paragraph -->

![height:10cm](./media/evaluation/03-swerve-fast/velocity-profile-0.png)
![height:10cm](./media/evaluation/03-swerve-fast/curvature-profile-0.png)

---

## Swerve Around Parked Vehicles - Faster (3/4)

<!-- _class: uncentered flex-paragraph -->

![height:7cm](./media/evaluation/03-swerve-fast/lon-position-0.png)
![height:7cm](./media/evaluation/03-swerve-fast/lat-position-0.png)
![height:7cm](./media/evaluation/03-swerve-fast/curvature-and-constraints-0.png)

---

## Swerve Around Parked Vehicles - Faster (4/4)

![height:7cm](./media/evaluation/03-swerve-fast/03-swerve-fast-reachsets.png)

---

## Merge Between Two Vehicles - (1/2)

<video width="100%" src="./media/rviz-simulations/04-merge-between.mp4" controls></video>

---

## Merge Between Two Vehicles - (2/2)

<!-- _class: uncentered ghetto-2x2 -->

![height:7cm](./media/evaluation/04-merge-between/lon-positions-0.png)
![height:7cm](./media/evaluation/04-merge-between/lat-positions-0.png)
![height:7cm](./media/evaluation/04-merge-between/velocity-profile-0.png)
![height:7cm](./media/evaluation/04-merge-between/curvature-profile-0.png)

---

## Merge Between Two Vehicles - Similar Corridors

![](./media/reachsets-and-corridors/04-merge-follow/lon-corridor-1.gif)
![](./media/reachsets-and-corridors/04-merge-follow/lon-corridor-2.gif)

---

## Merge Between Two Vehicles - The Other Corridor (1/2)

<video width="100%" src="./media/rviz-simulations/04-merge-behind.mp4" controls></video>

---

## Merge Between Two Vehicles - The Other Corridor (2/2)

<!-- _class: uncentered ghetto-2x2 -->

![height:7cm](./media/evaluation/04-merge-behind/lon-positions-0.png)
![height:7cm](./media/evaluation/04-merge-behind/lat-positions-0.png)
![height:7cm](./media/evaluation/04-merge-behind/velocity-profile-0.png)
![height:7cm](./media/evaluation/04-merge-behind/curvature-profile-0.png)

---

## Lead Car Following - Limitations of Decoupled Motion (1/3)

![](./media/reachsets-and-corridors/04-merge-follow/lon-corridor-1.gif)

---

## Lead Car Following - Limitations of Decoupled Motion (2/3)

<video width="100%" src="./media/rviz-simulations/04-merge-follow.mp4" controls></video>

---

## Lead Car Following - Limitations of Decoupled Motion (3/3)

<!-- _class: uncentered ghetto-2x2 -->

![height:7cm](./media/evaluation/04-merge-follow/lon-positions-0.png)
![height:7cm](./media/evaluation/04-merge-follow/lat-positions-0.png)
![height:7cm](./media/evaluation/04-merge-follow/velocity-profile-0.png)
![height:7cm](./media/evaluation/04-merge-follow/curvature-profile-0.png)

---

# Conclusion & Future Work

<!-- _class: small -->

- Generally, the method is capable of finding narrow passages and smooth trajectories contained within in real time
- Best applied and investigated in a model predictive control manner
  - Initially in a simplified simulation 
- Requires a more elaborate approach for constructing the reference path (and target velocity)
  - Perhaps by fusing previously planned path and neighboring lane center lines 
- Multiple driving corridors need to be explored
  - Accumulated drivable area metric is perhaps not ideal 
- Decoupled longitudinal and lateral planning has some limitations
  - Method has already been extended to a coupled extraction of driving corridors and optimization problem formulation
- Can perhaps be extended to model *soft obstacles*
  - Pot holes, safety distances, lane boundaries

<!-- _footer: 'Schäfer, L., Manzinger, S. and Althoff, M., 2021. Computation of solution spaces for optimization-based trajectory planning. IEEE Transactions on Intelligent Vehicles.' -->

[//]: # (---)

[//]: # ()
[//]: # (# Personal Takeaways)

[//]: # ()
[//]: # (- Write a proposal)

[//]: # (- Start simple)

[//]: # (- Learned a lot)

[//]: # (  - About trajectory planning and robotics)

[//]: # (  - The tools of the trade - C++, CMake, ROS)

---

# Thanks for having me!

--- 

# Backup slides

---

## Lateral Driving Corridor


![](./media/reachsets-and-corridors/04-merge-follow/lon-corridor-2.gif)
![](./media/reachsets-and-corridors/04-merge-follow/lat-coridor-2.gif)

- A sequence of connected sets
- A subset of the longitudinal corridor, derived from longitudinal plan
- Provides lateral planning constraints

---

<!-- _class: uncentered -->

## Lateral Driving Corridor

![height:4.5cm](./media/reachsets-and-corridors/06-around-slow/reachsets.gif)
![height:4.5cm](./media/reachsets-and-corridors/06-around-slow/lat-corridor-2.gif)

- Can provide a unique passing side

---

<!-- _class: uncentered -->

## ~~Lateral~~ Longitudinal Driving Corridor

![height:4.5cm](./media/reachsets-and-corridors/06-around-fast/reachsets.gif)
![height:4.5cm](./media/reachsets-and-corridors/06-around-fast/lon-corridor-1.gif)

- But does not have to...
  - Sometimes longitudinal corridor suffices
- Main purpose is to provide lateral constraints

---

## Trajectory Following - Reduce Velocity to Target

<!-- _class: uncentered flex-paragraph -->

![height:7cm](./media/evaluation/reduce-velocity/velocity-profile-0.png)
![height:7cm](./media/evaluation/reduce-velocity/velocity-profile-10.png)
![height:7cm](./media/evaluation/reduce-velocity/velocity-profile-15.png)

[//]: # ()
[//]: # (# Scenario 03-swerve)

[//]: # ()
[//]: # (<video src="./media/demo/video/swerve-plan.mp4" controls></video>)

[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (# Issues on 03-swerve)

[//]: # ()
[//]: # (![70%]&#40;./media/demo/swerve-plan-boundary-issue.png&#41;)

[//]: # ()
[//]: # (- Planning close to the reachable set border)

[//]: # (- Reference path changes during the lange change maneuver)

[//]: # (- Path freezing not implemented &#40;correctly&#41; yet)

[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (# Scenario 04-merge)

[//]: # ()
[//]: # (<video src="./media/demo/video/merge-plan.mp4" controls></video>)

[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (# Issues on 04-merge)

[//]: # ()
[//]: # (- Driving too close to leading vehicle)

[//]: # (    - Three circle collision method not implemented yet due to issues in CommonRoad-Reach)

[//]: # (- Jerky path when the reference path curvature changes drastically)

[//]: # (    - Need to implement linear interpolation of reference path in planner)

[//]: # (- The high curvature results in highly underapproximated reachable sets)

[//]: # (- Increased maximum lateral acceleration to be able to take turn fast enough)

[//]: # (- The position where the lanes merge is across two road sections)

[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (# Overtake on 04-merge)

[//]: # ()
[//]: # (<video src="./media/demo/video/merge-plan-extreme.mp4" controls></video>)

[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (# Scenario 02-twisty)

[//]: # ()
[//]: # (<video src="./media/demo/video/twisty-plan-default.mp4" controls></video>)

[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (# Scenario 02-twisty - faster)

[//]: # ()
[//]: # (<video src="./media/demo/video/twisty-plan-pid-issues.mp4" controls></video>)

[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (# Issues on 02-twisty)

[//]: # ()
[//]: # (- PID controller influences planner)

[//]: # (    - Can be *resolved* with different weights)

[//]: # (- Change of reference path)

[//]: # ()
[//]: # (![bg right]&#40;./media/demo/twisty-plan-pid-issues.png&#41;)

[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (# Scenario 02-twisty - faster, smoother)

[//]: # ()
[//]: # (<video src="./media/demo/video/twisty-plan-custom-planner-params.mp4" controls></video>)

[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (# Scenario 06-around)

[//]: # ()
[//]: # (<video src="./media/demo/video/around-plan.mp4" controls></video>)

[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (# Scenario <br> 05-lane-change)

[//]: # ()
[//]: # (<!-- _class: uncentered -->)

[//]: # ()
[//]: # (- Can't represent road boundaries due to kink in reference path)

[//]: # (- Works with larger reference path resolution)

[//]: # (  - Highly underapproximates reachable sets)

[//]: # (  - Results in very jerky trajectories, if any)

[//]: # ()
[//]: # (![bg right]&#40;./media/demo/lane-change-reachset-issues.png&#41;)

[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (# Future Work & Open Issues)

[//]: # ()
[//]: # (- Implementation of *soft obstacles*)

[//]: # (- The reference path is *not good enough*)

[//]: # (- Planning very close to obstacles)

[//]: # (  - In combination with PID controller may result in collisions or at least breaks reachability analysis)

[//]: # (- Cost function weights can be optimized)

[//]: # (- Collision checking and planning via three circles)

[//]: # (  - Issues in CommonRoad-Reach need to be resolved)

[//]: # (- Path freezing yet not &#40;correctly&#41; implemented)

[//]: # (- Reference path interpolation in lateral planner)

[//]: # (- Reachable sets can *hop over* obstacles)

[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (# Key References)

[//]: # ()
[//]: # (<!-- _class: small -->)

[//]: # ()
[//]: # (1. Söntges, S. and Althoff, M., 2017. Computing the drivable area of autonomous road vehicles in dynamic road scenes. IEEE Transactions on Intelligent Transportation Systems, 19&#40;6&#41;, pp.1855-1866.)

[//]: # (    - On reachability analysis)

[//]: # (1. Pek, C. and Althoff, M., 2018, November. Computationally efficient fail-safe trajectory planning for self-driving vehicles using convex optimization. In 2018 21st International Conference on Intelligent Transportation Systems &#40;ITSC&#41; &#40;pp. 1447-1454&#41;. IEEE.)

[//]: # (    - On convex optimization problem formulation)

[//]: # (1. Manzinger, S., Pek, C. and Althoff, M., 2020. Using reachable sets for trajectory planning of automated vehicles. IEEE Transactions on Intelligent Vehicles, 6&#40;2&#41;, pp.232-248.)

[//]: # (    - Another one on convex optimization, more details on collision checking and integration with reachability analysis)

[//]: # (1. Gutjahr, B., Gröll, L. and Werling, M., 2016. Lateral vehicle trajectory optimization using constrained linear time-varying MPC. IEEE Transactions on Intelligent Transportation Systems, 18&#40;6&#41;, pp.1586-1595.)

[//]: # (    - Yet another on convex optimization, more details on problem formulation)

[//]: # (1. Würsching, G. and Althoff, M., 2021, September. Sampling-based optimal trajectory generation for autonomous vehicles using reachable sets. In 2021 IEEE International Intelligent Transportation Systems Conference &#40;ITSC&#41; &#40;pp. 828-835&#41;. IEEE.)

[//]: # (    - A sampling based method using reachability analysis)

[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (# Questions)

[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (# BACKUP_SLIDES)

[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (# Reachability Analysis)

[//]: # ()
[//]: # (<!-- _footer: 'Figure source:<br>Manzinger, S., Pek, C. and Althoff, M., 2020. Using reachable sets for trajectory planning of automated vehicles. IEEE Transactions on Intelligent Vehicles, 6&#40;2&#41;, pp.232-248.' -->)

[//]: # ()
[//]: # (<!-- _class: uncentered -->)

[//]: # ()
[//]: # (![bg right 70%]&#40;./media/figures/reachability-analysis.png&#41;)

[//]: # ()
[//]: # (- Propagation via linear time-invariant system)

[//]: # (    - State $x = &#40;\zeta, v_{\zeta}, \eta, v_\eta&#41;^T$)

[//]: # (    - Input $u = &#40;a_\zeta, a_\eta&#41;^T$)

[//]: # (    $$)

[//]: # (    x_{k+1} = \begin{pmatrix})

[//]: # (        1 & \Delta t & 0 & 0 \\)

[//]: # (        0 & 1 & 0 & 0 \\)

[//]: # (        0 & 0 & 1 & \Delta t \\)

[//]: # (        0 & 0 & 0 & 1)

[//]: # (    \end{pmatrix} x_k + \begin{pmatrix})

[//]: # (        \frac{1}{2} \Delta t^2 & 0 \\)

[//]: # (        \Delta t & 0 \\)

[//]: # (        0 & \frac{1}{2} \Delta t^2 \\)

[//]: # (        0 & \Delta t)

[//]: # (    \end{pmatrix} u_k)

[//]: # (    $$)

[//]: # (- Convex over-approximation of velocity in *&#40;e&#41;*)

[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (# Approximating All System Inputs)

[//]: # ()
[//]: # (<!-- _footer: 'Figure source: <br>Söntges, S. and Althoff, M., 2017. Computing the drivable area of autonomous road vehicles in dynamic road scenes. IEEE Transactions on Intelligent Transportation Systems, 19&#40;6&#41;, pp.1855-1866.' -->)

[//]: # ()
[//]: # (![bg right 80%]&#40;./media/figures/inputs-approximation.png&#41;)

[//]: # ()
[//]: # (- Pontryagin's principe $\rightarrow$ switching time $\gamma$)

[//]: # (- $$x_t^{&#40;l&#41;}&#40;\gamma&#41; = x_0 + \dot{x_0}t -a_{max}t^2&#40;\frac{1}{2} - 2\gamma + \gamma^2&#41;$$)

[//]: # (- $$\dot{x}_t^{&#40;l&#41;}&#40;\gamma&#41; = \dot{x}_0 - a_{max}t&#40;1 - 2\gamma&#41;$$)

[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (# Driving Corridor Extraction)

[//]: # ()
[//]: # (<!-- _footer: 'Figure source: <br>Manzinger, S., Pek, C. and Althoff, M., 2020. Using reachable sets for trajectory planning of automated vehicles. IEEE Transactions on Intelligent Vehicles, 6&#40;2&#41;, pp.232-248.' -->)

[//]: # (<!-- _class: uncentered -->)

[//]: # ()
[//]: # (![bg right 80%]&#40;./media/figures/dc-graph.png&#41;)

[//]: # ()
[//]: # (- Goal:)

[//]: # (    - Extract driving corridors with largest area)

[//]: # (- Solution:)

[//]: # (    - Unique path to any node)

[//]: # (    - Implicit graph representation)

[//]: # (    - Area lost metric)

[//]: # (    - Dijkstra, generator functions)

[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (# Longitudinal Time-invariant system)

[//]: # ()
[//]: # (- $x_{lon}&#40;t&#41; = &#40;s, v, a, j&#41;^T$)

[//]: # (- Continuous-time linear time-invariant system)

[//]: # (    - $\frac{d^4}{dt^4} s&#40;t&#41; = u&#40;t&#41;$)

[//]: # (- Discrete-time linear time-invariant system)

[//]: # (    - $)

[//]: # (    x_{k+1} =)

[//]: # (    \begin{pmatrix})

[//]: # (    1 & \Delta t & \frac{\Delta t^2}{2} & \frac{\Delta t^3}{6} \\)

[//]: # (    0 & 1 & \Delta t & \frac{\Delta t^2}{2} \\)

[//]: # (    0 & 0 & 1 & \Delta t \\)

[//]: # (    0 & 0 & 0 & 1)

[//]: # (    \end{pmatrix})

[//]: # (    x_k +)

[//]: # (    \begin{pmatrix})

[//]: # (    \frac{\Delta t^4}{24} \\)

[//]: # (    \frac{\Delta t^3}{6} \\)

[//]: # (    \frac{\Delta t^2}{2} \\)

[//]: # (    \Delta t)

[//]: # (    \end{pmatrix})

[//]: # (    u_k)

[//]: # (    $)

[//]: # (- Constraint on $s$ from longitudinal corridor)

[//]: # (- Constraint on $v$ based on reference path curvature)

[//]: # (- Static constraints on $a$ and $j$)

[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (# Longitudinal Costs)

[//]: # ()
[//]: # (- $x_{lon}&#40;t&#41; = &#40;s, v, a, j&#41;^T$)

[//]: # (- $J_{lon}&#40;x_{lon}&#41;&#40;t&#41; = \int_0^{t_h} w_v&#40;x_{lon}^{&#40;1&#41;}&#40;t&#41; - v_{ref}&#41;^2 + w_a x_{lon}^{&#40;2&#41;}&#40;t&#41;^2 + w_j x_{lon}^{&#40;3&#41;}&#40;t&#41;^2$)

[//]: # (- Reference velocity needed, as we don't have any *goal region*)

[//]: # (  - Might lead to dangerous overtakes)

[//]: # (- We parametrized the weights, so they can be dependent the current traffic scenario)

[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (# Lateral Time-variant System)

[//]: # ()
[//]: # (- $x_{lat} = &#40;d, \theta, \kappa, \dot{\kappa}&#41;^T$)

[//]: # (- Linear time-variant system)

[//]: # (    $$)

[//]: # (    \dot{x}_{lat} =)

[//]: # (    \begin{pmatrix})

[//]: # (    0 & v&#40;t&#41; & 0 & 0 \\)

[//]: # (    0 & 0 & v&#40;t&#41; & 0 \\)

[//]: # (    0 & 0 & 0 & 0)

[//]: # (    \end{pmatrix})

[//]: # (    x_{lat}&#40;t&#41; +)

[//]: # (    \begin{pmatrix})

[//]: # (    0 \\ 0 \\ 0 \\ 1)

[//]: # (    \end{pmatrix})

[//]: # (    u&#40;t&#41;)

[//]: # (    +)

[//]: # (    \begin{pmatrix})

[//]: # (    -v&#40;t&#41; \\ 0 \\ 0 \\ 0)

[//]: # (    \end{pmatrix})

[//]: # (    z&#40;t&#41;)

[//]: # (    $$)

[//]: # (- $\kappa&#40;t&#41; \leq min&#40;\frac{\sqrt{a_{max}^2 - a_{lon}^2&#40;t&#41;}}{v^2&#40;t&#41; + \epsilon}, \kappa_{max}&#41;$)

[//]: # (- Time-invariant constraints for $\dot{\kappa}$ and $u$ based on actuators)

[//]: # (    - Not implemented for $u$ yet!)

[//]: # (- Constraints for $d$ from longitudinal corridor)

[//]: # (- Discretized as in [PhD thesis]&#40;https://publikationen.bibliothek.kit.edu/1000093098/36215719&#41; of Benjamin Gutjahr)

[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (# Lateral Costs)

[//]: # ()
[//]: # (- $x_{lat} = &#40;d, \theta, \kappa, \dot{\kappa}&#41;^T$)

[//]: # (- $J_{lat}&#40;x_{lat}&#41;&#40;t&#41; = \int_0^{t_h} w_dx_{lat}^{&#40;0&#41;}&#40;t&#41;^2 + w_{\theta}&#40;x_{lat}^{&#40;1&#41;}&#40;t&#41; - \theta_{\Gamma}&#40;t&#41;&#41;^2 + w_{\kappa}x_{lat}^{&#40;2&#41;}&#40;t&#41;^2 + w_{\dot{\kappa}}x_{lat}^{&#40;3&#41;}&#40;t&#41;^2$)

[//]: # (- we parametrized the weights, so they can be dependent on the velocity or current traffic scenario)

[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (# Scenario Simulation)

[//]: # ()
[//]: # (- Reverse-engineered proprietary format)

[//]: # (  - `$ rostopic list; rostopic info <?>; rosmsg info <?>; roscd <?>`)

[//]: # (  - Used Python and Pandas to more efficiently study XML annotations format)

[//]: # (- Translated CommonRoad scenarios in Atlas ROS messages)

[//]: # (  - Heavily used Adaptor pattern for object translation)

[//]: # (  - Used a variation of the Builder pattern for the XML annotations)

[//]: # ()
[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (# Differences between Atlas and CommonRoad)

[//]: # ()
[//]: # (- In Atlas)

[//]: # (  - A map message defines the road network)

[//]: # (    - Road sections with lanes ordered from right to left; Boundaries between)

[//]: # (    - Lanes with front and back gradients)

[//]: # (    - Traffic lights control **beginning** of lanes)

[//]: # (    - Intersections aren't explicitly modeled)

[//]: # (  - An XML annotations message defines everything else)

[//]: # (    - Speed limits, traffic lights, road signs and priorities)

[//]: # (- In CommonRoad - [XML format specification]&#40;https://gitlab.lrz.de/tum-cps/commonroad-scenarios/-/blob/master/documentation/XML_commonRoad_2020a.pdf&#41;)

[//]: # (    - Lanelets with left and right neighbours, predecessors and successors)

[//]: # (    - Intersections)

[//]: # (    - Traffic lights control **end** of lanelets; Include direction)

[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (<!-- _class: uncentered white -->)

[//]: # (![bg]&#40;./media/demo/scenario-demo.png&#41;)

[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (# Scenario Creation &#40;Old&#41;)

[//]: # ()
[//]: # (<!-- _class: uncentered -->)

[//]: # ()
[//]: # (![height:500px]&#40;./media/crdesigner-old.png&#41;)

[//]: # ()
[//]: # (<!-- No planning problem creation. Used notebooks. -->)

[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (# Scenario Creation &#40;New&#41;)

[//]: # ()
[//]: # (<!-- _class: uncentered -->)

[//]: # ()
[//]: # (![height:500px]&#40;./media/crdesigner-new.png&#41;)

[//]: # ()
[//]: # (<!-- Now has planning problem creation. -->)

[//]: # (<!-- Would probably be developed further. -->)

[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (# Key Ideas on Soft Obstacles)

[//]: # ()
[//]: # (- Instead of removing colliding sets, store them in a new *class* of reachability)

[//]: # (  - Easy: Note which obstacles a set has collided with, only extend)

[//]: # (  - Hard: Repartition across *classes*, represent collisions via boolean algebra)

[//]: # (      $\mathcal{O}_1 \land &#40;\mathcal{O}_2 \lor \mathcal{O}_3&#41;$)

[//]: # (- Integrate into driving corridor extraction)

[//]: # (  - Convert the problem of finding a *safe* trajectory into a graph search problem)

[//]: # (  - Might benefit from existing research, such as finding shortest paths for transportation of dangerous goods)

[//]: # ()
[//]: # (---)

[//]: # ()
[//]: # (# Key Ideas on Soft Obstacles)

[//]: # ()
[//]: # (> Another possibility to assess the risk of a situation)

[//]: # (is to compute the drivable area for an uncertain prediction)

[//]: # (with probabilistic occupancies with different level sets of)

[//]: # (probability to determine at which level a collision cannot be)

[//]: # (avoided anymore.)

[//]: # (<!-- _footer: 'Söntges, S. and Althoff, M., 2017. Computing the drivable area of autonomous road vehicles in dynamic road scenes. IEEE Transactions on Intelligent Transportation Systems, 19&#40;6&#41;, pp.1855-1866.)

[//]: # (' -->)
