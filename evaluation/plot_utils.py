"""
Provides functionality for plotting scenarios/experiments
recorded in a ROS bag file via the ./record.sh bash script.
Use the Experiment class and its methods.
"""

import rosbag
import matplotlib.pyplot as plt
import matplotlib as mpl
import numpy as np
import pandas as pd
import tf
import genpy
from operator import itemgetter, attrgetter
from pathlib import Path
from typing import TYPE_CHECKING, Union, List, Tuple, Optional
from contextlib import contextmanager

# Drawing scenarios
from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.visualization.mp_renderer import MPRenderer

# Drawing ego vehicle
from commonroad.geometry.shape import Rectangle
from commonroad.scenario.obstacle import StaticObstacle, ObstacleType
from commonroad.scenario.state import InitialState

if TYPE_CHECKING:
    from geometry_msgs.msg import Pose
    from nav_msgs.msg import Odometry

    VectorLike = Union[List[float], np.ndarray]


class Experiment:
    def __init__(
            self,
            bag_file: str,
            scenario_path: str,
            scenario_start: int = 0,
            scenario_figsize: Tuple[int, int] = (20, 3),
            scenario_fontsize: int = 18,
            cmap: str = 'viridis',
            wheelbase_length: float = 2.709,
    ):
        if not Path(bag_file).exists():
            raise FileNotFoundError('Given ROS bag file does not exist!')

        bag = rosbag.Bag(bag_file)
        self.planning_steps = self._read_topic_from_bag('/analytics/planning_step', bag)
        self.odoms = self._read_topic_from_bag('/odom', bag)

        if self.planning_steps:
            first_lon_plan_request = self.planning_steps[0].longitudinal_plan_request
            self.T = first_lon_plan_request.T
            self.dt = first_lon_plan_request.dt

        self.scenario_path = scenario_path
        self.scenario_start = scenario_start
        self.scenario_figsize = scenario_figsize
        self.scenario_fontsize = scenario_fontsize
        self.cmap = mpl.colormaps[cmap]
        self.wheelbase_length = wheelbase_length

        # Set global larger font size
        mpl.rcParams.update({'font.size': self.scenario_fontsize})

    @contextmanager
    def with_font_size(self, size):
        current = self.scenario_fontsize
        self.scenario_fontsize = size
        mpl.rcParams.update({'font.size': self.scenario_fontsize})
        yield
        self.scenario_fontsize = current
        mpl.rcParams.update({'font.size': self.scenario_fontsize})

    def plot_plan_evolution(self):
        """
        Plots the driven trajectories and all planned trajectories
        along the way on top of the given CommonRoad scenario.
        Uses *rear axle* as reference point, as usual.
        """
        self._assert_planning_steps()

        # plot scenario
        self._draw_scenario(0)

        # plot planned paths over time
        planned_trajectories = [
            [
                step.pose
                for step in message.trajectory.trajectory
            ]
            for message in self.planning_steps
        ]
        for i, trajectory in enumerate(planned_trajectories):
            progression = (i+1) / len(planned_trajectories)
            color = self.cmap(progression)
            self._plot_trajectory(trajectory, color=color)

        # plot driven path
        driven_trajectory = [
            message.odom.pose.pose
            for message in self.planning_steps
        ]
        self._plot_trajectory(driven_trajectory, linewidth=5, color='black', linestyle=':')

    def plot_plan_at_step(self, time_step: int):
        """
        Plots the planned path at the given discrete time step,
        as well as the reference and entire driven path.
        """
        step = self.planning_steps[time_step]
        odom = step.odom

        # Time can shift, compute real scenario dt based on time since first step
        initial_step = self.planning_steps[0]
        time_passed = step.odom.header.stamp - initial_step.odom.header.stamp
        discrete_step = int(time_passed.to_sec() / self.dt)
        self._draw_scenario(discrete_step, ego_odom=odom)

        plt.plot(*zip(*[
            [p.x, p.y]
            for p in step.reference_path
        ]), zorder=999, label='reference', linestyle=':')

        self._plot_trajectory(
            [
                point.pose
                for point in step.trajectory.trajectory
            ],
            label='planned',
            linestyle='-',
            linewidth=2,
        )

        self._plot_trajectory(
            [
                odom.pose.pose
                for odom in self.odoms
            ],
            label='driven',
            linestyle='-.',
        )

        plt.legend(fontsize=self.scenario_fontsize).set_zorder(99)

    def plot_velocity_and_derivatives(self, timestep: int):
        self._assert_planning_steps()

        step = self.planning_steps[timestep]
        time = timestep*self.dt + np.arange(self.T+1)*self.dt
        dynamics = step.longitudinal_plan_response
        constraints = step.longitudinal_plan_request

        plt.xlabel('time [s]')

        # Velocity
        plt.plot(time, dynamics.velocities, label='velocity [$m/s$]')

        v_target = np.repeat(constraints.v_ref, self.T+1)
        plt.plot(time, v_target, label='target velocity [$m/s$]', linestyle=':')

        # Acceleration
        plt.plot(time, dynamics.accelerations, label='acceleration [$m/s^2$]', linestyle='--')

        # Jerk
        plt.plot(time, dynamics.jerks, label='jerk [$m/s^3$]', linestyle='-.')

        plt.legend()
        plt.show()

    def plot_lon_plan(self, timestep: int):
        """
        Plots the constraints and solution of the
        longitudinal planning problem.
        Also plots the rear resulting velocities,
        which are different due to the transformation
        from curvilienar to cartesian coordinates.
        """
        self._assert_planning_steps()

        step = self.planning_steps[timestep]
        time = timestep*self.dt + np.arange(self.T+1)*self.dt
        constraints = step.longitudinal_plan_request
        dynamics = step.longitudinal_plan_response

        ##########
        # Position

        # Plan
        plt.plot(time, dynamics.positions, label='planned')
        plt.xlabel('time [s]')
        plt.ylabel(r'longitudinal position [$m$]')

        # Constraints
        s_max = [s.max for s in constraints.s]
        s_min = [s.min for s in constraints.s]
        plt.plot(time, s_max, label='max', linestyle='--')
        plt.plot(time, s_min, label='min', linestyle='--')

        plt.legend()
        plt.show()

        ##########
        # Velocity

        # Plan
        plt.plot(time, dynamics.velocities, label='planned longitudinal')
        plt.xlabel('time [s]')
        plt.ylabel('velocity [$m/s$]')

        # Constraints
        v_max = np.repeat(constraints.v.max, self.T+1)
        v_min = np.repeat(constraints.v.min, self.T+1)
        v_target = np.repeat(constraints.v_ref, self.T+1)
        plt.plot(time, v_max, label='max', linestyle='--')
        plt.plot(time, v_min, label='min', linestyle='--')
        plt.plot(time, v_target, label='target', linestyle=':')

        real_velocities = [
            self._get_rear_axle_velocity(
                np.linalg.norm(attrgetter('x', 'y')(point.velocity.linear)),
                point.velocity.angular.z,
            )
            for point in step.trajectory.trajectory
        ]
        plt.plot(time[:len(real_velocities)], real_velocities, label='planned cartesian', linestyle='-.')

        plt.legend()
        plt.show()

        ##############
        # Acceleration

        # Plan
        plt.plot(time, dynamics.accelerations, label='planned')
        plt.xlabel('time [s]')
        plt.ylabel('longitudinal acceleration [$m/s^2$]')

        # Constraints
        a_max = np.repeat(constraints.a.max, self.T+1)
        a_min = np.repeat(constraints.a.min, self.T+1)
        plt.plot(time, a_max, label='max', linestyle='--')
        plt.plot(time, a_min, label='min', linestyle='--')

        plt.legend()
        plt.show()

        ######
        # Jerk

        # Plan
        plt.plot(time, dynamics.jerks, label='planned')
        plt.xlabel('time [s]')
        plt.ylabel('longitudinal jerk [$m/s^3$]')

        # Constraints
        j_max = np.repeat(constraints.j, self.T+1)
        j_min = np.repeat(-constraints.j, self.T+1)
        plt.plot(time, j_max, label='max', linestyle='--')
        plt.plot(time, j_min, label='min', linestyle='--')

        plt.legend()
        plt.show()

        ########
        # Jounce - input
        plt.plot(time[:-1], dynamics.jounces)
        plt.xlabel('time [s]')
        plt.ylabel('longitudinal jounce [$m/s^4$]')

        plt.show()

    def plot_curvature_and_derivatives(self, timestep: int):
        """
        Plots the constraints and solution of the
        lateral planning problem.
        """
        self._assert_planning_steps()

        step = self.planning_steps[timestep]
        time = timestep*self.dt + np.arange(self.T+1)*self.dt
        constraints = step.lateral_plan_request
        dynamics = step.lateral_plan_response

        plt.xlabel('time [s]')

        # Curvature
        plt.plot(time, dynamics.curvatures, label=r'curvature $\kappa$ [$\frac{1}{m}$]')

        # Curvature rate
        plt.plot(time, dynamics.d_curvatures, label=r'curvature rate $\dot{\kappa}$ [$\frac{1}{m s}$]', linestyle='--')

        plt.legend()
        plt.show()

    def plot_lat_plan(self, timestep: int, until: int = -1):
        """
        Plots the constraints and solution of the
        lateral planning problem.
        """
        self._assert_planning_steps()

        step = self.planning_steps[timestep]
        time = timestep*self.dt + np.arange(self.T+1)*self.dt
        constraints = step.lateral_plan_request
        dynamics = step.lateral_plan_response

        ##########
        # Position

        # Plan
        plt.plot(time, dynamics.positions, label='planned')
        plt.xlabel('time [s]')
        plt.ylabel(r'lateral position [$m$]')

        # Constraints
        d_max = [d.max for d in constraints.d]
        d_min = [d.min for d in constraints.d]
        plt.plot(time[:until], d_max[:until], label='max', linestyle='--')
        plt.plot(time[:until], d_min[:until], label='min', linestyle='--')

        # Target is always 0 (on reference path)
        plt.plot(time, np.zeros(self.T+1), label='target', linestyle=':')

        plt.legend()
        plt.show()

        #############
        # Orientation

        plt.plot(time, dynamics.orientations, label='planned')
        plt.xlabel('time [s]')
        plt.ylabel('orientation [rad]')

        # Reference
        reference_orientations = constraints.theta_gamma
        plt.plot(time, reference_orientations, label='reference', linestyle=':')

        plt.legend()
        plt.show()

        ###########
        # Curvature

        plt.plot(time, dynamics.curvatures, label='planned')
        plt.xlabel('time [s]')
        plt.ylabel(r'curvature $\kappa$ [$\frac{1}{m}$]')

        # Constraints
        k_max = [k.max for k in constraints.kappa]
        k_min = [k.min for k in constraints.kappa]
        plt.plot(time, k_max, label='max', linestyle='--')
        plt.plot(time, k_min, label='min', linestyle='--')

        plt.legend()
        plt.show()

        ################
        # Curvature rate

        plt.plot(time, dynamics.d_curvatures, label='planned')
        plt.xlabel('time [s]')
        plt.ylabel(r'curvature rate $\dot{\kappa}$ [$\frac{1}{m s}$]')

        # Constraints
        dk_max = np.repeat(constraints.d_kappa.max, self.T+1)
        dk_min = np.repeat(constraints.d_kappa.min, self.T+1)
        plt.plot(time, dk_max, label='max', linestyle='--')
        plt.plot(time, dk_min, label='min', linestyle='--')

        plt.legend()
        plt.show()

        ################
        # Curvature rate rate

        plt.plot(time[:-1], dynamics.dd_curvatures, label='planned')
        plt.xlabel('time [s]')
        plt.ylabel(r'curvature rate rate $\ddot{\kappa}$ [$\frac{1}{m s^2}$]')

        plt.show()

    def plot_lon_plan_following_and_evolution(
            self,
            timestep_from: int,
            timestep_to: int,
            plot_distance_mismatch: bool = False,
    ):
        """
        On each planning cycle, plots the planned and observed
        velocity for the next discrete time step.
        The plot shows the true velocity over time
        as well as how much disturbance/noise in the form of
        acceleration/deceleration the planner adds at each time step.
        """
        self._assert_planning_steps()

        time = timestep_from*self.dt + np.arange(1, timestep_to - timestep_from)*self.dt

        planned_next_velocities = [
            self._get_rear_axle_velocity(
                np.linalg.norm(attrgetter('x', 'y')(message.trajectory.trajectory[1].velocity.linear)),
                message.trajectory.trajectory[1].velocity.angular.z,
            )
            if message.trajectory.trajectory else None
            for message in self.planning_steps[timestep_from:timestep_to - 1]
        ]
        plt.plot(time, planned_next_velocities, label='planned')
        plt.xlabel('time [s]')
        plt.ylabel('velocity [$m/s$]')

        target_velocities = [
            message.longitudinal_plan_request.v_ref
            if message.trajectory.trajectory else None
            for message in self.planning_steps[timestep_from + 1:timestep_to]
        ]
        plt.plot(time, target_velocities, label='target', linestyle=':')

        initial_planning_velocities = [
            message.longitudinal_plan_request.v_initial
            if message.trajectory.trajectory else None
            for message in self.planning_steps[timestep_from + 1:timestep_to]
        ]
        plt.plot(time, initial_planning_velocities, label='initial longitudinal', linestyle='--')

        observed_next_velocities = [
            self._get_rear_axle_velocity(
                np.linalg.norm(attrgetter('x', 'y')(message.odom.twist.twist.linear)),
                message.odom.twist.twist.angular.z,
            )
            for message in self.planning_steps[timestep_from + 1:timestep_to]
        ]
        plt.plot(time, observed_next_velocities, label='observed', linestyle='-.')

        plt.legend()

        if plot_distance_mismatch:
            plt.twinx()
            self._plot_distance_mismatch(timestep_from, timestep_to)

        plt.show()

    def _plot_distance_mismatch(
            self,
            timestep_from: int,
            timestep_to: int,
    ):
        """
        Plots the ratio between real travelled distance and
        longitudinal curvilinear distance, computed from the
        first two trajectory points at each planning step.
        The plot explains the rapid decelerations planned when
        the vehicle is cutting a corner.
        """
        time = timestep_from*self.dt + np.arange(timestep_to - timestep_from)*self.dt

        curvilinear_dist = np.array([
            message.longitudinal_plan_response.positions[1] - message.longitudinal_plan_response.positions[0]
            if message.trajectory.trajectory else 0
            for message in self.planning_steps[timestep_from:timestep_to]
        ])
        euclidean_dist = np.array([
            np.linalg.norm(
                self._get_rear_axle_position(message.trajectory.trajectory[1].pose)
                - self._get_rear_axle_position(message.trajectory.trajectory[0].pose)
            )
            if message.trajectory.trajectory else 0
            for message in self.planning_steps[timestep_from:timestep_to]
        ])
        angle = np.array([
            message.lateral_plan_response.orientations[1] - message.lateral_plan_response.orientations[0]
            if message.trajectory.trajectory else 0
            for message in self.planning_steps[timestep_from:timestep_to]
        ])
        angle[angle < -np.pi] += 2*np.pi
        angle[angle >= np.pi] -= 2*np.pi

        distance = euclidean_dist  # fallback when angle is 0
        ne0 = angle != 0  # not equal 0 mask
        distance[ne0] = (
                euclidean_dist[ne0] / (2 * np.sin(angle[ne0] / 2))  # radius
                * angle[ne0]
        )

        # Prevent division by zero for points where the planning failed
        # Points will be removed later
        curvilinear_dist[curvilinear_dist == 0] = 1

        # Compute difference ratio
        diff_ratio = distance / curvilinear_dist

        # Remove points for which planning failed. See fallbacks above
        diff_ratio[euclidean_dist == 0] = None

        plt.plot(time, diff_ratio, color='purple', linewidth=0.5)
        plt.ylabel('driven/longitudinal distance', color='purple')

    def plot_lat_plan_following_and_evolution(
            self,
            timestep_from: int,
            timestep_to: int,
    ):
        """
        On each planning cycle, plots the planned and observed
        curvature for the next discrete time step.
        The plot shows the true curvature over time
        as well as how much disturbance/noise the planner
        adds at each time step.
        """
        self._assert_planning_steps()

        time = timestep_from*self.dt + np.arange(1, timestep_to - timestep_from)*self.dt

        planned_next_curvatures = [
            message.lateral_plan_response.curvatures[1] if message.trajectory.trajectory else None
            for message in self.planning_steps[timestep_from:timestep_to - 1]

        ]
        plt.plot(time, planned_next_curvatures, label='planned')
        plt.xlabel('time [s]')
        plt.ylabel(r'curvature [$\frac{1}{m}$]')

        observed_next_curvatures = [
            self._get_rear_axle_curvature(message.odom)
            for message in self.planning_steps[timestep_from + 1:timestep_to]
        ]
        plt.plot(time, observed_next_curvatures, label='observed')

        plt.legend()
        plt.show()

    def get_performance_statistics(self) -> 'pd.DataFrame':
        """
        Returns
        -------
        pd.DataFrame
            Containing statistic on elapsed planning performance from message stamps
        """
        self._assert_planning_steps()

        times = np.array([
            (
                message.reach_analysis_start_stamp,
                message.reach_analysis_end_stamp,
                message.longitudinal_plan_request.stamp,
                message.longitudinal_plan_response.stamp,
                message.lateral_plan_request.stamp,
                message.lateral_plan_response.stamp,
                message.total_end_stamp
            )
            for message in self.planning_steps
            if message.trajectory.trajectory
        ])

        elapsed_times = pd.DataFrame(
            np.diff(times, axis=1),
            columns=['reachability', '_', 'lon_plan', '_', 'lat_plan', '_']
        )
        elapsed_times['total'] = elapsed_times.sum(axis=1)
        elapsed_times = elapsed_times.drop(columns=['_'])
        # timestamps are in nanoseconds, convert to seconds
        elapsed_seconds = elapsed_times * 1e-9

        return elapsed_seconds.describe()

    def plot_motion_metrics_from_odom(self, first=10, last=-20, sample_every=10):
        """
        Plots the evolution of curvature and velocity, as well as their derivatives,
        over time by using the /odom topic as source of truth.

        Parameters
        ----------
        first
            odometry message index to take
        last
            odometry message index to take, also accepts negative indices.
        sample_every
            configures the n for which every n-th odometry message is used in the plot. Reduces noise.
        """
        self._assert_odom()

        odoms = [
            odom
            for i, odom in enumerate(self.odoms[first:last])
            if i % sample_every == 0
        ]

        initial_time = self.odoms[0].header.stamp.to_sec()
        times = np.array([
            odom.header.stamp.to_sec() - initial_time
            for odom in odoms
        ])
        times -= first*0.01  # Odometry data published at 100Hz

        #############
        # Orientations
        orientations = [
            tf.transformations.euler_from_quaternion(attrgetter('x', 'y', 'z', 'w')(odom.pose.pose.orientation))[2]
            for odom in odoms
        ]
        plt.plot(times, orientations)
        plt.xlabel('time [s]')
        plt.ylabel('orientation [rad]')
        plt.show()

        ##########################
        # Curvatures & derivatives

        curvatures = [
            self._get_rear_axle_curvature(odom)
            for odom in odoms
        ]
        plt.plot(times, curvatures)
        plt.xlabel('time [s]')
        plt.ylabel(r'curvature [$\frac{1}{m}$]')
        plt.show()

        curvature_rate_times, curvature_rates = self._get_derivative(times, curvatures)
        plt.plot(curvature_rate_times, curvature_rates)
        plt.xlabel('time [s]')
        plt.ylabel(r'curvature rate [$\frac{1}{m s}$]')
        plt.show()

        curvature_rate_rate_times, curvature_rate_rates = self._get_derivative(curvature_rate_times, curvature_rates)
        plt.plot(curvature_rate_rate_times, curvature_rate_rates)
        plt.xlabel('time [s]')
        plt.ylabel(r'curvature rate rate [$\frac{1}{m s^2}$]')
        plt.show()

        ##########################
        # Velocities & derivatives

        velocities = np.array([
            self._get_rear_axle_velocity(
                np.linalg.norm(attrgetter('x', 'y')(odom.twist.twist.linear)),
                odom.twist.twist.angular.z,
            )
            for odom in odoms
        ])
        plt.plot(times, velocities)
        plt.xlabel('time [s]')
        plt.ylabel('velocity [$m/s$]')
        plt.show()

        acceleration_times, accelerations = self._get_derivative(times, velocities)
        plt.plot(acceleration_times, accelerations)
        plt.xlabel('time [s]')
        plt.ylabel('acceleration [$m/s^2$]')
        plt.show()

        jerk_times, jerks = self._get_derivative(acceleration_times, accelerations)
        plt.plot(jerk_times, jerks)
        plt.xlabel('time [s]')
        plt.ylabel('jerk [$m/s^3$]')
        plt.show()

    def _draw_scenario(
            self,
            time_step: int,
            ego_odom: Optional['Odometry'] = None,
    ):
        """
        Draws the scenario at the given time_step via CommonRoad-IO.
        """
        scenario, planning_problem_set = CommonRoadFileReader(self.scenario_path).open()

        rnd = MPRenderer(figsize=self.scenario_figsize)
        rnd.draw_params.time_begin = time_step + self.scenario_start

        if ego_odom:
            ego_vehicle = self._get_ego_obstacle(ego_odom, scenario.generate_object_id())
            scenario.add_objects(ego_vehicle)

        scenario.draw(rnd)
        rnd.render()

        plt.xticks(fontsize=self.scenario_fontsize)
        plt.yticks(fontsize=self.scenario_fontsize)
        plt.xlabel('x [m]', fontsize=self.scenario_fontsize)
        plt.ylabel('y [m]', fontsize=self.scenario_fontsize)

    def _get_ego_obstacle(self, odom: 'Odometry', id_: int) -> 'StaticObstacle':
        """
        Returns
        -------
        StaticObstacle
            the ego vehicle at the given pose as a static obstacle
        """
        _, _, yaw = tf.transformations.euler_from_quaternion(attrgetter('x', 'y', 'z', 'w')(odom.pose.pose.orientation))
        return StaticObstacle(
            obstacle_id=id_,
            obstacle_type=ObstacleType.CAR,
            obstacle_shape=Rectangle(width=1.820, length=4.774),
            initial_state=InitialState(
                position=self._get_center_position(odom.pose.pose)[:-1],
                orientation=yaw,
            ),
        )

    def _plot_trajectory(
            self,
            poses: 'List[Pose]',
            **kwargs,
    ):
        """
        Plots the given trajectory of poses of the front axle
        as poses on the rear axle.
        """
        if poses:
            x, y, _ = zip(*map(self._get_rear_axle_position, poses))
            plt.plot(x, y, zorder=99, **kwargs)

    def _get_center_position(self, pose: 'Pose') -> np.ndarray:
        """
        Returns
        -------
        np.ndarray
            A 3D vector of the center position corresponding
            to the given front axle position and orientation.
        """
        return self._get_rear_offset_position(pose, 0.5)

    def _get_rear_axle_position(self, pose: 'Pose') -> np.ndarray:
        """
        Returns
        -------
        np.ndarray
            A 3D vector of the rear axle position corresponding
            to the given front axle position and orientation.
        """
        return self._get_rear_offset_position(pose, 1)

    def _get_rear_offset_position(self, pose: 'Pose', offset: float) -> np.ndarray:
        """
        Returns
        -------
        np.ndarray
            A 3D vector of an offset position towards
            the rear of the vehicle.
            Equals rear axle position for offset=1, center for offset=0.5.
        """
        position_vector = attrgetter('x', 'y', 'z')(pose.position)
        vector_to_rear = self._quat_rotate(
            [-offset * self.wheelbase_length, 0, 0],
            attrgetter('x', 'y', 'z', 'w')(pose.orientation),
        )
        return position_vector + vector_to_rear

    def _get_rear_axle_velocity(self, front_axle_center_point_velocity: float, yaw_rate: float):
        virtual_front_wheel_angle = 0

        if front_axle_center_point_velocity != 0:
            virtual_front_wheel_angle = np.arcsin((self.wheelbase_length * yaw_rate) / front_axle_center_point_velocity)

        return front_axle_center_point_velocity * np.cos(virtual_front_wheel_angle)

    def _get_rear_axle_curvature(self, odom: 'Odometry') -> float:
        yaw_rate = odom.twist.twist.angular.z
        linear_twist = odom.twist.twist.linear
        front_axle_center_point_velocity = np.linalg.norm([linear_twist.x, linear_twist.y])
        virtual_front_wheel_angle = 0

        if front_axle_center_point_velocity != 0:
            virtual_front_wheel_angle = np.arcsin((self.wheelbase_length * yaw_rate) / front_axle_center_point_velocity)
        rear_axle_center_point_curvature = np.tan(virtual_front_wheel_angle) / self.wheelbase_length

        return rear_axle_center_point_curvature

    @classmethod
    def _quat_rotate(cls, vector: 'VectorLike', rotation_quaternion: 'VectorLike'):
        """
        Rotates a given vector by the given ROS quaternion.

        Notes
        -----
        See https://answers.ros.org/question/196149/how-to-rotate-vector-by-quaternion-in-python/
        """
        quaternion_vector = list(vector)
        quaternion_vector.append(0.0)
        return tf.transformations.quaternion_multiply(
            tf.transformations.quaternion_multiply(rotation_quaternion, quaternion_vector),
            tf.transformations.quaternion_conjugate(rotation_quaternion)
        )[:3]

    @classmethod
    def _read_topic_from_bag(cls, topic: str, bag: 'rosbag.Bag'):
        message_stream = bag.read_messages([topic])
        message_getter = itemgetter(1)
        return list(map(message_getter, message_stream))

    @classmethod
    def _get_derivative(cls, x, y):
        """
        Computes the derivative of a given plot of x,y
        """
        dy = np.diff(y) / np.diff(x)
        new_x = (x[:-1] + x[1:]) / 2

        return new_x, dy

    def _assert_planning_steps(self):
        if not self.planning_steps:
            raise ValueError('Bag file does not contain any messages to /analytics/planning_step!')

    def _assert_odom(self):
        if not self.odoms:
            raise ValueError('Bag file does not contain any messages to /odom!')
