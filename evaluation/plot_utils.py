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
from operator import itemgetter, attrgetter
from pathlib import Path
from typing import TYPE_CHECKING, Union, List, Tuple

from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.visualization.mp_renderer import MPRenderer

if TYPE_CHECKING:
    from geometry_msgs.msg import Pose
    from nav_msgs.msg import Odometry

    VectorLike = Union[List[float], np.ndarray]


class Experiment:
    def __init__(self, bag_file: str, cmap: str = 'viridis', wheelbase_length: float = 2.709):
        if not Path(bag_file).exists():
            raise FileNotFoundError('Given ROS bag file does not exist!')

        bag = rosbag.Bag(bag_file)
        message_stream = bag.read_messages(['/analytics/planning_step'])
        message_getter = itemgetter(1)
        self.messages = list(map(message_getter, message_stream))

        first_lon_plan_request = self.messages[0].longitudinal_plan_request
        self.T = first_lon_plan_request.T
        self.dt = first_lon_plan_request.dt

        self.cmap = mpl.colormaps[cmap]
        self.wheelbase_length = wheelbase_length

    def plot_plan_evolution(self, scenario_path: str, figsize: Tuple[int, int], fontsize: int):
        """
        Plots the driven trajectories and all planned trajectories
        along the way on top of the given CommonRoad scenario.
        Uses *rear axle* as reference point, as usual.
        """
        # plot scenario
        self._draw_scenario(scenario_path, 0, figsize, fontsize)

        # plot planned paths over time
        planned_trajectories = [
            [
                step.pose
                for step in message.trajectory.trajectory
            ]
            for message in self.messages
        ]
        for i, trajectory in enumerate(planned_trajectories):
            progression = (i+1) / len(planned_trajectories)
            color = self.cmap(progression)
            self._plot_trajectory(trajectory, color=color)

        # plot driven path
        driven_trajectory = [
            message.odom.pose.pose
            for message in self.messages
        ]
        self._plot_trajectory(driven_trajectory, linewidth=5, color='black', linestyle=':')

        plt.show()

    def plot_lon_plan(self, timestep: int):
        """
        Plots the constraints and solution of the
        longitudinal planning problem.
        Also plots the rear resulting velocities,
        which are different due to the transformation
        from curvilienar to euclidean coordinates.
        """
        step = self.messages[timestep]
        time = timestep*self.dt + np.arange(self.T+1)*self.dt
        constraints = step.longitudinal_plan_request
        dynamics = step.longitudinal_plan_response

        ##########
        # Position

        # Plan
        plt.plot(time, dynamics.positions, label='planned')
        plt.xlabel('time (s)')
        plt.ylabel(r'position $\zeta$ ($m$)')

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
        plt.plot(time, dynamics.velocities, label='planned')
        plt.xlabel('time (s)')
        plt.ylabel('longitudinal velocity ($m/s$)')

        # Constraints
        v_max = np.repeat(constraints.v.max, self.T+1)
        v_min = np.repeat(constraints.v.min, self.T+1)
        v_target = np.repeat(constraints.v_ref, self.T+1)
        plt.plot(time, v_max, label='max', linestyle='--')
        plt.plot(time, v_min, label='min', linestyle='--')
        plt.plot(time, v_target, label='target', linestyle=':')

        plt.legend()
        plt.show()

        ##############
        # Acceleration

        # Plan
        plt.plot(time, dynamics.accelerations, label='planned')
        plt.xlabel('time (s)')
        plt.ylabel('longitudinal acceleration ($m/s^2$)')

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
        plt.xlabel('time (s)')
        plt.ylabel('longitudinal jerk ($m/s^3$)')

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
        plt.xlabel('time (s)')
        plt.ylabel('longitudinal jounce ($m/s^4$)')
        plt.show()

        #################
        # Real velocities

        real_velocities = [
            self._get_rear_axle_velocity(
                np.linalg.norm(attrgetter('x', 'y')(point.velocity.linear)),
                point.velocity.angular.z,
            )
            for point in step.trajectory.trajectory
        ]
        plt.plot(time, real_velocities, label='planned')
        plt.xlabel('time (s)')
        plt.ylabel('total velocity ($m/s$)')

        plt.plot(time, v_target, label='target', linestyle=':')

        plt.legend()
        plt.show()

    def plot_lat_plan(self, timestep: int):
        """
        Plots the constraints and solution of the
        lateral planning problem.
        """
        step = self.messages[timestep]
        time = timestep*self.dt + np.arange(self.T+1)*self.dt
        constraints = step.lateral_plan_request
        dynamics = step.lateral_plan_response

        ##########
        # Position

        # Plan
        plt.plot(time, dynamics.positions, label='planned')
        plt.xlabel('time (s)')
        plt.ylabel(r'lateral position $\eta$ ($m$)')

        # Constraints
        d_max = [d.max for d in constraints.d]
        d_min = [d.min for d in constraints.d]
        plt.plot(time, d_max, label='max', linestyle='--')
        plt.plot(time, d_min, label='min', linestyle='--')

        # Target is always 0 (on reference path)
        plt.plot(time, np.zeros(self.T+1), label='target', linestyle=':')

        plt.legend()
        plt.show()

        #############
        # Orientation

        plt.plot(time, dynamics.orientations, label='planned')
        plt.xlabel('time (s)')
        plt.ylabel('orientation (rad)')

        # Reference
        reference_orientations = constraints.theta_gamma
        plt.plot(time, reference_orientations, label='reference', linestyle=':')

        plt.legend()
        plt.show()

        ###########
        # Curvature

        plt.plot(time, dynamics.curvatures, label='planned')
        plt.xlabel('time (s)')
        plt.ylabel(r'curvature $\kappa$ (rad/s)')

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
        plt.xlabel('time (s)')
        plt.ylabel(r'curvature rate $\dot{\kappa}$ ($rad/s^2$)')

        # Constraints
        dk_max = np.repeat(constraints.d_kappa.max, self.T+1)
        dk_min = np.repeat(constraints.d_kappa.min, self.T+1)
        plt.plot(time, dk_max, label='max', linestyle='--')
        plt.plot(time, dk_min, label='min', linestyle='--')

        plt.legend()
        plt.show()

        ################
        # Curvature rate rate

        plt.plot(time, dynamics.d_curvatures, label='planned')
        plt.xlabel('time (s)')
        plt.ylabel(r'curvature rate rate $\ddot{\kappa}$ ($rad/s^2$)')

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
        time = timestep_from*self.dt + np.arange(1, timestep_to - timestep_from)*self.dt

        planned_next_velocities = [
            self._get_rear_axle_velocity(
                np.linalg.norm(attrgetter('x', 'y')(message.trajectory.trajectory[1].velocity.linear)),
                message.trajectory.trajectory[1].velocity.angular.z,
            )
            if message.trajectory.trajectory else None
            for message in self.messages[timestep_from:timestep_to-1]
        ]
        plt.plot(time, planned_next_velocities, label='planned')
        plt.xlabel('time (s)')
        plt.ylabel('velocity ($m/s$)')

        target_velocities = [
            message.longitudinal_plan_request.v_ref
            if message.trajectory.trajectory else None
            for message in self.messages[timestep_from+1:timestep_to]
        ]
        plt.plot(time, target_velocities, label='target', linestyle=':')

        initial_planning_velocities = [
            message.longitudinal_plan_request.v_initial
            if message.trajectory.trajectory else None
            for message in self.messages[timestep_from+1:timestep_to]
        ]
        plt.plot(time, initial_planning_velocities, label='initial longitudinal', linestyle='--')

        observed_next_velocities = [
            self._get_rear_axle_velocity(
                np.linalg.norm(attrgetter('x', 'y')(message.odom.twist.twist.linear)),
                message.odom.twist.twist.angular.z,
            )
            for message in self.messages[timestep_from+1:timestep_to]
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

        # NOTE: I compared these distances to the ones travelled by curvilinear_vel * dt
        #       and euclidean_vel * dt, they were very close (1e-4 maximum deviation)
        curvilinear_dist = np.array([
            message.longitudinal_plan_response.positions[1] - message.longitudinal_plan_response.positions[0]
            if message.trajectory.trajectory else 0
            for message in self.messages[timestep_from:timestep_to]
        ])
        euclidean_dist = np.array([
            np.linalg.norm(
                self._get_rear_axle_position(message.trajectory.trajectory[1].pose)
                - self._get_rear_axle_position(message.trajectory.trajectory[0].pose)
            )
            if message.trajectory.trajectory else 0
            for message in self.messages[timestep_from:timestep_to]
        ])
        angle = np.array([
            message.lateral_plan_response.orientations[1] - message.lateral_plan_response.orientations[0]
            if message.trajectory.trajectory else 0
            for message in self.messages[timestep_from:timestep_to]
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

        plt.plot(time, diff_ratio, color='gray', linewidth=0.5)
        plt.ylabel('Ratio of driven to longitudinal curvilinear distance', color='gray')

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

        time = timestep_from*self.dt + np.arange(1, timestep_to - timestep_from)*self.dt

        planned_next_curvatures = [
            message.lateral_plan_response.curvatures[1] if message.trajectory.trajectory else None
            for message in self.messages[timestep_from:timestep_to-1]

        ]
        plt.plot(time, planned_next_curvatures, label='planned')
        plt.xlabel('time (s)')
        plt.ylabel('curvature ($rad/s$)')

        observed_next_curvatures = [
            self._get_rear_axle_curvature(message.odom)
            for message in self.messages[timestep_from+1:timestep_to]
        ]
        plt.plot(time, observed_next_curvatures, label='observed')

        plt.legend()
        plt.show()

    def get_planning_frequency_statistics(self) -> 'pd.DataFrame':
        """
        Returns
        -------
        pd.DataFrame
            Statistics on the elapsed time between plans based
            on the odometry messages.
        """
        times = np.array([
            message.odom.header.stamp
            for message in self.messages
        ])
        diffs = times[1:] - times[:-1]
        diff_millis = [diff.to_nsec() * 1e-6 for diff in diffs]

        return pd.Series(diff_millis).describe()

    @classmethod
    def _draw_scenario(
            cls,
            path: str,
            time_step: int,
            figsize: Tuple[int, int],
            fontsize: int):
        """
        Draws the scenario at the given time_step via CommonRoad-IO.
        """
        scenario, planning_problem_set = CommonRoadFileReader(path).open()

        rnd = MPRenderer(figsize=figsize)
        rnd.draw_params.time_begin = time_step
        scenario.draw(rnd)
        rnd.render()

        plt.xticks(fontsize=fontsize)
        plt.yticks(fontsize=fontsize)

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

    def _get_rear_axle_position(self, pose: 'Pose') -> np.ndarray:
        """
        Returns
        -------
        np.ndarray
            A 3D vector of the rear axle position corresponding
            to the given front axle position and orientation.
        """
        position_vector = attrgetter('x', 'y', 'z')(pose.position)
        vector_to_rear = self._quat_rotate(
            [-self.wheelbase_length, 0, 0],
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
