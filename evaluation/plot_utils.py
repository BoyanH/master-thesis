import rosbag
import matplotlib.pyplot as plt
import matplotlib as mpl
import numpy as np
import pandas as pd
import tf
from operator import itemgetter, attrgetter
from pathlib import Path

from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.visualization.mp_renderer import MPRenderer


class Experiment:
    def __init__(self, bag_file: str, cmap='viridis', wheelbase_length=2.709):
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

    def draw_plan_evolution(self, scenario_path, figsize, fontsize):
        """
        Plots the driven trajectories and all planned trajectories
        along the way on top of the given CommonRoad scenario.
        Uses *front axle* as reference point.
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

    def plot_lon_plan(self, timestep):
        """
        Plots the constraints and solution of the
        longitudinal planning problem.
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
        plt.ylabel('velocity ($m/s$)')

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
        plt.ylabel('acceleration ($m/s^2$)')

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
        plt.ylabel('jerk ($m/s^3$)')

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
        plt.ylabel('jounce ($m/s^4$)')
        plt.show()

    def plot_lat_plan(self, timestep):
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
        plt.ylabel(r'position $\eta$ ($m$)')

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

    def plot_lon_plan_following_and_evolution(self, timestep_from, timestep_to):
        """
        PID controller mostly follows plan quite nicely,
        but plan is evolving between iterations not smoothly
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

        observed_next_velocities = [
            self._get_rear_axle_velocity(
                np.linalg.norm(attrgetter('x', 'y')(message.odom.twist.twist.linear)),
                message.odom.twist.twist.angular.z,
            )
            for message in self.messages[timestep_from+1:timestep_to]
        ]
        plt.plot(time, observed_next_velocities, label='observed')

        target_velocities = [
            message.longitudinal_plan_request.v_ref
            if message.trajectory.trajectory else None
            for message in self.messages[timestep_from:timestep_to-1]
        ]
        plt.plot(time, target_velocities, label='target', linestyle=':')

        plt.legend()
        plt.show()

    def plot_lat_plan_following_and_evolution(self, timestep_from, timestep_to):
        """
        PID controller mostly follows plan quite nicely,
        but plan is evolving between iterations not smoothly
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

    def get_planning_frequency_statistics(self):
        """
        Returns
        -------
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
    def _draw_scenario(cls, path, time_step, figsize, fontsize):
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

    def _plot_trajectory(self, poses, **kwargs):
        """
        Plots the given trajectory of poses of the front axle
        as poses on the rear axle.
        """
        if poses:
            x, y, _ = zip(*map(self._get_rear_axle_position, poses))
            plt.plot(x, y, zorder=99, **kwargs)

    def _get_rear_axle_position(self, pose):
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

    def _get_rear_axle_velocity(self, front_axle_center_point_velocity, yaw_rate):
        virtual_front_wheel_angle = 0

        if front_axle_center_point_velocity != 0:
            virtual_front_wheel_angle = np.arcsin((self.wheelbase_length * yaw_rate) / front_axle_center_point_velocity)

        return front_axle_center_point_velocity * np.cos(virtual_front_wheel_angle)

    def _get_rear_axle_curvature(self, odom):
        yaw_rate = odom.twist.twist.angular.z
        linear_twist = odom.twist.twist.linear
        front_axle_center_point_velocity = np.linalg.norm([linear_twist.x, linear_twist.y])
        virtual_front_wheel_angle = 0

        if front_axle_center_point_velocity != 0:
            virtual_front_wheel_angle = np.arcsin((self.wheelbase_length * yaw_rate) / front_axle_center_point_velocity)
        rear_axle_center_point_curvature = np.tan(virtual_front_wheel_angle) / self.wheelbase_length

        return rear_axle_center_point_curvature

    @classmethod
    def _quat_rotate(cls, vector, rotation_quaternion):
        """
        Rotates a given vector by the given ROS quaternion.
        """
        quaternion_vector = list(vector)
        quaternion_vector.append(0.0)
        return tf.transformations.quaternion_multiply(
            tf.transformations.quaternion_multiply(rotation_quaternion, quaternion_vector),
            tf.transformations.quaternion_conjugate(rotation_quaternion)
        )[:3]
