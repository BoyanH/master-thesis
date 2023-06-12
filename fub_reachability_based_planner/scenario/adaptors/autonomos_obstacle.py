import numpy as np
import autonomos_obstacle_msgs.msg as _autonomos
from typing import Iterator
from nav_msgs.msg import Odometry
from . import commonroad
from . import fub
import fub_reachability_based_planner.utils as u


class Obstacles(_autonomos.Obstacles):
    def __init__(self, obstacles: Iterator['commonroad.ObstacleInTime']):
        super().__init__()
        self.header.frame_id = 'map'
        self.obstacles = [Obstacle(obstacle) for obstacle in obstacles]


class Obstacle(_autonomos.Obstacle):
    def __init__(self, obstacle: 'commonroad.ObstacleInTime'):
        super().__init__()

        self.header.frame_id = 'map'

        self.id = obstacle.id

        self.classification_certainty = 1
        # TODO: proper conversion
        self.classification = 5  # car
        self.motion_type = 3  # moving

        self.odom = ObstacleOdom(obstacle)
        self.bounding_box = ObstacleBoundingBox(self.odom, obstacle)
        self.contour = ObstacleContour(obstacle)

        # TODO: first & last observed


class ObstacleOdom(Odometry):
    def __init__(self, obstacle: 'commonroad.ObstacleInTime'):
        super().__init__()

        self.header.frame_id = 'map'

        self.pose.pose.position = fub.Point(*obstacle.position)
        self.pose.pose.orientation = fub.Quaternion(obstacle.orientation)

        # TODO: re-add
        #       It's easier to debug when all obstacles are static
        # self.twist.twist.linear.x = obstacle.velocity
        # self.twist.twist.angular.x = obstacle.acceleration
        # self.twist.twist.angular.z = obstacle.yaw_rate


class ObstacleBoundingBox(_autonomos.BoundingBox):
    def __init__(self, odom: Odometry, obstacle: 'commonroad.ObstacleInTime'):
        super().__init__()

        self.header.frame_id = 'map'

        # TODO: Not sure about these.
        #       Ask Stephan about the need for the transformations.
        self.center_pose.position = fub.Point(*obstacle.position)
        self.center_pose.position.z += obstacle.height / 2
        self.center_pose.orientation = fub.Quaternion(obstacle.orientation + np.pi / 2)

        self.size.x = obstacle.width
        self.size.y = obstacle.length
        self.size.z = obstacle.height


class ObstacleContour(_autonomos.Contour):
    def __init__(self, obstacle: 'commonroad.ObstacleInTime'):
        super().__init__()

        self.header.frame_id = 'map'

        # Compute contour points
        # Quite an elegant way to go about it,
        # copied from SimulatorIO.cpp

        # Determine four corners of contour
        center = u.as_3d_vector(obstacle.position)
        orientation = obstacle.orientation + np.pi / 2
        w, l = obstacle.width, obstacle.length

        v_front_left = u.rotate_around_z_by_angle(
            vector=[-w/2, l/2, 0.],
            theta=orientation,
        )
        v_front_right = u.rotate_around_z_by_angle(
            vector=[w/2, l/2, 0],
            theta=orientation,
        )

        front_left = center + v_front_left
        front_right = center + v_front_right
        rear_right = center - v_front_left
        rear_left = center - v_front_right

        corners = [
            front_left, front_right, rear_right, rear_left
        ]

        # Sample points every .2 meters around corners
        # for the full contour
        for corner_idx, corner in enumerate(corners):
            next_corner = corners[(corner_idx+1) % len(corners)]
            direction = next_corner - corner
            total_distance = np.linalg.norm(direction)
            unit_direction = direction / total_distance

            for sample in np.arange(0, total_distance, 0.2):
                self.contour_points.append(
                    fub.Point.from_vector(corner + sample*unit_direction)
                )
