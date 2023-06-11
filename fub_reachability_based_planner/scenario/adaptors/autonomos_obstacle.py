import numpy as np
import autonomos_obstacle_msgs.msg as _autonomos
from typing import Iterator
from nav_msgs.msg import Odometry
from . import commonroad
from . import fub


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

        center = fub.Point(*obstacle.position)
        w, l = obstacle.width, obstacle.length

        front_left = fub.Point(center.x - w/2, center.y + l/2, center.z)
        front_right = fub.Point(center.x + w/2, center.y + l/2, center.z)
        rear_left = fub.Point(center.x - w/2, center.y - l/2, center.z)
        rear_right = fub.Point(center.x + w/2, center.y - l/2, center.z)

        # TODO: Might use interpolation as in the SimulatorIO.cpp.
        #       However, this seems to work just fine.
        self.contour_points = [
            front_left, front_right, rear_left, rear_right
        ]
