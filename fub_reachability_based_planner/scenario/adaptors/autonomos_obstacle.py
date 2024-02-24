"""
Adapts our own CommonRoad interface (.commonroad) to the one of
corresponding autonomos_obstacle_msgs ROS messages.

Notes
-----
* Adaptee: .commonroad
* Adptor: self
* Target: autonomos_obstacle_msgs

More specifically, most classes contained herein have the same interface
as an autonomos_obstacle_msgs class,
but are given a CommonRoad type in their constructor.
Exceptions are classes such as `ObstacleOdom`, which are
solely helper adaptors for certain message attributes.
"""

import numpy as np
import autonomos_obstacle_msgs.msg as _autonomos
from typing import Iterator
from nav_msgs.msg import Odometry
from . import commonroad
from . import fub
import fub_reachability_based_planner.utils as utils


class Obstacles(_autonomos.Obstacles):
    def __init__(self, obstacles: Iterator['commonroad.ObstacleInTime']):
        super().__init__()
        self.header.frame_id = 'map'
        self.obstacles = [Obstacle(obstacle) for obstacle in obstacles]


class Obstacle(_autonomos.Obstacle):
    # Mapping of obstacle types from commonroad to autonomos
    OBSTACLE_MAPPING = {
        commonroad.ObstacleType.UNKNOWN: _autonomos.Obstacle.UNCLASSIFIED,
        commonroad.ObstacleType.CAR: _autonomos.Obstacle.CAR,
        commonroad.ObstacleType.TRUCK: _autonomos.Obstacle.TRUCK,
        commonroad.ObstacleType.BUS: _autonomos.Obstacle.TRUCK,  # no bus
        commonroad.ObstacleType.BICYCLE: _autonomos.Obstacle.BIKE,
        commonroad.ObstacleType.PEDESTRIAN: _autonomos.Obstacle.PEDESTRIAN,
        commonroad.ObstacleType.PRIORITY_VEHICLE: _autonomos.Obstacle.ELEVATED,  # I guess
        commonroad.ObstacleType.PARKED_VEHICLE: _autonomos.Obstacle.CAR,  # no parked
        commonroad.ObstacleType.CONSTRUCTION_ZONE: _autonomos.Obstacle.UNKNOWN_BIG,  # no construction zones
        commonroad.ObstacleType.TRAIN: _autonomos.Obstacle.UNKNOWN_BIG,  # no trains
        commonroad.ObstacleType.ROAD_BOUNDARY: _autonomos.Obstacle.UNCLASSIFIED,  # not used in autonomos
        commonroad.ObstacleType.MOTORCYCLE: _autonomos.Obstacle.MOTORBIKE,
        commonroad.ObstacleType.TAXI: _autonomos.Obstacle.CAR,  # no taxis
        commonroad.ObstacleType.BUILDING: _autonomos.Obstacle.UNKNOWN_BIG,  # no buildings
        commonroad.ObstacleType.PILLAR: _autonomos.Obstacle.UNCLASSIFIED,  # not used in autonomos
        commonroad.ObstacleType.MEDIAN_STRIP: _autonomos.Obstacle.UNCLASSIFIED,  # not used in autonomos
    }

    def __init__(self, obstacle: 'commonroad.ObstacleInTime'):
        super().__init__()

        self.header.frame_id = 'map'

        self.id = obstacle.id

        self.classification_certainty = 1
        self.classification = self.OBSTACLE_MAPPING.get(obstacle.type)

        if obstacle.is_static:
            self.motion_type = _autonomos.Obstacle.MT_STATIONARY
        elif obstacle.velocity == 0:
            self.motion_type = _autonomos.Obstacle.MT_STOPPED
        else:
            self.motion_type = _autonomos.Obstacle.MT_MOVING

        self.odom = ObstacleOdom(obstacle)
        self.bounding_box = ObstacleBoundingBox(obstacle)
        self.contour = ObstacleContour(obstacle)

        # TODO: first & last observed


class ObstacleOdom(Odometry):
    def __init__(self, obstacle: 'commonroad.ObstacleInTime'):
        super().__init__()

        self.header.frame_id = 'map'

        self.pose.pose.position = fub.Point(*obstacle.position)
        self.pose.pose.orientation = fub.Quaternion(obstacle.orientation)

        # TODO: Is this correct and complete?
        self.twist.twist.linear.x = obstacle.velocity
        self.twist.twist.angular.x = obstacle.acceleration
        self.twist.twist.angular.z = obstacle.yaw_rate


class ObstacleBoundingBox(_autonomos.BoundingBox):
    def __init__(self, obstacle: 'commonroad.ObstacleInTime'):
        super().__init__()

        self.header.frame_id = 'map'

        self.center_pose.position = fub.Point(*obstacle.position)
        self.center_pose.position.z += obstacle.height / 2
        self.center_pose.orientation = fub.Quaternion(obstacle.orientation)

        # orientation=0 is facing east
        # An object's (obstacle's) length is
        # its size in the direction it is facing.
        self.size.x = obstacle.length
        self.size.y = obstacle.width
        self.size.z = obstacle.height


class ObstacleContour(_autonomos.Contour):
    def __init__(self, obstacle: 'commonroad.ObstacleInTime'):
        super().__init__()

        self.header.frame_id = 'map'

        # Compute contour points
        # Quite an elegant way to go about it,
        # copied from SimulatorIO.cpp

        # Determine four corners of contour
        center = utils.as_3d_vector(obstacle.position)
        orientation = obstacle.orientation + np.pi/2
        w, l = obstacle.width, obstacle.length

        v_front_left = utils.rotate_around_z_by_angle(
            vector=[-w/2, l/2, 0.],
            theta=orientation,
        )
        v_front_right = utils.rotate_around_z_by_angle(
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
