"""
Adapts our own CommonRoad interface (.commonroad) to the one of
related fub_ simulator message classes.

Notes
-----
* Adaptee: .commonroad
* Adptor: self
* Target: simulator classes of FU Berlin, mostly position and goal related.

More specifically, each class contained herein has the same interface
as a fub_ message class, but is given a CommonRoad type in its constructor.
"""


from typing import Optional
from tf.transformations import quaternion_from_euler
from nav_msgs.msg import Odometry
import geometry_msgs.msg as _geometry
from . import commonroad


class StationaryInitialPose(Odometry):
    def __init__(self, initial_state: commonroad.InitialState):
        super().__init__()

        self.header.frame_id = 'map'
        self.child_frame_id = 'base_link'

        self.pose.pose.position = Point(*initial_state.position)
        self.pose.pose.orientation = Quaternion(initial_state.orientation)


class InitialPose(StationaryInitialPose):
    def __init__(self, initial_state: commonroad.InitialState):
        super().__init__(initial_state)

        # NOTE: This isn't entirely correct, as CommonRoad uses the
        # rear axle center as reference point, we use the front.
        # It's better for this to be taken care of during scenario creation
        # or by implementing a conversion in CommonRoad-IO.
        self.twist.twist.linear.x = initial_state.velocity
        self.twist.twist.angular.z = initial_state.yaw_rate


class Goal(_geometry.PoseStamped):
    def __init__(self, goal: commonroad.GoalState):
        super().__init__()

        self.header.frame_id = 'map'

        self.pose.position = Point(*goal.position.center)
        self.pose.orientation = Quaternion(goal.orientation.mean)


class InitialStateGoal(_geometry.PoseStamped):
    def __init__(self, initial_state: commonroad.InitialState):
        super().__init__()

        self.header.frame_id = 'map'

        self.pose.position = Point(*initial_state.position)
        self.pose.orientation = Quaternion(initial_state.orientation)


class Point(_geometry.Point):
    def __init__(self, x: float, y: float, z: Optional[float] = 0.0):
        # CommonRoad can but not always does provide a z-coordinate
        super().__init__(x, y, z)

    @classmethod
    def from_vector(cls, vector):
        return cls(*vector)


class Quaternion(_geometry.Quaternion):
    def __init__(self, yaw: float):
        quaternion = quaternion_from_euler(0, 0, yaw)
        super().__init__(*quaternion)
