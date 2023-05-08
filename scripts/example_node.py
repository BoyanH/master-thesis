#!/usr/bin/env python

import rospy
from std_msgs.msg import String

# Such dependencies must be listed in requirements.txt
# and are automatically handled by catkin_virtualenv
import commonroad


def main():
    pub = rospy.Publisher('hello_python', String, queue_size=10)
    rospy.init_node('python-greeter', anonymous=True)
    rate = rospy.Rate(10)

    while not rospy.is_shutdown():
        pub.publish("Hello, ROS! I am a Python node.")
        pub.publish(f"Hello, CommonRoad! I see you can read scenarios with version `{commonroad.SCENARIO_VERSION}`")
        rate.sleep()


if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
