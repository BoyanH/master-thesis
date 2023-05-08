#!/usr/bin/env python

import rospy
from std_msgs.msg import String


def main():
    pub = rospy.Publisher('hello_python', String, queue_size=10)
    rospy.init_node('python-greeter', anonymous=True)
    rate = rospy.Rate(10)

    while not rospy.is_shutdown():
        pub.publish("Hello, ROS! I am a Python node.")
        rate.sleep()


if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
