#!/usr/bin/env python

import rospy
from autonomos_atlas_msgs.msg import FullAtlasData
from fub_reachability_based_planner import map


def main():
    rospy.init_node('scenario_visualization')

    # latch=True ensures all subscribers get the latest map data
    # See http://wiki.ros.org/rospy/Overview/Publishers%20and%20Subscribers
    pub = rospy.Publisher('map/atlas_full', FullAtlasData, queue_size=1, latch=True)

    data = map.load_cr_scenario_as_atlas_map()
    pub.publish(data)

    rospy.spin()


if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
