#!/usr/bin/env python3
import rospy
from nav_msgs.msg import OccupancyGrid
from nav_msgs.srv import GetMap, GetMapResponse

class MapServiceBridge:
    def __init__(self):
        self.current_map = None
        rospy.Subscriber('/map', OccupancyGrid, self.map_cb)
        rospy.Service('/map', GetMap, self.service_cb) 

    def map_cb(self, msg):
        self.current_map = msg

    def service_cb(self, req):
        if self.current_map is not None:
            return GetMapResponse(map=self.current_map)
        rospy.logwarn("Map-Service aufgerufen, aber noch keine Daten auf /map empfangen.")
        return None

if __name__ == '__main__':
    rospy.init_node('map_service_bridge')
    MapServiceBridge()
    rospy.spin()