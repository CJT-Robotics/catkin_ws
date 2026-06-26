#!/usr/bin/env python3

import rospy
from sensor_msgs.msg import JointState


class JointStateOffset:

    def __init__(self):
        self.offsets = rospy.get_param("~offsets", {})

        self.pub = rospy.Publisher(
            "/cjt/joint_states",
            JointState,
            queue_size=10)

        self.sub = rospy.Subscriber(
            "/cjt/joint_states_raw",
            JointState,
            self.callback)

    def callback(self, msg):

        out = JointState()

        out.header = msg.header
        out.name = list(msg.name)
        out.position = list(msg.position)
        out.velocity = list(msg.velocity)
        out.effort = list(msg.effort)

        for i, joint_name in enumerate(out.name):
            offset = self.offsets.get(joint_name, 0.0)
            out.position[i] += offset

        self.pub.publish(out)


if __name__ == "__main__":
    rospy.init_node("joint_state_offset")
    joint_state_offset = JointStateOffset()
    rospy.spin()