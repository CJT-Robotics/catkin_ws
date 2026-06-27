#!/usr/bin/env python3

import rospy
from sensor_msgs.msg import JointState

class JointStateOffset:

    def __init__(self):
        self.offsets = rospy.get_param("~offsets", {})

        self.pub = rospy.Publisher(
            "joint_states",
            JointState,
            queue_size=10)

        self.sub = rospy.Subscriber(
            "joint_states_raw",
            JointState,
            self.callback)
            
        rospy.loginfo("joint_state_offset ready.")

    def callback(self, msg):

        out = JointState()

        out.header = msg.header
        out.name = list(msg.name)
        out.position = list(msg.position)
        out.velocity = list(msg.velocity)
        out.effort = list(msg.effort)

        for i, joint_name in enumerate(out.name):
            offset = self.offsets.get(joint_name, 0.0)

            factor = 1.0
            if joint_name == "arm_4_wrist_joint":
                factor = 1.5

            out.position[i] = (out.position[i] + offset) / factor
            
            if len(out.velocity) > i:
                out.velocity[i] = out.velocity[i] / factor

        self.pub.publish(out)


if __name__ == "__main__":
    rospy.init_node("joint_state_offset")
    joint_state_offset = JointStateOffset()
    rospy.spin()