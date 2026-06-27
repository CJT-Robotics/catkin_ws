#!/usr/bin/env python3

import rospy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64


class JointStateToCommands:

    def __init__(self):

        # Load offsets from the launch file
        self.offsets = rospy.get_param("~offsets", {})
        self.target_topic = "arm_target_joint_states"

        if not self.offsets:
            rospy.logwarn("No offsets loaded. All offsets will be assumed to be 0.")

        # Store scaling factors for each joint
        self.factors = {}

        # Create one publisher per joint
        self.publishers = {}

        for joint_name in self.offsets.keys():

            topic = "{}_position_controller/command".format(joint_name)

            # Default scaling factor
            factor = 1.0

            # Apply custom factor for joint 4
            if joint_name == "arm_4_wrist_joint":
                factor = 1.5

            self.factors[joint_name] = factor

            self.publishers[joint_name] = rospy.Publisher(
                topic,
                Float64,
                queue_size=10
            )

            rospy.loginfo(
                "Publishing %s -> %s (factor %.2f)",
                joint_name,
                topic,
                factor
            )

        # Subscribe to MoveIt target joint states
        rospy.Subscriber(
            self.target_topic,
            JointState,
            self.callback,
            queue_size=1
        )

        rospy.loginfo("joint_state_to_commands ready.")

    def callback(self, msg):

        positions = dict(zip(msg.name, msg.position))

        # Loop over every joint we know how to command
        for joint_name, publisher in self.publishers.items():

            if joint_name not in positions:
                rospy.logwarn_throttle(
                    5.0,
                    "Joint %s not present in %s",
                    joint_name,
                    self.target_topic,
                )
                continue

            # Remove offset and apply scaling factor

            offset = self.offsets.get(joint_name, 0.0)
            command = positions[joint_name] * self.factors[joint_name] - offset


            # Publish Float64 command
            publisher.publish(Float64(command))


if __name__ == "__main__":

    rospy.init_node("joint_state_to_commands")

    JointStateToCommands()

    rospy.spin()