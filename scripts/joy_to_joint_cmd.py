#!/usr/bin/env python3
import rospy
from sensor_msgs.msg import Joy
from std_msgs.msg import Float64

class JoyToJointCmd:
    def __init__(self):
        # Parameters (override via rosparam / launch)
        self.joint0_topic = rospy.get_param("~joint0_command_topic", "/cjt/arm_control/joint_0_position_controller/command")
        self.joint1_topic = rospy.get_param("~joint1_command_topic", "/cjt/arm_control/joint_1_position_controller/command")

        # Which joystick axes control joint0 and joint1
        self.axis_joint0 = rospy.get_param("~axis_joint0", 4)  # left stick horizontal, often 0
        self.axis_joint1 = rospy.get_param("~axis_joint1", 5)  # left stick vertical, often 1 (may be inverted)

        # Scaling: how fast we move (rad/s if your controllers expect radians)
        self.speed = rospy.get_param("~speed", 0.8)

        # Limits (radians). Tune to your hardware.
        self.joint0_min = rospy.get_param("~joint0_min", 0)
        self.joint0_max = rospy.get_param("~joint0_max",  3.2)
        self.joint1_min = rospy.get_param("~joint1_min", 0.3)
        self.joint1_max = rospy.get_param("~joint1_max",  2.5)

        # Publish rate and state
        self.rate_hz = rospy.get_param("~rate_hz", 50.0)
        self.j0 = rospy.get_param("~joint0_start", 0.0)
        self.j1 = rospy.get_param("~joint1_start", 1.83)

        # Deadband for joystick noise
        self.deadband = rospy.get_param("~deadband", 0.05)

        # Latest joystick values
        self.a0 = 0.0
        self.a1 = 0.0

        # Publishers
        self.pub0 = rospy.Publisher(self.joint0_topic, Float64, queue_size=10)
        self.pub1 = rospy.Publisher(self.joint1_topic, Float64, queue_size=10)

        # Subscriber
        self.sub = rospy.Subscriber("/cjt/joy", Joy, self.on_joy, queue_size=10)

        rospy.loginfo("joy_to_dynamixel publishing to:")
        rospy.loginfo("  joint0: %s", self.joint0_topic)
        rospy.loginfo("  joint1: %s", self.joint1_topic)

    def on_joy(self, msg: Joy):
        # Guard for short axis arrays
        if len(msg.axes) <= max(self.axis_joint0, self.axis_joint1):
            rospy.logwarn_throttle(2.0, "Joy message has only %d axes, need at least %d",
                                   len(msg.axes), max(self.axis_joint0, self.axis_joint1) + 1)
            return

        self.a0 = msg.axes[self.axis_joint0]
        self.a1 = -msg.axes[self.axis_joint1]

        # Apply deadband
        if abs(self.a0) < self.deadband:
            self.a0 = 0.0
        if abs(self.a1) < self.deadband:
            self.a1 = 0.0

    @staticmethod
    def clamp(x, lo, hi):
        return max(lo, min(hi, x))

    def spin(self):
        rate = rospy.Rate(self.rate_hz)
        last = rospy.Time.now()

        while not rospy.is_shutdown():
            now = rospy.Time.now()
            dt = (now - last).to_sec()
            last = now

            # Integrate joystick input into position setpoints
            self.j0 += self.a0 * self.speed * dt
            self.j1 += self.a1 * self.speed * dt

            # Clamp to limits
            self.j0 = self.clamp(self.j0, self.joint0_min, self.joint0_max)
            self.j1 = self.clamp(self.j1, self.joint1_min, self.joint1_max)

            # Publish commands
            self.pub0.publish(Float64(self.j0))
            self.pub1.publish(Float64(self.j1))

            rate.sleep()

def main():
    rospy.init_node("joy_to_joint_cmd")
    node = JoyToJointCmd()
    node.spin()

if __name__ == "__main__":
    main()