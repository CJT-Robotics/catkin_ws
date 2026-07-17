#!/usr/bin/env python3
import rospy
from sensor_msgs.msg import Joy
from std_msgs.msg import Float64

class JoyToJointCmd:
    def __init__(self):
        # Command topics
        self.joint0_topic = rospy.get_param(
            "~tower1_command_topic",
            "/cjt/camera_tower/tower1_yaw_joint_position_controller/command",
        )
        self.joint1_topic = rospy.get_param(
            "~tower2_command_topic",
            "/cjt/camera_tower/tower2_pitch_joint_position_controller/command",
        )
        self.joint2_topic = rospy.get_param(
            "~tower3_command_topic",
            "/cjt/camera_tower/tower3_roll_joint_position_controller/command",
        )

        # Which joystick axes control joint0 and joint1
        self.axis_joint0 = rospy.get_param("~axis_joint0", 4)
        self.axis_joint1 = rospy.get_param("~axis_joint1", 5)

        # Buttons for joint2 control (digital)
        # convention: button pressed => 1, released => 0
        # button4 decreases, button5 increases by default (configurable)
        self.button_joint2_dec = rospy.get_param("~button_joint2_dec", 4)
        self.button_joint2_inc = rospy.get_param("~button_joint2_inc", 5)

        # Speed (units: radians/sec of integrated setpoint)
        self.speed = rospy.get_param("~speed", 0.8)
        self.joint2_speed = rospy.get_param("~joint2_speed", self.speed)  # allow separate tuning

        # Limits (radians). Tune to your hardware.
        self.joint0_min = rospy.get_param("~joint0_min", 0.0)
        self.joint0_max = rospy.get_param("~joint0_max", 3.2)
        self.joint1_min = rospy.get_param("~joint1_min", 0.3)
        self.joint1_max = rospy.get_param("~joint1_max", 2.5)
        self.joint2_min = rospy.get_param("~joint2_min", 0.0)
        self.joint2_max = rospy.get_param("~joint2_max", 5.2)

        # Publish rate and state
        self.rate_hz = rospy.get_param("~rate_hz", 50.0)
        self.j0 = rospy.get_param("~joint0_start", 0.0)
        self.j1 = rospy.get_param("~joint1_start", 1.83)
        self.j2 = rospy.get_param("~joint2_start", 0.0)

        # Deadband for joystick noise (axes only)
        self.deadband = rospy.get_param("~deadband", 0.05)

        # Latest joystick inputs
        self.a0 = 0.0
        self.a1 = 0.0
        self.b2 = 0.0  # -1..+1 from buttons (digital)

        # Publishers
        self.pub0 = rospy.Publisher(self.joint0_topic, Float64, queue_size=10)
        self.pub1 = rospy.Publisher(self.joint1_topic, Float64, queue_size=10)
        self.pub2 = rospy.Publisher(self.joint2_topic, Float64, queue_size=10)

        # Subscriber
        self.sub = rospy.Subscriber("/cjt/joy", Joy, self.on_joy, queue_size=10)

        rospy.loginfo("joy_to_dynamixel publishing to:")
        rospy.loginfo("  joint0: %s", self.joint0_topic)
        rospy.loginfo("  joint1: %s", self.joint1_topic)
        rospy.loginfo("  joint2: %s", self.joint2_topic)
        rospy.loginfo("joint2 buttons: dec=%d inc=%d", self.button_joint2_dec, self.button_joint2_inc)

    def on_joy(self, msg: Joy):
        # Guard for short axis arrays
        if len(msg.axes) <= max(self.axis_joint0, self.axis_joint1):
            rospy.logwarn_throttle(
                2.0,
                "Joy message has only %d axes, need at least %d",
                len(msg.axes),
                max(self.axis_joint0, self.axis_joint1) + 1,
            )
            return

        self.a0 = msg.axes[self.axis_joint0]
        self.a1 = -msg.axes[self.axis_joint1]

        # Apply deadband to axes
        if abs(self.a0) < self.deadband:
            self.a0 = 0.0
        if abs(self.a1) < self.deadband:
            self.a1 = 0.0

        # Joint2 from buttons 4/5 (digital -> -1, 0, +1)
        # Guard for short button arrays
        need_buttons = max(self.button_joint2_dec, self.button_joint2_inc)
        if len(msg.buttons) <= need_buttons:
            rospy.logwarn_throttle(
                2.0,
                "Joy message has only %d buttons, need at least %d",
                len(msg.buttons),
                need_buttons + 1,
            )
            self.b2 = 0.0
            return

        dec = 1 if msg.buttons[self.button_joint2_dec] else 0
        inc = 1 if msg.buttons[self.button_joint2_inc] else 0

        # inc wins over dec if both pressed? (here they cancel out)
        self.b2 = float(inc - dec)  # +1 inc, -1 dec, 0 none/both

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
            self.j2 += self.b2 * self.joint2_speed * dt

            # Clamp to limits
            self.j0 = self.clamp(self.j0, self.joint0_min, self.joint0_max)
            self.j1 = self.clamp(self.j1, self.joint1_min, self.joint1_max)
            self.j2 = self.clamp(self.j2, self.joint2_min, self.joint2_max)

            # Publish commands
            self.pub0.publish(Float64(self.j0))
            self.pub1.publish(Float64(self.j1))
            # self.pub2.publish(Float64(self.j2))

            # rospy.loginfo("Publishing joint0: %f", self.j0)
            # rospy.loginfo("Publishing joint1: %f", self.j1)
            # rospy.loginfo("Publishing joint2: %f", self.j2)

            rospy.loginfo_throttle(1.0,
            "connections: %d",  
            self.pub1.get_num_connections())

            rate.sleep()

def main():
    rospy.init_node("joy_to_joint_cmd")
    node = JoyToJointCmd()
    node.spin()

if __name__ == "__main__":
    main()
