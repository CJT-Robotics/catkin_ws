#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy

class TwistToJoyBridge:
    def __init__(self):
        rospy.init_node('cjt_twist_to_joy')

        # Achsen-Zuweisung für das Joy-Array
        self.axis_linear_x = 1   
        self.axis_angular_z = 0  
        
        # Synchronisiert mit den physikalischen Maximalwerten aus der TEB-Planer-Konfiguration
        self.max_vel_x = 1
        self.max_vel_theta = 0.4

        # Harder softwareseitiger Schutz-Begrenzer (Clamping) für die Joystick-Ausgabe
        self.max_joy_output = 1

        self.joy_pub = rospy.Publisher('/cjt/joy', Joy, queue_size=1)
        self.twist_sub = rospy.Subscriber('/cjt/cmd_vel', Twist, self.twist_callback)

    def twist_callback(self, msg):
        joy_msg = Joy()
        joy_msg.axes = [0.0] * 8 
        joy_msg.buttons = [0] * 12
        
        # Aktiviert dauerhaft den virtuellen Totmannschalter (Button Index 11)
        joy_msg.buttons[11] = 1 

        linear_x = msg.linear.x
        angular_z = msg.angular.z

        # Skalierung der Geschwindigkeiten auf den Wertebereich [-1.0 bis 1.0]
        joy_linear = linear_x / self.max_vel_x if self.max_vel_x != 0 else 0.0
        joy_angular = angular_z / self.max_vel_theta if self.max_vel_theta != 0 else 0.0

        # Werte begrenzen und in das Array schreiben
        joy_msg.axes[self.axis_linear_x] = max(min(joy_linear, self.max_joy_output), -self.max_joy_output)
        joy_msg.axes[self.axis_angular_z] = max(min(joy_angular, 2 * self.max_joy_output), -2 * self.max_joy_output)

        self.joy_pub.publish(joy_msg)

if __name__ == '__main__':
    try:
        bridge = TwistToJoyBridge()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass