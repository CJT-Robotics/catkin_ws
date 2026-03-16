#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy

class TwistToJoyBridge:
    def __init__(self):
        rospy.init_node('cjt_twist_to_joy')

        # --- Parameter ---
        self.axis_linear_x = 1   
        self.axis_angular_z = 0  
        
        # Max-Werte aus deiner TEB-Config zum Normalisieren auf den Joy-Bereich [-1.0 bis 1.0]
        # (Anpassen, falls deine Motorsteuerung keine normalisierten Werte erwartet!)
        self.max_vel_x = 0.15
        self.max_vel_theta = 0.4

        self.joy_pub = rospy.Publisher('/cjt/joy', Joy, queue_size=1)
        
        # WICHTIG: Wir subscriben auf cmd_vel, nicht auf den Pfad!
        self.twist_sub = rospy.Subscriber('/cjt/cmd_vel', Twist, self.twist_callback)

    def twist_callback(self, msg):
        joy_msg = Joy()
        joy_msg.axes = [0.0] * 8 
        joy_msg.buttons = [0] * 12
        
        # Enable-Button / Totmannschalter für den Roboter
        joy_msg.buttons[11] = 1 

        # Werte auslesen
        linear_x = msg.linear.x
        angular_z = msg.angular.z

        # Auf den Wertebereich des Joysticks skalieren (meist -1.0 bis 1.0)
        # Wenn deine Joystick-Node direkte Geschwindigkeiten (0.15) erwartet, 
        # kannst du die Division durch max_vel_... auch einfach weglassen.
        joy_linear = linear_x / self.max_vel_x if self.max_vel_x != 0 else 0.0
        joy_angular = angular_z / self.max_vel_theta if self.max_vel_theta != 0 else 0.0

        max_joy_output = 0.2

        # Clamping, um Limits strikt einzuhalten
        joy_msg.axes[self.axis_linear_x] = max(min(joy_linear, max_joy_output), -max_joy_output)
        joy_msg.axes[self.axis_angular_z] = max(min(joy_angular, 2*max_joy_output), -2*max_joy_output)

        self.joy_pub.publish(joy_msg)

if __name__ == '__main__':
    try:
        bridge = TwistToJoyBridge()
        rospy.spin() # Rate(10) ist nicht mehr nötig, da wir synchron zum cmd_vel publishen
    except rospy.ROSInterruptException:
        pass