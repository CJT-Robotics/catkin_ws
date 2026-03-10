#!/usr/bin/env python3
import rospy
from sensor_msgs.msg import Joy
import sys, select, termios, tty

msg = """
CJT-Roboter: Joy-Emulator (Publiziert auf /cjt/joy)
--------------------------------------------------
Steuerung (simuliert linken Analogstick):
        w
   a    s    d
        x

Leertaste : Stop (Achsen auf 0)
STRG-C    : Beenden
"""

def getKey(settings):
    tty.setraw(sys.stdin.fileno())
    select.select([sys.stdin], [], [], 0)
    key = sys.stdin.read(1)
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key

if __name__=="__main__":
    settings = termios.tcgetattr(sys.stdin)
    rospy.init_node('emulated_cjt_joy_node')
    
    # Publiziert echte Joy-Nachrichten
    pub = rospy.Publisher('/cjt/joy', Joy, queue_size=1)
    rate = rospy.Rate(10) # 10 Hz wie ein echter Controller

    # Achsen: [Links/Rechts, Vor/Zurück, L2, Rechts L/R, Rechts V/Z, R2]
    # Buttons: [A, B, X, Y, LB, RB, Back, Start, Power, StickL, StickR]
    axes = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    buttons = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]

    try:
        print(msg)
        while not rospy.is_shutdown():
            # Kurzer Timeout beim Lesen, damit wir kontinuierlich senden können
            tty.setraw(sys.stdin.fileno())
            rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
            if rlist:
                key = sys.stdin.read(1)
            else:
                key = ''
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)

            # Tastatur auf Achsen mappen (Vollausschlag = 1.0)
            if key == 'w':
                axes[1] = 1.0; axes[0] = 0.0
            elif key == 'x':
                axes[1] = -1.0; axes[0] = 0.0
            elif key == 'a':
                axes[1] = 0.0; axes[0] = 1.0
            elif key == 'd':
                axes[1] = 0.0; axes[0] = -1.0
            elif key == ' ':
                axes[1] = 0.0; axes[0] = 0.0
            elif key == '\x03': # STRG+C
                break

            joy_msg = Joy()
            joy_msg.header.stamp = rospy.Time.now()
            # Der Deadman-Switch (Button 0) wird dauerhaft gedrückt simuliert,
            # solange das Skript läuft, damit teleop_twist_joy die Befehle akzeptiert.
            buttons[0] = 1 
            
            joy_msg.axes = axes
            joy_msg.buttons = buttons
            pub.publish(joy_msg)
            rate.sleep()

    except Exception as e:
        print(e)
    finally:
        joy_msg = Joy()
        joy_msg.axes = [0.0]*6
        joy_msg.buttons = [0]*11
        pub.publish(joy_msg)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)