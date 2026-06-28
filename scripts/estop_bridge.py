#!/usr/bin/env python3

import rospy
import serial
from std_msgs.msg import Bool

PORT = "/dev/esp32"
BAUD = 9600
TIMEOUT_SEC = 0.2

def main():
    rospy.init_node("estop_bridge")

    pub = rospy.Publisher("estop", Bool, queue_size=1)
    pub2 = rospy.Publisher("camera_tower/estop", Bool, queue_size=1)

    estop = True
    last_rx = rospy.Time(0)

    ser = serial.Serial(PORT, BAUD, timeout=0.05)

    rate = rospy.Rate(50)

    while not rospy.is_shutdown():

        try:
            line = ser.readline().decode("utf-8").strip()

            if line == "1":
                estop = False
                last_rx = rospy.Time.now()

            elif line == "0":
                estop = True
                last_rx = rospy.Time.now()

        except Exception as e:
            rospy.logwarn_throttle(5.0, f"Serial error: {e}")

        if (rospy.Time.now() - last_rx).to_sec() > TIMEOUT_SEC:
            estop = True

        pub.publish(estop)
        pub2.publish(estop)
        rate.sleep()


if __name__ == "__main__":
    main()
