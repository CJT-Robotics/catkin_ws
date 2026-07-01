#!/usr/bin/env python3

import rospy
import serial
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, SetBoolResponse

PORT = "/dev/esp32"
BAUD = 9600
TIMEOUT_SEC = 0.2

class EstopBridge:
    def __init__(self):
        rospy.init_node("estop_bridge")

        self.pub = rospy.Publisher("estop", Bool, queue_size=1)

        self.hardware_estop = True
        self.digital_estop = False  
        
        self.last_rx = rospy.Time(0)

        self.srv = rospy.Service("~set_digital_estop", SetBool, self.handle_digital_estop)

        try:
            self.ser = serial.Serial(PORT, BAUD, timeout=0.05)
        except Exception as e:
            rospy.logerr(f"Konnte serielle Schnittstelle {PORT} nicht öffnen: {e}")
            self.ser = None

    def handle_digital_estop(self, req):
        if req.data:
            self.digital_estop = True
            msg = "True"
        else:
            self.digital_estop = False
            msg = "False"

        return SetBoolResponse(success=True, message=msg)

    def spin(self):
        rate = rospy.Rate(50)

        while not rospy.is_shutdown():
            if self.ser and self.ser.is_open:
                try:
                    line = self.ser.readline().decode("utf-8").strip()

                    if line == "1":
                        if self.hardware_estop: 
                            self.digital_estop = False 
                        
                        self.hardware_estop = False
                        self.last_rx = rospy.Time.now()

                    elif line == "0":
                        self.hardware_estop = True
                        self.last_rx = rospy.Time.now()

                except Exception as e:
                    rospy.logwarn_throttle(5.0, f"Serial error: {e}")
            else:
                self.hardware_estop = True

            if (rospy.Time.now() - self.last_rx).to_sec() > TIMEOUT_SEC:
                self.hardware_estop = True

            combined_estop = self.hardware_estop or self.digital_estop

            self.pub.publish(combined_estop)
            
            rate.sleep()

if __name__ == "__main__":
    try:
        bridge = EstopBridge()
        bridge.spin()
    except rospy.ROSInterruptException:
        pass