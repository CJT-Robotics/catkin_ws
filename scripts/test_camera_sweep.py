#!/usr/bin/env python3
import rospy
from std_msgs.msg import Float64

def main():
    rospy.init_node("test_joint0_pub", anonymous=False)
    pub = rospy.Publisher("/cjt/arm_control/joint_0_position_controller/command", Float64, queue_size=10)

    rospy.loginfo("Publishing to: %s", pub.resolved_name)
    rospy.sleep(0.5)

    r = rospy.Rate(10)
    val = 0.0
    step = 0.1

    while not rospy.is_shutdown():
        pub.publish(Float64(val))
        rospy.loginfo_throttle(1.0, "publishing joint0=%0.3f (connections=%d)", val, pub.get_num_connections())

        val += step
        if val > 0.5 or val < -0.5:
            step *= -1.0

        r.sleep()

if __name__ == "__main__":
    main()