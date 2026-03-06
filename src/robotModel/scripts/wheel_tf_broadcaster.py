#!/usr/bin/env python3

import rospy
import tf
import tf2_ros
from std_msgs.msg import Float32MultiArray
import math

# Namen der Räder im URDF
WHEEL_NAMES = [
    "Rad_VL", "Rad_VLM", "Rad_HLM", "Rad_HL",
    "Rad_VR", "Rad_VRM", "Rad_HRM", "Rad_HR"
]

# Speichert die aktuellen Rotationswinkel der Räder
wheel_angles = {wheel: 0.0 for wheel in WHEEL_NAMES}

def rpm_to_rad_s(rpm):
    return rpm * (2 * math.pi / 60)

# Initialisiere eine Variable, um die Verschiebung nur einmal vorzunehmen
left_wheels_shifted = False

def get_wheel_positions(tf_buffer):
    global left_wheels_shifted
    positions = {}
    
    for wheel in WHEEL_NAMES:
        try:
            # Abrufen der Transformation für jedes Rad
            trans = tf_buffer.lookup_transform("phidget_link", wheel, rospy.Time(0), rospy.Duration(1.0))
            x, y, z = trans.transform.translation.x, trans.transform.translation.y, trans.transform.translation.z
            
            # Verschiebung der linken Räder nur einmal vornehmen
            if ("VL" in wheel or "VLM" in wheel or "HL" in wheel or "HLM" in wheel) and not left_wheels_shifted:
                y -= 100.1  # Verschiebe die linken Räder nach rechts (Anpassen des Werts nach Bedarf)
                left_wheels_shifted = True  # Setze die Variable auf True, um die Verschiebung zu verhindern
            
            positions[wheel] = (x, y, z)
            # rospy.loginfo(f"Position for {wheel}: {positions[wheel]}")  # Debugging-Zeile
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
            rospy.logwarn(f"Could not get transform for {wheel}: {e}")
            positions[wheel] = (0, 0, 0)  # Setzen auf Null, wenn Transformation nicht gefunden wird
    
    return positions


def callback(msg, tf_buffer):
    if len(msg.data) != 8:
        rospy.logerr("Received RPM array does not have 8 elements!")
        return

    wheel_positions = get_wheel_positions(tf_buffer)
    br = tf.TransformBroadcaster()
    current_time = rospy.Time.now()
    dt = 1.0 / 10.0  # Angenommene Frequenz von 30 Hz

    for i, rpm in enumerate(msg.data):
        angular_velocity = rpm_to_rad_s(rpm)
        wheel_angles[WHEEL_NAMES[i]] += angular_velocity * dt  # Winkel fortlaufend addieren
        quat = tf.transformations.quaternion_from_euler(0, wheel_angles[WHEEL_NAMES[i]], 0)
        
        pos = wheel_positions.get(WHEEL_NAMES[i], (0, 0, 0))
        
        br.sendTransform(
            pos,
            quat,
            current_time,
            WHEEL_NAMES[i],
            "base_link"
        )

def main():
    rospy.init_node("wheel_tf_publisher")
    
    # Initialisiere TF-Listener
    tf_buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(tf_buffer)

    # Subscriber für RPM-Daten
    rospy.Subscriber("/cjt/skid_rpm_real", Float32MultiArray, callback, tf_buffer)
    rospy.spin()

if __name__ == "__main__":
    main()
