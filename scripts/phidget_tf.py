#!/usr/bin/env python3
import rospy
import tf
from phidget_pub.msg import SpatialOrientation  # Passe dies entsprechend dem Namen der Nachricht an

# Erzeugung eines globalen tf-TransformBroadcasters
br = tf.TransformBroadcaster()

# Initiale Ausrichtung (Quaternion für Ausgangszustand)
previous_quat = [0.0, 0.0, 0.0, 1.0]  # (x, y, z, w) der Quaternionen für den Ursprung

def orientation_callback(msg):
    global previous_quat
    
    # Extrahiere roll und pitch aus der Nachricht
    roll = msg.roll
    pitch = msg.pitch

    # yaw wird auf 0 gesetzt
    yaw = 0.0

    # Erzeuge die Quaternionen-Repräsentation aus roll, pitch, yaw
    quat = tf.transformations.quaternion_from_euler(roll, pitch, yaw)

    # Hier stellen wir sicher, dass wir nur die Rotation anpassen, nicht die Position
    # Der Ursprung bleibt (0,0,0), aber die Rotation wird durch quat geändert.
    br.sendTransform((0.0, 0.0, 0.0),
                     quat,
                     rospy.Time.now(),
                     "phidget_link",       # Child-Frame
                     "base_link")  # Parent-Frame
    
    # Speichern des aktuellen Quaternionen für den nächsten Loop
    previous_quat = quat

def listener():
    rospy.init_node('imu_tf_broadcaster', anonymous=True)
    # Abonniere das Topic /cjt/robot_orientation
    rospy.Subscriber("/cjt/robot_orientation", SpatialOrientation, orientation_callback)
    rospy.spin()

if __name__ == '__main__':
    listener()
