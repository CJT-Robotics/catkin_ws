#!/usr/bin/env python3

import rospy
import tf
import tf.transformations as tft
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import String

class TFManager:
    def __init__(self):
        rospy.init_node("tf_manager", anonymous=True)
        self.tf_broadcaster = tf.TransformBroadcaster()
        self.frames = {}  # Dictionary für mehrere Frames
        self.subscriber = rospy.Subscriber("tf_update", String, self.update_tf)
        rospy.Timer(rospy.Duration(0.1), self.publish_tfs)
        rospy.loginfo("TF Manager gestartet")

    def add_frame(self, parent_frame: str, child_frame: str, offset=[0.0, 0.0, 0.0], rotation=[0.0, 0.0, 0.0], draw_line=False):
        self.frames[child_frame] = {
            "parent": parent_frame,
            "offset": offset,
            "rotation": rotation,
            "draw_line": draw_line
        }
        rospy.loginfo(f"Frame hinzugefügt: {child_frame} mit Parent {parent_frame}, Linie: {draw_line}")

    def update_tf(self, msg: String):
        try:
            data = msg.data.split()
            if len(data) == 9:  # Es werden jetzt 9 Parameter erwartet: 3 für Offset und 3 für Rotation (Roll, Pitch, Yaw), 1 für Linie
                child_frame, parent_frame = data[0], data[1]
                offset = list(map(float, data[2:5]))  # x, y, z Offset
                rotation = list(map(float, data[5:8]))  # Roll, Pitch, Yaw
                draw_line = data[8].lower() == "true"  # Wahr oder Falsch für Linie
                
                if child_frame in self.frames:
                    self.frames[child_frame]["offset"] = offset
                    self.frames[child_frame]["rotation"] = rotation
                    self.frames[child_frame]["draw_line"] = draw_line
                else:
                    self.add_frame(parent_frame, child_frame, offset, rotation, draw_line)
            else:
                rospy.logwarn("Ungültige Anzahl an Parametern in der Nachricht")
        except Exception as e:
            rospy.logerr(f"Fehler beim Verarbeiten der Nachricht: {e}")

    def publish_tfs(self, event):
        for child_frame, data in self.frames.items():
            # Umwandlung der Euler-Winkel (Roll, Pitch, Yaw) in einen Quaternionen
            quaternion = tft.quaternion_from_euler(*data["rotation"])
            
            # Veröffentlichung der TF
            self.tf_broadcaster.sendTransform(
                data["offset"],
                quaternion,
                rospy.Time.now(),
                child_frame,
                data["parent"]
            )

if __name__ == "__main__":
    try:
        tf_manager = TFManager()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
