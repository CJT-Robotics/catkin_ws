#!/usr/bin/env python3
import rospy
import csv
import tf2_ros
import math

class PathRecorder:
    def __init__(self):
        rospy.init_node('cjt_path_recorder')
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        
        self.file_path = rospy.get_param('~file_path', '/tmp/cjt_path.csv')
        self.record_distance = rospy.get_param('~record_distance', 0.2) # Alle 20cm speichern
        
        self.path = []
        self.last_x = None
        self.last_y = None

    def run(self):
        rate = rospy.Rate(10)
        rospy.loginfo(f"Starte Aufzeichnung in: {self.file_path}")
        
        while not rospy.is_shutdown():
            try:
                trans = self.tf_buffer.lookup_transform('map', 'base_link', rospy.Time(0))
                x = trans.transform.translation.x
                y = trans.transform.translation.y
                
                # Nur speichern, wenn Distanz zum letzten Punkt groß genug ist
                if self.last_x is None or math.hypot(x - self.last_x, y - self.last_y) >= self.record_distance:
                    self.path.append((x, y))
                    self.last_x = x
                    self.last_y = y
                    rospy.loginfo(f"Wegpunkt gespeichert: X={x:.2f}, Y={y:.2f}")
                    
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
                pass
            
            rate.sleep()

    def save_to_csv(self):
        with open(self.file_path, mode='w', newline='') as file:
            writer = csv.writer(file)
            writer.writerow(['x', 'y'])
            for p in self.path:
                writer.writerow([p[0], p[1]])
        rospy.loginfo(f"Pfad mit {len(self.path)} Punkten gespeichert.")

if __name__ == '__main__':
    recorder = PathRecorder()
    rospy.on_shutdown(recorder.save_to_csv)
    recorder.run()