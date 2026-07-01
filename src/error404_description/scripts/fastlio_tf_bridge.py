#!/usr/bin/env python3
import rospy
import tf2_ros
import tf.transformations as tf_trans
import numpy as np
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped

class FastLioTfBridge:
    def __init__(self):
        rospy.init_node('fastlio_tf_bridge', anonymous=True)
        
        # --- 1. PARAMETER & FRAME-MAPPING ---
        self.map_frame = rospy.get_param('~map_frame', 'map')                   # Der globale, flache Nullpunkt
        self.world_frame = rospy.get_param('~world_frame', 'camera_init')       # Die schiefe FAST-LIO Welt
        self.base_frame = rospy.get_param('~base_frame', 'base_footprint')      # Euer Roboter auf dem Boden
        
        self.odom_sensor_frame = rospy.get_param('~odom_sensor_frame', 'body')  # Sensor-Name im FAST-LIO Topic
        self.urdf_sensor_frame = rospy.get_param('~urdf_sensor_frame', 'livox_frame') # Sensor-Name in der URDF
        
        # --- 2. TF INFRASTRUKTUR ---
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        
        # Normaler Broadcaster für die Bewegung, statischer für die Karten-Nullung
        self.tf_broadcaster = tf2_ros.TransformBroadcaster()
        self.static_broadcaster = tf2_ros.StaticTransformBroadcaster()
        
        # --- 3. PUBLISHER & SUBSCRIBER ---
        # Das finale Topic für eure lokalen Planer (z.B. move_base, teb_local_planner)
        self.odom_pub = rospy.Publisher('/odometry/base_footprint', Odometry, queue_size=10)
        
        # Matrizen-Speicher
        self.T_sensor_to_base = None
        self.T_map_to_world = None
        
        # Ablauf starten: Erst URDF laden, dann auf Daten lauschen
        self.get_static_transform()
        self.odom_sub = rospy.Subscriber('/Odometry', Odometry, self.odom_callback, queue_size=10)
        
        rospy.loginfo("FastLio TF Bridge aktiv. Warte auf Sensordaten...")

    def get_static_transform(self):
        """ Holt sich genau einmal den starren Hebelarm aus der URDF """
        rospy.loginfo(f"Lese Hebelarm aus URDF: {self.base_frame} -> {self.urdf_sensor_frame} ...")
        
        while not rospy.is_shutdown() and self.T_sensor_to_base is None:
            try:
                # Wir fragen den TF-Baum nach der Verschraubung
                trans = self.tf_buffer.lookup_transform(self.base_frame, self.urdf_sensor_frame, rospy.Time(0), rospy.Duration(1.0))
                
                t = [trans.transform.translation.x, trans.transform.translation.y, trans.transform.translation.z]
                q = [trans.transform.rotation.x, trans.transform.rotation.y, trans.transform.rotation.z, trans.transform.rotation.w]
                
                # Matrix aufbauen und direkt invertieren (da wir später vom Sensor ZURÜCK zum Roboter rechnen)
                T_base_to_sensor = tf_trans.quaternion_matrix(q)
                T_base_to_sensor[0:3, 3] = t
                self.T_sensor_to_base = tf_trans.inverse_matrix(T_base_to_sensor)
                
                rospy.loginfo("Hebelarm erfolgreich geladen!")
                
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
                rospy.logwarn("Warte auf robot_state_publisher (URDF)...")
                rospy.sleep(1.0)

    def odom_callback(self, msg):
        """ Wird bei jeder neuen Position von FAST-LIO (ca. 50Hz) aufgerufen """
        
        # Sicherheitsabbruch, falls URDF fehlt oder Frame-Name falsch ist
        if self.T_sensor_to_base is None or msg.child_frame_id != self.odom_sensor_frame:
            return
            
        # --- SCHRITT A: FAST-LIO BEWEGUNG LESEN ---
        t_odom = [msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z]
        q_odom = [msg.pose.pose.orientation.x, msg.pose.pose.orientation.y, msg.pose.pose.orientation.z, msg.pose.pose.orientation.w]
        
        T_world_to_sensor = tf_trans.quaternion_matrix(q_odom)
        T_world_to_sensor[0:3, 3] = t_odom
        
        # --- SCHRITT B: HEBELARM HERAUSRECHNEN (URDF anwenden) ---
        # Berechnet die Position des Roboters im (noch schiefen) camera_init-Raum
        T_world_to_base = np.dot(T_world_to_sensor, self.T_sensor_to_base)
        
        # --- SCHRITT C: AUTO-ALIGNMENT (Einmalig beim Start) ---
        if self.T_map_to_world is None:
            # Die allererste Pose wird als Nullpunkt genommen und invertiert.
            # Das drückt die schiefe Welt exakt flach auf den Boden (Map).
            self.T_map_to_world = tf_trans.inverse_matrix(T_world_to_base)
            
            t_static = TransformStamped()
            t_static.header.stamp = msg.header.stamp 
            t_static.header.frame_id = self.map_frame
            t_static.child_frame_id = self.world_frame
            
            t_inv = tf_trans.translation_from_matrix(self.T_map_to_world)
            q_inv = tf_trans.quaternion_from_matrix(self.T_map_to_world)
            
            t_static.transform.translation.x = t_inv[0]
            t_static.transform.translation.y = t_inv[1]
            t_static.transform.translation.z = t_inv[2]
            t_static.transform.rotation.x = q_inv[0]
            t_static.transform.rotation.y = q_inv[1]
            t_static.transform.rotation.z = q_inv[2]
            t_static.transform.rotation.w = q_inv[3]
            
            self.static_broadcaster.sendTransform(t_static)
            rospy.loginfo("--- AUTO-ALIGNMENT ERFOLGREICH ---")
            rospy.loginfo(f"Der Map-Frame '{self.map_frame}' wurde flach auf den Boden generiert.")
        
        # --- SCHRITT D: DEN TF-BAUM PUBLIZIEREN (Für RViz und die Struktur) ---
        t_new = tf_trans.translation_from_matrix(T_world_to_base)
        q_new = tf_trans.quaternion_from_matrix(T_world_to_base)
        
        t = TransformStamped()
        t.header.stamp = msg.header.stamp 
        t.header.frame_id = self.world_frame
        t.child_frame_id = self.base_frame
        
        t.transform.translation.x = t_new[0]
        t.transform.translation.y = t_new[1]
        t.transform.translation.z = t_new[2]
        t.transform.rotation.x = q_new[0]
        t.transform.rotation.y = q_new[1]
        t.transform.rotation.z = q_new[2]
        t.transform.rotation.w = q_new[3]
        
        self.tf_broadcaster.sendTransform(t)

        # --- SCHRITT E: DIE PERFEKTE ODOMETRIE PUBLIZIEREN (Für den Planer/cmd_vel) ---
        # Um die perfekt waagrechte Position im map-Frame zu erhalten, 
        # verrechnen wir die Bewegung noch mit unserer Auto-Alignment-Nullung:
        T_map_to_base = np.dot(self.T_map_to_world, T_world_to_base)
        
        t_odom_pub = tf_trans.translation_from_matrix(T_map_to_base)
        q_odom_pub = tf_trans.quaternion_from_matrix(T_map_to_base)

        odom_msg = Odometry()
        odom_msg.header.stamp = msg.header.stamp
        odom_msg.header.frame_id = self.map_frame       # Bezug ist jetzt unsere flache Karte
        odom_msg.child_frame_id = self.base_frame       # Zeigt auf den Boden

        odom_msg.pose.pose.position.x = t_odom_pub[0]
        odom_msg.pose.pose.position.y = t_odom_pub[1]
        odom_msg.pose.pose.position.z = t_odom_pub[2]

        odom_msg.pose.pose.orientation.x = q_odom_pub[0]
        odom_msg.pose.pose.orientation.y = q_odom_pub[1]
        odom_msg.pose.pose.orientation.z = q_odom_pub[2]
        odom_msg.pose.pose.orientation.w = q_odom_pub[3]

        # Geschwindigkeiten (Twist) aus FAST-LIO 1:1 durchreichen
        odom_msg.twist.twist = msg.twist.twist

        self.odom_pub.publish(odom_msg)

if __name__ == '__main__':
    try:
        FastLioTfBridge()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass