#!/usr/bin/env python3

import rospy
import tf2_ros
import geometry_msgs.msg
from geometry_msgs.msg import Twist, PoseStamped
from sensor_msgs.msg import Joy
import tf.transformations as tf_trans
import numpy as np
import tempfile
import os
import warnings

# Solver-Kombination
from trac_ik_python.trac_ik import IK
from ikpy.chain import Chain

from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from interactive_markers.interactive_marker_server import InteractiveMarkerServer
from interactive_markers.menu_handler import MenuHandler
from visualization_msgs.msg import InteractiveMarkerControl
from visualization_msgs.msg import InteractiveMarker
from visualization_msgs.msg import Marker

class TracIKInteractiveNode:
    def __init__(self):
        rospy.init_node('ik_node')

        param_name = rospy.search_param('robot_description')
        if not param_name:
            rospy.logerr("Konnte 'robot_description' nicht finden!")
            return
        
        urdf_string = rospy.get_param(param_name)

        self.base_link = "base_link"
        self.tip_link = "arm_6_roll_top"

        # TRAC-IK initialisieren
        self.ik_solver = IK(self.base_link, self.tip_link, urdf_string=urdf_string, timeout=0.01, epsilon=1e-4)
        self.joint_names = self.ik_solver.joint_names
        rospy.loginfo(f"TRAC-IK Gelenke (Reihenfolge beachten!): {self.joint_names}")

        with tempfile.NamedTemporaryFile(mode='w', delete=False, suffix='.urdf') as f:
            f.write(urdf_string)
            self.urdf_path = f.name

        self.arm_chain_elements = [
            "base_link", "arm_1_waist_base_fixed", "arm_1_waist_base", "arm_1_waist_joint", "arm_1_waist_link",
            "arm_1_waist_top_fixed", "arm_1_waist_top", "arm_2_shoulder_base_fixed", "arm_2_shoulder_base",
            "arm_2_shoulder_joint", "arm_2_shoulder_link", "arm_2_shoulder_top_fixed", "arm_2_shoulder_top",
            "arm_3_elbow_base_fixed", "arm_3_elbow_base", "arm_3_elbow_joint", "arm_3_elbow_link",
            "arm_3_elbow_top_fixed", "arm_3_elbow_top", "arm_4_wrist_base_fixed", "arm_4_wrist_base",
            "arm_4_wrist_joint", "arm_4_wrist_link", "arm_4_wrist_top_fixed", "arm_4_wrist_top",
            "arm_5_yawpitch_base_fixed", "arm_5_yawpitch_base", "arm_5_yawpitch_joint", "arm_5_yawpitch_link",
            "arm_5_yawpitch_top_fixed", "arm_5_yawpitch_top", "arm_6_roll_base_fixed", "arm_6_roll_base",
            "arm_6_roll_joint", "arm_6_roll_link", "arm_6_roll_top_fixed", "arm_6_roll_top"
        ]

        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            self.fk_chain = Chain.from_urdf_file(self.urdf_path, base_elements=self.arm_chain_elements, active_links_mask=None)

        self.target_pub = rospy.Publisher('arm_target_joint_states', JointState, queue_size=1)

        self.approve_enabled = True
        self.enable_sub = rospy.Subscriber('ik_approve_enable', Bool, self.enable_cb)
        
        self.auto_publish = False
        self.auto_pub_sub = rospy.Subscriber('ik_auto_publish', Bool, self.auto_pub_cb)

        # --- Externe API: Pose Lesen und Setzen ---
        self.pose_pub = rospy.Publisher('/cjt/ik_target_pose_get', PoseStamped, queue_size=1)
        self.pose_sub = rospy.Subscriber('/cjt/ik_target_pose_set', PoseStamped, self.set_pose_cb)
        # ------------------------------------------

        # --- SpaceMouse Konfiguration ---
        self.spacenav_lin_speed = 0.1
        self.spacenav_ang_speed = 0.5
        self.spacenav_deadzone = 0.07
        
        self.invert_lin_x = False
        self.invert_lin_y = True
        self.invert_lin_z = True
        self.invert_ang_x = False
        self.invert_ang_y = True
        self.invert_ang_z = True

        # --- SpaceMouse Tasten & State Machine ---
        self.btn_idx_home = 6
        self.btn_idx_middle = 7
        self.btn_idx_left = 8
        self.btn_idx_right = 9
        self.btn_idx_custom = 14

        # --- Greifer Konfiguration ---
        self.gripper_joint_names = ["arm_7_gripper_joint_1_joint", "arm_7_gripper_joint_2_joint"]
        self.btn_idx_gripper_open = 0
        self.btn_idx_gripper_close = 1
        
        self.gripper_angle = 0.0
        self.gripper_speed = 1.0
        self.gripper_min = np.radians(-30.0)
        self.gripper_max = np.radians(45.0)
        
        self.last_gripper_time = rospy.Time.now()
        rospy.Timer(rospy.Duration(0.05), self.gripper_update_cb) 
        # ----------------------------------

        # --- Fest definierte Posen (inkl. Greifer) ---
        self.angles_home   = self.create_angles([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 100.0)
        self.angles_middle = self.create_angles([0.0, 35.0, 16.0, 0.0, 0.0, 0.0], 0.0)
        self.angles_left   = self.create_angles([140.0, 90.0, 20.0, 0.0, 80.0, 50.0], 100.0)
        self.angles_right  = self.create_angles([-160.0, 90.0, -50.0, 0.0, -80.0, -50.0], 100.0)
        
        self.angles_custom = None 
        self.custom_btn_press_time = None

        self.is_home = False
        self.current_buttons = [] 
        self.last_buttons = []
        
        self.spacenav_joy_sub = rospy.Subscriber('spacenav/joy', Joy, self.spacenav_joy_cb)
        self.last_spacenav_time = rospy.Time.now()
        self.spacenav_sub = rospy.Subscriber('spacenav/twist', Twist, self.spacenav_cb)

        self.current_angles = [0.0] * self.ik_solver.number_of_joints
        self.preview_angles = [0.0] * self.ik_solver.number_of_joints
        self.first_real_state_received = False
        self.ik_valid = True 

        self.real_joint_sub = rospy.Subscriber('/joint_states', JointState, self.joint_state_cb)

        self.keepout_min = np.array([-0.55, -1.0, 0.0])  
        self.keepout_max = np.array([ -0.25,  1.0, 0.5])  
        
        self.keepout_pub = rospy.Publisher('ik_keepout_zone', Marker, queue_size=1, latch=True)
        self.publish_keepout_marker()

        self.last_ik_time = rospy.Time.now()
        self.ik_cooldown = rospy.Duration(0.033) 

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.tf2_broadcaster = tf2_ros.TransformBroadcaster()

        self.menu_handler = MenuHandler()
        self.menu_handler.insert("Prove", callback=self.approve_callback)

        self.server = InteractiveMarkerServer("arm_ik_target")
        self.create_interactive_marker()

    def create_angles(self, arm_angles_deg, gripper_deg):
        return {
            'arm': [np.radians(a) for a in arm_angles_deg],
            'gripper': np.radians(gripper_deg)
        }

    def log_joint_angles(self):
        deg_angles = np.degrees(self.preview_angles)
        formatted_angles = [f"{a:6.1f}°" for a in deg_angles]
        gripper_deg = np.degrees(self.gripper_angle)
        rospy.loginfo_throttle(0.5, f"Ziel Gelenke: [{', '.join(formatted_angles)}] | Greifer: {gripper_deg:.1f}°")

    def publish_current_pose(self, pose):
        """Hilfsfunktion: Veröffentlicht die aktuelle Ziel-Pose."""
        msg = PoseStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = self.base_link
        msg.pose = pose
        self.pose_pub.publish(msg)

    def set_pose_cb(self, msg):
        """Callback: Setzt die Ziel-Pose von extern (Topic)."""
        if self.is_home:
            rospy.logwarn_throttle(1.0, "In Home-Position. Externes Setzen über Topic blockiert.")
            return
            
        if rospy.Time.now() - self.last_ik_time < self.ik_cooldown:
            return

        # Marker aktualisieren
        self.server.setPose("ik_target", msg.pose)
        self.server.applyChanges()

        # IK berechnen
        self.execute_ik(msg.pose, "ik_target")

    def compute_fk(self, target_angles):
        ikpy_angles = [0.0] * len(self.fk_chain.links)
        joint_idx = 0
        for i, link in enumerate(self.fk_chain.links):
            if link.name in self.joint_names:
                ikpy_angles[i] = target_angles[joint_idx]
                joint_idx += 1
        return self.fk_chain.forward_kinematics(ikpy_angles, full_kinematics=True)

    def matrix_to_quaternion(self, rot_matrix):
        t = np.trace(rot_matrix)
        if t > 0:
            M = np.sqrt(t + 1.0) * 2
            qw, qx, qy, qz = 0.25 * M, (rot_matrix[2,1]-rot_matrix[1,2])/M, (rot_matrix[0,2]-rot_matrix[2,0])/M, (rot_matrix[1,0]-rot_matrix[0,1])/M
        else:
            if (rot_matrix[0,0] > rot_matrix[1,1]) and (rot_matrix[0,0] > rot_matrix[2,2]):
                M = np.sqrt(1.0 + rot_matrix[0,0] - rot_matrix[1,1] - rot_matrix[2,2]) * 2
                qw, qx, qy, qz = (rot_matrix[2,1]-rot_matrix[1,2])/M, 0.25 * M, (rot_matrix[0,1]+rot_matrix[1,0])/M, (rot_matrix[0,2]+rot_matrix[2,0])/M
            elif rot_matrix[1,1] > rot_matrix[2,2]:
                M = np.sqrt(1.0 + rot_matrix[1,1] - rot_matrix[0,0] - rot_matrix[2,2]) * 2
                qw, qx, qy, qz = (rot_matrix[0,2]-rot_matrix[2,0])/M, (rot_matrix[0,1]+rot_matrix[1,0])/M, 0.25 * M, (rot_matrix[1,2]+rot_matrix[2,1])/M
            else:
                M = np.sqrt(1.0 + rot_matrix[2,2] - rot_matrix[0,0] - rot_matrix[1,1]) * 2
                qw, qx, qy, qz = (rot_matrix[1,0]-rot_matrix[0,1])/M, (rot_matrix[0,2]+rot_matrix[2,0])/M, (rot_matrix[1,2]+rot_matrix[2,1])/M, 0.25 * M
        return qx, qy, qz, qw

    def publish_preview_tfs(self, fk_matrices):
        tf_messages = []
        time_stamp = rospy.Time.now()
        ikpy_root_name = self.fk_chain.links[0].name

        root_anchor = geometry_msgs.msg.TransformStamped()
        root_anchor.header.stamp = time_stamp
        root_anchor.header.frame_id = self.base_link              
        root_anchor.child_frame_id = f"{ikpy_root_name}_preview"  
        root_anchor.transform.rotation.w = 1.0
        tf_messages.append(root_anchor)

        for i, link in enumerate(self.fk_chain.links):
            if link.name == ikpy_root_name: continue
            
            matrix_curr = fk_matrices[i]
            matrix_prev = fk_matrices[i-1]
            relative_matrix = np.dot(np.linalg.inv(matrix_prev), matrix_curr)
            
            trans = relative_matrix[:3, 3]
            qx, qy, qz, qw = self.matrix_to_quaternion(relative_matrix[:3, :3])

            t_msg = geometry_msgs.msg.TransformStamped()
            t_msg.header.stamp = time_stamp
            
            parent_name = self.fk_chain.links[i-1].name
            t_msg.header.frame_id = f"{parent_name}_preview"
            t_msg.child_frame_id = f"{link.name}_preview"
            
            t_msg.transform.translation.x, t_msg.transform.translation.y, t_msg.transform.translation.z = trans
            t_msg.transform.rotation.x, t_msg.transform.rotation.y, t_msg.transform.rotation.z, t_msg.transform.rotation.w = qx, qy, qz, qw
            
            tf_messages.append(t_msg)

        self.tf2_broadcaster.sendTransform(tf_messages)

    def publish_target_states(self):
        msg = JointState()
        msg.header.stamp = rospy.Time.now()
        msg.name = list(self.joint_names) + self.gripper_joint_names
        msg.position = list(self.preview_angles) + [self.gripper_angle, -self.gripper_angle]
        self.target_pub.publish(msg)

    def gripper_update_cb(self, event):
        if not self.current_buttons or self.is_home:
            return
            
        now = rospy.Time.now()
        dt = (now - self.last_gripper_time).to_sec()
        self.last_gripper_time = now

        if dt > 0.1: dt = 0.05

        changed = False
        try:
            if self.current_buttons[self.btn_idx_gripper_close] == 1:
                self.gripper_angle += self.gripper_speed * dt
                changed = True
            elif self.current_buttons[self.btn_idx_gripper_open] == 1:
                self.gripper_angle -= self.gripper_speed * dt
                changed = True
        except IndexError:
            pass 

        if changed:
            self.gripper_angle = np.clip(self.gripper_angle, self.gripper_min, self.gripper_max)
            gripper_deg = np.degrees(self.gripper_angle)
            rospy.loginfo_throttle(0.2, f"Greifer-Winkel: {gripper_deg:.1f}°")

            if self.auto_publish and self.approve_enabled:
                self.publish_target_states()

    def spacenav_joy_cb(self, msg):
        self.current_buttons = list(msg.buttons) 

        if not self.last_buttons:
            self.last_buttons = list(msg.buttons)
            return

        for i, state in enumerate(msg.buttons):
            prev_state = self.last_buttons[i]
            
            if state == 1 and prev_state == 0:
                if i == self.btn_idx_custom:
                    self.custom_btn_press_time = rospy.Time.now()
                
            elif state == 0 and prev_state == 1:
                if i == self.btn_idx_custom and self.custom_btn_press_time is not None:
                    duration = (rospy.Time.now() - self.custom_btn_press_time).to_sec()
                    self.custom_btn_press_time = None
                    
                    if self.is_home:
                        rospy.logwarn("In Home-Position. Custom-Button blockiert.")
                        continue

                    if duration > 1.0 or self.angles_custom is None:
                        self.angles_custom = {
                            'arm': list(self.preview_angles),
                            'gripper': self.gripper_angle
                        }
                        rospy.loginfo("Neue benutzerdefinierte Gelenk-Position (inkl. Greifer) gespeichert!")
                    else:
                        self.jump_to_angles(self.angles_custom, "Custom")
                
                elif i == self.btn_idx_middle:
                    self.jump_to_angles(self.angles_middle, "Mitte")
                    if self.is_home:
                        self.is_home = False
                        rospy.loginfo("Arm verlässt Home-Position. Steuerung freigegeben.")
                        
                elif i == self.btn_idx_home:
                    if self.is_home: continue 
                    
                    diff_rad = np.array(self.preview_angles) - np.array(self.angles_middle['arm'])
                    max_err_deg = np.max(np.abs(np.degrees(diff_rad)))
                    
                    if max_err_deg <= 15.0: 
                        self.jump_to_angles(self.angles_home, "Home")
                        self.is_home = True
                        rospy.loginfo("Home-Position erreicht. Arm ist blockiert.")
                    else:
                        rospy.logwarn(f"Winkel weichen zu stark ab (Abw: {max_err_deg:.1f}°)! Bitte erst in die Mitte fahren.")
                            
                elif i == self.btn_idx_left:
                    if not self.is_home:
                        self.jump_to_angles(self.angles_left, "Links")
                    else:
                        rospy.logwarn("In Home-Position. Links-Button blockiert.")
                        
                elif i == self.btn_idx_right:
                    if not self.is_home:
                        self.jump_to_angles(self.angles_right, "Rechts")
                    else:
                        rospy.logwarn("In Home-Position. Rechts-Button blockiert.")

        self.last_buttons = list(msg.buttons)

    def jump_to_angles(self, target_data, name):
        self.preview_angles = list(target_data['arm'])
        self.gripper_angle = target_data['gripper']
        
        fk_matrices = self.compute_fk(self.preview_angles)
        ee_matrix = fk_matrices[-1]

        p = geometry_msgs.msg.Pose()
        p.position.x = ee_matrix[0, 3]
        p.position.y = ee_matrix[1, 3]
        p.position.z = ee_matrix[2, 3]

        qx, qy, qz, qw = self.matrix_to_quaternion(ee_matrix[:3, :3])
        p.orientation.x = qx
        p.orientation.y = qy
        p.orientation.z = qz
        p.orientation.w = qw

        self.server.setPose("ik_target", p)
        self.server.applyChanges()

        self.ik_valid = True
        self.update_marker_color(self.ik_valid, "ik_target")
        self.publish_preview_tfs(fk_matrices)
        self.publish_current_pose(p)

        rospy.loginfo(f"Fahre Position an: {name}")
        self.log_joint_angles()

        if self.auto_publish and self.approve_enabled:
            self.publish_target_states()

    def apply_deadzone(self, value):
        if abs(value) < self.spacenav_deadzone:
            return 0.0
        return value

    def spacenav_cb(self, msg):
        if self.is_home:
            return

        now = rospy.Time.now()
        dt = (now - self.last_spacenav_time).to_sec()
        self.last_spacenav_time = now

        if dt > 0.1: dt = 0.01

        lx = self.apply_deadzone(msg.linear.x)
        ly = self.apply_deadzone(msg.linear.y)
        lz = self.apply_deadzone(msg.linear.z)
        ax = self.apply_deadzone(msg.angular.x)
        ay = self.apply_deadzone(msg.angular.y)
        az = self.apply_deadzone(msg.angular.z)

        if lx == 0.0 and ly == 0.0 and lz == 0.0 and ax == 0.0 and ay == 0.0 and az == 0.0:
            return

        marker = self.server.get("ik_target")
        if marker is None: return
        
        p = marker.pose

        inv_lx = -1.0 if self.invert_lin_x else 1.0
        inv_ly = -1.0 if self.invert_lin_y else 1.0
        inv_lz = -1.0 if self.invert_lin_z else 1.0
        inv_ax = -1.0 if self.invert_ang_x else 1.0
        inv_ay = -1.0 if self.invert_ang_y else 1.0
        inv_az = -1.0 if self.invert_ang_z else 1.0

        # --- LOKALE (TCP) BEWEGUNGS-STEUERUNG ---
        
        q_current = [p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]
        rot_mat = tf_trans.quaternion_matrix(q_current)[:3, :3] 
        
        dx = (lx * inv_lx) * self.spacenav_lin_speed * dt
        dy = (ly * inv_ly) * self.spacenav_lin_speed * dt
        dz = (lz * inv_lz) * self.spacenav_lin_speed * dt
        v_local = np.array([dx, dy, dz])
        
        v_global = np.dot(rot_mat, v_local)

        p.position.x += v_global[0]
        p.position.y += v_global[1]
        p.position.z += v_global[2]

        wx = (ax * inv_ax) * self.spacenav_ang_speed * dt
        wy = (ay * inv_ay) * self.spacenav_ang_speed * dt
        wz = (az * inv_az) * self.spacenav_ang_speed * dt
        
        q_rot_local = tf_trans.quaternion_from_euler(wx, wy, wz)
        
        q_new = tf_trans.quaternion_multiply(q_current, q_rot_local)
        
        p.orientation.x = q_new[0]
        p.orientation.y = q_new[1]
        p.orientation.z = q_new[2]
        p.orientation.w = q_new[3]
        
        # ----------------------------------------

        self.server.setPose("ik_target", p)
        self.server.applyChanges()

        self.execute_ik(p, "ik_target")

    def process_feedback(self, feedback):
        if rospy.Time.now() - self.last_ik_time < self.ik_cooldown:
            return
        self.execute_ik(feedback.pose, feedback.marker_name)

    def execute_ik(self, target_pose, marker_name, ignore_keepout=False):
        self.last_ik_time = rospy.Time.now()
        
        px = target_pose.position.x
        py = target_pose.position.y
        pz = target_pose.position.z

        euler = tf_trans.euler_from_quaternion([
            target_pose.orientation.x,
            target_pose.orientation.y,
            target_pose.orientation.z,
            target_pose.orientation.w
        ])
        roll, pitch, yaw = np.degrees(euler[0]), np.degrees(euler[1]), np.degrees(euler[2])
        rospy.loginfo_throttle(0.5, f"Aktuelles Ziel | X:{px:.3f} Y:{py:.3f} Z:{pz:.3f} | R:{roll:.1f}° P:{pitch:.1f}° Y:{yaw:.1f}°")

        if not ignore_keepout and (self.keepout_min[0] <= px <= self.keepout_max[0] and
            self.keepout_min[1] <= py <= self.keepout_max[1] and
            self.keepout_min[2] <= pz <= self.keepout_max[2]):
            
            if self.ik_valid: 
                self.ik_valid = False
                self.update_marker_color(self.ik_valid, marker_name)
                rospy.logwarn_throttle(1.0, "Ziel liegt in der Sperrzone! IK blockiert.")
            return 

        sol = self.ik_solver.get_ik(
            self.preview_angles,
            px, py, pz,
            target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w
        )

        if sol is not None:
            temp_preview_angles = list(sol)
            fk_matrices = self.compute_fk(temp_preview_angles)
            
            pos_array = np.array([px, py, pz])
            tip_pos = fk_matrices[-1][:3, 3]
            distance = np.linalg.norm(pos_array - tip_pos)
            
            if distance > 0.005:
                if self.ik_valid:
                    self.ik_valid = False
                    self.update_marker_color(self.ik_valid, marker_name)
                rospy.logwarn_throttle(1.0, f"Ziel nicht exakt getroffen! Abweichung: {distance*1000:.1f} mm. Preview eingefroren.")
                return 
            
            self.preview_angles = temp_preview_angles

            if not self.ik_valid:
                self.ik_valid = True
                self.update_marker_color(self.ik_valid, marker_name)

            self.publish_preview_tfs(fk_matrices)
            self.publish_current_pose(target_pose)
            self.log_joint_angles()

            if self.auto_publish and self.approve_enabled:
                self.publish_target_states()
        else:
            if self.ik_valid:
                self.ik_valid = False
                self.update_marker_color(self.ik_valid, marker_name)
            rospy.logwarn_throttle(1.0, "Ziel unerreichbar. Preview eingefroren.")

    def enable_cb(self, msg):
        self.approve_enabled = msg.data
        status = "FREIGEGEBEN" if self.approve_enabled else "GESPERRT"
        rospy.loginfo(f"Master-Freigabe ist nun: {status}")

    def auto_pub_cb(self, msg):
        self.auto_publish = msg.data
        modus = "LIVE (Automatisch)" if self.auto_publish else "MANUELL (Klick erforderlich)"
        rospy.loginfo(f"Steuerungs-Modus geändert: {modus}")

    def publish_keepout_marker(self):
        marker = Marker()
        marker.header.frame_id = self.base_link
        marker.header.stamp = rospy.Time.now()
        marker.ns = "keepout_zone"
        marker.id = 0
        marker.type = Marker.CUBE
        marker.action = Marker.ADD

        marker.pose.position.x = (self.keepout_min[0] + self.keepout_max[0]) / 2.0
        marker.pose.position.y = (self.keepout_min[1] + self.keepout_max[1]) / 2.0
        marker.pose.position.z = (self.keepout_min[2] + self.keepout_max[2]) / 2.0
        marker.pose.orientation.w = 1.0

        marker.scale.x = self.keepout_max[0] - self.keepout_min[0]
        marker.scale.y = self.keepout_max[1] - self.keepout_min[1]
        marker.scale.z = self.keepout_max[2] - self.keepout_min[2]

        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 0.3 

        self.keepout_pub.publish(marker)

    def joint_state_cb(self, msg):
        try:
            temp_angles = []
            for name in self.joint_names:
                idx = msg.name.index(name)
                temp_angles.append(msg.position[idx])
            
            self.current_angles = temp_angles
            
            if not self.first_real_state_received:
                self.preview_angles = list(self.current_angles)
                
                if "arm_7_gripper_joint_1_joint" in msg.name:
                    idx = msg.name.index("arm_7_gripper_joint_1_joint")
                    self.gripper_angle = msg.position[idx]
                    
                self.first_real_state_received = True
        except ValueError:
            pass

    def create_interactive_marker(self):
        int_marker = InteractiveMarker()
        int_marker.header.frame_id = self.base_link
        int_marker.name = "ik_target"
        int_marker.description = "Click to approve"
        int_marker.scale = 0.25

        rospy.sleep(0.6) 
        try:
            trans = self.tf_buffer.lookup_transform(self.base_link, self.tip_link, rospy.Time(0), rospy.Duration(1.0))
            int_marker.pose.position.x = trans.transform.translation.x
            int_marker.pose.position.y = trans.transform.translation.y
            int_marker.pose.position.z = trans.transform.translation.z
            int_marker.pose.orientation = trans.transform.rotation
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
            rospy.logwarn(f"TF2 Fehler beim Spawn, nutze Fallback: {e}")
            int_marker.pose.position.x = 0.4
            int_marker.pose.orientation.w = 1.0

        self.visual_marker = Marker()
        self.visual_marker.type = Marker.SPHERE
        self.visual_marker.scale.x = self.visual_marker.scale.y = self.visual_marker.scale.z = 0.08
        self.visual_marker.color.r, self.visual_marker.color.g, self.visual_marker.color.b, self.visual_marker.color.a = 0.0, 1.0, 0.0, 0.9 
        
        visual_control = InteractiveMarkerControl()
        visual_control.interaction_mode = InteractiveMarkerControl.BUTTON
        visual_control.always_visible = True
        visual_control.markers.append(self.visual_marker)
        int_marker.controls.append(visual_control)
        
        for w, x, y, z, axis in [(1,1,0,0,"x"), (1,0,1,0,"z"), (1,0,0,1,"y")]:
            rot_c = InteractiveMarkerControl()
            rot_c.name, rot_c.orientation.w, rot_c.orientation.x, rot_c.orientation.y, rot_c.orientation.z = f"rotate_{axis}", w, x, y, z
            rot_c.interaction_mode = InteractiveMarkerControl.ROTATE_AXIS
            int_marker.controls.append(rot_c)

            move_c = InteractiveMarkerControl()
            move_c.name, move_c.orientation.w, move_c.orientation.x, move_c.orientation.y, move_c.orientation.z = f"move_{axis}", w, x, y, z
            move_c.interaction_mode = InteractiveMarkerControl.MOVE_AXIS
            int_marker.controls.append(move_c)

        self.server.insert(int_marker, self.process_feedback)
        self.menu_handler.apply(self.server, int_marker.name)
        self.server.applyChanges()

    def update_marker_color(self, is_valid, int_marker_name="ik_target"):
        int_marker = self.server.get(int_marker_name)
        if int_marker:
            if is_valid:
                int_marker.controls[0].markers[0].color.r = 0.0
                int_marker.controls[0].markers[0].color.g = 1.0
                int_marker.controls[0].markers[0].color.b = 0.0
            else:
                int_marker.controls[0].markers[0].color.r = 1.0
                int_marker.controls[0].markers[0].color.g = 0.0
                int_marker.controls[0].markers[0].color.b = 0.0
            
            self.server.insert(int_marker)
            self.server.applyChanges()

    def approve_callback(self, feedback):
        if not self.approve_enabled:
            rospy.logwarn("Aktion blockiert: Master-Freigabe ist aktuell entzogen!")
            return

        if not self.ik_valid:
            rospy.logerr("Kann nicht bestaeigen: Aktuelle Kugelposition ist unerreichbar oder ungueltig!")
            return

        self.publish_target_states()
        rospy.loginfo("Sende Zielwinkel an /arm_target_joint_states (Manuell freigegeben)")

    def clean_up(self):
        if hasattr(self, 'urdf_path') and os.path.exists(self.urdf_path):
            os.remove(self.urdf_path)

if __name__ == '__main__':
    node = None
    try:
        node = TracIKInteractiveNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
    finally:
        if node:
            node.clean_up()