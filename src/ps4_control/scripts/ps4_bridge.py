#!/usr/bin/env python3
import rospy
from sensor_msgs.msg import Joy
from ds4_driver.msg import Status, Feedback
from std_msgs.msg import Bool, String
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool, SetBoolRequest

class PS4JoyBridge:
    def __init__(self):
        rospy.init_node('ps4_joy_bridge_node')
        
        self.pub_joy = rospy.Publisher('joy', Joy, queue_size=10)
        self.pub_spacenav_joy = rospy.Publisher('spacenav/joy', Joy, queue_size=10)
        self.pub_spacenav_twist = rospy.Publisher('spacenav/twist', Twist, queue_size=10)
        self.pub_relay = rospy.Publisher('cam_mount/relay_cmd', String, queue_size=10)
        self.pub_feedback = rospy.Publisher('set_feedback', Feedback, queue_size=1)
        
        self.pub_ik_approve_enable = rospy.Publisher('ik_approve_enable', Bool, queue_size=1)
        self.pub_ik_auto_publish = rospy.Publisher('ik_auto_publish', Bool, queue_size=1)
        
        try:
            rospy.wait_for_service('estop_bridge/set_digital_estop', timeout=2.0)
            self.estop_service = rospy.ServiceProxy('estop_bridge/set_digital_estop', SetBool)
        except rospy.ROSException:
            rospy.logwarn("E-Stop Service nicht verfügbar")
            self.estop_service = None
        
        self.sub_status = rospy.Subscriber('status', Status, self.status_callback)
        
        self.current_profile = 1
        self.last_buttons = [0] * 18
        self.last_axes = [0.0] * 6
        
        self.light_state = False
        self.estop_state = False
        
        self.ik_approve_enabled = True
        self.ik_auto_publish = False
        
        self.saved_ik_approve_enabled = True
        self.saved_ik_auto_publish = False
        
        self.deadzone = 0.1

        self.arm_lin_speed = 1
        self.arm_ang_speed = 1
        
        self.rotation_mode_xy = False
        self.rotation_mode_z = False
        
        self.profile_colors = {
            1: (0.0, 0.0, 1.0),
            2: (1.0, 0.0, 0.0)
        }
        

        self.spacenav_button_0 = False  # D-Pad Links -> Greifer öffnen
        self.spacenav_button_1 = False  # D-Pad Rechts -> Greifer schließen
        self.spacenav_button_6 = False  # D-Pad Unten -> Home
        self.spacenav_button_7 = False  # D-Pad Oben -> Middle
        self.spacenav_button_14 = False # Cross -> Custom
        
        self.spacenav_button_2 = False
        self.spacenav_button_3 = False
        self.spacenav_button_8 = False
        self.spacenav_button_9 = False
        
        self.set_led_color(*self.profile_colors[1])

        # Timer für kontinuierliches Publishing mit 50 Hz (0.02 Sekunden)
        self.publish_timer = rospy.Timer(rospy.Duration(0.02), self.publish_loop)
        
        rospy.loginfo("=== PS4 Joy Bridge gestartet ===")
        rospy.loginfo("📌 ALLGEMEIN:")
        rospy.loginfo("  - PS: Profil wechseln (auch während Not-Aus möglich)")
        rospy.loginfo("  - Trackpad: NOT-AUS (deaktiviert IK & Bewegungen)")
        rospy.loginfo("  - Options: Not-Aus zurücksetzen (reaktiviert IK)")
        rospy.loginfo("  - Share: Status anzeigen")
        rospy.loginfo("  - Publish-Rate: 50 Hz (smooth Bewegungen)")
        rospy.loginfo("")
        rospy.loginfo("🔵 PROFIL 1: Fahren + Kamera (blaue LED)")
        rospy.loginfo("  - Linker Stick: Fahren")
        rospy.loginfo("  - Rechter Stick: Kamera")
        rospy.loginfo("  - L3: Enable Motor")
        rospy.loginfo("  - Triangle: Licht")
        rospy.loginfo("  - D-Pad Links/Rechts: Greifer")
        rospy.loginfo("")
        rospy.loginfo("🔴 PROFIL 2: Armsteuerung 6 DOF (rote LED)")
        rospy.loginfo("  - Linker Stick: Translation X/Y")
        rospy.loginfo("  - Rechter Stick: Translation Z")
        rospy.loginfo("  - L2 halten: Rotation um Y und Z (um einen Punkt)")
        rospy.loginfo("  - R2 halten: Rotation um X (eigene Achse)")
        rospy.loginfo("  - D-Pad Oben: Middle-Position (SpaceMouse Button 7)")
        rospy.loginfo("  - D-Pad Unten: Home-Position (SpaceMouse Button 6)")
        rospy.loginfo("  - D-Pad Links: Greifer öffnen (SpaceMouse Button 0)")
        rospy.loginfo("  - D-Pad Rechts: Greifer schließen (SpaceMouse Button 1)")
        rospy.loginfo("  - Cross: Custom-Position speichern/laden (SpaceMouse Button 14)")
        rospy.loginfo("  - Triangle: Licht (einmalig)")
        rospy.loginfo("  - L3: IK Approve toggeln (einmalig)")
        rospy.loginfo("  - R3: IK Auto-Publish toggeln (einmalig)")
        rospy.loginfo("===================================")

    def set_led_color(self, r, g, b):
        feedback = Feedback()
        feedback.set_led = True
        feedback.led_r = r
        feedback.led_g = g
        feedback.led_b = b
        self.pub_feedback.publish(feedback)

    def apply_deadzone(self, value):
        if abs(value) < self.deadzone:
            return 0.0
        return value

    def status_callback(self, msg):
        # Normale Buttons
        current_buttons = [
            msg.button_cross,    # 0
            msg.button_circle,   # 1
            msg.button_triangle, # 2
            msg.button_square,   # 3
            msg.button_l1,       # 4
            msg.button_r1,       # 5
            msg.button_l2,       # 6
            msg.button_r2,       # 7
            msg.button_share,    # 8
            msg.button_options,  # 9
            msg.button_ps,       # 10
            msg.button_trackpad, # 11
            msg.button_l3,       # 12
            msg.button_r3        # 13
        ]
        
        current_buttons.append(msg.button_dpad_up)      # 14
        current_buttons.append(msg.button_dpad_down)    # 15
        current_buttons.append(msg.button_dpad_left)    # 16
        current_buttons.append(msg.button_dpad_right)   # 17
        
        current_axes = [
            msg.axis_left_x,
            msg.axis_left_y,
            msg.axis_l2,
            msg.axis_right_x,
            msg.axis_right_y,
            msg.axis_r2
        ]
        
        if any(current_buttons[14:18]):
            rospy.logdebug(f"D-Pad: O={current_buttons[14]}, U={current_buttons[15]}, L={current_buttons[16]}, R={current_buttons[17]}")

        # --- Profilwechsel (PS-Taste) - IMMER erlaubt, auch bei Not-Aus ---
        if current_buttons[10] == 1 and self.last_buttons[10] == 0:
            # Profilwechsel immer erlaubt (auch während Not-Aus)
            if self.current_profile == 1:
                self.current_profile = 2
                rospy.loginfo("=== 🔴 Profil 2: Armsteuerung 6 DOF aktiviert ===")
                # LED nur ändern wenn kein Not-Aus aktiv
                if not self.estop_state:
                    self.set_led_color(*self.profile_colors[2])
            else:
                self.current_profile = 1
                rospy.loginfo("=== 🔵 Profil 1: Fahrsteuerung aktiviert ===")
                # LED nur ändern wenn kein Not-Aus aktiv
                if not self.estop_state:
                    self.set_led_color(*self.profile_colors[1])
        
        self.current_axes = current_axes
        self.current_buttons = current_buttons
        
        self.spacenav_button_0 = (current_buttons[16] == 1)
        self.spacenav_button_1 = (current_buttons[17] == 1)

        if self.current_profile == 1:
            self.spacenav_button_6 = False
            self.spacenav_button_7 = False
            self.spacenav_button_14 = False
            
        else:
            self.spacenav_button_6 = (current_buttons[15] == 1)
            self.spacenav_button_7 = (current_buttons[14] == 1)

            if current_buttons[0] == 1 and self.last_buttons[0] == 0:
                rospy.loginfo("💾 Custom-Position gespeichert/geladen (SpaceMouse Button 14)")
            self.spacenav_button_14 = (current_buttons[0] == 1)

            self.spacenav_button_2 = False
            self.spacenav_button_3 = False
            self.spacenav_button_8 = False
            self.spacenav_button_9 = False

        self.process_global_functions(current_buttons)

        if not self.estop_state:
            if self.current_profile == 1:
                self.process_drive_events(current_buttons)
            else:
                self.process_arm_events(current_buttons)
        
        self.last_buttons = current_buttons
        self.last_axes = current_axes

    def process_drive_events(self, buttons):
        if buttons[2] == 1 and self.last_buttons[2] == 0:
            self.light_state = not self.light_state
            relay_cmd = "on" if self.light_state else "off"
            self.pub_relay.publish(String(relay_cmd))
            rospy.loginfo(f"💡 Licht: {'AN' if self.light_state else 'AUS'}")

    def process_arm_events(self, buttons):
        """Profil 2: Flanken-Events"""
        if buttons[2] == 1 and self.last_buttons[2] == 0:
            self.light_state = not self.light_state
            relay_cmd = "on" if self.light_state else "off"
            self.pub_relay.publish(String(relay_cmd))
            rospy.loginfo(f"💡 Licht: {'AN' if self.light_state else 'AUS'}")
        if buttons[12] == 1 and self.last_buttons[12] == 0:
            if not self.estop_state:
                self.ik_approve_enabled = not self.ik_approve_enabled
                self.pub_ik_approve_enable.publish(Bool(self.ik_approve_enabled))
                rospy.loginfo(f"🔓 IK Approve: {'FREIGEGEBEN' if self.ik_approve_enabled else 'GESPERRT'}")
            else:
                rospy.logwarn("⚠️ IK Approve Toggle während Not-Aus nicht möglich!")
        
        if buttons[13] == 1 and self.last_buttons[13] == 0:
            if not self.estop_state:
                self.ik_auto_publish = not self.ik_auto_publish
                self.pub_ik_auto_publish.publish(Bool(self.ik_auto_publish))
                rospy.loginfo(f"📤 IK Auto-Publish: {'AKTIV' if self.ik_auto_publish else 'INAKTIV'}")
            else:
                rospy.logwarn("⚠️ IK Auto-Publish Toggle während Not-Aus nicht möglich!")

    def process_global_functions(self, buttons):
        if buttons[11] == 1 and self.last_buttons[11] == 0:
            if not self.estop_state:
                self.estop_state = True

                self.saved_ik_approve_enabled = self.ik_approve_enabled
                self.saved_ik_auto_publish = self.ik_auto_publish

                self.ik_approve_enabled = False
                self.ik_auto_publish = False
                self.pub_ik_approve_enable.publish(Bool(False))
                self.pub_ik_auto_publish.publish(Bool(False))
                
                rospy.logwarn("🛑 NOT-AUS AUSGELÖST !!!")
                rospy.logwarn("   - IK Approve: GESPERRT (False)")
                rospy.logwarn("   - IK Auto-Publish: DEAKTIVIERT (False)")
                rospy.logwarn("   - Alle Bewegungen gestoppt")

                if self.estop_service:
                    try:
                        req = SetBoolRequest()
                        req.data = True
                        self.estop_service.call(req)
                    except Exception as e:
                        rospy.logerr(f"Fehler beim Not-Aus Service: {e}")

                self.pub_relay.publish(String("off"))
                self.light_state = False

                self.set_led_color(1.0, 0.0, 0.0)

        elif buttons[9] == 1 and self.last_buttons[9] == 0:
            if self.estop_state:
                self.estop_state = False

                self.ik_approve_enabled = self.saved_ik_approve_enabled
                self.ik_auto_publish = self.saved_ik_auto_publish

                self.ik_auto_publish = True

                self.pub_ik_approve_enable.publish(Bool(self.ik_approve_enabled))
                self.pub_ik_auto_publish.publish(Bool(self.ik_auto_publish))
                
                rospy.loginfo("✅ NOT-AUS ZURÜCKRESETZT")
                rospy.loginfo(f"   - IK Approve: {'FREIGEGEBEN' if self.ik_approve_enabled else 'GESPERRT'}")
                rospy.loginfo(f"   - IK Auto-Publish: AKTIV (True) - Automatische Steuerung")
                
                # E-Stop Service zurücksetzen
                if self.estop_service:
                    try:
                        req = SetBoolRequest()
                        req.data = False
                        self.estop_service.call(req)
                    except Exception as e:
                        rospy.logerr(f"Fehler beim Zurücksetzen des Not-Aus Service: {e}")

                self.set_led_color(*self.profile_colors[self.current_profile])

        if buttons[8] == 1 and self.last_buttons[8] == 0:
            rospy.loginfo("=== 📊 STATUS ===")
            rospy.loginfo(f"Profil: {self.current_profile}")
            rospy.loginfo(f"Not-Aus: {'AKTIV (True)' if self.estop_state else 'INAKTIV (False)'}")
            rospy.loginfo(f"IK Approve: {'FREIGEGEBEN' if self.ik_approve_enabled else 'GESPERRT'}")
            rospy.loginfo(f"IK Auto-Publish: {'AKTIV' if self.ik_auto_publish else 'INAKTIV'}")
            rospy.loginfo(f"SpaceMouse Buttons: 0={self.spacenav_button_0}, 1={self.spacenav_button_1}, 6={self.spacenav_button_6}, 7={self.spacenav_button_7}, 14={self.spacenav_button_14}")
            rospy.loginfo("=================")

    def publish_loop(self, event):
        """Kontinuierlicher Publish-Timer mit 50 Hz"""
        if not hasattr(self, 'current_axes') or not hasattr(self, 'current_buttons'):
            return
        
        axes = self.current_axes
        buttons = self.current_buttons

        self.publish_spacenav_joy()

        if not self.estop_state:
            if self.current_profile == 1:
                self.publish_drive_profile(axes, buttons)
            else:
                self.publish_arm_profile(axes, buttons)

    def publish_spacenav_joy(self):
        spacenav_joy = Joy()
        spacenav_joy.header.stamp = rospy.Time.now()
        spacenav_joy.axes = [0.0] * 6
        spacenav_joy.buttons = [0] * 15
        
        if self.spacenav_button_0:
            spacenav_joy.buttons[0] = 1
        if self.spacenav_button_1:
            spacenav_joy.buttons[1] = 1
        if self.spacenav_button_6:
            spacenav_joy.buttons[6] = 1
        if self.spacenav_button_7:
            spacenav_joy.buttons[7] = 1
        if self.spacenav_button_14:
            spacenav_joy.buttons[14] = 1
        
        self.pub_spacenav_joy.publish(spacenav_joy)

    def publish_drive_profile(self, axes, buttons):
        joy_msg = Joy()
        joy_msg.header.stamp = rospy.Time.now()
        joy_msg.axes = [
            self.apply_deadzone(axes[0]),
            self.apply_deadzone(axes[1]),
            0.0,
            0.0,
            -self.apply_deadzone(axes[3]),
            self.apply_deadzone(axes[4]),
            0.0,
            0.0
        ]
        
        joy_msg.buttons = [
            0, 0, 0, 0,
            0, 0, 0, 0,
            0, 0, 0,
            buttons[12],
            0, 0
        ]
        
        self.pub_joy.publish(joy_msg)

    def publish_arm_profile(self, axes, buttons):
        
        self.rotation_mode_xy = (buttons[6] == 1)  # L2
        self.rotation_mode_z = (buttons[7] == 1)   # R2
        
        twist_msg = Twist()
        
        if not self.rotation_mode_xy and not self.rotation_mode_z:
            # Translation Mode (keine Rotationstaste gedrückt)
            twist_msg.linear.x = self.apply_deadzone(axes[1]) * self.arm_lin_speed
            twist_msg.linear.y = self.apply_deadzone(axes[0]) * self.arm_lin_speed
            twist_msg.linear.z = self.apply_deadzone(axes[4]) * self.arm_lin_speed
            twist_msg.angular.x = 0.0
            twist_msg.angular.y = 0.0
            twist_msg.angular.z = 0.0
            
        elif self.rotation_mode_xy and not self.rotation_mode_z:
            # L2 gedrückt: Rotation um Y und Z (um einen Punkt)
            # Linker Stick: Y (oben/unten) und Z (links/rechts)
            twist_msg.linear.x = 0.0
            twist_msg.linear.y = 0.0
            twist_msg.linear.z = 0.0
            twist_msg.angular.x = 0.0
            twist_msg.angular.y = self.apply_deadzone(axes[1]) * self.arm_ang_speed   # Y-Achse des Sticks -> Rotation um Y
            twist_msg.angular.z = self.apply_deadzone(-axes[0]) * self.arm_ang_speed  # X-Achse des Sticks -> Rotation um Z
            
        elif not self.rotation_mode_xy and self.rotation_mode_z:
            # R2 gedrückt: Rotation um X (eigene Achse)
            # Rechter Stick: X (links/rechts)
            twist_msg.linear.x = 0.0
            twist_msg.linear.y = 0.0
            twist_msg.linear.z = 0.0
            twist_msg.angular.x = self.apply_deadzone(-axes[3]) * self.arm_ang_speed  # X-Achse des rechten Sticks -> Rotation um X
            twist_msg.angular.y = 0.0
            twist_msg.angular.z = 0.0
            
        else:
            # Beide Tasten gedrückt: Priorität für L2 (Rotation Y/Z)
            twist_msg.linear.x = 0.0
            twist_msg.linear.y = 0.0
            twist_msg.linear.z = 0.0
            twist_msg.angular.x = 0.0
            twist_msg.angular.y = self.apply_deadzone(axes[1]) * self.arm_ang_speed
            twist_msg.angular.z = self.apply_deadzone(-axes[0]) * self.arm_ang_speed
        
        self.pub_spacenav_twist.publish(twist_msg)

if __name__ == '__main__':
    try:
        node = PS4JoyBridge()
        rospy.spin()
    except rospy.ROSInterruptedException:
        pass
    except Exception as e:
        rospy.logerr(f"Fehler: {e}")