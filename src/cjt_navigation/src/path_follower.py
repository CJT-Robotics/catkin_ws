#!/usr/bin/env python3
import rospy
import csv
import math
import tf2_ros
from geometry_msgs.msg import Twist, PoseStamped, PointStamped
from nav_msgs.msg import Path
from tf.transformations import euler_from_quaternion

class PurePursuitFollower:
    def __init__(self):
        rospy.init_node('cjt_path_follower')
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        
        # --- NEU: Publisher für die Visualisierung ---
        # latch=True speichert die Nachricht, sodass auch später geöffnete RViz-Fenster den Pfad sehen
        self.path_pub = rospy.Publisher('/cjt/viz/global_path', Path, queue_size=1, latch=True)
        self.lookahead_pub = rospy.Publisher('/cjt/viz/lookahead_point', PointStamped, queue_size=1)
        
        self.cmd_pub = rospy.Publisher('/cjt/cmd_vel', Twist, queue_size=1)
        rospy.Subscriber('/move_base_simple/goal', PoseStamped, self.goal_callback)
        
        self.file_path = rospy.get_param('~file_path', '/tmp/cjt_path.csv')
        self.lookahead_distance = 0.5 
        
        self.max_vel_x = 0.15 
        self.max_vel_theta = 0.4 
        
        self.path = self.load_path()
        self.current_goal = None
        self.active_route = []

    def load_path(self):
        path = []
        try:
            with open(self.file_path, mode='r') as file:
                reader = csv.DictReader(file)
                for row in reader:
                    path.append((float(row['x']), float(row['y'])))
            rospy.loginfo(f"Pfad geladen: {len(path)} Punkte.")
            
            # --- NEU: Pfad direkt nach dem Laden für RViz publizieren ---
            self.publish_path_for_rviz(path)
            
        except Exception as e:
            rospy.logerr(f"Fehler beim Laden des Pfades: {e}")
        return path

    def publish_path_for_rviz(self, path_coords):
        path_msg = Path()
        path_msg.header.frame_id = 'map'
        path_msg.header.stamp = rospy.Time.now()
        
        for p in path_coords:
            pose = PoseStamped()
            pose.pose.position.x = p[0]
            pose.pose.position.y = p[1]
            pose.pose.orientation.w = 1.0 # Neutrale Rotation
            path_msg.poses.append(pose)
            
        self.path_pub.publish(path_msg)

    def goal_callback(self, msg):
        self.current_goal = (msg.pose.position.x, msg.pose.position.y)
        rospy.loginfo(f"Neues Ziel empfangen: {self.current_goal}")
        self.calculate_route()

    def calculate_route(self):
        if not self.path or not self.current_goal: return
        rx, ry, _ = self.get_robot_pose()
        start_idx = min(range(len(self.path)), key=lambda i: math.hypot(self.path[i][0]-rx, self.path[i][1]-ry))
        end_idx = min(range(len(self.path)), key=lambda i: math.hypot(self.path[i][0]-self.current_goal[0], self.path[i][1]-self.current_goal[1]))
        
        step = 1 if start_idx <= end_idx else -1
        self.active_route = self.path[start_idx:end_idx+step:step]
        self.active_route.append(self.current_goal)
        
        # --- OPTIONAL: Die berechnete "aktive" Teilroute publizieren ---
        self.publish_path_for_rviz(self.active_route) 
        
    def get_robot_pose(self):
        try:
            trans = self.tf_buffer.lookup_transform('map', 'base_link', rospy.Time(0))
            x = trans.transform.translation.x
            y = trans.transform.translation.y
            q = trans.transform.rotation
            _, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
            return x, y, yaw
        except:
            return None, None, None

    def run(self):
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            if not self.active_route:
                self.cmd_pub.publish(Twist())
                rate.sleep()
                continue
                
            rx, ry, ryaw = self.get_robot_pose()
            if rx is None: continue

            target_pt = self.active_route[-1]
            for pt in self.active_route:
                dist = math.hypot(pt[0] - rx, pt[1] - ry)
                if dist >= self.lookahead_distance:
                    target_pt = pt
                    break
            
            # --- NEU: Den anvisierten Lookahead-Punkt publizieren ---
            lookahead_msg = PointStamped()
            lookahead_msg.header.frame_id = 'map'
            lookahead_msg.header.stamp = rospy.Time.now()
            lookahead_msg.point.x = target_pt[0]
            lookahead_msg.point.y = target_pt[1]
            lookahead_msg.point.z = 0.0
            self.lookahead_pub.publish(lookahead_msg)

            final_dist = math.hypot(self.active_route[-1][0] - rx, self.active_route[-1][1] - ry)
            if final_dist < 0.15:
                rospy.loginfo("Ziel erreicht!")
                self.active_route = []
                continue

            angle_to_target = math.atan2(target_pt[1] - ry, target_pt[0] - rx)
            angle_diff = (angle_to_target - ryaw + math.pi) % (2 * math.pi) - math.pi
            
            cmd = Twist()
            if abs(angle_diff) > 0.5:
                cmd.linear.x = 0.0
                cmd.angular.z = math.copysign(self.max_vel_theta, angle_diff)
            else:
                cmd.linear.x = self.max_vel_x
                cmd.angular.z = angle_diff * 1.5 
                cmd.angular.z = max(min(cmd.angular.z, self.max_vel_theta), -self.max_vel_theta)

            self.cmd_pub.publish(cmd)
            rate.sleep()

if __name__ == '__main__':
    follower = PurePursuitFollower()
    follower.run()