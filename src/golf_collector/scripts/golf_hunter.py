#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from cv_bridge import CvBridge
import cv2
import numpy as np
import time
import math
import random
import threading  
import subprocess 
import re         
from ros_gz_interfaces.msg import Contacts 

class GolfHunter(Node):
    def __init__(self):
        super().__init__('golf_hunter')
        self.bridge = CvBridge()
        
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Image, '/camera/image_raw', self.image_callback, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.create_subscription(Odometry, '/model/golf_bot/odometry', self.odom_callback, 10) 
        self.create_subscription(Contacts, '/bumper_contact', self.bumper_callback, 10)
        
        self.obstacle_ahead = False
        self.image_center_x = 320 
        
        self.score = 0
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0 
        self.marked_balls = [] 
        self.path_history = [] 
        
        self.waypoints = [
            (-8, -8), (-8, 8),  
            (-4, 8), (-4, -8),  
            (0, -8), (0, 8),    
            (4, 8), (4, -8),    
            (8, -8), (8, 8)     
        ]
        self.current_wp = 0 
        
        # --- STATE MACHINE TIMERS ---
        self.is_teleporting = False # NEW: Locks the robot in place while teleporting!
        self.blindfold_until = 0.0 
        self.escape_spin_dir = 1.0
        self.is_evading = False
        self.evade_step1_until = 0.0
        self.evade_step2_until = 0.0
        self.evade_turn_dir = 1.0
        self.target_visible = False 
        self.bumper_hit = False
        self.last_bumper_object = None 
        
        self.active_balls = [f"ball_{i}" for i in range(15)]

    def odom_callback(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        
        q = msg.pose.pose.orientation
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        self.robot_yaw = math.atan2(siny_cosp, cosy_cosp)
        
        if len(self.path_history) == 0 or math.dist(self.path_history[-1], (self.robot_x, self.robot_y)) > 0.2:
            self.path_history.append((self.robot_x, self.robot_y))

    def scan_callback(self, msg):
        front_ranges = msg.ranges[160:200] 
        valid_ranges = [r for r in front_ranges if msg.range_min < r < msg.range_max]
        if valid_ranges and min(valid_ranges) < 0.4: # Reduced from 0.6 to 0.4
            self.obstacle_ahead = True
        else:
            self.obstacle_ahead = False

    def bumper_callback(self, msg):
        self.bumper_hit = False
        # Don't reset last_bumper_object here, let the worker consume it
        if len(msg.contacts) > 0:
            for contact in msg.contacts:
                n1 = contact.entity1.name
                n2 = contact.entity2.name
                if "ball" in n1.lower():
                    self.last_bumper_object = n1.split("::")[0]
                    self.bumper_hit = True
                elif "ball" in n2.lower():
                    self.last_bumper_object = n2.split("::")[0]
                    self.bumper_hit = True

    def image_callback(self, msg):
        twist = Twist()
        
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            return

        # ==========================================
        # STATE 0: THE TELEPORT PAUSE (Absolute Highest Priority)
        # ==========================================
        if self.is_teleporting:
            # Hit the brakes! Do not move while the spell is casting.
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.cmd_pub.publish(twist)
            self.draw_map()
            cv2.imshow("Robot Camera", cv_image) # Keep updating the camera so we see it vanish
            cv2.waitKey(1)
            return

        # ==========================================
        # STATE 1: THE SCORE BLINDFOLD
        # ==========================================
        if time.time() < self.blindfold_until:
            twist.linear.x = -0.25  
            twist.angular.z = 0.8 * self.escape_spin_dir 
            self.cmd_pub.publish(twist)
            self.draw_map() 
            cv2.imshow("Robot Camera", cv_image)
            cv2.waitKey(1)
            return 

        # ==========================================
        # PRE-FLIGHT: VISION CHECK
        # ==========================================
        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        lower_orange = np.array([5, 120, 100]) # Slightly more inclusive
        upper_orange = np.array([30, 255, 255])
        mask = cv2.inRange(hsv, lower_orange, upper_orange)
        contours, _ = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
        
        self.target_visible = False
        ball_center_error = 0
        current_blob_area = 0
        
        if contours:
            c = max(contours, key=cv2.contourArea)
            current_blob_area = cv2.contourArea(c)
            if current_blob_area > 50: 
                M = cv2.moments(c)
                if M["m00"] != 0:
                    ball_x = int(M["m10"] / M["m00"])
                    ball_center_error = self.image_center_x - ball_x
                    self.target_visible = True

        # ==========================================
        # STATE 2: THE AVOIDANCE ARC
        # ==========================================
        # Only evade if we don't see a ball or the ball is NOT centered
        should_evade = self.obstacle_ahead and (not self.target_visible or abs(ball_center_error) > 100)

        if should_evade and not self.is_evading:
            self.is_evading = True
            self.evade_step1_until = time.time() + 1.0 
            self.evade_step2_until = time.time() + 3.0 
            self.evade_turn_dir = random.choice([-1.0, 1.0]) 

        if self.is_evading:
            if time.time() < self.evade_step1_until:
                twist.linear.x = -0.15
                twist.angular.z = self.evade_turn_dir
            elif time.time() < self.evade_step2_until:
                twist.linear.x = 0.3
                twist.angular.z = 0.0 
                if self.obstacle_ahead:
                    self.evade_step1_until = time.time() + 1.0
                    self.evade_step2_until = time.time() + 3.0
            else:
                self.is_evading = False 

            self.cmd_pub.publish(twist)
            self.draw_map()
            cv2.imshow("Robot Camera", cv_image)
            cv2.waitKey(1)
            return

        # ==========================================
        # STATE 3: NORMAL VISION & HUNTING
        # ==========================================
        if self.target_visible:
            # CHECK FOR COLLECTION (Bumper or Large Blob Area)
            if self.bumper_hit or (current_blob_area > 20000 and abs(ball_center_error) < 50):
                is_duplicate = False
                for (mx, my) in self.marked_balls:
                    if math.dist((self.robot_x, self.robot_y), (mx, my)) < 0.8:
                        is_duplicate = True
                        break
                
                if not is_duplicate:
                    self.get_logger().info(f"✅ BALL SECURED! Starting removal...")
                    self.is_teleporting = True 
                    threading.Thread(target=self.teleport_worker, args=(self.robot_x, self.robot_y)).start()
                    return
                else:
                    self.get_logger().info("Already collected a ball here. Scanning for others.")
                    self.blindfold_until = time.time() + 2.0 
                    self.escape_spin_dir = random.choice([-1.0, 1.0])
                    return

            twist.linear.x = 0.35            
            twist.angular.z = ball_center_error * 0.005 
        else:
            self.navigate_waypoints(twist)
            
        self.cmd_pub.publish(twist)
        cv2.imshow("Robot Camera", cv_image)
        self.draw_map()
        cv2.waitKey(1)

    # ==========================================
    # BACKGROUND WORKER
    # ==========================================
    def teleport_worker(self, rx, ry):
        closest_ball = None
        min_dist = 999.0
        
        # PRIORITIZE BUMPER INFO
        if self.last_bumper_object and self.last_bumper_object in self.active_balls:
            closest_ball = self.last_bumper_object
            min_dist = 0.0 # Force success
            self.get_logger().info(f"Bumper identified object: {closest_ball}")
        
        if not closest_ball:
            self.get_logger().info(f"Background worker: Searching for closest ball near ({rx:.2f}, {ry:.2f})...")
            for ball in self.active_balls[:]: 
                # Use full path or ensure environment is correct
                out = subprocess.getoutput(f"gz model -m {ball} -p")
                
                # Matches format like: [-3.150000 -3.840000 0.080000]
                match = re.search(r'\[\s*([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)\s*\]', out)
                
                if match:
                    try:
                        bx = float(match.group(1))
                        by = float(match.group(2))
                        dist = math.dist((rx, ry), (bx, by))
                        
                        if dist < min_dist:
                            min_dist = dist
                            closest_ball = ball
                    except ValueError:
                        continue
                else:
                    if "Requesting state" not in out and out.strip() != "":
                        self.get_logger().warn(f"Could not parse pose for {ball}. Output was: {out[:50]}...")

        if closest_ball and min_dist < 5.0: # Increased threshold as fallback for camera detection
            self.get_logger().info(f"✨ MAGIC: Removing {closest_ball} from the world (dist: {min_dist:.2f}m)")
            cmd = f"gz service -s /world/golf_world/remove --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 2000 --req 'name: \"{closest_ball}\", type: 2'"
            
            res = subprocess.getoutput(cmd)
            
            if "true" in res.lower():
                self.score += 1
                self.marked_balls.append((rx, ry)) 
                if closest_ball in self.active_balls:
                    self.active_balls.remove(closest_ball)
                self.get_logger().info(f"Successfully collected {closest_ball}! Total Score: {self.score}/15")
                self.last_bumper_object = None # Reset after successful consumption
            else:
                self.get_logger().error(f"Failed to remove {closest_ball}. Gazebo response: {res}")
        else:
            self.get_logger().warn(f"Teleport failed: No ball found within 5.0m (Closest: {closest_ball} at {min_dist:.2f}m)")
            self.last_bumper_object = None # Reset on failure too

        # Trigger the evasion blindfold and release the brakes
        self.blindfold_until = time.time() + 3.0 
        self.escape_spin_dir = random.choice([-1.0, 1.0])
        self.is_teleporting = False 
        self.blindfold_until = time.time() + 3.0 
        self.escape_spin_dir = random.choice([-1.0, 1.0])
        self.is_teleporting = False 

    def navigate_waypoints(self, twist):
        if self.current_wp >= len(self.waypoints):
            self.get_logger().info("🏁 MISSION COMPLETE! Map fully swept.")
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            return

        target_x, target_y = self.waypoints[self.current_wp]
        dist = math.dist((self.robot_x, self.robot_y), (target_x, target_y))

        if dist < 2.0:
            self.get_logger().info(f"Waypoint {self.current_wp} reached! Moving to next sector.")
            self.current_wp += 1
            return 

        angle_to_target = math.atan2(target_y - self.robot_y, target_x - self.robot_x)
        angle_error = angle_to_target - self.robot_yaw
        angle_error = math.atan2(math.sin(angle_error), math.cos(angle_error))

        twist.linear.x = 0.4
        twist.angular.z = angle_error * 0.8

    def draw_map(self):
        map_img = np.zeros((400, 400, 3), dtype=np.uint8)
        
        def to_px(x, y):
            px = int((10 - y) * (400 / 20.0))
            py = int((10 - x) * (400 / 20.0)) 
            return px, py

        for i in range(1, len(self.waypoints)):
            p1 = to_px(*self.waypoints[i-1])
            p2 = to_px(*self.waypoints[i])
            cv2.line(map_img, p1, p2, (0, 0, 100), 1)

        if self.current_wp < len(self.waypoints):
            tx, ty = self.waypoints[self.current_wp]
            cv2.circle(map_img, to_px(tx, ty), 5, (0, 0, 255), -1)

        for i in range(1, len(self.path_history)):
            p1 = to_px(*self.path_history[i-1])
            p2 = to_px(*self.path_history[i])
            cv2.line(map_img, p1, p2, (255, 0, 0), 1)
            
        for mx, my in self.marked_balls:
            cv2.circle(map_img, to_px(mx, my), 5, (0, 255, 0), -1)
            
        cv2.circle(map_img, to_px(self.robot_x, self.robot_y), 4, (255, 255, 255), -1)
        
        cv2.putText(map_img, f"Score: {self.score}/15", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        cv2.imshow("Live Mission Map", map_img)

def main():
    rclpy.init()
    node = GolfHunter()
    rclpy.spin(node)
    node.destroy_node()
    cv2.destroyAllWindows()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
