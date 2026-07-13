#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import csv
import math
import os
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose
from turtlesim.srv import SetPen

class ClosedLoopSquareNode(Node):
    def __init__(self):
        super().__init__('closed_loop_square')
        
        # Declare the parameter with a default value (fallback)
        self.declare_parameter('csv_file_path', 'waypoints.csv')
        
        # State variables
        self.current_pose = Pose()
        self.pose_received = False
        self.cmd_vel = Twist()

        # Publisher and Subscriber
        # FIX 1: Subscriber queue size must be 1 to prevent reading stale, old pose data!
        self.pose_sub = self.create_subscription(Pose, '/turtle2/pose', self.pose_callback, 1)
        self.cmd_pub = self.create_publisher(Twist, '/turtle2/cmd_vel', 10)

        # Service Client
        self.set_pen_client = self.create_client(SetPen, '/turtle2/set_pen')

    def pose_callback(self, msg):
        """Callback function to update the turtle's current position."""
        self.current_pose = msg
        self.pose_received = True

    def get_waypoints_from_csv(self):
        """Reads x, y, theta from the CSV file specified by the ROS parameter."""
        waypoints = []
        
        # Get the file path from the ROS 2 parameter
        file_path = self.get_parameter('csv_file_path').get_parameter_value().string_value
        
        try:
            with open(file_path, 'r') as csvfile:
                csv_reader = csv.reader(csvfile)
                for row in csv_reader:
                    if len(row) >= 3:
                        point = {
                            'x': float(row[0].strip()),
                            'y': float(row[1].strip()),
                            'theta': float(row[2].strip())
                        }
                        waypoints.append(point)
            self.get_logger().info(f"Loaded {len(waypoints)} waypoints from {file_path}")
        except Exception as e:
            self.get_logger().error(f"Error reading CSV at {file_path}: {e}")
            
        return waypoints

    def normalize_angle(self, angle):
        """Keeps angles within -pi to pi range to prevent spinning the long way."""
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def rotate_to_heading(self, target_theta, rate):
        """Rotates the turtle to a specific heading (theta) in place."""
        self.get_logger().info(f"Rotating to heading: {target_theta}")
        
        while rclpy.ok():
            # Use spin_once for the delay instead of rate.sleep()
            rclpy.spin_once(self, timeout_sec=0.1) 
            
            angle_error = self.normalize_angle(target_theta - self.current_pose.theta)
            
            if abs(angle_error) < 0.05:  # Loosened to ~3 degrees for reliable breaking
                break
            
            # Calculate speed, but force a minimum speed so it doesn't freeze
            speed = 2.0 * angle_error
            if 0 < speed < 0.3:
                speed = 0.3
            elif -0.3 < speed < 0:
                speed = -0.3
                
            self.cmd_vel.linear.x = 0.0
            self.cmd_vel.angular.z = speed
            self.cmd_pub.publish(self.cmd_vel)
            
        self.cmd_vel.angular.z = 0.0
        self.cmd_pub.publish(self.cmd_vel)

    def move_to_goal(self, target_x, target_y, rate):
        """Drives the turtle to the X, Y coordinates."""
        self.get_logger().info(f"Driving to: x={target_x}, y={target_y}")
        
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            
            delta_x = target_x - self.current_pose.x
            delta_y = target_y - self.current_pose.y
            distance = math.sqrt(delta_x**2 + delta_y**2)
            
            if distance < 0.15:
                break
                
            path_angle = math.atan2(delta_y, delta_x)
            angle_error = self.normalize_angle(path_angle - self.current_pose.theta)
            
            if abs(angle_error) > 0.5:
                self.cmd_vel.linear.x = 0.0
            else:
                linear_speed = 1.5 * distance
                # Force minimum forward speed so it physically crosses the threshold
                if linear_speed < 0.2:
                    linear_speed = 0.2
                self.cmd_vel.linear.x = linear_speed
                
            angular_speed = 2.5 * angle_error
            self.cmd_vel.angular.z = angular_speed
            self.cmd_pub.publish(self.cmd_vel)
            
        self.cmd_vel.linear.x = 0.0
        self.cmd_vel.angular.z = 0.0
        self.cmd_pub.publish(self.cmd_vel)

    def run(self):
        """Main control loop."""
        self.get_logger().info("Waiting for pose...")
        while rclpy.ok() and not self.pose_received:
            rclpy.spin_once(self, timeout_sec=1.0)
        
        self.get_logger().info("Waiting for publisher to connect...")
        import time
        time.sleep(1.0) 
            
        rate = self.create_rate(10)
        
        # Wait for service and call SetPen
        while not self.set_pen_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('SetPen service not available, waiting again...')
        
        pen_req = SetPen.Request()
        pen_req.r, pen_req.g, pen_req.b, pen_req.width, pen_req.off = 0, 0, 3, 3, 0
        future = self.set_pen_client.call_async(pen_req)
        rclpy.spin_until_future_complete(self, future)
        
        # Load Goals
        goals = self.get_waypoints_from_csv()
        if goals:
            first_point = goals[0]
            last_point = goals[-1]
            
            # Check if coordinates match
            if (first_point['x'] != last_point['x']) or (first_point['y'] != last_point['y']):
                self.get_logger().info("Adding closing waypoint to loop back to start.")
                goals.append(first_point)
                
        # Execute Path
        for goal in goals:
            self.move_to_goal(goal['x'], goal['y'], rate)
            self.get_logger().info("Finish x move")
            self.rotate_to_heading(goal['theta'], rate)
            self.get_logger().info("Finish z turn")

            
        self.get_logger().info("Path Finished. Loop Closed.")
        
        # Stop the turtle
        self.cmd_vel.linear.x = 0.0
        self.cmd_vel.angular.z = 0.0
        self.cmd_pub.publish(self.cmd_vel)

def main(args=None):
    rclpy.init(args=args)
    controller = ClosedLoopSquareNode()
    
    try:
        controller.run()
    except KeyboardInterrupt:
        pass
    finally:
        controller.destroy_node()
        # Shutdown if not already shut down
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()