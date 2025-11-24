#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import math


class GoalPose:
    def __init__(self):
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0


class TurtleBot(Node):

    def __init__(self):
        super().__init__('turtlebot3_controller')

        # Publisher
        self.velocity_publisher = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        # Odometry subscriber
        self.pose_subscriber = self.create_subscription(
            Odometry,
            '/odom',
            self.update_pose,
            10
        )

        # Internal robot pose
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        # Control loop
        self.timer = self.create_timer(0.1, self.control_loop)

        # Movement state
        self.goal_pose = None
        self.distance_tolerance = 0.1
        self.active = False
        self.state = 0

        # Path-following
        self.path = []
        self.path_index = 0

    # ------------------------------
    # Pose update
    # ------------------------------
    def quaternion_to_yaw(self, q):
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def update_pose(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.theta = self.quaternion_to_yaw(msg.pose.pose.orientation)

    # ------------------------------
    # Helper math
    # ------------------------------
    def euclidean_distance(self, goal):
        return math.sqrt((goal.x - self.x)**2 + (goal.y - self.y)**2)

    def steering_angle(self, goal):
        return math.atan2(goal.y - self.y, goal.x - self.x)

    def angle_difference(self, goal):
        return abs(goal.theta - self.theta)

    def linear_vel(self, goal, constant=1.0):
        vel = constant * self.euclidean_distance(goal)
        return min(vel, 0.5)  # limit speed

    def angular_vel(self, goal, constant=2.0):
        return constant * (self.steering_angle(goal) - self.theta)

    def angular_vel_pose(self, goal, constant=0.5):
        return constant * (goal.theta - self.theta)

    # ------------------------------
    # User input menu
    # ------------------------------
    def move2goal(self):
        print("")
        print("=== TURTLEBOT3 CONTROLLER ===")
        print("1 = Go to point (x,y)")
        print("2 = Go to pose (x,y,theta)")
        print("3 = Follow path from TXT file")
        print("=============================")

        self.state = int(input("Select state: "))

        # POINT or POSE
        if self.state in (1, 2):
            self.goal_pose = GoalPose()
            self.goal_pose.x = float(input("Goal X: "))
            self.goal_pose.y = float(input("Goal Y: "))
            if self.state == 2:
                self.goal_pose.theta = float(input("Goal theta: "))
            self.distance_tolerance = float(input("Distance tolerance: "))
            self.active = True
            return

        # PATH FOLLOWING
        if self.state == 3:
            filename = input("TXT path filename: ")

            self.path = []
            try:
                with open(filename, "r") as f:
                    for line in f:
                        parts = line.split()
                        if len(parts) < 2:
                            continue
                        wp = GoalPose()
                        wp.x = float(parts[0])
                        wp.y = float(parts[1])
                        self.path.append(wp)

                print(f"Loaded {len(self.path)} path points from {filename}")

            except FileNotFoundError:
                print("ERROR: File not found:", filename)
                return

            if len(self.path) == 0:
                print("ERROR: No valid points loaded.")
                return

            self.path_index = 0
            self.goal_pose = self.path[self.path_index]
            self.distance_tolerance = 0.05
            self.active = True
            return

    # ------------------------------
    # Main control loop
    # ------------------------------
    def control_loop(self):
        if not self.active or self.goal_pose is None:
            return

        msg = Twist()
        distance = self.euclidean_distance(self.goal_pose)

        # ------------------------------------
        # STATE 1: Go to point
        # ------------------------------------
        if self.state == 1:
            if distance >= self.distance_tolerance:
                msg.linear.x = self.linear_vel(self.goal_pose)
                msg.angular.z = self.angular_vel(self.goal_pose)
            else:
                msg.linear.x = 0.0
                msg.angular.z = 0.0
                self.active = False
                self.get_logger().info("Point reached!")
                self.velocity_publisher.publish(msg)
                self.move2goal()

        # ------------------------------------
        # STATE 2: Go to pose
        # ------------------------------------
        elif self.state == 2:
            if distance >= self.distance_tolerance:
                msg.linear.x = self.linear_vel(self.goal_pose)
                msg.angular.z = self.angular_vel(self.goal_pose)
            else:
                if self.angle_difference(self.goal_pose) >= 0.1:
                    msg.angular.z = self.angular_vel_pose(self.goal_pose)
                else:
                    msg.linear.x = 0.0
                    msg.angular.z = 0.0
                    self.active = False
                    self.get_logger().info("Pose reached!")
                    self.velocity_publisher.publish(msg)
                    self.move2goal()

        # ------------------------------------
        # STATE 3: Follow path
        # ------------------------------------
        elif self.state == 3:
            if self.path_index >= len(self.path):
                msg.linear.x = 0.0
                msg.angular.z = 0.0
                self.active = False
                self.get_logger().info("Completed entire path!")
                self.move2goal()
                return

            current_wp = self.path[self.path_index]
            distance = self.euclidean_distance(current_wp)

            if distance >= self.distance_tolerance:
                msg.linear.x = self.linear_vel(current_wp)
                msg.angular.z = self.angular_vel(current_wp)
            else:
                self.get_logger().info(f"Reached waypoint {self.path_index+1}")
                self.path_index += 1
                if self.path_index < len(self.path):
                    self.goal_pose = self.path[self.path_index]
                else:
                    msg.linear.x = 0.0
                    msg.angular.z = 0.0
                    self.active = False
                    self.get_logger().info("Completed entire path!")
                    self.velocity_publisher.publish(msg)
                    self.move2goal()
                    return

        self.velocity_publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    turtle = TurtleBot()
    turtle.move2goal()

    try:
        rclpy.spin(turtle)
    except KeyboardInterrupt:
        pass

    turtle.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

