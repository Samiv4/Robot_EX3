#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose
from math import pow, atan2, sqrt


class TurtleBot(Node):

    def __init__(self):
        super().__init__('turtlebot_controller')

        # Publisher
        self.velocity_publisher = self.create_publisher(
            Twist,
            '/turtle1/cmd_vel',
            10
        )

        # Subscriber
        self.pose_subscriber = self.create_subscription(
            Pose,
            '/turtle1/pose',
            self.update_pose,
            10
        )

        self.pose = Pose()
        self.timer = self.create_timer(0.1, self.control_loop)  # 10 Hz

        # Variables for goal
        self.goal_pose = None
        self.distance_tolerance = 0.1
        self.active = False
        self.state = 0

    def update_pose(self, msg):
        self.pose = msg

    def euclidean_distance(self, goal_pose):
        return sqrt((goal_pose.x - self.pose.x)**2 +
                    (goal_pose.y - self.pose.y)**2)
                    
    def angle_difference(self, goal_pose):
        return sqrt((goal_pose.theta-self.pose.theta)**2)

    def linear_vel(self, goal_pose, constant=1.5):
        return constant * self.euclidean_distance(goal_pose)

    def steering_angle(self, goal_pose):
        return atan2(goal_pose.y - self.pose.y,
                     goal_pose.x - self.pose.x)

    def angular_vel(self, goal_pose, constant=6.0):
        return constant * (self.steering_angle(goal_pose) - self.pose.theta)
        
    def angular_vel_pose(self, goal_pose, constant=1.0):
        return constant * (self.goal_pose.theta - self.pose.theta)

    def move2goal(self):
        """Get user goal settings."""
        self.goal_pose = Pose()

        # STATE comes as string → convert to int
        self.state = int(input("Set your state, point (1), pose (2), or path (3): "))

        self.goal_pose.x = float(input("Set your x goal: "))
        self.goal_pose.y = float(input("Set your y goal: "))
        #For a pose we need theta too
        if self.state == 2:
            self.goal_pose.theta = float(input("Set your theta angle: "))
        self.distance_tolerance = float(input("Set your tolerance: "))
        self.active = True

    def control_loop(self):
        """Timer loop running at 10 Hz."""
        if not self.active or self.goal_pose is None:
            return

        # STATE 1: Go to point
        if self.state == 1:
            distance = self.euclidean_distance(self.goal_pose)
            msg = Twist()

            if distance >= self.distance_tolerance:
                msg.linear.x = self.linear_vel(self.goal_pose)
                msg.angular.z = self.angular_vel(self.goal_pose)
            else:
                msg.linear.x = 0.0
                msg.angular.z = 0.0
                self.active = False
                self.get_logger().info("Goal reached!")
                self.velocity_publisher.publish(msg)
                self.move2goal()

            self.velocity_publisher.publish(msg)

        # STATE 2: Go to pose
        elif self.state == 2:
            distance = self.euclidean_distance(self.goal_pose)
            msg = Twist()

            if distance >= self.distance_tolerance:
                msg.linear.x = self.linear_vel(self.goal_pose)
                msg.angular.z = self.angular_vel(self.goal_pose)
            else:
                msg.linear.x = 0.0
                msg.angular.z = 0.0
                if self.angle_difference(self.goal_pose) >= 0.1:
                    self.get_logger().info("Still moving to theta!")
                    msg.angular.z = self.angular_vel_pose(self.goal_pose)
                    self.velocity_publisher.publish(msg)
                    
                else:
                    self.active = False 
                    self.get_logger().info("Goal reached!")
                    self.velocity_publisher.publish(msg)
                    self.move2goal()
            self.velocity_publisher.publish(msg)

        # STATE 3: Follow path
        elif self.state == 3:
            self.get_logger().info("TODO PATH")
            self.move2goal()

        else:
            self.get_logger().info("Invalid state")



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
