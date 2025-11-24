#!/usr/bin/env python3
import rclpy
from geometry_msgs.msg import Twist
import time
import math

def main():
    rclpy.init()
    node = rclpy.create_node('turtle_square')
    pub = node.create_publisher(Twist, '/turtle1/cmd_vel', 10)

    msg = Twist()

    for _ in range(4):  
        msg.linear.x = 2.0
        msg.angular.z = 0.0
        pub.publish(msg)
        time.sleep(2.0)

        msg.linear.x = 0.0
        msg.angular.z = math.pi/2
        pub.publish(msg)
        time.sleep(1.5)

    msg.linear.x = 0.0
    msg.angular.z = 0.0
    pub.publish(msg)

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

