#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64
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
        
        # Publish distance error
        self.distance_error_pub = self.create_publisher(Float64, '/controller/distance_error', 10)
        self.angular_error_pub = self.create_publisher(Float64, '/controller/angular_error', 10)
        
        # Internal robot pose
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        # Control loop
        self.dt = 0.1
        self.timer = self.create_timer(self.dt, self.control_loop)

        # Movement state
        self.goal_pose = None
        self.distance_tolerance = 0.05
        self.active = False
        self.state = 0
        self.prev_distance_error = 0.0
        self.prev_angular_error = 0.0

        # Path-following (pure-pursuit style)
        self.path = []
        self.path_index = 0
        self.lookahead_distance = 0.3


    # 
    # Pose update
    # 
    def quaternion_to_yaw(self, q):
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def update_pose(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.theta = self.quaternion_to_yaw(msg.pose.pose.orientation)

    #
    # Helper math
    #
    def euclidean_distance(self, goal):
        return math.sqrt((goal.x - self.x)**2 + (goal.y - self.y)**2)

    def distance_to_point(self, x, y):
        return math.sqrt((x - self.x)**2 + (y - self.y)**2)

    def steering_angle(self, goal):
        return math.atan2(goal.y - self.y, goal.x - self.x)

    def angle_difference(self, goal):
        return abs(goal.theta - self.theta)

    def linear_vel(self, goal, kp=1.0, kd=0.1):
        error = self.euclidean_distance(goal)
        error_derivative = (error - self.prev_distance_error) / self.dt
        vel = kp * error + kd * error_derivative
        self.prev_distance_error = error
        return min(vel, 0.4)

    def angular_vel(self, goal, kp=2, kd=0.05):
        error = self.steering_angle(goal) - self.theta
        error = math.atan2(math.sin(error), math.cos(error))
        error_derivative = (error - self.prev_angular_error) / self.dt
        angvel = kp * error + kd * error_derivative
        self.prev_angular_error = error
        return min(angvel, 1.7)

    def angular_vel_pose(self, goal, kp=1, kd=0.05):
        error = goal.theta - self.theta
        error = math.atan2(math.sin(error), math.cos(error))
        error_derivative = (error - self.prev_angular_error) / self.dt
        angvel = kp * error + kd * error_derivative
        self.prev_angular_error = error
        return min(angvel, 1.7)

    #
    # Pure Pursuit Methods
    #
    def find_lookahead_point(self):
        """
        Find the point on the path that is approximately lookahead_distance away
        from the robot's current position.
        """
        if not self.path or self.path_index >= len(self.path):
            return None

        # Search forward from current path_index
        for i in range(self.path_index, len(self.path)):
            dist = self.distance_to_point(self.path[i].x, self.path[i].y)
            
            # Found a point beyond lookahead distance
            if dist >= self.lookahead_distance:
                return self.path[i]
            
            # If this is close enough and it's the last point, use it
            if i == len(self.path) - 1 and dist < self.lookahead_distance * 1.5:
                return self.path[i]

        # If no point found beyond lookahead, return the last point
        return self.path[-1]

    def update_path_index(self):
        """
        Update path_index to skip waypoints that are behind the robot.
        This prevents the robot from trying to return to passed waypoints.
        """
        if not self.path or self.path_index >= len(self.path):
            return

        # Skip waypoints that are very close or behind us
        while self.path_index < len(self.path) - 1:
            dist = self.distance_to_point(self.path[self.path_index].x, 
                                         self.path[self.path_index].y)
            
            if dist < 0.1:  # Very close, move to next waypoint
                self.path_index += 1
                self.get_logger().info(f"Passed waypoint {self.path_index}")
            else:
                break

    def pure_pursuit_control(self):
        """
        compute angular velocity to steer toward
        the lookahead point on the path.
        """
        lookahead_point = self.find_lookahead_point()
        
        if lookahead_point is None:
            return 0.0

        # Calculate angle to lookahead point
        angle_to_goal = math.atan2(lookahead_point.y - self.y, 
                                   lookahead_point.x - self.x)

        # Calculate heading error
        alpha = angle_to_goal - self.theta
        alpha = math.atan2(math.sin(alpha), math.cos(alpha))  # Normalize

        # Pure pursuit formula
        # Angular velocity proportional to lateral offset
        ld = self.distance_to_point(lookahead_point.x, lookahead_point.y)
        if ld < 0.01:  # Avoid division by zero
            return 0.0
            
        angular_vel = (2.0 * 0.4 * math.sin(alpha)) / ld  # 0.4 is linear velocity
        
        return angular_vel        

    # 
    # User input menu
    # 
    def move2goal(self):
        print("")
        print("=== TURTLEBOT3 CONTROLLER ===")
        print("1 = Go to point (x,y)")
        print("2 = Go to pose (x,y,theta)")
        print("3 = Follow path from TXT file")
        print("=============================")

        self.state = int(input("Select state: "))
        self.prev_distance_error = 0.0
        self.prev_angular_error = 0.0

        # POINT or POSE
        if self.state in (1, 2):
            self.goal_pose = GoalPose()
            self.goal_pose.x = float(input("Goal X: "))
            self.goal_pose.y = float(input("Goal Y: "))
            if self.state == 2:
                self.goal_pose.theta = float(input("Goal theta: "))
            self.get_logger().info("Starting to move to a point/pose")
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
            self.get_logger().info("Starting to move the path")
            self.active = True
            return

    # 
    # Main control loop
    # 
    def control_loop(self):
        if not self.active or self.goal_pose is None:
            return

        msg = Twist()

        if self.state == 1:
            distance = self.euclidean_distance(self.goal_pose)
            angular_error = abs(self.steering_angle(self.goal_pose) - self.theta)
    
            msg_dist = Float64()
            msg_dist.data = distance  # Fixed: was distance_error
            self.distance_error_pub.publish(msg_dist)
            msg_ang = Float64()
            msg_ang.data = angular_error
            self.angular_error_pub.publish(msg_ang)
    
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

    # 
    # STATE 2: Go to pose
    # 
        elif self.state == 2:
            distance = self.euclidean_distance(self.goal_pose)
            msg_dist = Float64()
            msg_dist.data = distance 
            self.distance_error_pub.publish(msg_dist)
    
            if distance >= self.distance_tolerance:
                msg.linear.x = self.linear_vel(self.goal_pose)
                msg.angular.z = self.angular_vel(self.goal_pose)
                
                angular_error = abs(self.steering_angle(self.goal_pose) - self.theta)
                msg_ang = Float64()
                msg_ang.data = angular_error
                self.angular_error_pub.publish(msg_ang)
                
            else:
                if self.angle_difference(self.goal_pose) >= 0.05:
                    msg.angular.z = self.angular_vel_pose(self.goal_pose)
                    
                    angular_error = abs(self.angle_difference(self.goal_pose))
                    msg_ang = Float64()
                    msg_ang.data = angular_error
                    self.angular_error_pub.publish(msg_ang)
                else:
                    msg.linear.x = 0.0
                    msg.angular.z = 0.0
                    self.active = False
                    self.get_logger().info("Pose reached!")
                    self.velocity_publisher.publish(msg)
                    self.move2goal()

        # 
        # STATE 3: Follow path with path controller
        # 
        elif self.state == 3:
            # Update which waypoint we've passed
            self.update_path_index()

            # Check if we reached the final goal
            final_point = self.path[-1]
            distance_to_goal = self.distance_to_point(final_point.x, final_point.y)

            if distance_to_goal < self.distance_tolerance:
                msg.linear.x = 0.0
                msg.angular.z = 0.0
                self.active = False
                self.get_logger().info("PAth completed")
                self.velocity_publisher.publish(msg)
                self.move2goal()
                return

            # Path control
            msg.linear.x = 0.4  # Constant forward speed
            msg.angular.z = self.pure_pursuit_control()
            
            # Limit angular velocity
            msg.angular.z = max(-1.7, min(1.7, msg.angular.z))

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
