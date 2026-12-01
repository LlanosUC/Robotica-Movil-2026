#!/usr/bin/env python3

import rclpy
import numpy as np
import random
from rclpy.node import Node 
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty
from geometry_msgs.msg import Pose, Twist
from tf_transformations import quaternion_from_euler


class Explorer(Node):
    
    def __init__(self):
        super().__init__('explorer')

        self.pose_pub = self.create_publisher(
            Pose,
            '/displacement',
            1
        )
        self.cmd_pub = self.create_publisher( 
            Twist, 
            '/cmd_vel', 
            10 )

        self.laser_sub = self.create_subscription(
            LaserScan, 
            '/scan', 
            self.lidar_cb,
            1 )

        self.explore_sub = self.create_subscription(
            Empty, 
            '/explore', 
            self.explore_cb,
            1 )


        self.timer = self.create_timer(0.05, self.control_cb)

        self.obstacle = False
        self.lidar_ready = False
        self.moving = False

        self.v = 0.2
        self.w = 1.0

        self.linear_time = 0.2 / self.v
        self.angular_time = np.deg2rad(28.5) / self.w

        self.speed = Twist()
        self.start_time = None
        self.duration = 0.0

        self.sentido = None
        self.ultimo_sentido = random.choice([-1,1])
        

    def lidar_cb(self, msg):
        self.obstacle = sum(1 for x in msg.ranges[62:118] 
                            if msg.range_min < x < 0.35) >= 1

        self.derecha = sum(
        1 for x in msg.ranges[62:90]
        if msg.range_min < x < 0.35
        )

        self.izquierda = sum(
            1 for x in msg.ranges[90:118]
            if msg.range_min < x < 0.35
        )

        self.lidar_ready = True
    def explore_cb(self, msg):

        if self.moving or not self.lidar_ready:
            return

        self.speed = Twist()

        if not self.obstacle:
            if self.sentido is not None or random.random() < 0.85:
                self.speed.linear.x = self.v
                self.duration = self.linear_time

            else:
                self.ultimo_sentido = random.choice([-1,1])
                self.speed.angular.z = self.w * self.ultimo_sentido
                self.duration = self.angular_time

        else:

            if self.sentido is None:
                if self.izquierda > self.derecha:
                    self.sentido = -1
                elif self.izquierda < self.derecha:
                    self.sentido = 1
                else:
                    self.sentido = self.ultimo_sentido

            self.ultimo_sentido = self.sentido
            self.speed.angular.z = self.w * self.sentido
            self.duration = self.angular_time

        self.start_time = self.get_clock().now()
        self.moving = True

        self.cmd_pub.publish(self.speed)

    def control_cb(self):

        if not self.moving:
            return

        current_time = self.get_clock().now()

        elapsed_time = (
            current_time - self.start_time
        ).nanoseconds / 1e9

        if elapsed_time >= self.duration or (
            self.speed.linear.x > 0 and self.obstacle):

            self.cmd_pub.publish(Twist())
            self.moving = False
            if self.speed.linear.x > 0:
                if elapsed_time >= self.duration and not self.obstacle:
                    self.sentido = None
            self.publish_displacement(elapsed_time)
        else:
            self.cmd_pub.publish(self.speed)

    def publish_displacement(self, elapsed_time):

        pose = Pose()

        lineal_d = self.speed.linear.x * elapsed_time
        angular_d = self.speed.angular.z * elapsed_time

        q = quaternion_from_euler(0.0, 0.0, angular_d)

        pose.position.x = lineal_d
        pose.orientation.x = q[0]
        pose.orientation.y = q[1]
        pose.orientation.z = q[2]
        pose.orientation.w = q[3]

        self.pose_pub.publish(pose)



def main( args = None ):

    rclpy.init( args = args )

    nodo = Explorer()

    rclpy.spin( nodo )
    nodo.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
  main()
