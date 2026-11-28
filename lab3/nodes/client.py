#!/usr/bin/env python3

import rclpy
import numpy as np
from rclpy.node import Node 
from std_msgs.msg import Empty
from geometry_msgs.msg import Pose
from tf_transformations import euler_from_quaternion

class Client(Node):
    
    def __init__(self):
        super().__init__('client')

        self.empty_pub = self.create_publisher(
            Empty,
            '/explore',
            1
        )

        self.pose_sub = self.create_subscription(
            Pose, 
            '/displacement', 
            self.pose_cb,
            1 )

        timer_period = 2
        self.timer = self.create_timer(timer_period, self.cb_partida)

        self.msg = Empty()
    
    def cb_partida(self):
        if self.empty_pub.get_subscription_count() > 0:
            self.get_logger().info('/explore escuchando')
            self.empty_pub.publish(self.msg)
            self.timer.cancel()

    def pose_cb(self, msg):

        _,_,yaw = euler_from_quaternion((msg.orientation.x,
                                        msg.orientation.y,
                                        msg.orientation.z,
                                        msg.orientation.w))

        self.get_logger().info(f'Desplazamiento lineal de: {msg.position.x}')
        self.get_logger().info(f'Desplazamiento angular de: {np.rad2deg(yaw)}')
        print()

        self.empty_pub.publish(self.msg)

def main( args = None ):

    rclpy.init( args = args )

    nodo = Client()

    rclpy.spin( nodo )
    nodo.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
  main()