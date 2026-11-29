#!/usr/bin/env python3

import rclpy
import numpy as np
import os
import math
from rclpy.node import Node 
from ament_index_python.packages import get_package_share_directory
from mapa import Mapa
from sensor_model import ModeloSensor
from geometry_msgs.msg import Pose, PoseArray
from tf_transformations import quaternion_from_euler, euler_from_quaternion

class Localizer(Node):
    
    def __init__(self):
        super().__init__('localizer')

        ruta_default = os.path.join(
            get_package_share_directory('lab3'), 'maps', 'mapa.yaml'
        )

        self.declare_parameter('mapa', ruta_default)
        self.declare_parameter('sigma', 0.1)
        self.declare_parameter('M', 1000)

        self.mapa = Mapa(self.get_parameter('mapa').value)
        self.modelo = ModeloSensor(
            self.mapa, self.get_parameter('sigma').value
        )

        self.M = self.get_parameter('M').value


        self.particles_pub = self.create_publisher(
            PoseArray,
            '/particles',
            10
        )
                
        self.create_subscription(Pose, '/displacement', self.displacement_cb, 10)

        self.init_particles()

        self.timer = self.create_timer(1.0, self.publish_particles)
        
    def init_particles(self):

        pixeles_libres = np.argwhere(self.mapa.libre)

        self.particles = np.zeros((self.M, 3))
        self.weights = np.ones(self.M) / self.M

        for i in range(self.M):
            
            pixel_libre = pixeles_libres[np.random.randint(len(pixeles_libres))]

            x, y = self.mapa.pixel_a_metros(*pixel_libre)

            theta = np.random.uniform(-np.pi, np.pi)

            self.particles[i] = [x,y,theta]
    
    def publish_particles(self):
        msg = PoseArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'

        for x, y, theta in self.particles:

            pose = Pose()

            pose.position.x = x
            pose.position.y = y

            q = quaternion_from_euler(0.0, 0.0, theta)

            pose.orientation.x = q[0]
            pose.orientation.y = q[1]
            pose.orientation.z = q[2]
            pose.orientation.w = q[3]

            msg.poses.append(pose)

        self.particles_pub.publish(msg)
  
    def displacement_cb(self, msg):

        d = msg.position.x
        _, _, dtheta = euler_from_quaternion((msg.orientation.x, msg.orientation.y,
                                              msg.orientation.z, msg.orientation.w))

 
        sigma_d = 0.1 * abs(d) + 0.01                      
        sigma_th = 0.1 * abs(dtheta) + np.deg2rad(2.0)     
        d_ruido = d + np.random.normal(0, sigma_d, self.M)
        dth_ruido = dtheta + np.random.normal(0, sigma_th, self.M)

 
        theta = self.particles[:, 2]
        self.particles[:, 0] += d_ruido * np.cos(theta)
        self.particles[:, 1] += d_ruido * np.sin(theta)
        nuevo = theta + dth_ruido
        self.particles[:, 2] = np.arctan2(np.sin(nuevo), np.cos(nuevo))  

        self.get_logger().info(f'Movimiento: d = {d:.3f} m, giro = {np.degrees(dtheta):.1f}°')
        self.publish_particles()
def main( args = None ):

    rclpy.init( args = args )

    nodo = Localizer()

    rclpy.spin( nodo )
    nodo.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
  main()
