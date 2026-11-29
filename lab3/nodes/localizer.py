#!/usr/bin/env python3

import rclpy
import numpy as np
import os
from rclpy.node import Node 
from ament_index_python.packages import get_package_share_directory
from mapa import Mapa
from sensor_model import ModeloSensor
from geometry_msgs.msg import Pose, PoseArray
from tf_transformations import quaternion_from_euler, euler_from_quaternion
from sensor_msgs.msg import LaserScan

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
        self.create_subscription(LaserScan, '/scan', self.lidar_cb, 10)

        self.init_particles()

        self.timer = self.create_timer(1.0, self.publish_particles)

        self.scan = None
        self.n_rayos = 15

        self.displacement = None
        self.fin_movimiento = None
        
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
        msg.header.frame_id = 'world_map'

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

        self.displacement = [d, dtheta]
        self.fin_movimiento = self.get_clock().now().nanoseconds
 
        self.get_logger().info(f'Movimiento: d = {d:.3f} m, giro = {np.degrees(dtheta):.1f}°')

    def sample_motion_model(self, d, dtheta):

        sigma_d = 0.1 * abs(d) + 0.01                      
        sigma_th = 0.1 * abs(dtheta) + np.deg2rad(2.0)     
        d_ruido = d + np.random.normal(0, sigma_d, self.M)
        dth_ruido = dtheta + np.random.normal(0, sigma_th, self.M)

 
        theta = self.particles[:, 2]
        self.particles[:, 0] += d_ruido * np.cos(theta)
        self.particles[:, 1] += d_ruido * np.sin(theta)
        nuevo = theta + dth_ruido
        self.particles[:, 2] = np.arctan2(np.sin(nuevo), np.cos(nuevo))  

    def lidar_cb(self, img):
        self.scan = img

        if self.displacement is None:
            return
        
        tiempo_scan = (img.header.stamp.sec * 10**9 + img.header.stamp.nanosec)

        self.get_logger().info(
            f'Scan: {tiempo_scan}, Fin: {self.fin_movimiento}'
        )
        if tiempo_scan < self.fin_movimiento:
            return

        d, dtheta = self.displacement

        self.displacement = None

        self.mcl(d, dtheta)

    def measurement_model(self):

        if self.scan is None:
            return None
        
        ranges = np.array(self.scan.ranges)
        angles = self.scan.angle_min + np.arange(
            len(ranges)
        ) * self.scan.angle_increment

        r, a = self.modelo.seleccionar_rayos(
            ranges, angles, self.scan.range_max, self.n_rayos
        )

        if len(r) == 0:
            return None
        
        log_weights = np.full(self.M, -np.inf)

        for i in range(self.M):

            x, y, theta = self.particles[i]

            fila, col = self.mapa.metros_a_pixel(x, y)

            if not self.mapa.dentro(fila, col):
                continue

            if not self.mapa.libre[fila, col]:
                continue

            log_weights[i] = self.modelo.log_verosimilitud(
                x, y, theta, r, a
            )

        return log_weights

    def normalize_weights(self, log_weights):

        if log_weights is None:
            return False

        # recuperar localización si todas las particulas tienen peso -inf
        if not np.any(np.isfinite(log_weights)):
            self.init_particles()
            return False

        weights = np.exp(log_weights - np.max(log_weights))

        self.weights = weights / np.sum(weights)

        return True
    
    def resampling(self):

        indices = np.random.choice(
            self.M,
            size=self.M,
            replace=True,
            p=self.weights
        )

        self.particles = self.particles[indices].copy()

        self.weights = np.ones(self.M) / self.M
    
    def mcl(self, d, dtheta):
        
        self.get_logger().info('Ejecutando MCL')
        self.sample_motion_model(d, dtheta)

        log_weights = self.measurement_model()

        if self.normalize_weights(log_weights):
            self.resampling()

        self.publish_particles()


def main( args = None ):

    rclpy.init( args = args )

    nodo = Localizer()

    rclpy.spin( nodo )
    nodo.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
  main()
