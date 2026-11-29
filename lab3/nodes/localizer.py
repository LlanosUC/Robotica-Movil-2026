#!/usr/bin/env python3

import rclpy
import numpy as np
import os
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from mapa import Mapa
from sensor_model import ModeloSensor
from geometry_msgs.msg import Pose, PoseArray
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty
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
        self.declare_parameter('n_rayos', 15)
        self.declare_parameter('frame_id', 'world_map')
        self.declare_parameter('radio_conv', 0.15)
        self.declare_parameter('fraccion_conv', 0.85)
        self.declare_parameter('R_conv', 0.98)
        self.declare_parameter('pasos_conv', 3)

        self.mapa = Mapa(self.get_parameter('mapa').value)
        self.modelo = ModeloSensor(self.mapa, self.get_parameter('sigma').value)

        self.M = self.get_parameter('M').value
        self.n_rayos = self.get_parameter('n_rayos').value
        self.frame_id = self.get_parameter('frame_id').value
        self.radio_conv = self.get_parameter('radio_conv').value
        self.fraccion_conv = self.get_parameter('fraccion_conv').value
        self.R_conv = self.get_parameter('R_conv').value
        self.pasos_conv = self.get_parameter('pasos_conv').value

        self.scan = None
        self.displacement = None
        self.fin_movimiento = None
        self.contador_conv = 0
        self.n_pasos = 0
        self.localizado = False

        self.init_particles()

        self.particles_pub = self.create_publisher(PoseArray, '/particles', 10)
        self.explore_pub = self.create_publisher(Empty, '/explore', 1)

        self.create_subscription(Pose, '/displacement', self.displacement_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.lidar_cb, 10)

        self.timer = self.create_timer(1.0, self.publish_particles)
        self.arranque = self.create_timer(2.0, self.primer_paso)

        self.get_logger().info(
            f'Localizer listo: M = {self.M}, sigma = {self.modelo.sigma}, n_rayos = {self.n_rayos}')

    def init_particles(self):
        pixeles_libres = np.argwhere(self.mapa.libre & (self.modelo.dist > 0.15))

        self.particles = np.zeros((self.M, 3))
        self.weights = np.ones(self.M) / self.M

        for i in range(self.M):
            pixel_libre = pixeles_libres[np.random.randint(len(pixeles_libres))]
            x, y = self.mapa.pixel_a_metros(*pixel_libre)
            theta = np.random.uniform(-np.pi, np.pi)
            self.particles[i] = [x, y, theta]

    def primer_paso(self):
        if self.explore_pub.get_subscription_count() > 0:
            self.get_logger().info('Explorer listo: primer /explore')
            self.explore_pub.publish(Empty())
            self.arranque.cancel()

    def publish_particles(self):
        msg = PoseArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id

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
        if self.localizado:
            return

        d = msg.position.x
        _, _, dtheta = euler_from_quaternion((msg.orientation.x, msg.orientation.y,
                                              msg.orientation.z, msg.orientation.w))

        self.displacement = [d, dtheta]
        self.fin_movimiento = self.get_clock().now().nanoseconds

        self.get_logger().info(f'Movimiento: d = {d:.3f} m, giro = {np.degrees(dtheta):.1f}°')

    def lidar_cb(self, msg):
        if self.localizado:
            return

        self.scan = msg

        if self.displacement is None:
            return

        tiempo_scan = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if tiempo_scan < self.fin_movimiento:
            return

        d, dtheta = self.displacement
        self.displacement = None
        self.mcl(d, dtheta)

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

    def measurement_model(self):
        if self.scan is None:
            return None

        ranges = np.array(self.scan.ranges)
        angles = self.scan.angle_min + np.arange(len(ranges)) * self.scan.angle_increment

        r, a = self.modelo.seleccionar_rayos(ranges, angles, self.scan.range_max, self.n_rayos)

        if len(r) == 0:
            self.get_logger().warn('No hay rayos válidos: se omite la medición')
            return None

        log_weights = np.full(self.M, -np.inf)

        for i in range(self.M):
            x, y, theta = self.particles[i]
            fila, col = self.mapa.metros_a_pixel(x, y)

            if not self.mapa.dentro(fila, col):
                continue
            if not self.mapa.libre[fila, col] or self.modelo.dist[fila, col] < 0.10:
                continue

            log_weights[i] = self.modelo.log_verosimilitud(x, y, theta, r, a)

        return log_weights

    def normalize_weights(self, log_weights):
        if log_weights is None:
            return False

        if not np.any(np.isfinite(log_weights)):
            self.get_logger().warn('Todas las partículas inválidas: reinicializando')
            self.init_particles()
            self.contador_conv = 0
            return False

        weights = np.exp(log_weights - np.max(log_weights))
        self.weights = weights / np.sum(weights)
        return True

    def resampling(self):
        indices = np.random.choice(self.M, size=self.M, replace=True, p=self.weights)
        self.particles = self.particles[indices].copy()
        self.weights = np.ones(self.M) / self.M

    def estimar_pose(self):
        x_m = np.mean(self.particles[:, 0])
        y_m = np.mean(self.particles[:, 1])

        s = np.mean(np.sin(self.particles[:, 2]))
        c = np.mean(np.cos(self.particles[:, 2]))
        th_m = np.arctan2(s, c)
        R = np.hypot(s, c)

        dist = np.hypot(self.particles[:, 0] - x_m, self.particles[:, 1] - y_m)
        fraccion = np.mean(dist < self.radio_conv)

        return x_m, y_m, th_m, fraccion, R

    def mcl(self, d, dtheta):
        self.n_pasos += 1
        self.sample_motion_model(d, dtheta)

        log_weights = self.measurement_model()
        if self.normalize_weights(log_weights):
            self.resampling()

        self.publish_particles()

        x_m, y_m, th_m, fraccion, R = self.estimar_pose()
        if fraccion >= self.fraccion_conv and R >= self.R_conv:
            self.contador_conv += 1
        else:
            self.contador_conv = 0

        self.get_logger().info(
            f'Paso {self.n_pasos}: {fraccion * 100:.0f}% partículas a < {self.radio_conv} m, '
            f'R = {R:.3f}, seguidos = {self.contador_conv}/{self.pasos_conv}')

        if self.contador_conv >= self.pasos_conv:
            self.localizado = True
            linea = (f'ROBOT LOCALIZADO en {self.n_pasos} pasos: x = {x_m:.3f} m, '
                     f'y = {y_m:.3f} m, theta = {np.degrees(th_m):.1f}°')
            print('\n' + '=' * len(linea) + '\n' + linea + '\n' + '=' * len(linea), flush=True)
            return

        self.explore_pub.publish(Empty())


def main(args=None):
    rclpy.init(args=args)
    nodo = Localizer()
    rclpy.spin(nodo)
    nodo.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
