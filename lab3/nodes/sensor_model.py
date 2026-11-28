#!/usr/bin/env python3

import os
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from ament_index_python.packages import get_package_share_directory
from mapa import Mapa


class ModeloSensor:

    def __init__(self, mapa, sigma=0.1):
        self.mapa = mapa
        self.sigma = sigma
        sin_paredes = (~mapa.ocupado).astype(np.uint8)
        dist_pixeles = cv2.distanceTransform(sin_paredes, cv2.DIST_L2, 5)
        self.dist = dist_pixeles * mapa.res          

 
        self.prob = np.exp(-0.5 * (self.dist / sigma) ** 2) / (sigma * np.sqrt(2 * np.pi))
        self.log_prob = -0.5 * (self.dist / sigma) ** 2 - np.log(sigma * np.sqrt(2 * np.pi))
        self.log_prob_min = self.log_prob.min()      

    def seleccionar_rayos(self, ranges, angles, z_max, n_rayos=15):
        """Descarta lecturas z_max (línea 4) y deja n_rayos repartidos parejo."""
        validos = np.isfinite(ranges) & (ranges < z_max - 0.01)
        r, a = ranges[validos], angles[validos]
        if len(r) > n_rayos:
            idx = np.linspace(0, len(r) - 1, n_rayos).astype(int)
            r, a = r[idx], a[idx]
        return r, a

    def log_verosimilitud(self, x, y, theta, r, a):
        """log P(z | x, m) para UNA pose (x, y, theta)."""
        xz = x + r * np.cos(theta + a)
        yz = y + r * np.sin(theta + a)

        cols = np.floor((xz - self.mapa.origen[0]) / self.mapa.res).astype(int)
        filas = self.mapa.alto - 1 - np.floor((yz - self.mapa.origen[1]) / self.mapa.res).astype(int)

        dentro = (filas >= 0) & (filas < self.mapa.alto) & (cols >= 0) & (cols < self.mapa.ancho)
        logp = np.full(len(r), self.log_prob_min)
        logp[dentro] = self.log_prob[filas[dentro], cols[dentro]]

        return logp.sum()    

    def mapa_verosimilitud(self, r, a, theta=0.0, paso=2):
        """Verosimilitud (máximo = 1) para todas las posiciones libres del mapa."""
        L = np.full((self.mapa.alto, self.mapa.ancho), np.nan)
        for fila in range(0, self.mapa.alto, paso):
            for col in range(0, self.mapa.ancho, paso):
                if not self.mapa.libre[fila, col]:
                    continue
                x, y = self.mapa.pixel_a_metros(fila, col)
                L[fila:fila + paso, col:col + paso] = self.log_verosimilitud(x, y, theta, r, a)
        L[~self.mapa.libre] = np.nan
        return np.exp(L - np.nanmax(L))


class SensorModelNode(Node):

    def __init__(self):
        super().__init__('sensor_model')

        ruta_default = os.path.join(
            get_package_share_directory('lab3'), 'maps', 'mapa.yaml')
        self.declare_parameter('mapa', ruta_default)
        self.declare_parameter('sigma', 0.1)
        self.declare_parameter('theta', 0.0)     
        self.declare_parameter('n_rayos', 15)    
        mapa = Mapa(self.get_parameter('mapa').value)
        self.modelo = ModeloSensor(mapa, self.get_parameter('sigma').value)
        self.theta = np.radians(self.get_parameter('theta').value)
        self.n_rayos = self.get_parameter('n_rayos').value

        self.scan = None
        self.n_guardadas = 0
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.create_timer(1.0, self.dibujar)
        self.get_logger().info(
            f'Modelo de sensor listo (sigma = {self.modelo.sigma} m, {self.n_rayos} rayos). '
            'Presiona "s" en la ventana para guardar.')

    def scan_cb(self, msg):
        self.scan = msg

    def dibujar(self):
        if self.scan is None:
            return
        ranges = np.array(self.scan.ranges)
        angles = self.scan.angle_min + np.arange(len(ranges)) * self.scan.angle_increment
        # CAMBIO: se pasa n_rayos
        r, a = self.modelo.seleccionar_rayos(ranges, angles, self.scan.range_max, self.n_rayos)
        if len(r) == 0:
            self.get_logger().warn('No hay rayos válidos')
            return

        L = self.modelo.mapa_verosimilitud(r, a, self.theta)

        img = np.full((self.modelo.mapa.alto, self.modelo.mapa.ancho, 3), 160, np.uint8)
        libre = ~np.isnan(L)
        colores = cv2.applyColorMap((L[libre] * 255).astype(np.uint8).reshape(-1, 1),
                                    cv2.COLORMAP_INFERNO)
        img[libre] = colores.reshape(-1, 3)
        img[self.modelo.mapa.ocupado] = (230, 200, 120)
        img = cv2.resize(img, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)

        cv2.imshow('P(z | x, m)', img)
        tecla = cv2.waitKey(1)
        if tecla == ord('s'):
            nombre = f'verosimilitud_{self.n_guardadas}.png'
            cv2.imwrite(nombre, img)
            self.n_guardadas += 1
            self.get_logger().info(f'Guardada {nombre}')


def main(args=None):
    rclpy.init(args=args)
    nodo = SensorModelNode()
    rclpy.spin(nodo)
    nodo.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
