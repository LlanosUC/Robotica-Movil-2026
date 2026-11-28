#!/usr/bin/env python3

import os
import sys
import cv2
import yaml
import numpy as np


class Mapa:

    def __init__(self, ruta_yaml):
        with open(ruta_yaml) as f:
            meta = yaml.safe_load(f)

        self.res = meta['resolution']        
        self.origen = meta['origin'][:2]     

        ruta_img = os.path.join(os.path.dirname(ruta_yaml), meta['image'])
        self.img = cv2.imread(ruta_img, cv2.IMREAD_GRAYSCALE)
        if self.img is None:
            raise FileNotFoundError(f'No se pudo leer {ruta_img}')

        self.alto, self.ancho = self.img.shape

        self.ocupado = self.img < 50
        self.libre = self.img > 250

    def metros_a_pixel(self, x, y):
        col = int((x - self.origen[0]) / self.res)
        fila = self.alto - 1 - int((y - self.origen[1]) / self.res)
        return fila, col

    def pixel_a_metros(self, fila, col):
        x = (col + 0.5) * self.res + self.origen[0]
        y = (self.alto - 1 - fila + 0.5) * self.res + self.origen[1]
        return x, y

    def dentro(self, fila, col):
        return 0 <= fila < self.alto and 0 <= col < self.ancho


if __name__ == '__main__':
    mapa = Mapa(sys.argv[1])

    print(f'Tamaño: {mapa.ancho} x {mapa.alto} pixeles = '
          f'{mapa.ancho * mapa.res:.2f} x {mapa.alto * mapa.res:.2f} m')
    print(f'Pixeles ocupados: {mapa.ocupado.sum()} | libres: {mapa.libre.sum()} | '
          f'desconocidos: {mapa.img.size - mapa.ocupado.sum() - mapa.libre.sum()}')

    for (x, y) in [(0.0, 0.0), (0.5, 0.5), (1.0, 2.0)]:
        f, c = mapa.metros_a_pixel(x, y)
        print(f'({x}, {y}) m -> fila {f}, col {c} -> {mapa.pixel_a_metros(f, c)} m')


    dibujo = cv2.cvtColor(mapa.img, cv2.COLOR_GRAY2BGR)
    puntos = [(0.5, 0.5, (0, 0, 255)),    
              (0.5, 2.0, (0, 180, 0)),    
              (2.0, 0.5, (255, 0, 0))]    
    for x, y, color in puntos:
        f, c = mapa.metros_a_pixel(x, y)
        cv2.circle(dibujo, (c, f), 6, color, -1)    

    cv2.imshow('Mapa con puntos de prueba', dibujo)
    cv2.waitKey(0)
