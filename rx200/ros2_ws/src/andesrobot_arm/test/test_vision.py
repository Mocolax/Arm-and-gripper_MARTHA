"""La proyección se comprueba sin nodos, modelo YOLO ni hardware."""

import pytest

import numpy as np

from andesrobot_arm.object_detector_node import pixel_a_punto, profundidad_en_metros


def test_centro_optico():
    assert pixel_a_punto(320, 240, 0.5, 600, 600, 320, 240) == (0.0, 0.0, 0.5)


def test_pixel_a_la_derecha():
    x, y, z = pixel_a_punto(321, 240, 0.5, 600, 600, 320, 240)
    assert x > 0
    assert y == 0
    assert z == 0.5


def test_escala_lineal_con_profundidad():
    cerca = pixel_a_punto(350, 260, 0.5, 600, 600, 320, 240)
    lejos = pixel_a_punto(350, 260, 1.0, 600, 600, 320, 240)
    assert lejos == pytest.approx(tuple(2 * valor for valor in cerca))


def test_mediana_y_unidades():
    imagen = np.full((11, 11), 500, dtype=np.uint16)
    imagen[0, 0] = 0
    imagen[5, 5] = 1400
    assert profundidad_en_metros(imagen, 5, 5) == 0.5
    assert profundidad_en_metros(imagen.astype(float) / 1000, 5, 5) == 0.5


def test_profundidad_invalida_y_bordes():
    imagen = np.zeros((11, 11), dtype=np.uint16)
    assert profundidad_en_metros(imagen, 5, 5) is None
    assert profundidad_en_metros(imagen, -1, 0) is None
    imagen[0, 0] = 700
    assert profundidad_en_metros(imagen, 0, 0) == 0.7
    assert profundidad_en_metros(np.full((11, 11), np.nan), 5, 5) is None


def test_punto_mas_alto_elige_la_parte_alta_de_la_bolsa():
    from andesrobot_arm.object_detector_node import fila_z_de_cuaternion, punto_mas_alto

    # Cámara a 50 cm mirando recto hacia abajo: girada 180° en x, así z óptico = abajo.
    fila_z = fila_z_de_cuaternion((1.0, 0.0, 0.0, 0.0))
    assert fila_z == (0.0, 0.0, -1.0)
    profundidad = np.full((480, 640), 0.50)       # mesa
    profundidad[200:260, 300:360] = 0.35          # borde de la bolsa, 15 cm más alto
    profundidad[280:300, 300:360] = 0.0           # huecos de la RealSense: se ignoran
    resultado = punto_mas_alto(
        profundidad, (250, 150, 450, 350), (600.0, 600.0, 320.0, 240.0), fila_z, 0.50,
    )
    assert resultado is not None
    (x, y, z), (u, v) = resultado
    assert z == pytest.approx(0.35)
    assert 300 <= u < 360 and 200 <= v < 260


def test_punto_mas_alto_sin_profundidad_devuelve_none():
    from andesrobot_arm.object_detector_node import punto_mas_alto

    vacia = np.zeros((480, 640))
    assert punto_mas_alto(vacia, (0, 0, 640, 480), (600, 600, 320, 240), (0, 0, -1), 0.5) is None
