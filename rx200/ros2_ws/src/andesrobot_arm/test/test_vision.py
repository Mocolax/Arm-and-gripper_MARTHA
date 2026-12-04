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
