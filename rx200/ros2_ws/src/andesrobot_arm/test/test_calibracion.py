"""La calibración debe recuperar un montaje conocido a partir de puntos sintéticos."""

import numpy as np
import pytest

from andesrobot_arm.calibrar_camara import (
    autocalibrar, calibrar, cargar_muestras, dispersion, escribir_launch, guardar_muestras,
    matriz, predecir, sin_cada_punto,
)


REAL = np.array([-0.05, 0.03, 0.06, 0.02, -0.08, 0.05])     # el montaje que queremos encontrar
MEDIDO = np.array([-0.065, 0.035, 0.045, 0.0, 0.0, 0.0])    # lo medido con regla


def muestras_sinteticas(n=8, ruido=0.0, semilla=0):
    camara_optico = matriz([0, 0.015, 0], [-np.pi / 2, 0, -np.pi / 2])
    rng = np.random.default_rng(semilla)
    muestras = []
    for i in range(n):
        # Varias poses (cintura distinta): es lo que deja separar desplazamiento de giro.
        base_pinza = matriz([0.15, 0.0, 0.27], [0, 0.85, (-0.3, 0.0, 0.3)[i % 3]])
        punto = np.array([rng.uniform(-0.1, 0.1), rng.uniform(-0.08, 0.08), 0.35])
        real = predecir(REAL, base_pinza, camara_optico, punto)
        muestras.append((base_pinza, camara_optico, punto, real + rng.normal(0, ruido, 3)))
    return muestras


def test_recupera_montaje_conocido_sin_previo():
    montaje, errores = calibrar(muestras_sinteticas(), MEDIDO, previo=False)
    assert max(errores) < 1e-6
    assert montaje == pytest.approx(REAL, abs=1e-5)


def test_con_previo_y_ruido_queda_cerca_y_detecta_punto_malo():
    muestras = muestras_sinteticas(n=9, ruido=0.003)
    malo = muestras[4]
    muestras[4] = (malo[0], malo[1], malo[2], malo[3] + np.array([0.0, 0.06, 0.0]))  # 6 cm mal
    montaje, errores = calibrar(muestras, MEDIDO)
    # El punto malo no arrastra el resto: los demás quedan bien.
    assert np.median(errores) < 0.01
    solos = sin_cada_punto(muestras, MEDIDO)
    assert int(np.argmax(solos)) == 4


def test_guardar_y_cargar_muestras(tmp_path):
    muestras = muestras_sinteticas(n=3)
    archivo = tmp_path / 'm.json'
    guardar_muestras(archivo, muestras, MEDIDO, 'redbull_can')
    cargadas, inicial = cargar_muestras(archivo)
    assert inicial == pytest.approx(MEDIDO)
    assert cargadas[2][3] == pytest.approx(muestras[2][3])


def test_escribir_launch():
    texto = "DeclareLaunchArgument('x', default_value='-0.065'),\n" + "".join(
        f"DeclareLaunchArgument('{e}', default_value='0.0'),\n"
        for e in ('y', 'z', 'roll', 'pitch', 'yaw'))
    nuevo = escribir_launch(texto, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
    assert "('x', default_value='0.1000')" in nuevo
    assert "('yaw', default_value='0.6000')" in nuevo


def vistas_sinteticas(ruido=0.0):
    """Un objeto quieto visto desde poses con cintura, muñeca y giro de muñeca distintos."""
    camara_optico = matriz([0, 0.015, 0], [-np.pi / 2, 0, -np.pi / 2])
    objeto = np.array([0.30, 0.02, 0.13])
    rng = np.random.default_rng(1)
    vistas = []
    for cintura, muneca, giro in [(0, 0.8, 0), (0.15, 0.8, 0), (-0.15, 0.8, 0), (0, 0.92, 0),
                                  (0, 0.68, 0), (0, 0.8, 0.6), (0, 0.8, -0.6), (0, 0.8, 1.0),
                                  (0.1, 0.8, 0.6), (-0.1, 0.9, -0.5)]:
        base_pinza = matriz([0.12, 0.0, 0.28], [giro, muneca, cintura])
        cadena = base_pinza @ matriz(REAL[:3], REAL[3:]) @ camara_optico
        punto = (np.linalg.inv(cadena) @ np.append(objeto, 1.0))[:3]
        vistas.append((base_pinza, camara_optico, punto + rng.normal(0, ruido, 3)))
    return vistas, objeto


def test_autocalibrar_recupera_montaje_sin_tocar():
    vistas, objeto = vistas_sinteticas()
    assert dispersion(vistas, MEDIDO).mean() > 0.01  # con lo medido, las vistas no coinciden
    montaje, encontrado = autocalibrar(vistas, MEDIDO, previo=False)
    assert montaje == pytest.approx(REAL, abs=1e-4)
    assert encontrado == pytest.approx(objeto, abs=1e-4)


def test_autocalibrar_con_ruido_y_previo_reduce_dispersion():
    vistas, _ = vistas_sinteticas(ruido=0.003)
    montaje, _ = autocalibrar(vistas, MEDIDO)
    assert dispersion(vistas, montaje).mean() < dispersion(vistas, MEDIDO).mean() / 2
