"""Confirma mensajes del contrato en memoria, sin enviar metas ni abrir hardware."""

from collections import deque
import threading
import time

from andesrobot_interfaces.msg import Object, ObjectArray

from andesrobot_arm.prueba_brazo import PruebaBrazo


def mensaje(numero, objetos):
    msg = ObjectArray(objects=[Object(label=label, confidence=conf) for label, conf in objetos])
    msg.header.frame_id = 'gripper_camera_optical_frame'
    msg.header.stamp.sec = numero
    return msg


def confirmar(monkeypatch, mensajes, label=''):
    monkeypatch.setattr('rclpy.ok', lambda: True)
    nodo = PruebaBrazo.__new__(PruebaBrazo)
    nodo.label = label
    nodo.condicion = threading.Condition()
    nodo.mensajes = deque(mensajes)
    return nodo.esperar_objeto(time.monotonic())[1]  # (label, pose): aquí basta la pose


def test_solo_mensajes_posteriores_y_mayor_confianza(monkeypatch):
    ahora = time.monotonic()
    mensajes = [(ahora - 10, mensaje(i, [('viejo', 0.99)])) for i in range(1, 4)]
    for i in range(4, 7):
        msg = mensaje(i, [('cuchara', 0.7), ('taza', 0.9)])
        msg.objects[1].pose.position.x = float(i)
        mensajes.append((ahora + 1, msg))
    pose = confirmar(monkeypatch, mensajes)
    assert pose.header.stamp.sec == 6
    assert pose.header.frame_id == 'gripper_camera_optical_frame'
    assert pose.pose.position.x == 6.0


def test_vacio_y_cambio_label_reinician_confirmacion(monkeypatch):
    ahora = time.monotonic() + 1
    etiquetas = ['taza', 'taza', '', 'cuchara', 'cuchara', 'taza', 'taza', 'taza']
    mensajes = [(ahora, mensaje(i, [(label, 0.9)] if label else []))
                for i, label in enumerate(etiquetas, 1)]
    assert confirmar(monkeypatch, mensajes).header.stamp.sec == 8


def test_label_opcional_y_no_repetir_imagen(monkeypatch):
    ahora = time.monotonic() + 1
    mensajes = [(ahora, mensaje(i, [('cuchara', 0.7), ('taza', 0.9)]))
                for i in [1, 1, 1, 2, 3]]
    assert confirmar(monkeypatch, mensajes, label='cuchara').header.stamp.sec == 3
