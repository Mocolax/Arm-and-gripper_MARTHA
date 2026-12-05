"""Mover el brazo con la mano y leer la pose: ./robot.sh a_mano (con el driver abierto).

1) Quita el torque solo al brazo (la pinza sigue con fuerza): SUJÉTALO, puede caer.
2) Lo pones donde quieras con la mano.
3) ENTER: lee los ángulos, los fija como objetivo de los motores y vuelve a dar torque. Fijar
   el objetivo ANTES de activar es clave: el driver solo enciende el torque y los motores irían
   de golpe a su último objetivo viejo.
4) Imprime la pose lista para copiar (por ejemplo como OBSERVACION en arm_controller_node.py).
No lo uses mientras el controlador ejecuta una acción.
"""

import time

import rclpy
from interbotix_xs_msgs.msg import JointGroupCommand
from interbotix_xs_msgs.srv import TorqueEnable
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

# Orden del grupo 'arm' del driver (el mismo de OBSERVACION).
ARTICULACIONES = ['waist', 'shoulder', 'elbow', 'wrist_angle', 'wrist_rotate']


def angulos_del_brazo(msg):
    """Ángulos del brazo en el orden del grupo, o None si falta alguno."""
    posiciones = dict(zip(msg.name, msg.position))
    if not all(n in posiciones for n in ARTICULACIONES):
        return None
    return [round(float(posiciones[n]), 3) for n in ARTICULACIONES]


def main():
    rclpy.init()
    nodo = Node('mover_a_mano')
    ultimo = {}
    nodo.create_subscription(
        JointState, '/rx200/joint_states', lambda m: ultimo.update(msg=m),
        qos_profile_sensor_data,
    )
    orden = nodo.create_publisher(JointGroupCommand, '/rx200/commands/joint_group', 1)
    torque = nodo.create_client(TorqueEnable, '/rx200/torque_enable')

    def poner_torque(activar):
        futuro = torque.call_async(TorqueEnable.Request(
            cmd_type='group', name='arm', enable=activar,
        ))
        rclpy.spin_until_future_complete(nodo, futuro, timeout_sec=3.0)
        if not futuro.done():
            raise RuntimeError('El driver no respondió al cambiar el torque')

    def leer():
        ultimo.clear()
        fin = time.monotonic() + 3.0
        while time.monotonic() < fin:
            rclpy.spin_once(nodo, timeout_sec=0.1)
            if 'msg' in ultimo and angulos_del_brazo(ultimo['msg']):
                return angulos_del_brazo(ultimo['msg'])
        raise RuntimeError('No llegan /rx200/joint_states: ¿está abierto ./robot.sh brazo/todo?')

    try:
        if not torque.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('No está el driver (/rx200/torque_enable)')
        print('Actual:', leer())
        input('SUJETA el brazo y pulsa ENTER para quitarle el torque (la pinza no cambia): ')
        poner_torque(False)
        input('Brazo libre. Muévelo a la pose que quieras y pulsa ENTER para fijarlo: ')
        angulos = leer()
        # Objetivo = posición actual ANTES de activar, para que no salte.
        for _ in range(3):
            orden.publish(JointGroupCommand(name='arm', cmd=angulos))
            rclpy.spin_once(nodo, timeout_sec=0.05)
        poner_torque(True)
        print('\nBrazo fijo. Pose (cintura, hombro, codo, muñeca, giro de muñeca) [rad]:')
        print(angulos)
    except (KeyboardInterrupt, EOFError):
        # Si se cortó con el brazo libre, dejarlo con fuerza donde está.
        print('\nCancelado: se fija el brazo donde esté.')
        try:
            angulos = leer()
            orden.publish(JointGroupCommand(name='arm', cmd=angulos))
            poner_torque(True)
        except RuntimeError as exc:
            print(f'No se pudo fijar: {exc}. Sujeta el brazo.')
    except RuntimeError as exc:
        print(f'Error: {exc}')
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
