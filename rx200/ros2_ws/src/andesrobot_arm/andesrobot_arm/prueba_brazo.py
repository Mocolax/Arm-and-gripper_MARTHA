"""Orquestador de teclado: solo usa interfaces del contrato, nunca la API de motores."""

from collections import deque
import sys
import threading
import time

import rclpy
from andesrobot_interfaces.action import MoveArmToPose, PickObject, PlaceObject
from andesrobot_interfaces.msg import ObjectArray
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer, TransformException, TransformListener

# Desplazamiento del punto de agarre por objeto, en metros y en la base del brazo
# (x al frente, y a la izquierda, z arriba). Se suma al centro que da la cámara.
# Vaso: +4 cm en y medido en el robot real el 2026-12-04 (entonces el modelo lo veía como
# 'bowl'; el modelo de Visión ya tiene 'cup'). Revisar tras calibrar la cámara: puede sobrar.
OFFSETS = {'cup': (0.0, 0.04, 0.0)}


class PruebaBrazo(Node):
    def __init__(self, label):
        super().__init__('prueba_brazo')
        self.label = label
        self.mensajes = deque(maxlen=100)
        self.condicion = threading.Condition()
        self.pose_guardada = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(ObjectArray, '/vision/gripper_objects', self.recibir, 1)
        self.pick = ActionClient(self, PickObject, '/arm/pick_object')
        self.place = ActionClient(self, PlaceObject, '/arm/place_object')
        self.move = ActionClient(self, MoveArmToPose, '/arm/move_to_pose')

    def recibir(self, msg):
        with self.condicion:
            self.mensajes.append((time.monotonic(), msg))
            self.condicion.notify_all()

    def esperar_objeto(self, desde):
        anterior, cuenta, ultimo_stamp = None, 0, None
        with self.condicion:
            while rclpy.ok() and time.monotonic() < desde + 5.0:
                while self.mensajes:
                    hora, msg = self.mensajes.popleft()
                    if hora <= desde:
                        continue
                    stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
                    if stamp == ultimo_stamp:
                        continue
                    ultimo_stamp = stamp
                    candidatos = [o for o in msg.objects
                                  if not self.label or o.label == self.label]
                    objeto = max(candidatos, key=lambda o: o.confidence, default=None)
                    if objeto is None:
                        anterior, cuenta = None, 0
                        continue
                    cuenta = cuenta + 1 if objeto.label == anterior else 1
                    anterior = objeto.label
                    if cuenta >= 3:
                        return objeto.label, PoseStamped(header=msg.header, pose=objeto.pose)
                self.condicion.wait(timeout=max(0, desde + 5.0 - time.monotonic()))
        return None, None

    def esperar(self, futuro):
        # El executor gira en otro hilo: el principal puede esperar sin bloquear TF ni feedback.
        while rclpy.ok() and not futuro.done():
            time.sleep(0.05)
        if not futuro.done():
            raise RuntimeError('ROS se cerró mientras se esperaba la acción')
        return futuro.result()

    def enviar(self, cliente, meta):
        if not cliente.wait_for_server(timeout_sec=3.0):
            print('No está el controlador; no se envió la meta.')
            return False
        goal = self.esperar(cliente.send_goal_async(
            meta, feedback_callback=lambda msg: print('Estado:', msg.feedback.status),
        ))
        if not goal.accepted:
            print('Meta rechazada: controlador ocupado o parada activa.')
            return False
        resultado = self.esperar(goal.get_result_async())
        print('Resultado:', resultado.result.success)
        return resultado.result.success

    def mover(self, nombre):
        return self.enviar(self.move, MoveArmToPose.Goal(pose_name=nombre))

    def agarrar(self, desde):
        label, objetivo = self.esperar_objeto(desde)
        if objetivo is None:
            print('Sin tres detecciones nuevas del mismo label en 5 s. Revise cámara y detector.')
            return
        try:
            try:
                tf = self.buffer.lookup_transform(
                    'rx200/base_link', objetivo.header.frame_id,
                    Time.from_msg(objetivo.header.stamp),
                )
            except TransformException:
                tf = self.buffer.lookup_transform(
                    'rx200/base_link', objetivo.header.frame_id, Time(),
                )
            guardada = PoseStamped(header=tf.header, pose=do_transform_pose(objetivo.pose, tf))
        except TransformException as exc:
            print(f'Sin TF para guardar dónde soltar; no se agarra: {exc}')
            return
        dx, dy, dz = OFFSETS.get(label, (0.0, 0.0, 0.0))
        p = guardada.pose.position
        p.x, p.y, p.z = p.x + dx, p.y + dy, p.z + dz
        print(f'{label}: agarrando en x={p.x * 100:.1f}, y={p.y * 100:.1f}, z={p.z * 100:.1f} cm'
              + (f' (offset {dx * 100:+.0f}, {dy * 100:+.0f}, {dz * 100:+.0f} cm)'
                 if label in OFFSETS else ''))
        # Congelar antes de mover: la cámara viaja con la pinza. Se manda en la base del brazo
        # (ya con el offset) y se guarda igual para soltar en el mismo sitio.
        self.pose_guardada = guardada
        self.enviar(self.pick, PickObject.Goal(target_pose=guardada, mode='grasp'))


def main(args=None):
    argumentos = rclpy.utilities.remove_ros_args(args=sys.argv if args is None else args)
    rclpy.init(args=args)
    nodo = PruebaBrazo(argumentos[1] if len(argumentos) > 1 else '')
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(nodo)

    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass

    hilo = threading.Thread(target=spin)
    hilo.start()
    try:
        while rclpy.ok():
            orden = input('\nENTER = agarrar | s = soltar | o = observar | h = home | '
                          'd = descanso | q = salir sin mover: ').strip().lower()
            desde = time.monotonic()
            if orden == 'q':
                break
            if orden == '':
                nodo.agarrar(desde)
            elif orden == 's':
                if nodo.pose_guardada is None:
                    print('No hay pose guardada para soltar.')
                elif nodo.enviar(nodo.place, PlaceObject.Goal(target_pose=nodo.pose_guardada)):
                    nodo.pose_guardada = None
                    nodo.mover('look_front')
            elif orden in ('o', 'h', 'd'):
                nodo.mover({'o': 'look_front', 'h': 'home', 'd': 'sleep'}[orden])
            else:
                print('Opción no válida.')
    except (KeyboardInterrupt, EOFError):
        print('\nSalida sin movimientos; una acción ya enviada puede seguir en el controlador.')
    finally:
        executor.shutdown()
        hilo.join()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
