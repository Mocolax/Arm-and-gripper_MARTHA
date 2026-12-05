"""Acciones del contrato sobre la secuencia probada; no hay validación de colisiones."""

import math
import os
import signal
import threading

import rclpy
from andesrobot_interfaces.action import MoveArmToPose, PickObject, PlaceObject
from andesrobot_interfaces.msg import GripperState
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionServer, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer, TransformException, TransformListener

from andesrobot_arm import crear_bot


# Pose de observación [rad]: cintura, hombro, codo, muñeca y giro de muñeca. Partió de la pose
# medida en el robot (2026-12-04, [-0.100, -0.923, 0.479, 1.302, 0.0]: pinza a ~23 cm mirando 49°
# abajo) y se retrocedió 6 cm a lo largo de la dirección en que mira la cámara (cinemática
# inversa, misma orientación): la cámara queda más arriba y atrás y ve más mesa. Después la
# muñeca se levantó 0.14 rad (~8°) para que la cámara mire un poco más al frente (pinza ~41°).
OBSERVACION = [-0.100, -0.957, 0.212, 1.464, 0.0]
PRE_Z = 0.08  # Separación vertical del pre-agarre [m].
AGARRE_PITCH = 1.4  # Pinza casi vertical, mirando abajo [rad].
# Retoque de la altura de agarre [m]; negativo baja más. Antes valía -0.05 porque la cámara sin
# calibrar ubicaba los objetos 5 cm arriba; el montaje calibrado (camara.launch.py) ya lo corrige.
AJUSTE_Z = float(os.environ.get('AJUSTE_Z', '0.0'))


def renombrar_joints(nombres, posiciones, velocidades):
    """Adapta solo juntas existentes; el RX200 no tiene joint_6 ni elevador vertical."""
    equivalencias = {
        'waist': 'joint_1', 'shoulder': 'joint_2', 'elbow': 'joint_3',
        'wrist_angle': 'joint_4', 'wrist_rotate': 'joint_5',
        'left_finger': 'left_finger_joint', 'right_finger': 'right_finger_joint',
    }
    indices = [i for i, nombre in enumerate(nombres) if nombre in equivalencias]
    return (
        [equivalencias[nombres[i]] for i in indices],
        [posiciones[i] for i in indices] if posiciones else [],
        [velocidades[i] for i in indices] if velocidades else [],
    )


def estado_pinza(posicion_dedo, ultima_orden, limite_cerrado):
    """Un dedo que no llega al cierre sugiere objeto; no es un sensor de fuerza."""
    if ultima_orden == 'release':
        return 'open', False
    if ultima_orden == 'grasp' and posicion_dedo > limite_cerrado + 0.003:
        return 'holding_object', True
    return 'closed', False


class GripperController(Node):
    def __init__(self, bot):
        super().__init__('gripper_controller_node')
        self.bot = bot
        # Sin ordenar movimiento al arrancar; hasta la primera orden solo es una estimación.
        self.ultima_orden = 'release'
        self.publicador = self.create_publisher(GripperState, '/arm/gripper_state', 1)
        self.create_timer(0.2, self.publicar)

    def estado(self):
        return estado_pinza(
            self.bot.gripper.get_finger_position(), self.ultima_orden,
            self.bot.gripper.left_finger_lower_limit,
        )

    def ordenar(self, orden):
        getattr(self.bot.gripper, orden)()
        self.ultima_orden = orden

    def publicar(self):
        estado, detectado = self.estado()
        self.publicador.publish(GripperState(state=estado, object_detected=detectado))


class ArmController(Node):
    def __init__(self, bot, pinza):
        super().__init__('arm_controller_node')
        self.bot, self.pinza = bot, pinza
        # La API modifica moving_time tras cada trayectoria: fijarlo evita ralentizar ciclos.
        self.t_mov = bot.arm.moving_time
        self.t_bajada = self.t_mov * 1.5
        self.cerrojo = threading.Lock()
        self.ocupado = False
        self.parada = threading.Event()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.publicador = self.create_publisher(JointState, '/arm/joint_states', 10)
        self.create_subscription(
            JointState, '/rx200/joint_states', self.recibir_joints, qos_profile_sensor_data,
        )
        self.create_subscription(Bool, '/base/emergency_stop', self.emergencia, 10)
        # Los servicios de metas siguen atendiendo mientras se ejecuta una acción larga.
        self.grupo = ReentrantCallbackGroup()
        self.servidores = []
        for tipo, nombre, ejecutar in (
            (PickObject, 'pick_object', self.agarrar),
            (PlaceObject, 'place_object', self.soltar),
            (MoveArmToPose, 'move_to_pose', self.mover),
        ):
            self.servidores.append(ActionServer(
                self, tipo, '/arm/' + nombre,
                execute_callback=lambda goal, t=tipo, e=ejecutar: self.ejecutar(goal, t, e),
                goal_callback=self.aceptar, callback_group=self.grupo,
            ))

    def recibir_joints(self, msg):
        nombres, posiciones, velocidades = renombrar_joints(
            msg.name, msg.position, msg.velocity,
        )
        self.publicador.publish(JointState(
            header=msg.header, name=nombres, position=posiciones, velocity=velocidades,
        ))

    def emergencia(self, msg):
        if msg.data:
            # Enclavada hasta reiniciar: False no reanuda una secuencia a medias.
            self.parada.set()
            self.get_logger().error(
                'Parada recibida: no habrá nuevas órdenes. Use la parada física; '
                'una trayectoria ya enviada no se puede retirar con esta API.',
            )

    def aceptar(self, _):
        with self.cerrojo:
            if self.ocupado or self.parada.is_set():
                return GoalResponse.REJECT
            self.ocupado = True
            return GoalResponse.ACCEPT

    def transformar_a_base(self, pose_stamped):
        if pose_stamped.header.frame_id == 'rx200/base_link':
            return pose_stamped
        try:
            tf = self.buffer.lookup_transform(
                'rx200/base_link', pose_stamped.header.frame_id,
                Time.from_msg(pose_stamped.header.stamp),
            )
        except TransformException:
            # El TF puede llegar después de la imagen; el último permite observar quieto.
            tf = self.buffer.lookup_transform(
                'rx200/base_link', pose_stamped.header.frame_id, Time(),
            )
        return PoseStamped(header=tf.header, pose=do_transform_pose(pose_stamped.pose, tf))

    def comprobar_parada(self):
        if self.parada.is_set() or not rclpy.ok():
            raise RuntimeError('Parada activa; no se ordenan más movimientos')

    def informar(self, goal, tipo, status):
        self.comprobar_parada()
        goal.publish_feedback(tipo.Feedback(status=status))

    def ejecutar(self, goal, tipo, accion):
        resultado = tipo.Result(success=False)
        try:
            resultado.success = bool(accion(goal, tipo))
            if self.parada.is_set() or not rclpy.ok():
                resultado.success = False
            if resultado.success:
                goal.succeed()
            else:
                goal.abort()
        except Exception as exc:
            resultado.success = False
            self.get_logger().error(f'Acción detenida: {exc}')
            if rclpy.ok():
                goal.publish_feedback(tipo.Feedback(status=str(exc)))
                goal.abort()
        finally:
            with self.cerrojo:
                self.ocupado = False
        return resultado

    def preparar(self, goal, tipo):
        self.informar(goal, tipo, 'approach')
        # Leer la pose real: no confiar en la trayectoria guardada por la API.
        self.bot.arm.capture_joint_positions()
        objetivo = self.transformar_a_base(goal.request.target_pose)
        p = objetivo.pose.position
        x, y, z = p.x, p.y, p.z + AJUSTE_Z
        # Límites provisionales del alcance, NO anticolisiones. Se conservan los probados.
        if (not all(math.isfinite(v) for v in (x, y, z))
                or z < -0.05 or math.hypot(x, y) > 0.40):
            raise RuntimeError('Objetivo rechazado por alcance o coordenadas inválidas')
        return x, y, z

    def ir_a(self, punto, altura, tiempo):
        """Lleva la punta de la pinza a `altura` metros sobre el punto, con la pinza vertical."""
        self.comprobar_parada()
        x, y, z = punto
        _, exito = self.bot.arm.set_ee_pose_components(
            x=x, y=y, z=z + altura, pitch=AGARRE_PITCH, moving_time=tiempo,
        )
        if not exito:
            raise RuntimeError('Punto fuera de alcance; no se continúa')

    def pre_posicion(self, punto):
        self.ir_a(punto, PRE_Z, self.t_mov)

    def vertical(self, goal, tipo, status, punto, altura):
        # NO se usa set_ee_cartesian_trajectory: el driver xs_sdk de Interbotix calcula mal el
        # tiempo entre puntos de una trayectoria (resta solo nanosegundos e ignora los segundos).
        # Al cruzar un segundo la trayectoria se descontrola, el driver queda marcado como
        # "moviéndose" y rechaza las siguientes ("Trajectory rejected since joints are still
        # moving") sin que la API se entere: el brazo se quedaba pegado a la mesa. Un movimiento
        # normal de 8 cm con la pinza fija sale prácticamente recto.
        self.informar(goal, tipo, status)
        self.ir_a(punto, altura, self.t_bajada)

    def agarrar(self, goal, tipo):
        if goal.request.mode != 'grasp':
            self.informar(goal, tipo, 'Modo no implementado: ' + goal.request.mode)
            return False
        punto = self.preparar(goal, tipo)
        self.comprobar_parada()
        self.pinza.ordenar('release')
        self.pre_posicion(punto)
        self.vertical(goal, tipo, 'descend', punto, 0.0)
        self.informar(goal, tipo, 'grasp')
        self.pinza.ordenar('grasp')
        detectado = self.pinza.estado()[1]
        self.vertical(goal, tipo, 'lift', punto, PRE_Z)
        self.informar(goal, tipo, 'carry')
        self.ir_a_home()
        return detectado

    def soltar(self, goal, tipo):
        punto = self.preparar(goal, tipo)
        self.pre_posicion(punto)
        self.vertical(goal, tipo, 'descend', punto, 0.0)
        self.informar(goal, tipo, 'release')
        self.pinza.ordenar('release')
        self.vertical(goal, tipo, 'lift', punto, PRE_Z)
        self.informar(goal, tipo, 'home')
        return self.ir_a_home()

    def ir_a_home(self):
        # 'home' del brazo = pose de observación, NO el home de Interbotix (brazo estirado al
        # frente): un motor molesta al estirarlo (2026-12-05). Así también queda listo para mirar.
        return self.bot.arm.set_joint_positions(OBSERVACION, moving_time=self.t_mov) is not False

    def mover(self, goal, tipo):
        nombre = goal.request.pose_name
        punto = goal.request.look_target
        if (punto.header.frame_id or punto.point.x or punto.point.y or punto.point.z
                or nombre not in ('home', 'carry', 'look_front', 'sleep')):
            self.informar(goal, tipo, 'no implementado')
            return False
        self.informar(goal, tipo, nombre)
        self.bot.arm.capture_joint_positions()
        self.comprobar_parada()
        # home, carry y look_front son la misma pose (ver ir_a_home).
        if not self.ir_a_home():
            return False
        # sleep es una extensión local, no una pose del contrato. Pasar por la observación
        # (alta) evita arrastrar la pinza por la mesa al venir desde una pose desconocida.
        if nombre == 'sleep':
            self.informar(goal, tipo, 'sleep')
            return self.bot.arm.go_to_sleep_pose(moving_time=self.t_mov) is not False
        return True


def main():
    # Interbotix inicializa ROS y mantiene SU executor: nunca añadir su nodo al nuestro.
    from interbotix_common_modules.common_robot.robot import robot_shutdown, robot_startup

    controlador = pinza = executor = hilo = None
    try:
        bot = crear_bot()
        robot_startup()
        # Interbotix llama rclpy.shutdown() al salir. Ctrl+C debe primero interrumpir el
        # principal, no cerrar el contexto antes de terminar sus hilos y duplicar shutdown.
        signal.signal(signal.SIGINT, signal.default_int_handler)
        pinza = GripperController(bot)
        controlador = ArmController(bot, pinza)
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(controlador)
        executor.add_node(pinza)

        def spin():
            try:
                executor.spin()
            except ExternalShutdownException:
                pass

        hilo = threading.Thread(target=spin)
        hilo.start()
        while rclpy.ok() and hilo.is_alive():
            hilo.join(timeout=0.2)
    except KeyboardInterrupt:
        print('Interrumpido; no se ordenan retornos. La parada física sigue siendo necesaria.')
    finally:
        if controlador is not None:
            controlador.parada.set()
        if executor is not None:
            executor.shutdown()
        if hilo is not None:
            hilo.join()
        for nodo in (controlador, pinza):
            if nodo is not None:
                nodo.destroy_node()
        # Con SIGTERM (cerrar la terminal, timeout) rclpy ya cerró el contexto: el segundo
        # shutdown de Interbotix solo daría un error sin importancia.
        if rclpy.ok():
            robot_shutdown()
