"""Adaptación del contrato sin crear nodos ni conectarse con motores."""

import pytest
from types import SimpleNamespace
import threading
from unittest.mock import Mock

from andesrobot_interfaces.action import MoveArmToPose, PickObject, PlaceObject
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.action import GoalResponse
from rclpy.time import Time
from tf2_ros import TransformException

from andesrobot_arm.arm_controller_node import (
    AJUSTE_Z, AGARRE_PITCH, ArmController, PRE_Z, estado_pinza, renombrar_joints,
)


def test_renombrar_joints():
    nombres = ['waist', 'shoulder', 'elbow', 'wrist_angle', 'wrist_rotate',
               'gripper', 'left_finger', 'right_finger']
    nuevos, posiciones, velocidades = renombrar_joints(nombres, list(range(8)), list(range(8)))
    assert nuevos == ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5',
                      'left_finger_joint', 'right_finger_joint']
    assert posiciones == velocidades == [0, 1, 2, 3, 4, 6, 7]


def test_velocidad_ausente():
    assert renombrar_joints(['waist', 'gripper'], [0.1, 0.2], []) == (
        ['joint_1'], [0.1], [],
    )
    assert renombrar_joints([], [], []) == ([], [], [])


@pytest.mark.parametrize('posicion,orden,esperado', [
    (0.04, 'release', ('open', False)),
    (0.02, 'release', ('open', False)),
    (0.024, 'grasp', ('holding_object', True)),
    (0.023, 'grasp', ('closed', False)),
    (0.02, 'grasp', ('closed', False)),
])
def test_estado_pinza(posicion, orden, esperado):
    assert estado_pinza(posicion, orden, 0.02) == esperado


@pytest.fixture
def controlador(monkeypatch):
    # No llamar __init__: no crear un nodo, un servidor de acciones ni un bot real.
    monkeypatch.setattr('rclpy.ok', lambda: True)
    nodo = ArmController.__new__(ArmController)
    nodo.bot = SimpleNamespace(arm=Mock())
    nodo.bot.arm.set_ee_pose_components.return_value = ([], True)
    nodo.pinza = Mock()
    nodo.pinza.estado.return_value = ('holding_object', True)
    nodo.t_mov, nodo.t_bajada = 3.0, 4.5
    nodo.parada = threading.Event()
    nodo.cerrojo = threading.Lock()
    nodo.ocupado = False
    return nodo


def meta(tipo):
    pose = PoseStamped()
    pose.header.frame_id = 'rx200/base_link'
    pose.pose.position.x, pose.pose.position.z = 0.25, 0.10
    solicitud = tipo.Goal(target_pose=pose)
    if tipo is PickObject:
        solicitud.mode = 'grasp'
    return Mock(request=solicitud)


def test_secuencia_agarre_y_tiempos_fijos(controlador):
    goal = meta(PickObject)
    assert controlador.agarrar(goal, PickObject)
    assert [c.args[0].status for c in goal.publish_feedback.call_args_list] == [
        'approach', 'descend', 'grasp', 'lift', 'carry',
    ]
    controlador.bot.arm.capture_joint_positions.assert_called_once()
    # Pre-agarre, bajada y subida: movimientos normales (nunca trayectorias del driver, que
    # tiene un bug de tiempos). Bajada y subida con el tiempo lento.
    z = 0.10 + AJUSTE_Z
    assert [c.kwargs for c in controlador.bot.arm.set_ee_pose_components.call_args_list] == [
        dict(x=0.25, y=0.0, z=z + PRE_Z, pitch=AGARRE_PITCH, moving_time=3.0),
        dict(x=0.25, y=0.0, z=z, pitch=AGARRE_PITCH, moving_time=4.5),
        dict(x=0.25, y=0.0, z=z + PRE_Z, pitch=AGARRE_PITCH, moving_time=4.5),
    ]
    controlador.bot.arm.set_ee_cartesian_trajectory.assert_not_called()
    assert [c.args[0] for c in controlador.pinza.ordenar.call_args_list] == ['release', 'grasp']


def test_secuencia_colocacion(controlador):
    goal = meta(PlaceObject)
    assert controlador.soltar(goal, PlaceObject)
    assert [c.args[0].status for c in goal.publish_feedback.call_args_list] == [
        'approach', 'descend', 'release', 'lift', 'home',
    ]
    controlador.pinza.ordenar.assert_called_once_with('release')


@pytest.mark.parametrize('x,z', [(0.41, 0.1), (0.2, -0.1), (float('nan'), 0.1)])
def test_rechaza_alcance_sin_ordenar_movimiento(controlador, x, z):
    goal = meta(PickObject)
    goal.request.target_pose.pose.position.x = x
    goal.request.target_pose.pose.position.z = z
    with pytest.raises(RuntimeError, match='rechazado'):
        controlador.agarrar(goal, PickObject)
    controlador.bot.arm.set_ee_pose_components.assert_not_called()
    controlador.pinza.ordenar.assert_not_called()


def test_bajada_fallida_no_cierra_ni_va_a_home(controlador):
    # El pre-agarre funciona; la bajada no tiene solución de cinemática inversa.
    controlador.bot.arm.set_ee_pose_components.side_effect = [([], True), ([], False)]
    with pytest.raises(RuntimeError, match='alcance'):
        controlador.agarrar(meta(PickObject), PickObject)
    controlador.pinza.ordenar.assert_called_once_with('release')
    controlador.bot.arm.go_to_home_pose.assert_not_called()


def test_parada_durante_bajada_no_cierra(controlador):
    def mover(**_):
        # La parada llega mientras el brazo va al pre-agarre: no debe bajar ni cerrar.
        controlador.parada.set()
        return [], True

    controlador.bot.arm.set_ee_pose_components.side_effect = mover
    with pytest.raises(RuntimeError, match='Parada activa'):
        controlador.agarrar(meta(PickObject), PickObject)
    controlador.pinza.ordenar.assert_called_once_with('release')
    controlador.bot.arm.go_to_home_pose.assert_not_called()


def test_una_meta_a_la_vez_y_parada(controlador):
    assert controlador.aceptar(None) == GoalResponse.ACCEPT
    assert controlador.aceptar(None) == GoalResponse.REJECT
    controlador.ocupado = False
    controlador.parada.set()
    assert controlador.aceptar(None) == GoalResponse.REJECT


@pytest.mark.parametrize('modo', ['handover', 'desconocido'])
def test_modos_no_implementados(controlador, modo):
    goal = meta(PickObject)
    goal.request.mode = modo
    assert not controlador.agarrar(goal, PickObject)
    assert 'no implementado' in goal.publish_feedback.call_args.args[0].status
    controlador.bot.arm.capture_joint_positions.assert_not_called()


@pytest.mark.parametrize('success', [True, False])
def test_callback_devuelve_result_y_estado_terminal(controlador, success):
    goal = Mock()
    controlador.ocupado = True
    resultado = controlador.ejecutar(goal, PickObject, lambda *_: success)
    assert isinstance(resultado, PickObject.Result)
    assert resultado.success == success
    (goal.succeed if success else goal.abort).assert_called_once()
    assert not controlador.ocupado


def test_look_target_no_implementado(controlador):
    solicitud = MoveArmToPose.Goal(pose_name='home')
    solicitud.look_target.header.frame_id = 'rx200/base_link'
    goal = Mock(request=solicitud)
    assert not controlador.mover(goal, MoveArmToPose)
    assert goal.publish_feedback.call_args.args[0].status == 'no implementado'
    controlador.bot.arm.go_to_home_pose.assert_not_called()


def test_transformar_con_hora_y_respaldo_ultimo_tf(controlador):
    pose = PoseStamped()
    pose.header.frame_id = 'gripper_camera_optical_frame'
    pose.header.stamp.sec = 123
    pose.pose.position.x = 0.1
    tf = TransformStamped()
    tf.header.frame_id = 'rx200/base_link'
    tf.transform.rotation.w = 1.0
    tf.transform.translation.z = 0.2
    controlador.buffer = Mock()
    controlador.buffer.lookup_transform.side_effect = [TransformException('sin hora'), tf]
    resultado = controlador.transformar_a_base(pose)
    assert resultado.header.frame_id == 'rx200/base_link'
    assert resultado.pose.position.x == pytest.approx(0.1)
    assert resultado.pose.position.z == pytest.approx(0.2)
    llamadas = controlador.buffer.lookup_transform.call_args_list
    assert llamadas[0].args[2] == Time.from_msg(pose.header.stamp)
    assert llamadas[1].args[2] == Time()


def test_sin_objeto_no_declara_exito(controlador):
    controlador.pinza.estado.return_value = ('closed', False)
    goal = meta(PickObject)
    resultado = controlador.ejecutar(goal, PickObject, controlador.agarrar)
    assert not resultado.success
    goal.abort.assert_called_once()
    goal.succeed.assert_not_called()


def test_angulos_del_brazo_en_orden_del_grupo():
    from andesrobot_arm.mover_a_mano import angulos_del_brazo
    from sensor_msgs.msg import JointState
    msg = JointState(
        name=['gripper', 'wrist_rotate', 'waist', 'elbow', 'shoulder', 'wrist_angle'],
        position=[9.0, 0.5, 0.1, 0.3, 0.2, 0.4],
    )
    assert angulos_del_brazo(msg) == [0.1, 0.2, 0.3, 0.4, 0.5]
    assert angulos_del_brazo(JointState(name=['waist'], position=[0.0])) is None
