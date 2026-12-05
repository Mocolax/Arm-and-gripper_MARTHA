"""Todo lo del brazo real que no necesita teclado, en una sola terminal (./robot.sh todo).

Arranca: driver de Interbotix (/rx200/*), arm_controller_node + gripper_controller_node
(/arm/*), cámara de la pinza con su TF (/vision/gripper_camera/*) y object_detector_node
(/vision/gripper_objects). Es la misma lista de nodos que se lanzan por separado con robot.sh;
el contrato del equipo define interfaces y dueños, no cuántas terminales se usan.
Con camara:=false arranca solo el brazo (por ejemplo, sin la RealSense conectada).
Con vista:=true (robot.sh lo pone si hay pantalla) abre una ventana (ver_camara) con la imagen
anotada del detector: cajas, etiquetas y el punto al que iría la pinza.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    AndSubstitution, LaunchConfiguration, PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    camara = LaunchConfiguration('camara')
    vista = LaunchConfiguration('vista')
    nuestro = FindPackageShare('andesrobot_arm')
    return LaunchDescription([
        DeclareLaunchArgument(
            'camara', default_value='true', choices=['true', 'false'],
            description='Lanzar también la RealSense y el detector YOLO.',
        ),
        DeclareLaunchArgument(
            'modelo', default_value='/autopick/modelo_robocup/best.pt',
            description='Modelo YOLO (.pt) que carga el detector.',
        ),
        DeclareLaunchArgument(
            'vista', default_value='false', choices=['true', 'false'],
            description='Ventana con la imagen anotada del detector (necesita pantalla).',
        ),
        # Driver oficial con nuestros modos (config/modes.yaml).
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('interbotix_xsarm_control'), 'launch',
                'xsarm_control.launch.py',
            ])),
            launch_arguments={
                'robot_model': 'rx200', 'use_rviz': 'false',
                'mode_configs': PathJoinSubstitution([nuestro, 'config', 'modes.yaml']),
                # false: no grabar la EEPROM de los motores al arrancar. Para grabarla el driver
                # les quita la fuerza y, con el brazo levantado, se cae (pasó el 2026-12-05 y se
                # soltó la cámara). La EEPROM ya quedó grabada en arranques anteriores.
                'load_configs': 'false',
            }.items(),
        ),
        # La API de Interbotix espera sola a que el driver esté listo.
        Node(package='andesrobot_arm', executable='arm_controller_node', output='screen'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                nuestro, 'launch', 'camara.launch.py',
            ])),
            condition=IfCondition(camara),
        ),
        Node(
            package='andesrobot_arm', executable='object_detector_node', output='screen',
            parameters=[{'modelo': LaunchConfiguration('modelo')}],
            condition=IfCondition(camara),
        ),
        Node(
            package='andesrobot_arm', executable='ver_camara',
            condition=IfCondition(AndSubstitution(camara, vista)),
        ),
    ])
