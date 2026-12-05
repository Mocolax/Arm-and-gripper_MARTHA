"""Conecta la RealSense al brazo sin duplicar los TF propios de la cámara."""

# MONTAJE de rx200/ee_gripper_link a gripper_camera_link. x: adelante positivo; y: izquierda
# positiva; z: arriba positivo, en metros. pitch positivo = mira hacia abajo (radianes).
# Calibrado el 2026-12-05 con `./robot.sh calibrar redbull_can,drink --auto` (13 vistas; la lata
# quieta queda ubicada con 0.4 cm de dispersión media). Antes, medido con regla:
# x=-0.065, y=0.035, z=0.045, ángulos 0.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    argumentos = [
        DeclareLaunchArgument('x', default_value='-0.0608'),
        DeclareLaunchArgument('y', default_value='0.0243'),
        DeclareLaunchArgument('z', default_value='0.0410'),
        DeclareLaunchArgument('roll', default_value='0.0002'),
        DeclareLaunchArgument('pitch', default_value='0.1549'),
        DeclareLaunchArgument('yaw', default_value='-0.0474'),
        # Número de serie de la RealSense de la pinza: hace falta cuando hay dos cámaras
        # conectadas (la de la cabeza es de Visión). Vacío = la primera que encuentre.
        DeclareLaunchArgument('serie', default_value=''),
    ]
    transformacion = []
    for eje in ('x', 'y', 'z', 'roll', 'pitch', 'yaw'):
        transformacion.extend(['--' + eje, LaunchConfiguration(eje)])
    return LaunchDescription(argumentos + [
        Node(
            package='realsense2_camera', executable='realsense2_camera_node',
            name='realsense_garra', namespace='', output='screen',
            parameters=[{
                'camera_name': 'gripper_camera', 'align_depth.enable': True,
                'rgb_camera.color_profile': '640,480,15',
                'depth_module.depth_profile': '640,480,15',
                'enable_gyro': False, 'enable_accel': False, 'publish_tf': True,
                'serial_no': ParameterValue(LaunchConfiguration('serie'), value_type=str),
            }],
        ),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            arguments=transformacion + [
                '--frame-id', 'rx200/ee_gripper_link', '--child-frame-id', 'gripper_camera_link',
            ],
            output='screen',
        ),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            arguments=['--frame-id', 'gripper_camera_color_optical_frame',
                       '--child-frame-id', 'gripper_camera_optical_frame'],
        ),
        Node(package='andesrobot_arm', executable='camera_driver_node', output='screen'),
    ])
