"""Conecta la RealSense al brazo sin duplicar los TF propios de la cámara."""

# MONTAJE: medir con el brazo en home desde la punta de la pinza hasta el centro
# del vidrio de la cámara. dx: adelante positivo; dy: izquierda positiva;
# dz: arriba positivo, en metros. pitch: inclinación hacia abajo, en radianes
# (positivo = mira hacia abajo). roll = pi si la cámara está de cabeza.
# Medido a mano el 2026-12-04: 6.5 cm atrás, 3.5 cm a la izquierda, 4.5 cm arriba, al derecho,
# gira con la muñeca, paralela a los dedos (pitch 0). Afinar con un objeto de
# posición conocida (README).

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    argumentos = [
        DeclareLaunchArgument('x', default_value='-0.065'),
        DeclareLaunchArgument('y', default_value='0.035'),
        DeclareLaunchArgument('z', default_value='0.045'),
        DeclareLaunchArgument('roll', default_value='0.0'),
        DeclareLaunchArgument('pitch', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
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
