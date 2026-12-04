"""Visualizar el RX200 oficial sin cargar controladores ni acceder al puerto USB."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    gui = LaunchConfiguration('gui')
    use_rviz = LaunchConfiguration('use_rviz')
    # Usar la descripción oficial, sin controladores ni puertos USB.
    description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('interbotix_xsarm_descriptions'),
            'launch',
            'xsarm_description.launch.py',
        ])),
        launch_arguments={
            'robot_model': 'rx200',
            'robot_name': 'arm',
            'hardware_type': 'fake',
            'use_world_frame': 'false',
            'use_sim_time': 'false',
            'use_joint_pub_gui': gui,
            'use_joint_pub': PythonExpression([
                "'false' if '", gui, "' == 'true' else 'true'",
            ]),
            'use_rviz': use_rviz,
            # Sin el panel de control de hardware de la configuración oficial.
            'rvizconfig': PathJoinSubstitution([
                FindPackageShare('andesrobot_arm'), 'rviz', 'rx200.rviz',
            ]),
        }.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'gui', default_value='true', choices=['true', 'false'],
            description='Mostrar sliders de articulaciones ficticias; no mueven motores.',
        ),
        DeclareLaunchArgument(
            'use_rviz', default_value='true', choices=['true', 'false'],
            description='Abrir RViz. Desactivar junto con gui para pruebas sin pantalla.',
        ),
        description,
    ])
