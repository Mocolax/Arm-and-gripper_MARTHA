"""Instalar los launches y la configuración del brazo en el índice de ROS 2."""

from glob import glob

from setuptools import setup


package_name = 'andesrobot_arm'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AndesRobot',
    maintainer_email='nicolas58david@hotmail.com',
    description='Visualización y control del RX200 real con el driver oficial de Interbotix.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'prueba_api = andesrobot_arm.prueba_api:main',
        'camera_driver_node = andesrobot_arm.camera_driver_node:main',
        'object_detector_node = andesrobot_arm.object_detector_node:main',
        'arm_controller_node = andesrobot_arm.arm_controller_node:main',
        'prueba_brazo = andesrobot_arm.prueba_brazo:main',
        'mover_a_mano = andesrobot_arm.mover_a_mano:main',
        'calibrar_camara = andesrobot_arm.calibrar_camara:main',
        'ver_camara = andesrobot_arm.ver_camara:main',
    ]},
)
