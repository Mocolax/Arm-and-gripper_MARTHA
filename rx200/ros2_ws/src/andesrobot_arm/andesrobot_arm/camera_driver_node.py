"""Adapta los nombres de Visión sin cambiar píxeles ni horas de captura.

RealSense no permite elegir el frame_id óptico exacto del contrato. El alias TF identidad
del launch hace válido este cambio de cabecera sin transformar los datos.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


class CameraDriver(Node):
    def __init__(self):
        super().__init__('camera_driver_node')
        # RealSense 4.59.2 usa tópicos privados (~): dependen del nombre del nodo,
        # no de camera_name, que se usa para sus frames.
        for tipo, origen, destino in (
            (Image, 'color/image_raw', 'color'),
            (Image, 'aligned_depth_to_color/image_raw', 'depth'),
            # Propuesta fuera del contrato, siguiendo /base/camera/camera_info.
            (CameraInfo, 'color/camera_info', 'camera_info'),
        ):
            publicador = self.create_publisher(
                tipo, '/vision/gripper_camera/' + destino, qos_profile_sensor_data,
            )
            self.create_subscription(
                tipo, '/realsense_garra/' + origen,
                lambda msg, pub=publicador: self.reenviar(msg, pub), qos_profile_sensor_data,
            )

    def reenviar(self, msg, publicador):
        # Conservamos también la hora de profundidad: el driver la alinea con el color.
        msg.header.frame_id = 'gripper_camera_optical_frame'
        publicador.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    nodo = CameraDriver()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
