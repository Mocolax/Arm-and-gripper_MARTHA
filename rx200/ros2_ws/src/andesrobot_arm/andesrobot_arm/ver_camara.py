"""Ventana con la imagen anotada del detector (cajas, etiquetas y punto de agarre).

La abre ./robot.sh todo cuando hay pantalla. Es más simple que rqt_image_view, que con el tópico
comprimido como argumento se suscribe como imagen sin comprimir y no muestra nada.
"""

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage

TOPICO = '/vision/gripper_objects/image/compressed'


def main():
    rclpy.init()
    nodo = Node('ver_camara')
    ultima = {}
    nodo.create_subscription(
        CompressedImage, TOPICO, lambda m: ultima.update(img=m), 1,
    )
    try:
        while rclpy.ok():
            rclpy.spin_once(nodo, timeout_sec=0.05)
            if 'img' in ultima:
                datos = np.frombuffer(bytes(ultima.pop('img').data), np.uint8)
                imagen = cv2.imdecode(datos, cv2.IMREAD_COLOR)
                if imagen is not None:
                    cv2.imshow('Camara de la pinza', imagen)
            # waitKey refresca la ventana; cerrar con la X la deja de mostrar hasta otra imagen.
            cv2.waitKey(1)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
