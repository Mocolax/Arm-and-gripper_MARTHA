"""Publica objetos en el frame óptico; confirmar y transformar es tarea del consumidor."""

import cv2
from message_filters import Subscriber, TimeSynchronizer
import numpy as np
import rclpy
from andesrobot_interfaces.msg import Object, ObjectArray
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image


def pixel_a_punto(u, v, z, fx, fy, cx, cy):
    """Proyecta en metros: el frame óptico tiene x derecha, y abajo y z al frente."""
    return (u - cx) * z / fx, (v - cy) * z / fy, z


def profundidad_en_metros(imagen, u, v):
    """La mediana 11x11 reduce ruido y descarta huecos de la RealSense."""
    alto, ancho = imagen.shape[:2]
    if not (0 <= u < ancho and 0 <= v < alto):
        return None
    parche = imagen[max(0, v - 5):v + 6, max(0, u - 5):u + 6]
    validos = parche[np.isfinite(parche) & (parche > 0)]
    if not validos.size:
        return None
    z = float(np.median(validos))
    # 16UC1 está en mm; 32FC1 ya está en metros.
    return z / 1000.0 if imagen.dtype == np.uint16 else z


class ObjectDetector(Node):
    def __init__(self):
        super().__init__('object_detector_node')
        # Probar la proyección no debe cargar PyTorch ni abrir el modelo.
        from ultralytics import YOLO

        self.modelo = YOLO('/autopick/modelo_robocup/best.pt')
        self.declare_parameter('extra_profundidad', 0.02)
        self.bridge = CvBridge()
        self.color = self.depth = self.info = None
        self.ultimo_stamp = None
        # Aunque lleguen en callbacks distintos, no mezclar profundidad de otra captura:
        # la cámara viaja con la pinza y un desfase cambia el punto calculado.
        self.entradas = [Subscriber(
            self, Image, '/vision/gripper_camera/' + tema, qos_profile=qos_profile_sensor_data,
        ) for tema in ('color', 'depth')]
        self.sincronizador = TimeSynchronizer(self.entradas, 10)
        self.sincronizador.registerCallback(self.recibir_imagenes)
        self.create_subscription(
            CameraInfo, '/vision/gripper_camera/camera_info',
            lambda msg: setattr(self, 'info', msg), qos_profile_sensor_data,
        )
        self.pub_objetos = self.create_publisher(ObjectArray, '/vision/gripper_objects', 1)
        # Imagen interna de diagnóstico, no es una interfaz del contrato.
        self.pub_imagen = self.create_publisher(
            CompressedImage, '/vision/gripper_objects/image/compressed', 1,
        )
        self.create_timer(0.2, self.detectar)

    def recibir_imagenes(self, color, depth):
        self.color, self.depth = color, depth

    def detectar(self):
        if self.color is None or self.depth is None or self.info is None:
            return
        color, depth, info = self.color, self.depth, self.info
        stamp = (color.header.stamp.sec, color.header.stamp.nanosec)
        # No repetir una imagen congelada: el consumidor confirma imágenes independientes.
        if stamp == self.ultimo_stamp:
            return
        self.ultimo_stamp = stamp
        objetos = ObjectArray(header=color.header)
        try:
            imagen = self.bridge.imgmsg_to_cv2(color, desired_encoding='bgr8')
            profundidad = self.bridge.imgmsg_to_cv2(depth, desired_encoding='passthrough')
        except CvBridgeError as exc:
            self.get_logger().warning(f'No se pudo leer la imagen: {exc}')
            self.pub_objetos.publish(objetos)
            return
        resultado = self.modelo.predict(
            imagen, device='cpu', conf=0.6, imgsz=640, verbose=False,
        )[0]
        anotada = resultado.plot()
        fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        if resultado.boxes is not None and fx > 0 and fy > 0:
            for caja in resultado.boxes:
                nombre = resultado.names[int(caja.cls[0].item())]
                x1, y1, x2, y2 = caja.xyxy[0].cpu().tolist()
                alto, ancho = imagen.shape[:2]
                u = int(np.clip(round((x1 + x2) / 2), 0, ancho - 1))
                v = int(np.clip(round((y1 + y2) / 2), 0, alto - 1))
                z = profundidad_en_metros(profundidad, u, v)
                if z is None or not 0.15 <= z <= 1.5:
                    continue
                # Pasar de la superficie visible al centro aproximado antes de proyectar.
                z += self.get_parameter('extra_profundidad').value
                objeto = Object(label=nombre, confidence=float(caja.conf[0].item()))
                p = objeto.pose.position
                p.x, p.y, p.z = pixel_a_punto(u, v, z, fx, fy, cx, cy)
                objeto.pose.orientation.w = 1.0
                objetos.objects.append(objeto)
                cv2.circle(anotada, (u, v), 5, (0, 255, 0), -1)
                texto = (f'{nombre} optico: X={p.x * 100:.1f} Y={p.y * 100:.1f} '
                         f'Z={p.z * 100:.1f} cm')
                cv2.putText(anotada, texto, (u, max(20, v - 10)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        # Vacío también informa: no dejar al consumidor con objetos que ya desaparecieron.
        self.pub_objetos.publish(objetos)
        correcto, jpeg = cv2.imencode('.jpg', anotada, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if correcto:
            self.pub_imagen.publish(CompressedImage(
                header=color.header, format='jpeg', data=jpeg.tobytes(),
            ))


def main(args=None):
    rclpy.init(args=args)
    nodo = None
    try:
        nodo = ObjectDetector()
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        if nodo is not None:
            nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
