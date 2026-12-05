"""Publica objetos en el frame óptico; confirmar y transformar es tarea del consumidor."""

import cv2
from message_filters import ApproximateTimeSynchronizer, Subscriber
import numpy as np
import rclpy
from andesrobot_interfaces.msg import Object, ObjectArray
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from tf2_ros import Buffer, TransformException, TransformListener

# Objetos que se agarran por su punto MÁS ALTO y no por el centro de la caja de YOLO. En una
# bolsa de pie el centro cae en la boca abierta (la profundidad mide el fondo); lo más alto es el
# borde o las manijas, que es lo que la pinza puede tomar bajando en vertical. En la lata, con la
# cámara inclinada el centro de la caja cae en el costado; lo más alto es la tapa (y su centro
# es un punto claro para calibrar). El modelo de Visión suele llamar a la lata 'drink' (2026-12-05,
# confianza ~0.9), así que van las dos etiquetas: ./robot.sh calibrar drink
PUNTO_MAS_ALTO = {'bag', 'redbull_can', 'drink'}
FRAME_BASE = 'rx200/base_link'  # "Arriba" se mide en la base del brazo, no en la cámara.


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


def punto_mas_alto(profundidad_m, caja, intrinsecos, fila_z, z_base, margen=0.015):
    """Centroide (frame óptico) y píxel de la parte más alta del objeto dentro de su caja.

    profundidad_m: imagen de profundidad en metros. caja: (x1, y1, x2, y2) en píxeles.
    intrinsecos: (fx, fy, cx, cy). fila_z y z_base: tercera fila de la rotación y tercera
    componente de la traslación cámara -> base, para calcular la altura de cada píxel.
    Toma los puntos a menos de `margen` metros de la altura máxima (percentil 98, para ignorar
    píxeles sueltos con ruido). Devuelve None si hay muy pocos puntos válidos.
    """
    fx, fy, cx, cy = intrinsecos
    alto, ancho = profundidad_m.shape[:2]
    x1, y1, x2, y2 = [int(round(c)) for c in caja]
    x1, y1, x2, y2 = max(0, x1), max(0, y1), min(ancho, x2), min(alto, y2)
    # Cada 2 píxeles basta y es 4 veces más rápido.
    v, u = np.mgrid[y1:y2:2, x1:x2:2]
    z = profundidad_m[y1:y2:2, x1:x2:2]
    validos = np.isfinite(z) & (z >= 0.15) & (z <= 1.5)
    if validos.sum() < 20:
        return None
    u, v, z = u[validos], v[validos], z[validos]
    puntos = np.column_stack(((u - cx) * z / fx, (v - cy) * z / fy, z))
    altura = puntos @ np.asarray(fila_z) + z_base
    arriba = altura >= np.percentile(altura, 98) - margen
    return tuple(puntos[arriba].mean(axis=0)), (int(u[arriba].mean()), int(v[arriba].mean()))


def fila_z_de_cuaternion(q):
    """Tercera fila de la matriz de rotación del cuaternión (x, y, z, w)."""
    x, y, z, w = q
    return (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y))


class ObjectDetector(Node):
    def __init__(self):
        super().__init__('object_detector_node')
        # Probar la proyección no debe cargar PyTorch ni abrir el modelo.
        from ultralytics import YOLO

        # 'modelo' permite cargar otro .pt sin tocar el código (por ejemplo el de Visión).
        self.modelo = YOLO(
            self.declare_parameter('modelo', '/autopick/modelo_robocup/best.pt').value)
        self.declare_parameter('extra_profundidad', 0.02)
        # Solo para PUNTO_MAS_ALTO: saber qué es "arriba" con la cámara inclinada.
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.bridge = CvBridge()
        self.color = self.depth = self.info = None
        self.ultimo_stamp = None
        # Aunque lleguen en callbacks distintos, no mezclar profundidad de otra captura:
        # la cámara viaja con la pinza y un desfase cambia el punto calculado.
        self.entradas = [Subscriber(
            self, Image, '/vision/gripper_camera/' + tema, qos_profile=qos_profile_sensor_data,
        ) for tema in ('color', 'depth')]
        # Aproximado (50 ms) y no exacto: con la cámara en USB 2 se pierden imágenes y casi
        # nunca llegaban color y profundidad con la misma hora exacta, así que no detectaba.
        self.sincronizador = ApproximateTimeSynchronizer(self.entradas, 10, 0.05)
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
        profundidad_m = (profundidad / 1000.0 if profundidad.dtype == np.uint16
                         else profundidad.astype(float))
        if resultado.boxes is not None and fx > 0 and fy > 0:
            for caja in resultado.boxes:
                nombre = resultado.names[int(caja.cls[0].item())]
                x1, y1, x2, y2 = caja.xyxy[0].cpu().tolist()
                alto, ancho = imagen.shape[:2]
                u = int(np.clip(round((x1 + x2) / 2), 0, ancho - 1))
                v = int(np.clip(round((y1 + y2) / 2), 0, alto - 1))
                alto_punto = None
                if nombre in PUNTO_MAS_ALTO:
                    alto_punto = self.parte_alta(
                        profundidad_m, (x1, y1, x2, y2), (fx, fy, cx, cy), color.header,
                    )
                if alto_punto is not None:
                    # Punto de la superficie (borde o manijas): sin extra_profundidad.
                    punto, (u, v) = alto_punto
                else:
                    z = profundidad_en_metros(profundidad, u, v)
                    if z is None or not 0.15 <= z <= 1.5:
                        continue
                    # Pasar de la superficie visible al centro aproximado antes de proyectar.
                    z += self.get_parameter('extra_profundidad').value
                    punto = pixel_a_punto(u, v, z, fx, fy, cx, cy)
                objeto = Object(label=nombre, confidence=float(caja.conf[0].item()))
                p = objeto.pose.position
                p.x, p.y, p.z = punto
                objeto.pose.orientation.w = 1.0
                objetos.objects.append(objeto)
                cv2.circle(anotada, (u, v), 5, (0, 255, 0), -1)
                texto = (f'{nombre} optico: X={p.x * 100:.1f} Y={p.y * 100:.1f} '
                         f'Z={p.z * 100:.1f} cm')
                cv2.putText(anotada, texto, (u, max(20, v - 10)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        # Vacío también informa: no dejar al consumidor con objetos que ya desaparecieron.
        self.pub_objetos.publish(objetos)
        # En la terminal (sirve por SSH): qué ve, máximo una vez por segundo.
        vistos = ', '.join(f'{o.label} {o.confidence:.2f}' for o in objetos.objects)
        self.get_logger().info(f'Detecto: {vistos or "nada"}', throttle_duration_sec=1.0)
        correcto, jpeg = cv2.imencode('.jpg', anotada, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if correcto:
            self.pub_imagen.publish(CompressedImage(
                # Formato estándar de image_transport: con solo 'jpeg' rqt_image_view recibe la
                # imagen pero no sabe que es bgr8 y no la dibuja.
                header=color.header, format='bgr8; jpeg compressed bgr8', data=jpeg.tobytes(),
            ))

    def parte_alta(self, profundidad_m, caja, intrinsecos, header):
        try:
            try:
                tf = self.buffer.lookup_transform(
                    FRAME_BASE, header.frame_id, Time.from_msg(header.stamp),
                )
            except TransformException:
                tf = self.buffer.lookup_transform(FRAME_BASE, header.frame_id, Time())
        except TransformException as exc:
            self.get_logger().warning(
                f'Sin TF a {FRAME_BASE}; se usa el centro de la caja: {exc}',
                throttle_duration_sec=2.0,
            )
            return None
        r, t = tf.transform.rotation, tf.transform.translation
        return punto_mas_alto(
            profundidad_m, caja, intrinsecos, fila_z_de_cuaternion((r.x, r.y, r.z, r.w)), t.z,
        )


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
