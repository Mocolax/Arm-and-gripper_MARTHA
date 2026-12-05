"""Calibrar el montaje de la cámara en la pinza usando el propio brazo como regla.

./robot.sh calibrar [label]   (con ./robot.sh todo abierto; label por defecto: card)

Por cada punto:
1) El brazo quieto (observación) mira una tarjeta plana sobre la mesa (o una lata de pie:
   ./robot.sh calibrar drink, y se toca el centro de la tapa). ENTER: se guarda dónde la
   ve la cámara (mediana de 3 detecciones) y la pose del brazo en ese momento.
2) Se quita el torque al brazo (SUJÉTALO). Llevas la pinza vertical, con los dedos cerrados
   tocando el centro de la tarjeta. ENTER: se guarda dónde está la punta de la pinza
   (rx200/ee_gripper_link, por los encoders) y el brazo vuelve a observación.
Con 4 o más puntos repartidos (izquierda, derecha, cerca, lejos), 'c' calcula por mínimos
cuadrados los 6 valores del montaje (x, y, z, roll, pitch, yaw de rx200/ee_gripper_link ->
gripper_camera_link) que mejor hacen coincidir lo que ve la cámara con lo que tocó la pinza, y
los puede escribir en launch/camara.launch.py.
"""

from datetime import datetime
import json
from pathlib import Path
import re
import signal
import sys
import threading
import time

import numpy as np
import rclpy
from andesrobot_interfaces.msg import ObjectArray
from interbotix_xs_msgs.msg import JointGroupCommand
from interbotix_xs_msgs.srv import RegisterValues, TorqueEnable
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener

from andesrobot_arm.arm_controller_node import OBSERVACION
from andesrobot_arm.mover_a_mano import angulos_del_brazo
from andesrobot_arm.object_detector_node import PUNTO_MAS_ALTO

BASE, PINZA = 'rx200/base_link', 'rx200/ee_gripper_link'
CAMARA, OPTICO = 'gripper_camera_link', 'gripper_camera_optical_frame'
# El detector suma esto a la profundidad (centro de un objeto con volumen); la tarjeta es plana:
# se quita para comparar con la superficie que toca la pinza. Igual que en object_detector_node.
EXTRA_PROFUNDIDAD = 0.02
LAUNCH = Path('/ros2_ws/src/andesrobot_arm/launch/camara.launch.py')
# Las muestras se guardan aquí (rx200/ros2_ws/calibracion/ en el host, fuera de git) para poder
# recalcular sin repetir todo: ./robot.sh calibrar <label> /ros2_ws/calibracion/<archivo>.json
CARPETA_MUESTRAS = Path('/ros2_ws/calibracion')
EJES = ('x', 'y', 'z', 'roll', 'pitch', 'yaw')
# Cuánto se cree en lo medido con regla: el ajuste puede alejarse de ahí solo si los datos lo
# justifican. Sin esto, con ruido y una sola pose, inventaba montajes absurdos (cámara al otro
# lado de la pinza). RUIDO = error típico de una muestra (tocar a mano, detección).
DUDA_POSICION = 0.015   # m
DUDA_ANGULO = np.radians(5.0)
RUIDO = 0.01            # m
# Poses para tomar puntos desde varios puntos de vista ('g' cambia): desde una sola pose, mover
# la cámara un poco se ve casi igual que girarla, y el ajuste no puede separar las dos cosas.
POSES = [
    ('observación', OBSERVACION),
    ('observación girada a la izquierda', [OBSERVACION[0] + 0.3] + OBSERVACION[1:]),
    ('observación girada a la derecha', [OBSERVACION[0] - 0.3] + OBSERVACION[1:]),
    ('observación mirando más lejos', OBSERVACION[:3] + [OBSERVACION[3] - 0.2, 0.0]),
]


def matriz(xyz, rpy):
    """Transformación 4x4 con la convención de static_transform_publisher (R = Rz·Ry·Rx)."""
    t = np.eye(4)
    t[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
    t[:3, 3] = xyz
    return t


def matriz_de_tf(tf):
    r, p = tf.transform.rotation, tf.transform.translation
    t = np.eye(4)
    t[:3, :3] = Rotation.from_quat([r.x, r.y, r.z, r.w]).as_matrix()
    t[:3, 3] = [p.x, p.y, p.z]
    return t


def predecir(montaje, base_pinza, camara_optico, punto_optico):
    """Punto visto por la cámara, llevado a la base con un montaje (6 valores) dado."""
    cadena = base_pinza @ matriz(montaje[:3], montaje[3:]) @ camara_optico
    return (cadena @ np.append(punto_optico, 1.0))[:3]


def calibrar(muestras, inicial, previo=True):
    """Montaje que mejor explica las muestras. Devuelve (montaje, errores por punto).

    previo=True: además pide no alejarse de `inicial` (lo medido) más de lo que justifiquen los
    datos (DUDA_*), y usa una pérdida robusta para que un punto malo no arrastre todo.
    """
    escala = np.array([RUIDO / DUDA_POSICION] * 3 + [RUIDO / DUDA_ANGULO] * 3)

    def residuos(m):
        datos = [predecir(m, bp, co, po) - real for bp, co, po, real in muestras]
        if previo:
            datos.append((m - inicial) * escala)
        return np.concatenate(datos)

    solucion = least_squares(
        residuos, inicial, loss='soft_l1' if previo else 'linear', f_scale=RUIDO,
    )
    return solucion.x, errores(muestras, solucion.x)


def dispersion(vistas, montaje):
    """Distancia [m] de cada vista al punto promedio: 0 si todas ubican el objeto igual."""
    puntos = np.array([predecir(montaje, bp, co, po) for bp, co, po in vistas])
    return np.linalg.norm(puntos - puntos.mean(axis=0), axis=1)


def autocalibrar(vistas, inicial, previo=True):
    """Montaje con el que todas las vistas de un MISMO objeto quieto lo ubican en el mismo sitio.

    vistas: [(base_pinza, camara_optico, punto_optico)] tomadas desde poses distintas.
    Incógnitas: el montaje (6) y dónde está el objeto (3). No hace falta tocar nada: la
    variedad de giros (cintura, muñeca, giro de muñeca) es lo que deja despejar el montaje.
    Devuelve (montaje, posición del objeto en la base).
    """
    escala = np.array([RUIDO / DUDA_POSICION] * 3 + [RUIDO / DUDA_ANGULO] * 3)
    objeto0 = np.mean([predecir(inicial, bp, co, po) for bp, co, po in vistas], axis=0)

    def residuos(v):
        datos = [predecir(v[:6], bp, co, po) - v[6:] for bp, co, po in vistas]
        if previo:
            datos.append((v[:6] - inicial) * escala)
        return np.concatenate(datos)

    solucion = least_squares(
        residuos, np.concatenate((inicial, objeto0)),
        loss='soft_l1' if previo else 'linear', f_scale=RUIDO / 2,
    )
    return solucion.x[:6], solucion.x[6:]


def centrar(q, punto_optico):
    """Corrige cintura y muñeca para que el objeto quede cerca del centro de la imagen.

    En el frame óptico x va a la derecha, y hacia abajo y z al frente. Objeto a la derecha ->
    girar la cintura a la derecha (negativo); objeto arriba en la imagen -> levantar la muñeca
    (negativo). Aproximado (la cámara no está en el eje de la cintura), por eso se repite.
    """
    x, y, z = punto_optico
    q = list(q)
    q[0] -= float(np.clip(np.arctan2(x, z), -0.3, 0.3))
    q[3] += float(np.clip(np.arctan2(y, z), -0.3, 0.3))
    return q


def poses_alrededor(q):
    """Poses cercanas a q que siguen mirando al objeto: giran cintura, muñeca y giro de muñeca."""
    # Giros de pinza moderados (±0.4 rad): con más, YOLO deja de reconocer el objeto (no se
    # entrenó con imágenes rotadas). Muñeca más hacia arriba que hacia abajo: al bajarla, el
    # objeto se sale por el borde de la imagen.
    cambios = [
        (0, 0, 0, 0, 0), (0.12, 0, 0, 0, 0), (-0.12, 0, 0, 0, 0), (0.2, 0, 0, 0, 0),
        (-0.2, 0, 0, 0, 0), (0, 0, 0, -0.1, 0), (0, 0, 0, 0.05, 0),
        (0, 0, 0, 0, 0.25), (0, 0, 0, 0, -0.25), (0, 0, 0, 0, 0.4), (0, 0, 0, 0, -0.4),
        (0.12, 0, 0, 0, 0.3), (-0.12, 0, 0, 0, -0.3), (0.12, 0, 0, -0.08, -0.3),
        (-0.12, 0, 0, -0.08, 0.3), (0, 0.05, 0, -0.05, 0), (0, -0.05, 0, 0.05, 0.2),
    ]
    return [[a + b for a, b in zip(q, c)] for c in cambios]


def sin_cada_punto(muestras, inicial):
    """Error de cada punto cuando se calibra SIN él: si es grande, ese punto no cuadra."""
    resultado = []
    for i in range(len(muestras)):
        resto = muestras[:i] + muestras[i + 1:]
        montaje, _ = calibrar(resto, inicial)
        resultado.append(errores([muestras[i]], montaje)[0])
    return resultado


def guardar_muestras(archivo, muestras, inicial, label):
    datos = {'label': label, 'inicial': list(inicial), 'muestras': [
        {'base_pinza': bp.tolist(), 'camara_optico': co.tolist(), 'punto_optico': po.tolist(),
         'tocado': real.tolist()} for bp, co, po, real in muestras]}
    archivo.write_text(json.dumps(datos, indent=1))


def cargar_muestras(archivo):
    datos = json.loads(Path(archivo).read_text())
    muestras = [(np.array(m['base_pinza']), np.array(m['camara_optico']),
                 np.array(m['punto_optico']), np.array(m['tocado'])) for m in datos['muestras']]
    return muestras, np.array(datos['inicial'])


def errores(muestras, montaje):
    return [float(np.linalg.norm(predecir(montaje, bp, co, po) - real))
            for bp, co, po, real in muestras]


def escribir_launch(texto, montaje):
    """Reemplaza los default_value de x..yaw en el texto de camara.launch.py."""
    for eje, valor in zip(EJES, montaje):
        texto, n = re.subn(
            rf"(DeclareLaunchArgument\('{eje}', default_value=')[^']*(')",
            rf'\g<1>{valor:.4f}\g<2>', texto,
        )
        if n != 1:
            raise ValueError(f'No se encontró el argumento {eje} en el launch')
    return texto


class Calibrador(Node):
    def __init__(self, label):
        super().__init__('calibrar_camara')
        self.label = label
        # Varias etiquetas separadas por comas: el modelo llama a la misma lata 'redbull_can' o
        # 'drink' según el ángulo.
        self.etiquetas = set(label.split(','))
        self.detecciones = []
        self.vistos = set()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(ObjectArray, '/vision/gripper_objects', self.recibir, 1)
        self.orden = self.create_publisher(JointGroupCommand, '/rx200/commands/joint_group', 1)
        self.torque = self.create_client(TorqueEnable, '/rx200/torque_enable')
        self.ultimo_js = None

    def recibir(self, msg):
        # Lo que se ve, para decirle al usuario qué etiqueta usar si no encuentra la suya.
        self.vistos = {f'{o.label} ({o.confidence:.2f})' for o in msg.objects}
        objetos = [o for o in msg.objects if o.label in self.etiquetas]
        if objetos:
            p = max(objetos, key=lambda o: o.confidence).pose.position
            self.detecciones.append(np.array([p.x, p.y, p.z]))

    def girar(self, segundos):
        # ROS se atiende en su propio hilo (ver main): aquí solo se espera. Con spin_once a mano
        # en este hilo las detecciones se atendían tarde y cada pose tardaba minutos.
        time.sleep(segundos)

    @staticmethod
    def esperar_futuro(futuro, segundos):
        fin = time.monotonic() + segundos
        while not futuro.done() and time.monotonic() < fin:
            time.sleep(0.02)

    def tf(self, padre, hijo):
        self.girar(0.3)
        return matriz_de_tf(self.buffer.lookup_transform(padre, hijo, Time()))

    def ver_tarjeta(self):
        self.detecciones.clear()
        # 3 detecciones en hasta 10 s: algunos objetos (la tarjeta) parpadean en el detector.
        fin = time.monotonic() + 10.0
        while len(self.detecciones) < 3 and time.monotonic() < fin:
            time.sleep(0.1)
        if len(self.detecciones) < 3:
            vistos = ', '.join(sorted(self.vistos)) or 'nada'
            raise RuntimeError(f'No se ve "{self.label}". El detector ve ahora: {vistos}.')
        puntos = np.array(self.detecciones)
        punto = np.median(puntos, axis=0)
        if np.max(np.linalg.norm(puntos - punto, axis=1)) > 0.01:
            print('  Ojo: las detecciones varían más de 1 cm; la muestra puede ser ruidosa.')
        if self.etiquetas <= PUNTO_MAS_ALTO:
            return punto  # Ya es un punto de la superficie de arriba (la tapa de la lata).
        # Quitar el extra que suma el detector, a lo largo del rayo de la cámara.
        return punto * (punto[2] - EXTRA_PROFUNDIDAD) / punto[2]

    def poner_torque(self, activar):
        futuro = self.torque.call_async(TorqueEnable.Request(
            cmd_type='group', name='arm', enable=activar,
        ))
        self.esperar_futuro(futuro, 3.0)
        if not futuro.done():
            raise RuntimeError('El driver no respondió al cambiar el torque')

    def fijar_donde_esta(self):
        # Objetivo = posición actual ANTES de dar torque, para que no salte (ver mover_a_mano).
        # Se suscribe solo mientras lee: /rx200/joint_states llega a 100 Hz.
        self.ultimo_js = None
        sub = self.create_subscription(
            JointState, '/rx200/joint_states', lambda m: setattr(self, 'ultimo_js', m),
            qos_profile_sensor_data,
        )
        fin = time.monotonic() + 3.0
        while time.monotonic() < fin and (
                self.ultimo_js is None or angulos_del_brazo(self.ultimo_js) is None):
            time.sleep(0.05)
        self.destroy_subscription(sub)
        if self.ultimo_js is None or angulos_del_brazo(self.ultimo_js) is None:
            raise RuntimeError('No llegan /rx200/joint_states')
        angulos = angulos_del_brazo(self.ultimo_js)
        for _ in range(3):
            self.orden.publish(JointGroupCommand(name='arm', cmd=angulos))
            self.girar(0.05)
        self.poner_torque(True)

    def perfil_lento(self, tiempo=3.0, aceleracion=0.6):
        """Cada movimiento dura `tiempo` s, sin importar qué dejó configurado otro programa."""
        cliente = self.create_client(RegisterValues, '/rx200/set_motor_registers')
        if not cliente.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('No está el driver (/rx200/set_motor_registers)')
        for registro, valor in (('Profile_Velocity', tiempo), ('Profile_Acceleration',
                                                               aceleracion)):
            futuro = cliente.call_async(RegisterValues.Request(
                cmd_type='group', name='arm', reg=registro, value=int(valor * 1000)))
            self.esperar_futuro(futuro, 3.0)

    def recorrer(self, poses):
        """Va a cada pose, espera quieto y guarda (base_pinza, camara_optico, punto_optico)."""
        vistas = []
        for i, pose in enumerate(poses, 1):
            self.orden.publish(JointGroupCommand(name='arm', cmd=[float(a) for a in pose]))
            self.girar(4.0)  # 3 s de movimiento + quedarse quieto
            try:
                punto = self.ver_tarjeta()
            except RuntimeError as exc:
                print(f'  Pose {i}/{len(poses)}: se omite ({exc})')
                continue
            vistas.append((self.tf(BASE, PINZA), self.tf(CAMARA, OPTICO), punto))
            print(f'  Pose {i}/{len(poses)}: objeto en {np.round(punto * 100, 1)} cm (óptico)')
        return vistas

    def ir_a_observacion(self, pose=0):
        # Directo al driver (no hace falta el controlador). Va a la velocidad que dejó el
        # controlador (3 s por movimiento); si el brazo está libre, primero se le da torque.
        nombre, angulos = POSES[pose]
        self.fijar_donde_esta()
        self.orden.publish(JointGroupCommand(name='arm', cmd=angulos))
        print(f'  Yendo a {nombre}...')
        self.girar(3.5)


def modo_automatico(nodo, label):
    """./robot.sh calibrar drink --auto: el objeto quieto a la vista, el brazo hace el resto."""
    q0 = None
    try:
        actual = nodo.tf(PINZA, CAMARA)
        inicial = np.concatenate((
            actual[:3, 3], Rotation.from_matrix(actual[:3, :3]).as_euler('xyz')))
        nodo.fijar_donde_esta()
        nodo.perfil_lento()
        # Siempre desde la observación y con el objeto centrado: si queda en un borde, al girar
        # el brazo se sale de la imagen y esa vista se pierde.
        q0 = list(OBSERVACION)
        nodo.orden.publish(JointGroupCommand(name='arm', cmd=q0))
        nodo.girar(4.0)
        for _ in range(2):
            q0 = centrar(q0, nodo.ver_tarjeta())
            nodo.orden.publish(JointGroupCommand(name='arm', cmd=q0))
            nodo.girar(4.0)
        print(f'Autocalibración con "{label}" desde {np.round(q0, 3).tolist()}. '
              'Ctrl+C para detener.')
        vistas = nodo.recorrer(poses_alrededor(q0))
    finally:
        if q0 is not None:  # volver a donde empezó
            nodo.orden.publish(JointGroupCommand(name='arm', cmd=[float(a) for a in q0]))
            nodo.girar(4.0)
    archivo = CARPETA_MUESTRAS / f'auto_{datetime.now():%Y-%m-%d_%H%M}.json'
    archivo.write_text(json.dumps({'label': label, 'inicial': list(inicial), 'vistas': [
        {'base_pinza': bp.tolist(), 'camara_optico': co.tolist(), 'punto_optico': po.tolist()}
        for bp, co, po in vistas]}, indent=1))
    if len(vistas) < 6:
        print(f'Solo {len(vistas)} vistas válidas: hacen falta 6 o más. Guardadas en {archivo}.')
        return
    montaje, objeto = autocalibrar(vistas, inicial)
    antes, despues = dispersion(vistas, inicial), dispersion(vistas, montaje)
    print(f'\n{len(vistas)} vistas. Dispersión del objeto [cm]: promedio '
          f'{antes.mean() * 100:.1f} -> {despues.mean() * 100:.1f}, máxima '
          f'{antes.max() * 100:.1f} -> {despues.max() * 100:.1f}')
    print('Medido :', ', '.join(f'{e}={v:.4f}' for e, v in zip(EJES, inicial)))
    print('Nuevo  :', ', '.join(f'{e}={v:.4f}' for e, v in zip(EJES, montaje)))
    print(f'Objeto en la base: {np.round(objeto * 100, 1)} cm. Vistas en {archivo}.')


def main():
    rclpy.init()
    # Ctrl+C debe interrumpir el programa sin cerrar ROS antes de tiempo: así el finally aún
    # puede devolver el brazo a su pose inicial.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    label = sys.argv[1] if len(sys.argv) > 1 and sys.argv[1] else 'card'
    nodo = Calibrador(label)
    # ROS se atiende en un hilo aparte; el principal solo espera y pide datos al usuario.
    executor = MultiThreadedExecutor()
    executor.add_node(nodo)
    threading.Thread(target=executor.spin, daemon=True).start()
    print(__doc__)
    muestras, inicial, pose = [], None, 0
    if len(sys.argv) > 2 and sys.argv[2].endswith('.json'):
        muestras, inicial = cargar_muestras(sys.argv[2])
        print(f'Cargadas {len(muestras)} muestras de {sys.argv[2]}; se añaden las nuevas.')
    CARPETA_MUESTRAS.mkdir(exist_ok=True)
    archivo = CARPETA_MUESTRAS / f'muestras_{datetime.now():%Y-%m-%d_%H%M}.json'
    try:
        if '--auto' in sys.argv:
            modo_automatico(nodo, label)
            return
        while True:
            orden = input(f'\n[{len(muestras)} puntos, pose: {POSES[pose][0]}] ENTER = nuevo '
                          'punto | o = ir a la pose | g = cambiar de pose | c = calcular | '
                          'q = salir: ').strip().lower()
            if orden == 'q':
                break
            if orden == 'g':
                pose = (pose + 1) % len(POSES)
                nodo.ir_a_observacion(pose)
                continue
            if orden == 'o':
                nodo.ir_a_observacion(pose)
                continue
            if orden == 'c':
                if len(muestras) < 4:
                    print('Hacen falta al menos 4 puntos.')
                    continue
                antes = errores(muestras, inicial)
                montaje, despues = calibrar(muestras, inicial)
                solos = sin_cada_punto(muestras, inicial) if len(muestras) >= 5 else []
                print('\nError por punto [cm]: antes -> después | calibrando sin ese punto')
                umbral = max(0.03, 2.5 * np.median(solos)) if solos else None
                for i, (a, d) in enumerate(zip(antes, despues)):
                    extra = ''
                    if solos:
                        extra = f' | {solos[i] * 100:5.1f}'
                        if solos[i] > umbral:
                            extra += '  <- sospechoso: no cuadra con los demás'
                    print(f'  {i + 1}: {a * 100:5.1f} -> {d * 100:5.1f}{extra}')
                print(f'Promedio: {np.mean(antes) * 100:.1f} -> {np.mean(despues) * 100:.1f} cm')
                print('Medido  :', ', '.join(f'{e}={v:.4f}' for e, v in zip(EJES, inicial)))
                print('Nuevo   :', ', '.join(f'{e}={v:.4f}' for e, v in zip(EJES, montaje)))
                cambio = montaje - inicial
                print(f'Cambio  : posición {np.linalg.norm(cambio[:3]) * 100:.1f} cm, '
                      f'ángulos hasta {np.degrees(np.max(np.abs(cambio[3:]))):.1f}°')
                quitar = input('Número de un punto a descartar (o ENTER para seguir): ').strip()
                if quitar.isdigit() and 1 <= int(quitar) <= len(muestras):
                    muestras.pop(int(quitar) - 1)
                    guardar_muestras(archivo, muestras, inicial, label)
                    print('Descartado. Pulsa c para recalcular.')
                    continue
                if input('¿Guardarlo en camara.launch.py? (s/n): ').strip().lower() == 's':
                    LAUNCH.write_text(escribir_launch(LAUNCH.read_text(), montaje))
                    print(f'Guardado en {LAUNCH}. Reinicia ./robot.sh todo para usarlo.')
                continue
            if orden:
                continue
            base_pinza = nodo.tf(BASE, PINZA)
            camara_optico = nodo.tf(CAMARA, OPTICO)
            if inicial is None:
                actual = nodo.tf(PINZA, CAMARA)
                inicial = np.concatenate((
                    actual[:3, 3], Rotation.from_matrix(actual[:3, :3]).as_euler('xyz')))
            try:
                punto = nodo.ver_tarjeta()
            except RuntimeError as exc:
                # No es grave: avisar y volver al menú sin perder los puntos ya tomados.
                print(f'  {exc} Acomódala (o relanza con otra etiqueta: ./robot.sh calibrar '
                      '<label>) y pulsa ENTER otra vez.')
                continue
            print(f'  Cámara ve el objeto (óptico): {np.round(punto * 100, 1)} cm')
            input('  SUJETA el brazo y pulsa ENTER para quitarle el torque: ')
            nodo.poner_torque(False)
            input('  Pinza vertical, dedos cerrados tocando el CENTRO del objeto. ENTER: ')
            real = nodo.tf(BASE, PINZA)[:3, 3]
            nodo.fijar_donde_esta()
            muestras.append((base_pinza, camara_optico, punto, real))
            guardar_muestras(archivo, muestras, inicial, label)
            prediccion = predecir(inicial, base_pinza, camara_optico, punto)
            print(f'  Tocado en {np.round(real * 100, 1)} cm; la cámara decía '
                  f'{np.round(prediccion * 100, 1)} cm (error '
                  f'{np.linalg.norm(prediccion - real) * 100:.1f} cm). Guardado en {archivo}.')
            input('  ENTER para volver a la pose (aleja la mano): ')
            nodo.ir_a_observacion(pose)
            print('  Mueve el objeto a otro sitio. Cada 2-3 puntos cambia de pose con g.')
    except (KeyboardInterrupt, EOFError, RuntimeError) as exc:
        print(f'\nDetenido: {exc}' if isinstance(exc, RuntimeError) else '\nDetenido.')
        try:
            nodo.fijar_donde_esta()
        except RuntimeError:
            print('No se pudo fijar el brazo: sujétalo.')
    finally:
        executor.shutdown()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
