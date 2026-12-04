"""Prueba de la API de Interbotix: el RX200 va a puntos (x, y, z) sin enseñarle rutas.

La API calcula sola los ángulos de las 5 articulaciones (cinemática inversa) para que la pinza
llegue a un punto medido desde la base del brazo, en metros: x hacia el frente, y hacia la
izquierda, z hacia arriba. NO evita choques: área despejada y mano en la parada física.

Necesita el driver abierto en otra terminal (./robot.sh brazo). Cierra AutoPick antes.
Cada paso espera ENTER; Ctrl+C lo detiene.
"""

from interbotix_common_modules.common_robot.robot import robot_shutdown, robot_startup

from andesrobot_arm import crear_bot


def main():
    # Se conecta al driver que ya está corriendo (topics y servicios /rx200/...).
    # La variable de entorno LENTO multiplica cuánto tarda cada movimiento.
    bot = crear_bot()
    robot_startup()
    arm, gripper = bot.arm, bot.gripper

    # (descripción, acción). set_ee_pose_components devuelve (ángulos, éxito).
    # pitch = inclinación de la pinza en radianes (0 = horizontal, 1.57 = mirando abajo).
    pasos = [
        ('Ir a la pose de inicio (home)', arm.go_to_home_pose),
        ('Abrir la pinza', gripper.release),
        ('Pinza al frente: x=0.25 m, z=0.15 m',
         lambda: arm.set_ee_pose_components(x=0.25, z=0.15)),
        ('Pinza a la izquierda: x=0.20 m, y=0.10 m, z=0.15 m',
         lambda: arm.set_ee_pose_components(x=0.20, y=0.10, z=0.15)),
        ('Mirar hacia abajo sobre la mesa: x=0.25 m, z=0.10 m, pitch=1.2 rad',
         lambda: arm.set_ee_pose_components(x=0.25, z=0.10, pitch=1.2)),
        # No se usa set_ee_cartesian_trajectory: el driver tiene un bug de tiempos que deja el
        # brazo trabado (ver arm_controller_node.py). Un movimiento normal corto sale casi recto.
        ('Bajar 5 cm', lambda: arm.set_ee_pose_components(x=0.25, z=0.05, pitch=1.2)),
        ('Cerrar la pinza', gripper.grasp),
        ('Volver a home', arm.go_to_home_pose),
        ('Ir a la pose de reposo (sleep)', arm.go_to_sleep_pose),
    ]
    try:
        for i, (texto, accion) in enumerate(pasos, 1):
            input(f'\n[{i}/{len(pasos)}] {texto}. ENTER para ejecutar (Ctrl+C sale): ')
            resultado = accion()
            # Si la cinemática inversa no encuentra solución, el brazo no se mueve.
            if isinstance(resultado, tuple) and not resultado[1]:
                print('  Punto fuera del alcance del RX200: no se movió.')
            elif resultado is False:
                print('  La API no pudo completar el movimiento.')
        print('\nPrueba terminada.')
    except KeyboardInterrupt:
        print('\nDetenido. El brazo se queda donde está (con torque).')
    finally:
        robot_shutdown()


if __name__ == '__main__':
    main()
