"""Brazo RX200 de AndesRobot."""

import os

# Duración base [s] de cada movimiento de la API. La variable de entorno LENTO la multiplica:
# LENTO=2 tarda el doble (más lento y suave). robot.sh conserva la variable de entorno.
TIEMPO_MOVIMIENTO = 3.0
TIEMPO_ACELERACION = 0.6


def crear_bot():
    """Conecta con el driver ya abierto (./robot.sh brazo) usando el multiplicador LENTO."""
    # Importación local: el detector y los tests no necesitan cargar la API de Interbotix.
    from interbotix_xs_modules.xs_robot.arm import InterbotixManipulatorXS

    lento = float(os.environ.get('LENTO', '1'))
    if not 0.5 <= lento <= 5:
        raise SystemExit('LENTO debe estar entre 0.5 y 5.')
    print(f'Velocidad: cada movimiento tarda {TIEMPO_MOVIMIENTO * lento:.1f} s (LENTO={lento}).')
    tiempo, aceleracion = TIEMPO_MOVIMIENTO * lento, TIEMPO_ACELERACION * lento
    bot = InterbotixManipulatorXS(
        robot_model='rx200', group_name='arm', gripper_name='gripper',
        moving_time=tiempo, accel_time=aceleracion,
    )
    # Bug de la API de Interbotix: al crearse guarda el tiempo ANTES de enviarlo, lo ve "igual" y
    # nunca lo escribe en los motores. El primer movimiento usaba entonces el perfil rápido del
    # driver (0.3 s, config/modes.yaml). Borrar el valor guardado obliga a escribirlo ya.
    bot.arm.moving_time = bot.arm.accel_time = None
    bot.arm.set_trajectory_time(tiempo, aceleracion)
    return bot
