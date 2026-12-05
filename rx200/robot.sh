#!/bin/bash
# Brazo RX200 real. Cada comando en su propia terminal (o sesión SSH):
#   ./robot.sh todo       brazo + controlador + cámara + detector en UNA terminal
#                         (sin RealSense: ./robot.sh todo camara:=false)
#   ./robot.sh brazo      driver oficial Interbotix: /rx200/joint_states y /rx200/commands/*
#   ./robot.sh controlador acciones /arm/* y estado de pinza (no inicia movimientos)
#   ./robot.sh camara     RealSense D435i alineada y adaptador /vision/gripper_camera/*
#   ./robot.sh autopick   AutoPick de Manuel (teclas en esta terminal)
#   ./robot.sh api        prueba de la API de Interbotix: el brazo va a puntos (x, y, z)
#   ./robot.sh detector   YOLO y ObjectArray en /vision/gripper_objects; no mueve el brazo
#   ./robot.sh agarrar [label] ENTER agarra; s suelta, o observa, h home, d descanso, q sale
#   ./robot.sh descanso   lleva el brazo a home y luego a la pose de descanso (sleep)
#   ./robot.sh a_mano     quita el torque, mueves el brazo con la mano y te da la pose
#   ./robot.sh calibrar [label] [muestras.json] calibra el montaje de la cámara (--auto: sin tocar)
# LENTO=2 ./robot.sh todo (o controlador) tarda el doble (1 = 3 s, rango 0.5 a 5).
# AJUSTE_Z (m, por defecto 0) baja o sube el punto de agarre: AJUSTE_Z=0.01 ./robot.sh todo
# api y autopick NO deben usarse con el controlador abierto: competirían por los motores.
# Montaje de la cámara: launch/camara.launch.py. Nada evita colisiones.
set -eo pipefail
cd "$(dirname "$0")"
DC=(docker compose -f docker/compose.yaml)

case "${1:-}" in
    todo)
        [ -e /dev/ttyDXL ] || { echo 'No existe /dev/ttyDXL: conecta el U2D2 e instala la' \
            'regla udev (README).' >&2; exit 1; }
        # Con pantalla se abre la ventana de la cámara con las detecciones; por SSH no.
        if [ -n "${DISPLAY:-}" ]; then
            xhost +si:localuser:"$(id -un)" >/dev/null; vista=true
        else
            vista=false
        fi
        cmd=(ros2 launch andesrobot_arm robot.launch.py vista:="$vista" "${@:2}") ;;
    brazo)
        [ -e /dev/ttyDXL ] || { echo 'No existe /dev/ttyDXL: conecta el U2D2 e instala la' \
            'regla udev (README).' >&2; exit 1; }
        cmd=(ros2 launch interbotix_xsarm_control xsarm_control.launch.py
             robot_model:=rx200 use_rviz:=false
             mode_configs:=/ros2_ws/install/andesrobot_arm/share/andesrobot_arm/config/modes.yaml
             load_configs:=false) ;;  # sin grabar EEPROM: no quita la fuerza al arrancar
    camara)
        cmd=(ros2 launch andesrobot_arm camara.launch.py) ;;
    controlador)
        cmd=(ros2 run andesrobot_arm arm_controller_node) ;;
    autopick)
        # Con pantalla local se abre también la ventana de OpenCV; por SSH no hace falta.
        [ -n "${DISPLAY:-}" ] && xhost +si:localuser:"$(id -un)" >/dev/null
        cmd=(bash -c 'cd /autopick && python3 auto_pick_rx200_moveit.py') ;;
    api)
        cmd=(ros2 run andesrobot_arm prueba_api) ;;
    detector)
        cmd=(ros2 run andesrobot_arm object_detector_node) ;;
    agarrar)
        cmd=(ros2 run andesrobot_arm prueba_brazo "${2:-}") ;;
    calibrar)
        cmd=(ros2 run andesrobot_arm calibrar_camara "${2:-card}" "${@:3}") ;;
    a_mano)
        cmd=(ros2 run andesrobot_arm mover_a_mano) ;;
    descanso)
        cmd=(ros2 action send_goal /arm/move_to_pose
             andesrobot_interfaces/action/MoveArmToPose "{pose_name: sleep}") ;;
    *)
        sed -n 2,18p "$0" >&2; exit 1 ;;
esac

# flock: si se abren varias terminales a la vez, solo una crea/recrea el contenedor y las
# demás esperan. Sin esto Docker se cruza y deja un contenedor con nombre <id>_andesrobot_arm.
flock "${XDG_RUNTIME_DIR:-/tmp}/andesrobot_arm.lock" "${DC[@]}" up -d
# -it: terminal interactiva, AutoPick lee las teclas de aquí.
exec "${DC[@]}" exec -it -e DISPLAY="${DISPLAY:-}" -e LENTO="${LENTO:-1}" -e AJUSTE_Z="${AJUSTE_Z:-0}" ros /rx200_entrypoint.sh "${cmd[@]}"
