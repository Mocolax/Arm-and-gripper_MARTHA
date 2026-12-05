#!/bin/bash
# Herramientas del brazo en Docker. Por defecto muestra el modelo, no mueve hardware.
set -eo pipefail
cd "$(dirname "$0")"
DC=(docker compose -f docker/compose.yaml)

help_text() {
    cat <<'EOF'
Uso: ./sim.sh [modelo|preparar|build|pruebas|shell|stop|help]
  modelo     RX200 en RViz con sliders (por defecto). Sin motores ni colisiones.
  preparar   Construir la imagen y compilar el paquete ROS 2.
  build      Recompilar el workspace dentro de Docker.
  pruebas    Ejecutar pytest sin abrir ventanas ni conectar el brazo.
  shell      Abrir una terminal con ROS 2 y las dependencias cargadas.
  stop       Apagar solo el contenedor del brazo.
EOF
}

# exec por sí solo no carga ROS: todos los comandos pasan por nuestro entrypoint.
run_ros() {
    "${DC[@]}" exec -T -e DISPLAY="${DISPLAY:-}" ros /rx200_entrypoint.sh "$@"
}

case "${1:-modelo}" in
    help|-h|--help) help_text; exit 0 ;;
    stop) "${DC[@]}" down; exit 0 ;;
    modelo|preparar|build|pruebas|shell) ;;
    *) help_text >&2; exit 1 ;;
esac

if [ "${1:-modelo}" = modelo ]; then
    if [ -z "${DISPLAY:-}" ]; then
        echo 'No hay DISPLAY. Usa una sesión gráfica, o ./sim.sh pruebas sin ventanas.' >&2
        exit 1
    fi
    # Acceso X11 solo al usuario del contenedor; nunca usar xhost +.
    xhost +si:localuser:"$(id -un)" >/dev/null
fi

# Solo preparar reconstruye la imagen; los demás comandos usan la existente.
if [ "${1:-modelo}" = preparar ]; then
    "${DC[@]}" build
fi
# flock: si se abren varias terminales a la vez, solo una crea/recrea el contenedor y las
# demás esperan. Sin esto Docker se cruza y deja un contenedor con nombre <id>_andesrobot_arm.
flock "${XDG_RUNTIME_DIR:-/tmp}/andesrobot_arm.lock" "${DC[@]}" up -d
run_ros bash -c 'cd /ros2_ws && colcon build --symlink-install'
case "${1:-modelo}" in
    preparar|build) echo 'Workspace del RX200 compilado.' ;;
    pruebas)
        run_ros bash -c \
            'cd /ros2_ws/src/andesrobot_arm && python3 -m pytest -q test'
        ;;
    shell) "${DC[@]}" exec -e DISPLAY="${DISPLAY:-}" ros /rx200_entrypoint.sh bash ;;
    modelo) run_ros ros2 launch andesrobot_arm display.launch.py ;;
esac
