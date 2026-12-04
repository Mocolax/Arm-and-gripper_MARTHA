#!/bin/bash
# Se ejecuta como root SOLO al construir la imagen. No arranca motores.
set -eo pipefail
source /opt/ros/humble/setup.bash
cd /opt/rx200_dependencies
mkdir -p src
vcs import src < rx200.repos

# El fabricante desactiva X-Series por defecto con COLCON_IGNORE. Habilitar
# únicamente esa familia, como hace su instalador oficial; Slate queda ignorada.
rm -- src/interbotix_ros_core/interbotix_ros_xseries/COLCON_IGNORE

# El core fija los SHA de estos submódulos. No necesitamos las bases móviles Slate.
git -C src/interbotix_ros_core submodule update --init --recursive -- \
    interbotix_ros_xseries/dynamixel_workbench_toolbox \
    interbotix_ros_xseries/interbotix_xs_driver

# Resolver solo el control del brazo (driver xs_sdk + descripción) y sus dependencias, no los
# ejemplos, percepción, LoCoBot, Gazebo o MoveIt que también existen en los repos oficiales.
paths="$(colcon list --packages-up-to interbotix_xsarm_control --paths-only)"
test -n "$paths"
mapfile -t package_paths <<< "$paths"
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    rosdep init
fi
rosdep update --rosdistro humble
# La capa anterior limpia los índices para reducir su tamaño; rosdep instala con apt
# y necesita recuperarlos antes de resolver las dependencias que faltan.
apt-get update
# Interbotix pide transforms3d vía pip; usamos el paquete equivalente de Ubuntu,
# instalado en el Dockerfile, para evitar modificar Python con pip como root.
rosdep install --from-paths "${package_paths[@]}" --ignore-src --rosdistro humble \
    -t build -t buildtool -t build_export -t buildtool_export -t exec \
    --skip-keys python-transforms3d-pip -y
colcon build --packages-up-to interbotix_xsarm_control \
    --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
