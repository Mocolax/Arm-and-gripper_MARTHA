#!/bin/bash
# También lo carga sim.sh en cada docker compose exec (exec no repite el ENTRYPOINT).
set -e
source /opt/ros/humble/setup.bash
source /opt/rx200_dependencies/install/setup.bash
if [ -f /ros2_ws/install/setup.bash ]; then
    source /ros2_ws/install/setup.bash
fi
exec "$@"
