# Reutiliza la imagen de los otros equipos (martha:humble) sin modificarla: YOLO y PyTorch van
# SOLO en esta imagen del brazo. Si martha:humble no existe, constrúyela desde docker/ de
# Navegation (ver README).
FROM martha:humble

USER root
# realsense2_camera = driver ROS 2 de la RealSense D435i (cámara de AutoPick).
RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-rosdep python3-vcstool python3-pytest python3-transforms3d python3-pip \
      ros-humble-realsense2-camera \
    && rm -rf /var/lib/apt/lists/*

# YOLO (ultralytics) con PyTorch para CPU, mucho más liviano que la versión CUDA.
# numpy<2: cv_bridge y los paquetes de ROS Humble están compilados con numpy 1.x.
# Dos capas: si falla YOLO, PyTorch queda en caché. Tiempo de espera largo para WiFi lento.
# ultralytics 8.4.13 = versión con la que se entrenó modelo_robocup/best.pt.
# opencv-python<4.12: las versiones nuevas exigen numpy 2.
RUN pip3 install --no-cache-dir --default-timeout=120 --retries 10 torch torchvision \
      --index-url https://download.pytorch.org/whl/cpu
RUN pip3 install --no-cache-dir --default-timeout=120 --retries 10 \
      "numpy<2" "opencv-python<4.12" ultralytics==8.4.13 \
    && pip3 uninstall -y setuptools
# ^ pip trae un setuptools nuevo que rompe colcon con paquetes Python; se quita y queda el de
#   Ubuntu (python3-setuptools), que es el que espera ROS Humble.

# Las fuentes oficiales de Interbotix y su compilación quedan en la imagen, no en nuestro Git.
COPY rx200.repos install_interbotix.sh /opt/rx200_dependencies/
RUN bash /opt/rx200_dependencies/install_interbotix.sh

# El transforms3d de Ubuntu (0.3) usa np.float y falla con el numpy 1.26 que trae YOLO; la API
# de Interbotix lo necesita. La versión de pip lo corrige (va en /usr/local, tiene prioridad).
# modern_robotics = la cinemática inversa que usa esa API.
RUN pip3 install --no-cache-dir "transforms3d>=0.4.1" modern_robotics

COPY entrypoint.sh /rx200_entrypoint.sh
RUN chmod +x /rx200_entrypoint.sh \
    && echo 'source /opt/rx200_dependencies/install/setup.bash' >> /home/ros/.bashrc
USER ros
WORKDIR /ros2_ws
ENTRYPOINT ["/rx200_entrypoint.sh"]
CMD ["sleep", "infinity"]
