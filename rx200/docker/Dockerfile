# Imagen del brazo RX200, autónoma: no depende de imágenes de otros repos. Todo lo que se instala
# tiene versión fija para que otro PC construya exactamente lo mismo que funcionó en el robot.
FROM osrf/ros:humble-desktop

# UID/GID del usuario del host: así los archivos que crea el contenedor (build/, rutas/) son tuyos.
ARG USERNAME=ros
ARG USER_UID=1000
ARG USER_GID=1000
ENV DEBIAN_FRONTEND=noninteractive

# Herramientas de compilación, visualización y el driver ROS 2 de la RealSense D435i.
RUN apt-get update && apt-get install -y --no-install-recommends \
      git sudo bash-completion nano \
      python3-colcon-common-extensions python3-rosdep python3-vcstool python3-pytest \
      python3-pip python3-transforms3d \
      ros-humble-xacro ros-humble-robot-state-publisher \
      ros-humble-joint-state-publisher ros-humble-joint-state-publisher-gui \
      ros-humble-realsense2-camera \
    && rm -rf /var/lib/apt/lists/*

# YOLO (ultralytics) con PyTorch para CPU, mucho más liviano que la versión CUDA. Dos capas: si
# falla YOLO, PyTorch queda en caché. Tiempo de espera largo para WiFi lento.
# Versiones = las probadas en el robot (2026-12-04); ultralytics 8.4.13 entrenó el modelo.
# numpy<2: cv_bridge y ROS Humble están compilados con numpy 1.x; opencv-python 4.12+ exige 2.x.
RUN pip3 install --no-cache-dir --default-timeout=120 --retries 10 \
      torch==2.14.1 torchvision==0.29.2 --index-url https://download.pytorch.org/whl/cpu
RUN pip3 install --no-cache-dir --default-timeout=120 --retries 10 \
      numpy==1.26.4 opencv-python==4.11.0.86 ultralytics==8.4.13 \
    && pip3 uninstall -y setuptools
# ^ pip trae un setuptools nuevo que rompe colcon con paquetes Python; se quita y queda el de
#   Ubuntu (python3-setuptools), que es el que espera ROS Humble.

# Las fuentes oficiales de Interbotix (versiones fijas en rx200.repos) se compilan en la imagen.
COPY rx200.repos install_interbotix.sh /opt/rx200_dependencies/
RUN bash /opt/rx200_dependencies/install_interbotix.sh

# El transforms3d de Ubuntu (0.3) usa np.float y falla con numpy 1.26; la API de Interbotix lo
# necesita. La versión de pip lo corrige (va en /usr/local, tiene prioridad).
# modern_robotics = la cinemática inversa que usa esa API.
RUN pip3 install --no-cache-dir transforms3d==0.4.2 modern_robotics==1.1.1

# Usuario normal con el UID del host, sudo sin contraseña y acceso a USB (dialout) y video.
RUN if getent group ${USER_GID} >/dev/null; then \
        groupmod -n ${USERNAME} $(getent group ${USER_GID} | cut -d: -f1); \
    else groupadd --gid ${USER_GID} ${USERNAME}; fi \
 && if getent passwd ${USER_UID} >/dev/null; then \
        usermod -l ${USERNAME} -d /home/${USERNAME} -m $(getent passwd ${USER_UID} | cut -d: -f1); \
    else useradd --uid ${USER_UID} --gid ${USER_GID} -m -s /bin/bash ${USERNAME}; fi \
 && usermod -aG video,sudo,dialout ${USERNAME} \
 && echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME}

# Plugin para ver imágenes comprimidas en rqt_image_view (la imagen anotada del detector). Va en
# su propia capa al final para no invalidar la caché de PyTorch e Interbotix.
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-compressed-image-transport \
    && rm -rf /var/lib/apt/lists/*

COPY entrypoint.sh /rx200_entrypoint.sh
RUN chmod +x /rx200_entrypoint.sh \
    && echo 'source /opt/ros/humble/setup.bash' >> /home/${USERNAME}/.bashrc \
    && echo 'source /opt/rx200_dependencies/install/setup.bash' >> /home/${USERNAME}/.bashrc
USER ${USERNAME}
WORKDIR /ros2_ws
ENTRYPOINT ["/rx200_entrypoint.sh"]
CMD ["sleep", "infinity"]
