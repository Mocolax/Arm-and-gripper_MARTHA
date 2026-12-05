# Brazo RX200 · AndesRobot

ROS 2 Humble dentro de Docker, con la misma distribución de carpetas de los otros equipos.
Incluye visualización sin hardware, acciones del contrato y AutoPick (YOLO + RealSense).

> Los sliders solo cambian el modelo visual. `robot.sh brazo` y `robot.sh autopick` SÍ mueven el
> brazo real; `robot.sh api` y `robot.sh agarrar` también. Ninguna opción evita colisiones.

## Estructura

Repositorio = carpeta Git del equipo. Workspace = carpeta que compila ROS 2. Paquete = unidad
de software ROS que va dentro de `src/`. Son tres niveles distintos:

```text
~/AndesRobot/
├── Navegation/                         # Repositorio de Navegación, sin cambios
├── Structure-Embedded-Systems_MATHA/   # Repositorio de Estructura, sin cambios
└── Arm-and-gripper_MARTHA/             # Repositorio de Brazo y Garra (fork)
    └── rx200/                          # Este workspace: RX200 real + cámara de la pinza
        ├── autopick/                     # AutoPick y modelo YOLO de Manuel (ver su README)
        ├── docker/                       # Imagen, contenedor y rx200.repos
        ├── sim.sh                        # Preparar, compilar, ver modelo y probar
        ├── robot.sh                      # Brazo real: driver, cámara y AutoPick
        └── ros2_ws/
            └── src/
                ├── andesrobot_interfaces/ # Mensajes y acciones del contrato
                └── andesrobot_arm/        # Nodos, lanzadores y pruebas del brazo
                    ├── andesrobot_arm/
                    ├── launch/
                    ├── resource/
                    ├── rviz/
                    ├── test/
                    ├── package.xml
                    ├── setup.cfg
                    └── setup.py
```

Vive en `rx200/` del fork de `AndesRobot-Oficial/Arm-and-gripper_MARTHA`, al lado del paquete
`martha_arm` (brazo EB300) del equipo, sin tocarlo.

## Preparar (una vez)

Necesitas Docker Engine, el plugin `docker compose` y permiso para usar Docker sin `sudo`.
Para ventanas, necesitas una sesión gráfica X11/XWayland y `xhost` (`x11-xserver-utils`).

Todo lo necesario está en este repo: la imagen parte de `osrf/ros:humble-desktop` (no depende
de imágenes de otros equipos) y las versiones de PyTorch, YOLO e Interbotix están fijas. Clona el
repo, cambia a la rama `rx200` y construye (la primera vez tarda: descarga ~2 GB):

```bash
git clone https://github.com/Mocolax/Arm-and-gripper_MARTHA.git ~/AndesRobot/Arm-and-gripper_MARTHA
cd ~/AndesRobot/Arm-and-gripper_MARTHA && git switch rx200
```

La imagen usa UID/GID 1000 (el primer usuario de Ubuntu). Si `id -u` te da otro número, construye
con `USER_UID=$(id -u) USER_GID=$(id -g) ./sim.sh preparar` para que los archivos sean tuyos.

```bash
cd ~/AndesRobot/Arm-and-gripper_MARTHA/rx200
./sim.sh preparar
```

La primera ejecución necesita internet: `vcstool` descarga las fuentes oficiales fijadas en
`docker/rx200.repos`; `rosdep` instala sus dependencias y `colcon` compila la descripción del RX200
y sus dependencias transitivas. Quedan en la imagen, bajo `/opt/rx200_dependencies`.
Nuestro paquete se compila en `/ros2_ws`, conectado con tu carpeta `ros2_ws/`.

**No ejecutes `colcon build` en el host.** Usa Docker; con el contenedor ya abierto:

```bash
docker exec andesrobot_arm /rx200_entrypoint.sh bash -c 'cd /ros2_ws && colcon build --symlink-install'
docker exec andesrobot_arm /rx200_entrypoint.sh bash -c 'cd /ros2_ws && source install/setup.bash && cd src/andesrobot_arm && python3 -m pytest -q test'
```

## Ver el RX200

```bash
./sim.sh modelo
```

Se abren RViz y una ventana con sliders de articulaciones. Debes ver el brazo completo con su
pinza; al mover los sliders cambia únicamente el modelo visual. `Ctrl+C` detiene el launch.
El dibujo usa software por compatibilidad, sin requerir GPU NVIDIA ni acceso a dispositivos.

El dominio por defecto es `12`, el de MARTHA; todos los equipos deben coincidir.
No abras el modelo ficticio en el dominio del brazo real; pytest usa un dominio aislado.

## Comandos

```bash
./sim.sh pruebas
```

La prueba arranca el launch sin ventanas y comprueba estados de las cinco articulaciones,
sin tópicos de comandos a motores.

| Comando | Función |
|---|---|
| `./sim.sh` / `./sim.sh modelo` | Modelo visual en RViz |
| `./sim.sh preparar` | Construir imagen y workspace |
| `./sim.sh build` | Recompilar el paquete |
| `./sim.sh pruebas` | Ejecutar pytest |
| `./sim.sh shell` | Terminal con los entornos ROS cargados |
| `./sim.sh stop` | Apagar solo el contenedor del brazo |

## Brazo real y AutoPick

**Una vez por PC** (este y el de Martha), instala la regla udev. Deja el U2D2 siempre en
`/dev/ttyDXL`, que es el puerto de la configuración oficial de Interbotix, y da acceso a la
RealSense:

```bash
sudo cp docker/udev/99-rx200.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

Desconecta y vuelve a conectar el U2D2; `ls -l /dev/ttyDXL` debe mostrar el enlace.
Si cambiaste algo en `docker/`, reconstruye con `./sim.sh preparar`.

El AutoPick de Manuel está en `autopick/` (sin DroidCam; ver `autopick/README.md`) y el
contenedor lo ve en `/autopick`. Abre **tres terminales** en esta carpeta:

```bash
./robot.sh brazo      # 1. driver: /rx200/joint_states y /rx200/commands/*
./robot.sh camara     # 2. RealSense y adaptador /vision/gripper_camera/*
./robot.sh autopick   # 3. AutoPick: las teclas se leen en esta terminal
```

Para probar la **API de Interbotix** (el brazo va solo a puntos x, y, z, sin rutas enseñadas),
cierra AutoPick y el controlador y, con `./robot.sh brazo` abierto, ejecuta `./robot.sh api`: cada paso espera
ENTER. El código está en `ros2_ws/src/andesrobot_arm/andesrobot_arm/prueba_api.py`.
`config/modes.yaml` hace que cada orden del driver dure 0.3 s (la oficial usa 2 s).

Por SSH es igual: tres sesiones `ssh` normales (sin `-X`). El video anotado con YOLO se ve desde
otro PC de la red con el mismo `ROS_DOMAIN_ID` (12 por defecto):

```bash
ROS_DOMAIN_ID=12 ros2 run rqt_image_view rqt_image_view /arm/autopick/image/compressed
```

Antes de mover: base atornillada, área despejada y la mano en la parada física. `ESC` es una
parada lógica, **no sustituye la física**; las flechas del teclado también envían `ESC`.
Las rutas enseñadas se guardan en `autopick/rutas/`.

## Agarrar un objeto con la cámara

**Atajo: dos terminales.** Todo lo que no necesita teclado (driver, controlador, cámara y
detector) arranca junto con `./robot.sh todo`; en otra terminal, `./robot.sh agarrar`. Las
piezas por separado (abajo) siguen sirviendo para reiniciar solo una. `LENTO` y `AJUSTE_Z` se
ponen delante de `todo`, por ejemplo `LENTO=1.5 AJUSTE_Z=0.01 ./robot.sh todo`
(`AJUSTE_Z` sube o baja el agarre en metros; vale 0 desde que la cámara está calibrada).

La cadena es **RealSense → camera_driver_node → object_detector_node → orquestador →
arm_controller_node → API de Interbotix**. Los tipos están en `andesrobot_interfaces`.
Visión es dueña de las cámaras; este launch local permite probarlas mientras se integra MARTHA.

| Interfaz implementada | Tipo | Nodo dueño (o consumidor) |
|---|---|---|
| `/vision/gripper_camera/color` | `sensor_msgs/Image`, rgb8 | `camera_driver_node` |
| `/vision/gripper_camera/depth` | `sensor_msgs/Image`, 16UC1 mm | `camera_driver_node` |
| `/vision/gripper_objects` | `andesrobot_interfaces/msg/ObjectArray` | `object_detector_node` |
| `/arm/joint_states` | `sensor_msgs/JointState` | `arm_controller_node` |
| `/arm/gripper_state` | `andesrobot_interfaces/msg/GripperState` | `gripper_controller_node` |
| `/arm/pick_object` | `andesrobot_interfaces/action/PickObject` | `arm_controller_node` |
| `/arm/place_object` | `andesrobot_interfaces/action/PlaceObject` | `arm_controller_node` |
| `/arm/move_to_pose` | `andesrobot_interfaces/action/MoveArmToPose` | `arm_controller_node` |
| `/base/emergency_stop` | `std_msgs/Bool` | Estructura publica; controlador consume |

Color y profundidad alineada conservan la hora del driver y usan
`gripper_camera_optical_frame`; los objetos conservan la cabecera del color.
`/vision/gripper_camera/camera_info` es una **propuesta**, no parte del contrato, siguiendo
`/base/camera/camera_info`. La imagen anotada es diagnóstico interno, tampoco es contractual.
El RX200 publica sus cinco articulaciones como `joint_1` a `joint_5` y sus dos dedos;
no inventamos `joint_6` ni `vertical_lift_joint` inexistentes.

El montaje calibrado está en `launch/camara.launch.py` (ver "Calibrar la cámara"). TF conecta `rx200/ee_gripper_link` con
`gripper_camera_link`; RealSense publica `gripper_camera_color_optical_frame` y un TF identidad
añade el alias `gripper_camera_optical_frame`. RealSense 4.59.2 usa tópicos privados, verificados
en su fuente `rs_node_setup.cpp` y la documentación instalada: `/realsense_garra/color/image_raw`,
`/realsense_garra/aligned_depth_to_color/image_raw`, `/realsense_garra/color/camera_info`.

Con el workspace compilado, abre **cinco terminales** (sin AutoPick ni `api`):

```bash
./robot.sh brazo        # 1. Driver oficial del RX200
./robot.sh controlador  # 2. Acciones y estados; no mueve al iniciar
./robot.sh camara       # 3. RealSense alineada, TF medido y adaptador de Visión
./robot.sh detector     # 4. YOLO en CPU a 5 Hz; no mueve el brazo
./robot.sh agarrar      # 5. Orquestador de teclado; opcional: ./robot.sh agarrar cuchara
```

Primero `o` lleva a observación (`OBSERVACION`, medida en el robot).
ENTER espera hasta 5 s **mensajes posteriores a la tecla**, exige el mismo label en tres
imágenes seguidas y escoge la detección de mayor confianza. Congela la pose antes de mover,
pues la cámara viaja en la pinza. El detector no confirma ni usa TF: publica todos los objetos,
incluso el arreglo vacío; usa mediana 11x11, profundidad [0.15, 1.5] m y
`extra_profundidad=0.02` m para aproximar el centro desde la superficie.

El controlador transforma a `rx200/base_link`, conserva los límites provisionales y la secuencia
probada: abrir, pre-agarre, bajar, cerrar, subir y carry (= home por ahora).
`s` coloca en la pose guardada y vuelve a observación; `h` va a home; `d` a sleep;
`q` sale sin mover. `sleep` es una extensión local fuera del contrato.
`./robot.sh descanso` también necesita el controlador. LENTO es ahora variable de entorno:
`LENTO=2 AJUSTE_Z=0.01 ./robot.sh controlador`. Los tiempos se fijan al iniciar para evitar
que la API acumule lentitud. El estado holding_object es una estimación por apertura del dedo.

En RViz usa **Fixed Frame: `rx200/base_link`** y TF para revisar el montaje. Imagen anotada:

```bash
ROS_DOMAIN_ID=12 ros2 run rqt_image_view rqt_image_view /vision/gripper_objects/image/compressed
```

Desde `./sim.sh shell`, se puede inspeccionar sin mover:

```bash
ros2 topic echo /vision/gripper_objects
ros2 interface show andesrobot_interfaces/action/PickObject
```

**Los siguientes ejemplos SÍ mueven el brazo**; solo ejecutarlos con área despejada,
base atornillada, TF verificado y parada física a mano. La pose del ejemplo no es una ruta segura:

```bash
ros2 action send_goal /arm/move_to_pose andesrobot_interfaces/action/MoveArmToPose '{pose_name: look_front}' --feedback
ros2 action send_goal /arm/pick_object andesrobot_interfaces/action/PickObject '{target_pose: {header: {frame_id: rx200/base_link}, pose: {position: {x: 0.25, y: 0.0, z: 0.10}, orientation: {w: 1.0}}}, mode: grasp}' --feedback
ros2 action send_goal /arm/place_object andesrobot_interfaces/action/PlaceObject '{target_pose: {header: {frame_id: rx200/base_link}, pose: {position: {x: 0.25, y: 0.0, z: 0.10}, orientation: {w: 1.0}}}}' --feedback
```

No hay detección de colisiones. `/base/emergency_stop=True` bloquea nuevas metas y nuevas
etapas hasta reiniciar el controlador, pero NO retira trayectorias ya enviadas ni sustituye
la parada física. Ctrl+C no ordena retornos; salir del cliente no cancela una acción en curso.
No ejecutes `api` ni `autopick` con el controlador abierto.

## Calibrar la cámara

Solo hace falta si la cámara se mueve de su soporte (golpe, desmontaje). Con `./robot.sh todo`
abierto, deja una lata de pie y quieta a la vista y, en otra terminal:

```bash
./robot.sh calibrar redbull_can,drink --auto
```

**El brazo se mueve solo** por 17 poses (unos minutos): área despejada y mano en la parada
física. Imprime la dispersión (cuánto difiere la posición de la lata entre vistas; busca menos
de 1 cm de máxima) y los valores nuevos. No los escribe solo: cópialos a
`launch/camara.launch.py` y reinicia `./robot.sh todo`. Las vistas quedan en
`ros2_ws/calibracion/`.

Sin `--auto` se hace tocando el objeto con la pinza (sin torque, sujeta el brazo): las
instrucciones salen en pantalla. `./robot.sh a_mano` quita el torque para leer una pose.

## Herramientas del brazo

| Comando | Qué hace |
|---|---|
| `./robot.sh todo` | Driver, controlador, cámara, detector y ventana de la cámara en una terminal. `vista:=false` sin ventana, `camara:=false` sin RealSense, `serie:=<número>` elige la RealSense si hay dos, `modelo:=<ruta .pt>` cambia el modelo YOLO |
| `./robot.sh agarrar [label]` | ENTER agarra lo que ve la cámara y va a la observación; `s` suelta, `o` observa, `d` descanso |
| `./robot.sh a_mano` | Quita la fuerza al brazo para moverlo con la mano y te da los ángulos de la pose |
| `./robot.sh calibrar <label> --auto` | Calibra solo el montaje de la cámara: con un objeto quieto (la lata: `redbull_can,drink`), el brazo lo mira desde 17 poses y busca el montaje con el que todas coinciden. Las vistas quedan en `ros2_ws/calibracion/` (fuera de git) |
| `./robot.sh calibrar <label>` | Calibración manual: tocas el objeto con la pinza en varios puntos (`g` cambia de pose, `c` calcula y marca puntos sospechosos) |

El driver arranca con `load_configs:=false`: no regraba la EEPROM de los motores, porque para
hacerlo les quita la fuerza y, con el brazo levantado, se cae. Aun así, apaga el brazo en
descanso (`d` en `agarrar`).

El modelo YOLO es el del equipo de Visión (27 clases, ver `autopick/README.md`). La lata sale
como `redbull_can` o `drink`; para ella y para `bag` el detector apunta a la parte más alta.

## Alcance

Visualización: `/arm/joint_states` ficticio, `/arm/robot_description` y TF con raíz
`arm/base_link`. En real, el adaptador expone `/arm/*` sobre el driver `/rx200/*`.
Sin planificación con MoveIt ni Gazebo.

Seguimos el [contrato del equipo](https://alejapinzonf.github.io/Robot_arquitecture_ROS2/):
al integrar con MARTHA, Estructura tendrá el único `robot_state_publisher` del robot completo
y Visión administrará las cámaras. No inventamos todavía la posición de montaje del brazo.
Por ahora `robot_state_publisher` sigue siendo el de Interbotix, con frames `rx200/*`, hasta
que Estructura incluya el brazo en el URDF de Martha; no duplicar el publicador al integrarlo.

Falta implementar handover, look_door, ready_handover, look_target, validar place con poses
de otros equipos, `/arm/point_to`, `/arm/open_door`, `/arm/gesture` y `/arm/detect_handover`.
Los modos y poses no implementados abortan con `success=false`. No se impone el timeout
opcional de agarre de 10 s: se conservan los tiempos seguros probados del robot real.
