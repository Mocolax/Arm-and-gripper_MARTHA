# Brazo RX200 de AndesRobot

- Repositorio independiente de Navegación y Estructura. No cambiar esos repos para trabajar aquí.
- ROS 2 Humble dentro de Docker; no compilar `ros2_ws/` en el host.
- Documentación, comentarios y mensajes en español; Python de hasta 99 columnas.
- Paquetes propios con prefijo `andesrobot_`. Dependencias oficiales en `docker/rx200.repos`.
- `./sim.sh` nunca toca hardware. `./robot.sh brazo` y `./robot.sh autopick` SÍ mueven el brazo
  real (driver oficial de Interbotix); no ejecutarlos automáticamente. Nada valida colisiones.
- Contrato del equipo: https://alejapinzonf.github.io/Robot_arquitecture_ROS2/ . El brazo expone
  `/arm/*`; las cámaras pertenecen a Visión. No publicar TF del robot completo al integrarlo:
  `robot_state_publisher` es responsabilidad de Estructura.
- La imagen parte de `osrf/ros:humble-desktop` y es autónoma (no usa imágenes de otros repos).
  Versiones fijas en el Dockerfile y en `docker/rx200.repos`; el repo debe funcionar completo en
  cualquier PC.
  YOLO y PyTorch (CPU) van solo en esta imagen del brazo.
- No crear commits, remotos o publicaciones sin petición del usuario.

## Agarrar un objeto con la cámara

- Contrato implementado: `andesrobot_interfaces` contiene Object, ObjectArray, GripperState y
  PickObject, PlaceObject, MoveArmToPose. ROS_DOMAIN_ID por defecto **12**, como MARTHA.
- Interfaces y responsables:

  | Interfaz | Nodo |
  |---|---|
  | `/vision/gripper_camera/color`, `/vision/gripper_camera/depth` | `camera_driver_node` |
  | `/vision/gripper_objects` | `object_detector_node` |
  | `/arm/joint_states`, `/arm/pick_object`, `/arm/place_object`, `/arm/move_to_pose` | `arm_controller_node` |
  | `/arm/gripper_state` | `gripper_controller_node` |
  | `/base/emergency_stop` | Estructura publica; `arm_controller_node` consume |

- Cinco terminales para pruebas manuales: `./robot.sh brazo`, `./robot.sh controlador`,
  `./robot.sh camara`, `./robot.sh detector`, `./robot.sh agarrar [label]`. No ejecutarlas
  automáticamente. `api` y `autopick` no pueden coexistir con el controlador.
- Cámara y objetos usan `gripper_camera_optical_frame` y la hora de captura. `camera_info`
  bajo `/vision/gripper_camera/` es una propuesta fuera del contrato, como `/base/camera/camera_info`.
- YOLO a 5 Hz publica todos los objetos sin TF; `prueba_brazo` confirma tres imágenes nuevas
  tras ENTER y guarda en base dónde soltar. Conserva mediana, proyección, tiempos, constantes,
  límites y capture_joint_positions probados. Interbotix tiene su propio executor; no bloquearlo
  con acciones. El controlador y la pinza son dos nodos aparte en otro executor.
- RViz: Fixed Frame `rx200/base_link`; imagen interna `/vision/gripper_objects/image/compressed`.
  Inspección sin movimiento: `ros2 topic echo /vision/gripper_objects`.
  Prueba manual que SÍ mueve: `ros2 action send_goal /arm/move_to_pose
  andesrobot_interfaces/action/MoveArmToPose '{pose_name: look_front}' --feedback`.
  README incluye metas PickObject y PlaceObject; no ejecutarlas automáticamente.
- Faltan handover, look_door, ready_handover, look_target, validar place con poses de otros
  equipos, `/arm/point_to`, `/arm/open_door`, `/arm/gesture`, `/arm/detect_handover`.
  carry equivale a home; sleep es extra local. RX200 no tiene joint_6 ni vertical_lift_joint.
- `robot_state_publisher` sigue siendo el de Interbotix con frames `rx200/*` hasta que
  Estructura incluya el brazo en el URDF de Martha. No duplicarlo durante la integración.
- La parada lógica impide nuevas órdenes, no retira trayectorias ya enviadas. No reemplaza
  la parada física. Salir del cliente no cancela automáticamente una acción.
- Con `andesrobot_arm` ya corriendo, validar únicamente dentro del contenedor, sin reiniciarlo:

  ```bash
  docker exec andesrobot_arm /rx200_entrypoint.sh bash -c 'cd /ros2_ws && colcon build --symlink-install'
  docker exec andesrobot_arm /rx200_entrypoint.sh bash -c 'cd /ros2_ws && source install/setup.bash && cd src/andesrobot_arm && python3 -m pytest -q test'
  ```
