# AutoPick (de Manuel) y modelo YOLO

Copia de [manuelibanez21/RX200_Rutas_ProbablesRobocup](https://github.com/manuelibanez21/RX200_Rutas_ProbablesRobocup)
(commit `321ea2e`), adaptada para MARTHA y traída aquí para que el repo funcione completo en
cualquier PC:

- `modelo_robocup/best.pt`: desde el 2026-12-05 es el modelo del equipo de Visión
  ([AndesRobot-Oficial/Computer_Vision](https://github.com/AndesRobot-Oficial/Computer_Vision),
  `Dataset/best.pt`, commit `7a001d6`; YOLO11n "reglamento3", 27 clases del reglamento 2027:
  bag, book, bottle, bowl, box, card, cereal_box, cleaning_supply, clothing, colgate_box, cup,
  drink, electronic_device, food, fork, fruit, key, knife, pitcher, plate, pringles, redbull_can,
  rubik_cube, spoon, tool, tray, writing_tool). Reemplazó al de Manuel (9 clases, sigue en el
  historial de git). Lo usan AutoPick y `object_detector_node`.
- `auto_pick_rx200_moveit.py`: enseñar y repetir rutas con teclado. Cambios respecto al original:
  sin DroidCam (RealSense como cámara única), teclas desde la terminal (sirve por SSH), video
  anotado en `/arm/autopick/image/compressed`, YOLO limitado a 5 Hz, cámara en los tópicos del
  contrato (`/vision/gripper_camera/*`) y corregido el brazo que bajaba con cada tecla.
- `rutas/`: aquí se guardan las rutas enseñadas.

Se lanza con `./robot.sh autopick` (sin el controlador abierto).
