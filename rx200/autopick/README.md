# AutoPick (de Manuel) y modelo YOLO

Copia de [manuelibanez21/RX200_Rutas_ProbablesRobocup](https://github.com/manuelibanez21/RX200_Rutas_ProbablesRobocup)
(commit `321ea2e`), adaptada para MARTHA y traída aquí para que el repo funcione completo en
cualquier PC:

- `modelo_robocup/best.pt`: YOLO11n de detección (ultralytics 8.4.13), 9 clases: bottle, bowl,
  redbull, card, bag, pringles, rubik, fork, spoon. Lo usan AutoPick y `object_detector_node`.
- `auto_pick_rx200_moveit.py`: enseñar y repetir rutas con teclado. Cambios respecto al original:
  sin DroidCam (RealSense como cámara única), teclas desde la terminal (sirve por SSH), video
  anotado en `/arm/autopick/image/compressed`, YOLO limitado a 5 Hz, cámara en los tópicos del
  contrato (`/vision/gripper_camera/*`) y corregido el brazo que bajaba con cada tecla.
- `rutas/`: aquí se guardan las rutas enseñadas.

Se lanza con `./robot.sh autopick` (sin el controlador abierto).
