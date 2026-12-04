# Interfaces AndesRobot

Tipos del [contrato del equipo](https://alejapinzonf.github.io/Robot_arquitecture_ROS2/).
`ObjectArray` conserva el frame y la hora de la imagen; las metas llevan su propio frame.
Las acciones separan meta, resultado `success` y feedback `status`.
Se generan con ROS 2 Humble y rosidl dentro del contenedor, nunca en el host.
