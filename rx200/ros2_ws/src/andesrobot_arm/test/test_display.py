"""Prueba real del launch sin RViz: debe emitir estados ficticios y ningún comando."""

import os
import signal
import subprocess
import time

from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


def test_display_headless(tmp_path):
    # Aislar la prueba del display y de cualquier robot en el dominio de trabajo.
    domain = 100 + os.getpid() % 100
    # Solo este PC, tanto para el launch como para el nodo de la prueba (deben coincidir).
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain))
    context = Context()
    context.init(domain_id=domain)
    node = Node('prueba_display_rx200', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    received = []
    subscription = node.create_subscription(
        JointState, '/arm/joint_states', received.append, qos_profile_sensor_data,
    )
    output_path = tmp_path / 'display.log'
    process = None
    try:
        with output_path.open('w') as output:
            process = subprocess.Popen(
                ['ros2', 'launch', 'andesrobot_arm', 'display.launch.py',
                 'gui:=false', 'use_rviz:=false'],
                env=env, stdout=output, stderr=subprocess.STDOUT, start_new_session=True,
            )
            deadline = time.monotonic() + 30
            while not received and time.monotonic() < deadline and process.poll() is None:
                executor.spin_once(timeout_sec=0.2)
            assert received, output_path.read_text()
            assert {'waist', 'shoulder', 'elbow', 'wrist_angle', 'wrist_rotate'} <= set(
                received[-1].name
            )
            assert process.poll() is None, output_path.read_text()
            topics = {name for name, _ in node.get_topic_names_and_types()}
            assert not any('/commands/' in topic for topic in topics)
    finally:
        # Detener el grupo completo, incluidos los nodos hijos del proceso ros2 launch.
        if process is not None and process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
        node.destroy_subscription(subscription)
        executor.shutdown()
        node.destroy_node()
        context.shutdown()
