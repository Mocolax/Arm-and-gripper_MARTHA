"""El adaptador solo cambia el frame, sin alterar la captura de Visión."""

from copy import deepcopy
from unittest.mock import Mock

import pytest
from sensor_msgs.msg import CameraInfo, Image

from andesrobot_arm.camera_driver_node import CameraDriver


@pytest.mark.parametrize('tipo', [Image, CameraInfo])
def test_solo_cambia_frame(tipo):
    msg = tipo()
    msg.header.frame_id = 'gripper_camera_color_optical_frame'
    msg.header.stamp.sec, msg.header.stamp.nanosec = 123, 456
    original = deepcopy(msg)
    publicador = Mock()
    CameraDriver.reenviar(None, msg, publicador)
    assert msg.header.frame_id == 'gripper_camera_optical_frame'
    publicador.publish.assert_called_once_with(msg)
    msg.header.frame_id = original.header.frame_id
    assert msg == original
