"""Use local pipes and a fake camera node to exercise SSH startup and EOF cleanup."""

import shlex
import subprocess
import sys

import pytest

from sparklab_yam import pi_cameras
from sparklab_yam.camera_rig import rig_path


@pytest.mark.parametrize("opened", [3, 2])
def test_camera_session(monkeypatch, tmp_path, opened):
    # Run the exact remote Python program with only the hardware and ROS imports stubbed.
    (tmp_path / "rclpy.py").write_text("""
def init(args):
    global rig
    rig = args[-1].split(':=')[1]

def ok(): return True
def spin_once(*args, **kwargs): pass
def try_shutdown(): pass
""")
    package = tmp_path / "sparklab_cameras"
    package.mkdir()
    (package / "__init__.py").touch()
    (package / "node.py").write_text(f"""
from pathlib import Path
import rclpy, yaml
class CameraNode:
    def __init__(self):
        rig = Path(rclpy.rig)
        config = yaml.safe_load(rig.read_text())
        for cam in config['cameras'].values():
            assert (rig.parent / cam['advanced_json']).is_file()
        self._pipes = [None] * {opened}
    def close(self):
        Path('closed').touch()
    def destroy_node(self): pass
""")
    popen = subprocess.Popen

    def fake_ssh(cmd, **kwargs):
        assert "127.0.0.1:17448:127.0.0.1:7447" in cmd
        remote = shlex.split(cmd[-1])
        assert remote[-3:-1] == ["-u", "-c"]
        return popen([sys.executable, *remote[-3:]], stdin=kwargs["stdin"], stdout=kwargs["stdout"],
                     cwd=tmp_path)

    monkeypatch.setattr(pi_cameras.subprocess, "Popen", fake_ssh)
    rig = rig_path("cameras_pi05.yaml")
    if opened == 3:
        proc = pi_cameras.start("unused", rig)
        pi_cameras.stop(proc)
        assert proc.returncode == 0
    else:
        with pytest.raises(RuntimeError, match="Pi camera startup failed"):
            pi_cameras.start("unused", rig)
    assert (tmp_path / "closed").exists()


def test_wireless_rgb():
    import cv2
    import numpy as np
    from sensor_msgs.msg import CompressedImage
    from sparklab_yam.camera_relay import decode

    bgr = np.full((240, 424, 3), [25, 75, 200], dtype=np.uint8)
    msg = CompressedImage()
    msg.data = cv2.imencode(".jpg", bgr)[1].tobytes()
    msg.header.frame_id = "left_wrist"
    msg.header.stamp.sec = 42
    rgb = decode(msg)
    assert rgb.header == msg.header
    assert (rgb.width, rgb.height, rgb.encoding, rgb.step) == (424, 240, "rgb8", 1272)
    np.testing.assert_allclose(rgb.data[:3], [200, 75, 25], atol=3)
