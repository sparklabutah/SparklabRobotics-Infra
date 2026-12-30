"""Check installed camera profiles without connecting to hardware."""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory

from lerobot_robot_sparklab.follower import YamUltraFollower, YamUltraFollowerConfig
from lerobot_robot_sparklab.linearbot import LinearBot, LinearBotConfig


def test_split_cameras():
    config = Path(get_package_share_directory("sparklab_yam")) / "config"

    def rig(suffix):
        return yaml.safe_load((config / f"cameras_pi05{suffix}.yaml").read_text())["cameras"]

    wrists, top = rig("_wrist"), rig("_top")
    assert set(wrists) == {"left_wrist", "right_wrist"}
    assert set(top) == {"top"}
    assert wrists | top == rig("")
    assert all(c["depth"] is False and c["fps"] == 30 for c in rig("").values())
    expected = dict.fromkeys(rig(""), (240, 424, 3))
    assert YamUltraFollower(YamUltraFollowerConfig()).cameras == expected
    assert LinearBot(LinearBotConfig()).cameras == expected


def test_camera_overrides():
    assert YamUltraFollower(YamUltraFollowerConfig(camera_ids=[])).cameras == {}
    workstation = YamUltraFollower(YamUltraFollowerConfig(camera_rig="cameras_gaze4collab.yaml"))
    assert workstation.cameras == {
        "top": (720, 1280, 3),
        "left_wrist": (480, 640, 3),
        "right_wrist": (480, 640, 3),
    }
    rig = Path(get_package_share_directory("sparklab_yam")) / "config/cameras_gaze4collab.yaml"
    for camera in yaml.safe_load(rig.read_text())["cameras"].values():
        assert camera.get("depth", True) and camera.get("fps", 30) == 30
