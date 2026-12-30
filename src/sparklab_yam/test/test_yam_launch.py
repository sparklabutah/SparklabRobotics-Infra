"""Inspect installed launch actions without starting drivers, SSH or cameras."""

from pathlib import Path
import runpy

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import ExecuteProcess


@pytest.fixture
def launch(monkeypatch):
    monkeypatch.delenv("YAM_ARM_HOST", raising=False)
    root = Path(get_package_share_directory("sparklab_yam"))
    module = runpy.run_path(str(root / "launch/yam.launch.py"))
    context = LaunchContext()
    for action in module["generate_launch_description"]().get_launch_arguments():
        action.execute(context)
    return module["_arms"], context, root


def test_default_uses_pi_arms_and_cameras(launch, monkeypatch):
    arms, ctx, root = launch
    monkeypatch.setenv("ROS_DISTRO", "jazzy")
    assert ctx.launch_configurations["camera_rig"] == str(root / "config/cameras_pi05.yaml")
    assert ctx.launch_configurations["quest_rig"] == ctx.launch_configurations["camera_rig"]
    actions = arms(ctx, "yam.yaml", ["local driver"], ["camera"])
    assert isinstance(actions[-1], ExecuteProcess)
    assert "local driver" not in actions and "camera" not in actions


def test_wrong_distro_blocks_pi_but_allows_local_sim(launch, monkeypatch):
    arms, ctx, _ = launch
    monkeypatch.setenv("ROS_DISTRO", "humble")
    with pytest.raises(RuntimeError, match="install-jazzy"):
        arms(ctx, "yam.yaml", [], [])
    ctx.launch_configurations["sim"] = "true"
    assert arms(ctx, "yam.yaml", ["sim"], ["camera"]) == ["sim", "camera"]


def test_profile_selects_camera_host_and_presets(launch):
    import json
    from sparklab_yam.camera_rig import on_pi
    from sparklab_yam.pi_cameras import payload

    _, ctx, root = launch
    rig = ctx.launch_configurations["camera_rig"]
    assert on_pi(rig)
    config, presets = json.loads(payload(rig))
    assert set(presets) == {"hand_default.json", "thirdperson_default.json"}
    assert len(config["cameras"]) == 3
    for camera in config["cameras"].values():
        assert (camera["width"], camera["height"], camera["fps"], camera["depth"]) == (424, 240, 30, False)
    gaze = root / "config/cameras_gaze4collab.yaml"
    assert not on_pi(gaze)
    assert gaze.read_bytes() == (root / "config/cameras.yaml").read_bytes()


@pytest.mark.parametrize("filename,enabled,remote", [
    ("cameras_pi05.yaml", "true", True),
    ("cameras_pi05.yaml", "false", False),
    ("cameras_gaze4collab.yaml", "true", False),
])
def test_remote_session_arguments(launch, monkeypatch, filename, enabled, remote):
    from launch.utilities import perform_substitutions
    arms, ctx, root = launch
    monkeypatch.setenv("ROS_DISTRO", "jazzy")
    path = str(root / "config" / filename)
    ctx.launch_configurations.update(camera_rig=path, cameras=enabled)
    actions = arms(ctx, "yam.yaml", [], [], "local camera")
    cmd = [perform_substitutions(ctx, arg) for arg in actions[-1].process_description.cmd]
    assert (path in cmd) == remote


@pytest.mark.parametrize("mobile,sim,mode", [
    ("false", "false", "hardware"), ("true", "false", "mobile"), ("true", "true", "sim"),
])
def test_lan_session_mode(launch, monkeypatch, mobile, sim, mode):
    from launch.utilities import perform_substitutions
    arms, ctx, _ = launch
    monkeypatch.setenv("ROS_DISTRO", "jazzy")
    ctx.launch_configurations.update(mobile=mobile, sim=sim, cameras="false")
    if sim == "true":
        assert arms(ctx, "params", ["sim"], []) == ["sim"]
        ctx.launch_configurations["arm_host"] = "linearbot"
    session = arms(ctx, "params", [], [])[-1]
    cmd = [perform_substitutions(ctx, arg) for arg in session.process_description.cmd]
    assert cmd[-3:] == ["linearbot", "params", mode]


def test_linearbot_launch_defaults_to_mobile(launch, monkeypatch):
    from launch.utilities import perform_substitutions
    arms, _, root = launch
    monkeypatch.setenv("ROS_DISTRO", "jazzy")
    module = runpy.run_path(str(root / "launch/linearbot.launch.py"))
    ctx = LaunchContext()
    for arg in module["generate_launch_description"]().get_launch_arguments():
        arg.execute(ctx)
    session = arms(ctx, "params", [], [])[-1]
    cmd = [perform_substitutions(ctx, arg) for arg in session.process_description.cmd]
    assert cmd[-4:-1] == ["linearbot", "params", "mobile"]
    assert cmd[-1].endswith("/cameras_pi05.yaml")
