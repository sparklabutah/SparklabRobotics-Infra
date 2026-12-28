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


def test_default_uses_pi_and_workstation_cameras(launch, monkeypatch):
    arms, ctx, root = launch
    monkeypatch.setenv("ROS_DISTRO", "jazzy")
    assert ctx.launch_configurations["camera_rig"] == str(root / "config/cameras.yaml")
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
