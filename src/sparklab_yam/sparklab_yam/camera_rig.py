"""Workstation launch helpers for the bimanual camera profiles."""

import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory


def pi_host():
    return os.environ.get("YAM_ARM_HOST") or "linearbot"


def rig_path(name):
    return Path(get_package_share_directory("sparklab_yam")) / "config" / name


def on_pi(path):
    host = yaml.safe_load(Path(path).read_text()).get("host", "workstation")
    if host not in ("workstation", "pi"):
        raise ValueError(f"Unknown camera host {host!r} in {path}")
    return host == "pi"
