"""Run the Pi camera node with the workstation's rig and presets over a separate SSH tunnel."""

import json
import os
from pathlib import Path
import select
import shlex
import subprocess
import sys
import tempfile
import time

import yaml


def payload(rig):
    """Send the selected YAML and only the presets referenced by that file."""
    config = yaml.safe_load(Path(rig).read_text())
    presets = {}
    for cam in config["cameras"].values():
        name = cam.get("advanced_json")
        if name:
            if Path(name).name != name or not name.endswith(".json"):
                raise ValueError("Camera presets must be adjacent JSON files")
            presets[name] = (Path(rig).parent / name).read_text()
    return json.dumps([config, presets]).encode() + b"\n"


def start(host, rig):
    data = payload(rig)
    # Use a separate SSH connection so queued images cannot delay arm heartbeats.
    remote = shlex.join(["env", f"ROS_DOMAIN_ID={int(os.getenv('ROS_DOMAIN_ID', '0'))}",
                         'ZENOH_CONFIG_OVERRIDE=mode="client";connect/endpoints=["tcp/127.0.0.1:17448"]',
                         "/home/i2rt/linearbot-camera/camera-python", "-u", "-c", Path(__file__).read_text()])
    env = os.environ.copy()
    env.pop("LD_LIBRARY_PATH", None)
    proc = subprocess.Popen(["ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=6",
                             "-o", "ExitOnForwardFailure=yes", "-o", "ServerAliveInterval=3",
                             "-o", "ServerAliveCountMax=2", "-R", "127.0.0.1:17448:127.0.0.1:7447",
                             "--", host, remote], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                            env=env, start_new_session=True)
    try:
        if not select.select([proc.stdout], [], [], 20)[0] or proc.stdout.readline() != b"ready\n":
            raise RuntimeError("Pi camera interpreter did not start")
        proc.stdin.write(str(time.time()).encode() + b"\n" + data)
        proc.stdin.flush()
        if not select.select([proc.stdout], [], [], 45)[0] or proc.stdout.readline() != b"CAMERAS_READY\n":
            raise RuntimeError("Pi camera startup failed. Check USB links and camera serials.")
    except BaseException:
        stop(proc)
        raise
    return proc


def stop(proc):
    try:
        proc.stdin.close()
    except BrokenPipeError:
        pass
    try:
        proc.wait(timeout=10)
    except subprocess.TimeoutExpired:
        proc.terminate()
        proc.wait(timeout=5)


def run_pi():
    # Reserve stdout for the handshake, including when native ROS libraries log.
    control = os.fdopen(os.dup(1), "w")
    os.dup2(2, 1)
    import rclpy
    from sparklab_cameras.node import CameraNode

    # Like the arm supervisor, sync before timestamping frames on the offline Pi.
    print("ready", file=control, flush=True)
    stamp = float(sys.stdin.readline())
    if abs(time.time() - stamp) > 0.1:
        subprocess.run(["sudo", "-n", "/usr/bin/date", "-s", f"@{stamp:.6f}"],
                       check=True, stdout=sys.stderr, timeout=3)
    config, presets = json.loads(sys.stdin.readline())
    with tempfile.TemporaryDirectory() as tmp:
        rig = Path(tmp) / "rig.yaml"
        rig.write_text(yaml.safe_dump(config, sort_keys=False))
        for name, content in presets.items():
            (rig.parent / name).write_text(content)
        quality = int(config.get("jpeg_quality", 0))
        rclpy.init(args=["--ros-args", "-p", f"jpeg_quality:={quality}", "-p", f"rig:={rig}"])
        node = CameraNode()
        try:
            if len(node._pipes) != len(config["cameras"]):
                raise RuntimeError("Some Pi cameras failed to open")
            print("CAMERAS_READY", file=control, flush=True)
            # EOF when the workstation closes the session. No camera commands on stdin.
            while rclpy.ok() and not select.select([sys.stdin], [], [], 0.1)[0]:
                rclpy.spin_once(node, timeout_sec=0)
        finally:
            node.close()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    run_pi()
