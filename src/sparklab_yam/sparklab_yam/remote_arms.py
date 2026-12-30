"""Manage the workstation router and independent Pi arm and camera tunnels."""

import fcntl
import json
import os
from pathlib import Path
import select
import shlex
import signal
import socket
import subprocess
import sys
import tempfile
import time

PREFIX = Path("/home/i2rt/linearbot-jazzy")
ROOT = Path("/home/i2rt/linearbot-arms")
SERIALS = {"left": "000C004133354B0332333837", "right": "0048001333354B0432333837"}
CLIENT = 'mode="client";connect/endpoints=["tcp/127.0.0.1:17447"]'


def workstation(host, params, mode, camera_rig=None):
    from . import pi_cameras
    from .camera_relay import relay
    from ament_index_python.packages import get_package_prefix

    # Start our own loopback router. A pre-existing router could connect this
    # launch to another robot and must not be silently reused.
    # Resolve the middleware in this process before the Pi can enable motors.
    # A Humble overlay on Jazzy previously let SSH start while all clients failed.
    from rclpy import get_rmw_implementation_identifier

    prefix = Path(get_package_prefix("rmw_zenoh_cpp"))
    if get_rmw_implementation_identifier() != "rmw_zenoh_cpp":
        raise RuntimeError("The YAM workstation must use rmw_zenoh_cpp")
    router_env = dict(os.environ, ZENOH_CONFIG_OVERRIDE='listen/endpoints=["tcp/127.0.0.1:7447"]')
    with socket.socket() as check:
        check.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        check.bind(("127.0.0.1", 7447))
    router = subprocess.Popen([prefix / "lib/rmw_zenoh_cpp/rmw_zenohd"], env=router_env,
                              start_new_session=True, stdout=sys.stderr)
    try:
        for _ in range(50):
            if router.poll() is not None:
                raise RuntimeError("Zenoh router exited")
            try:
                with socket.create_connection(("127.0.0.1", 7447), timeout=0.1):
                    break
            except OSError:
                time.sleep(0.1)
        else:
            raise RuntimeError("Zenoh router did not listen")
        camera = pi_cameras.start(host, camera_rig) if camera_rig else None
        try:
            with relay(camera_rig) as decoder:
                if mode == "cameras":
                    print("CAMERAS_READY", flush=True)
                    while router.poll() is None and camera.poll() is None:
                        if decoder and not decoder.is_alive():
                            raise RuntimeError("Camera relay exited")
                        time.sleep(0.5)
                    raise RuntimeError("Camera session ended")
                session(host, params, mode, router, camera, decoder)
        except KeyboardInterrupt:
            pass
        finally:
            if camera:
                pi_cameras.stop(camera)
    finally:
        router.terminate()
        router.wait(timeout=5)


def session(host, params, mode, router, camera=None, decoder=None):
    domain = int(os.environ.get("ROS_DOMAIN_ID", "0"))
    mobile = mode == "mobile"
    if mobile:
        mode = "hardware"
    remote = shlex.join([str(PREFIX / "bin/python"), str(ROOT / "remote_arms.py"),
                         "--pi", str(domain), mode])
    forwards = []
    if mobile:
        # Refuse startup before the arm supervisor enables CAN if the vendor server is absent.
        remote = ("ss -Hltn 'sport = :11323' | grep -q . || "
                  "{ echo 'Start flow_base_controller.py on the Pi first' >&2; exit 1; }; exec " + remote)
        forwards = ["-L", "127.0.0.1:11323:127.0.0.1:11323"]
    cmd = ["ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=6",
           "-o", "ExitOnForwardFailure=yes", "-o", "ServerAliveInterval=3",
           "-o", "ServerAliveCountMax=2", "-R", "127.0.0.1:17447:127.0.0.1:7447",
           *forwards, "--", host, remote]
    config = Path(params).read_text()
    # Keep SSH alive during Ctrl-C so the drivers can finish parking.
    # RoboStack's libcrypto is incompatible with the system ssh binary.
    ssh_env = os.environ.copy()
    ssh_env.pop("LD_LIBRARY_PATH", None)
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, env=ssh_env,
                            start_new_session=True, bufsize=0)
    try:
        if not select.select([proc.stdout], [], [], 15)[0] or proc.stdout.readline() != b"ready\n":
            raise RuntimeError("Pi arm supervisor did not start")
        proc.stdin.write(json.dumps([time.time(), config]).encode() + b"\n")
        if not select.select([proc.stdout], [], [], 10)[0] or proc.stdout.readline() != b"connected\n":
            raise RuntimeError("Pi tunnel did not start")
        print("ROUTER_READY", flush=True)
        while proc.poll() is None and router.poll() is None:
            if decoder and not decoder.is_alive():
                raise RuntimeError("Camera relay exited")
            if camera and camera.poll() is not None:
                raise RuntimeError("Pi camera session ended")
            proc.stdin.write(b".")
            time.sleep(0.5)
        raise RuntimeError(f"Pi arm session ended ({proc.returncode})")
    except KeyboardInterrupt:
        pass
    finally:
        proc.stdin.close()
        proc.wait(timeout=30)


def next_arm(directory, started, elapsed):
    """Only advance after a live state from the previous arm at rest."""
    for side in SERIALS:
        if side not in started:
            return side
        if (directory / f"{side}.failed").exists():
            raise RuntimeError(f"{side} arm reported a fault")
        if not (directory / f"{side}.ready").exists():
            if elapsed > 60:
                raise RuntimeError(f"{side} arm startup timed out")
            return None
    return None


def pi(domain, mode):
    lock = (ROOT / "arms.lock").open("a")
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    if mode == "hardware":
        for side, serial in SERIALS.items():
            net = Path("/sys/class/net") / f"can_{side}"
            if (net / "device/../serial").read_text().strip() != serial or (net / "operstate").read_text().strip() != "up":
                raise RuntimeError(f"Check can_{side} serial and link state")
    print("ready", flush=True)
    stamp, config = json.loads(sys.stdin.readline())
    skew = time.time() - stamp
    if abs(skew) > 0.1:
        # This dedicated Pi boots without an RTC or reachable NTP server.
        print(f"Syncing Pi clock to workstation (offset {skew:.3f}s)", file=sys.stderr)
        subprocess.run(["sudo", "-n", "/usr/bin/date", "-s", f"@{stamp:.6f}"],
                       check=True, stdout=sys.stderr, timeout=3)
    env = dict(os.environ, AMENT_PREFIX_PATH=str(PREFIX), LD_LIBRARY_PATH=str(PREFIX / "lib"),
               PYTHONPATH=f"{ROOT}/deps:{ROOT}/i2rt:{ROOT}/src/sparklab_yam",
               OPENBLAS_NUM_THREADS="1", RMW_IMPLEMENTATION="rmw_zenoh_cpp",
               ROS_DOMAIN_ID=domain, ZENOH_CONFIG_OVERRIDE=CLIENT)
    with tempfile.TemporaryDirectory() as tmp:
        params = Path(tmp) / "yam.yaml"
        params.write_text(config)
        env["YAM_SESSION_DIR"] = tmp
        arms = {}
        last_start = time.monotonic()
        try:
            with socket.create_connection(("127.0.0.1", 17447), timeout=2):
                print("connected", flush=True)
            while True:
                if not select.select([0], [], [], 3)[0]:
                    raise RuntimeError("No SSH heartbeat for 3 seconds, stopping both drivers")
                if not os.read(0, 4096):
                    break
                if any(p.poll() is not None for p in arms.values()):
                    raise RuntimeError("Arm driver exited")
                side = next_arm(Path(tmp), arms, time.monotonic() - last_start)
                if side:
                    print(f"Starting {side} arm ({mode})", file=sys.stderr)
                    cmd = [sys.executable, "-m", "sparklab_yam.driver", "--ros-args",
                           "-r", f"__ns:=/{side}", "--params-file", str(params),
                           "-p", "sim:=" + str(mode == "sim").lower()]
                    last_start = time.monotonic()
                    arms[side] = subprocess.Popen(cmd, env=env, stdin=subprocess.DEVNULL,
                                                  stdout=sys.stderr)
        finally:
            for p in arms.values():
                p.terminate()
            for p in arms.values():
                p.wait()


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    signal.signal(signal.SIGHUP, signal.default_int_handler)
    target, value, mode, *rig = sys.argv[1:]
    if mode == "cameras" and target != "--pi" and len(rig) == 1:
        workstation(target, value, mode, rig[0])
    elif mode not in ("hardware", "sim", "mobile") or (target == "--pi" and mode == "mobile"):
        raise ValueError(mode)
    elif target == "--pi":
        pi(value, mode)
    else:
        workstation(target, value, mode, *rig)
