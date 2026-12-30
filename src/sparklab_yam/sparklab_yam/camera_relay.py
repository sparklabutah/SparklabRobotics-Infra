"""Decode the wireless camera transport into the rig's normal workstation topics."""

import threading
from contextlib import contextmanager
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CompressedImage, Image

from sparklab_cameras.node import _image


def decode(msg):
    bgr = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
    if bgr is None:
        raise ValueError("Invalid camera JPEG")
    return _image(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), "rgb8", msg.header.stamp, msg.header.frame_id)


@contextmanager
def relay(rig):
    config = yaml.safe_load(Path(rig).read_text()) if rig else {}
    if not config.get("jpeg_quality"):
        yield None
        return
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("linearbot_camera_relay")
    pending = set(config["cameras"])
    ready = threading.Event()
    stop = threading.Event()

    def receive(msg, name, pub):
        pub.publish(decode(msg))
        pending.discard(name)
        if not pending:
            ready.set()

    for name in config["cameras"]:
        topic = f"/cameras/{name}/color/image_raw"
        pub = node.create_publisher(Image, topic, 1)
        node.create_subscription(CompressedImage, topic + "/compressed",
                                 lambda msg, n=name, p=pub: receive(msg, n, p), 1)

    def spin():
        while not stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)

    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    try:
        if not ready.wait(10):
            raise RuntimeError(f"No decoded frames from {sorted(pending)}")
        yield thread
    finally:
        stop.set()
        thread.join()
        node.destroy_node()
        rclpy.try_shutdown()
