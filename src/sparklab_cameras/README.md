# RealSense cameras

## Wiring

Use the [profile table](../sparklab_yam/config/README.md#choosing-a-profile)
to match each camera to its USB host. Standard YAM streams RGB from the Pi.
Gaze4Collab and depth-based grasping need all three cameras on workstation USB 3.

### Check a stream without starting the arms

Stop any active rig launch. In a sourced Jazzy terminal, choose one command.

```bash
# Pi RGB
ros2 launch sparklab_yam camera.launch.py

# Workstation RGB-D
ros2 launch sparklab_yam camera.launch.py camera_rig:="$PWD/src/sparklab_yam/config/cameras_gaze4collab.yaml"
```

For Pi capture, open a [client terminal](../../README.md#client-terminal).
For standalone workstation capture, use the same middleware as its launch.
Run `ros2 topic hz /cameras/top/color/image_raw` and repeat for `left_wrist`
and `right_wrist`. Check IDs visually and stop this launch before starting YAM.

## The camera node

Only [node.py](sparklab_cameras/node.py) opens the cameras during a launch.
A failed camera is logged and skipped locally. The managed Pi session
requires every configured camera. The workstation decodes
`/cameras/<id>/color/image_raw/compressed` to RGB, retaining timestamp and frame ID.

| Topic | Type | Content |
|---|---|---|
| `/cameras/<id>/color/image_raw` | `Image` `rgb8` | colour |
| `/cameras/<id>/depth/image_raw` | `Image` `16UC1` | depth in **mm**, 0 = no reading |
| `/cameras/<id>/{color,depth}/camera_info` | `CameraInfo` | intrinsics |
| `/cameras/<id>/points` | `PointCloud2` | xyz (m) + rgb, ≤ 10 Hz, only while something subscribes |

Depth and point clouds require `depth: true`. Aligned depth uses the same
pixel coordinates and intrinsics as color. The camera ID is the frame ID.

## Camera settings

Stop capture first. These tools access USB directly. Run them on the machine
with the cameras and a built camera package. The examples use workstation USB 3.

```bash
ros2 run sparklab_cameras apply_presets src/sparklab_yam/config/cameras_gaze4collab.yaml
ros2 run sparklab_cameras calibrate --serial 353322271147
```

The first command reloads saved RealSense JSON presets. The second lets you
tune exposure, white balance and gain for one serial. Save the selected
settings in the [profile](../sparklab_yam/config/README.md). Launch reapplies them.

## Intrinsics

Run `ros2 run sparklab_cameras export_intrinsics intrinsics.yaml`. Check the
output before replacing the rig calibration. For mount positions use the
[YAM extrinsics procedure](../sparklab_yam/README.md#calibrating-a-camera).
