# YAM rig configuration

## Choosing a profile

| File | USB host | Streams at 30 fps |
|---|---|---|
| [cameras_pi05.yaml](cameras_pi05.yaml) | LinearBot Pi, passive cables and USB 2 hub | Three 424×240 RGB views, JPEG quality 92 over Wi-Fi |
| [cameras_gaze4collab.yaml](cameras_gaze4collab.yaml) | Workstation USB 3 | Aligned RGB-D, sizes below |
| [cameras.yaml](cameras.yaml) | Workstation | Compatibility link to the RGB-D profile for GELLO and simulation |
| [Wrist pair](cameras_pi05_wrist.yaml) and [top](cameras_pi05_top.yaml) | Legacy split wiring | Only the cameras named in each file |

YAM, LinearBot, camera-only launch and the LeRobot follower default to the Pi
profile. The `host` field selects capture on remote launches. Local YAM
launches always capture locally. Quest uses `camera_rig` unless `quest_rig`
overrides it. Set `jpeg_quality: 0` for raw Pi transport only if bandwidth permits.

## Gaze4Collab RGB-D profile

| id | serial | model | capture |
|---|---|---|---|
| `left_wrist` | 353322271147 | D405 | 640×480 @ 30 |
| `right_wrist` | 323622272781 | D405 | 640×480 @ 30 |
| `top` | 243322071190 | D435F | 1280×720 @ 30 |

The [study launcher](../../../HANDOVER_LINEARBOT.md#gaze4collab-rollout)
selects this profile automatically. For manual use, append
`camera_rig:="$PWD/src/sparklab_yam/config/cameras_gaze4collab.yaml"` to the
YAM launch and `--robot.camera_rig=cameras_gaze4collab.yaml` to LeRobot.

## Replacing a camera

1. Stop camera processes. Update `serial` in **each profile that uses the unit**.
   Keep IDs stable. They determine `/cameras/<id>` and `observation.images.<id>`.
2. Set `width`, `height` and `fps`. `crop_height` keeps the specified number
   of centered rows. `depth: false` disables depth and clouds.
3. Set `advanced_json` to an adjacent preset such as `hand_default.json` or
   `thirdperson_default.json`, or specify `exposure`, `white_balance` and `gain`.
4. [Export intrinsics](../../sparklab_cameras/README.md#intrinsics), verify
   wrist sides visually and [recalibrate](../README.md#calibrating-a-camera)
   after any mount change.

[yam.yaml](yam.yaml) holds driver, teleop and board parameters.
[extrinsics.yaml](extrinsics.yaml) supplies static transforms.
[intrinsics.yaml](intrinsics.yaml) stores the exported camera calibration.
