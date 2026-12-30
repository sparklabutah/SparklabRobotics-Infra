# Quest headset bridge

## Running

1. On the workstation, run `./scripts/make_certs.sh` once from the repository
   root. The bridge reads `cert.pem` and `key.pem` there.
2. Start the [YAM launch](../sparklab_yam/README.md#starting-the-rig) or the
   [Stretch bridge](../lerobot_robot_sparklab/README.md#with-the-quest).
3. Open `https://<workstation-LAN-IP>:8443/` in the headset browser. On the
   lab LAN the workstation address is `10.195.64.140`. Verify the certificate
   and enter VR. No headset app is required.

Without a readable certificate pair the bridge serves HTTP. For USB development
with that mode, run `adb reverse tcp:8443 tcp:8443` and open `http://localhost:8443`.

[bridge.py](sparklab_quest/bridge.py) serves the page and camera video.
[input.py](sparklab_quest/input.py) exposes controller state.
[pose_mapping.py](sparklab_quest/pose_mapping.py) maps clutch motion to targets.

## Topics

| Topic | Type | Content |
|---|---|---|
| `/quest/head/pose` | `PoseStamped` | headset pose |
| `/quest/<arm>/pose` | `PoseStamped` | controller pose, at your wrist |
| `/quest/<arm>/joy` | `Joy` | Pressed flags and analog values (0–1). Stick axes 10 and 11 range from −1 to 1. |
| `/quest/settings` | `String` | JSON of the page's sliders |
| `/quest/<arm>/haptic` | `Float32` | vibration strength 0..1, from teleop |
| `/quest/<arm>/engaged` | `Bool` | clutch held, from teleop |

The frame is `quest`: Y up, −Z the way you faced when entering VR, origin on the
floor. Quaternions are `[x, y, z, w]`.

| button | index | teleop uses it for |
|---|---|---|
| `TRIGGER` | 0 | gripper |
| `GRIP` | 1 | clutch |
| `THUMBSTICK` | 3 | send the arm home |
| `A_X` | 4 | precision mode |
| `B_Y` | 5 | Enable or disable YAM teleop, or toggle recording |

## Read controller state

Use `left` or `right` for `<arm>`. Ignore poses older than 0.2 s.

```python
from sparklab_quest import buttons
from sparklab_quest.input import QuestInput

quest = QuestInput(node)               # subscribes on your node
ctrl = quest.controller("right")       # None until the first pose arrives
if ctrl and ctrl.age_s < buttons.XR_FRAME_STALE_TIMEOUT_S:
    holding = buttons.pressed(ctrl.buttons, buttons.GRIP)
    squeeze = buttons.value(ctrl.axes, buttons.TRIGGER)
```
