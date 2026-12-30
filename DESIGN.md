# Design decisions and measurements

For commands, start with the [workspace guide](README.md). Measurements below
describe specific runs and hardware. Check the current launch and configuration
before using them as limits.

| Question | Section |
|---|---|
| Who owns the motors and what happens on disconnect? | [ROS 2](#ros-2) · [Drivers](#the-arm-drivers) · [Shutdown](#shutting-down-safely) |
| How do we map hand motion to joints? | [Teleoperation](#teleoperation) · [IK](#inverse-kinematics) · [GELLO](#the-gello-node) |
| Which calibration applies? | [Arm geometry](#the-arm-model) · [Cameras](#cameras) · [Calibration](#camera-calibration) |
| What affects policy behavior? | [Simulation](#the-isaac-twin) · [Rollout](#rollout-control) · [ABC](#the-abc-bridge) · [Throughput](#measured-on-this-rig) |
| How do the agents work? | [Harness](#the-agent-harness) · [cap-x](#cap-x-on-the-rig) · [Coding agent](#the-coding-agent) |
| What does the recorder save? | [Gaze](#gaze-recording-for-gaze4collab) · [GELLO](#recording-gello-teleop) · [Stretch](#stretch-4) |
| Who controls the mobile base? | [LinearBot](#linearbot) |

## ROS 2

Separate nodes isolate CAN timing from inference, camera capture and UI work.
Standard ROS messages allow inspection and replay without custom interface builds.
Drivers, cameras and Quest can start without importing LeRobot or torch.

| Graph | Router or middleware | Workstation role |
|---|---|---|
| Pi YAM and LinearBot | Workstation Zenoh on `127.0.0.1:7447` | Start the router, TF, Quest and clients |
| Stretch 4 | Selected robot's Zenoh router on port 7447 | Join as a Jazzy client |
| Isaac ROS twin | Bundled Humble DDS, domain 42 by default | Join from a compatible DDS environment |
| Isaac policy server | HTTP on 8081 | Use the `yam_ultra_sim` plugin |

RoboStack Jazzy supplies Python 3.12 on the workstation and ARM64 Pi. Mixing
the Humble overlay with Jazzy previously let remote arms start while local TF
and camera nodes failed to load `rmw_zenoh_cpp`. The supervisor resolves the
middleware and reserves the router port before connecting to the Pi. It refuses
to reuse an existing router that might belong to another rig.

The Pi arm and camera sessions use separate SSH connections and loopback ports
17447 and 17448. This keeps video out of the heartbeat queue. Both connections
still share bandwidth and power. The offline Pi can boot with substantial clock
skew, so the supervisors correct offsets above 100 ms before publishing.

## The arm drivers

| Failure mode | Design response |
|---|---|
| Inference held the GIL long enough for motor watchdog error `0xD` | One process per arm. Zero CAN adapter errors cannot rule out missed deadlines. |
| i2rt continued returning its last pose after a control thread died | Stop publishing state. The follower rejects state or images older than 0.5 s. |
| A large target can create a large position error | Clamp both the follower action and driver target against measured joints. This bounds target error, not speed. |
| A second session could start on the same CAN bus | The Pi verifies serials and link state and locks `~/linearbot-arms/arms.lock`. |
| Concurrent initialization competes for CPU | Compile FK before enabling motors. Start the right driver only after the left reaches rest and publishes state. |

**Copy measured arrays before interpolation.** `MotorChainRobot.get_joint_pos()`
returns a live array. Using it as a fixed ramp origin moved both arms in
about 0.65 s at up to 3 rad/s during a nominal 10 s ramp. `SimRobot` returned
a copy and hid the fault.

The driver owns startup, parking and hand guidance. Its ramps obey
`max_step` at 100 Hz and can run for twice `park_duration_s` to accommodate
tracking lag. The [current parameters](src/sparklab_yam/config/yam.yaml)
use 5 s. Startup ignores external commands during the ramp.

## Shutting down safely

i2rt closes by cutting torque. The driver first requests a folded zero pose.
A dead motor chain cannot perform that motion. A software shutdown or a lost
connection can therefore cause either movement or a drop.

- A driver fault, SSH EOF or 3 s without a heartbeat requests shutdown of
  both Pi drivers. Each arm has 60 s to signal readiness during startup.
- The workstation leaves SSH open during parking. Launch allows 30 s for
  local drivers and 35 s for the remote session before escalation.
- Signal handlers keep ROS usable until parking completes. Background clients
  must stop spinning before destroying the executor and node. Otherwise a
  shutdown can interrupt service calls or race an active callback.

## Teleoperation

Grip captures the headset yaw and the last commanded gripper pose. Turning
the head during a grip leaves the reference fixed. Using measured position
as the anchor accumulated tracking error on repeated presses.

After another controller moves the arm, the caller uses `seed()` to reset
the IK state. A background resync thread raced LeRobot startup. Direct
teleop reseeds on engagement changes and the recorder reseeds after parking.

The mapper discards hand motion beyond `pos_reach_limit` and
`rot_reach_limit`. Accumulated error at a joint stop caused oscillation.
Rotation gains other than one can leave a residual after curved motion
(about 23° in a 60° + 60° test at 1.5×). Regrip to realign.

## Inverse kinematics

[IKSolver](src/sparklab_yam/sparklab_yam/ik/solver.py) minimizes position and
orientation error together, weighting rotation at 0.1 m/rad. Each tick takes
one damped least-squares step.

- Damping increases below a smallest weighted singular value of 0.02.
  At joint 5 = 88°, a 1° twist moved no joint more than 0.7°.
- A joint crossing its limit is fixed there and the remaining joints solve
  again. With joint 5 at its stop, a further 15° twist cost 6 mm of position
  error versus 32 mm with post-solve clipping.
- The per-tick limit scales the entire step to preserve direction.
  Teleop bounds rotational lead below 0.6 rad, avoiding the 180° ambiguity.

The [retired solver](archive/README.md) split position and rotation and
pulled toward rest to prevent elbow flips. It introduced about 1 mm bias
and 3.7 mm lag on a 5 cm circle at 100 Hz. The coupled solver retained the
elbow bend even after a 0.45 m excursion beyond the workspace.

**Pose conventions matter.** Driver `DEFAULT_Q_REST` and park currently use
six zeros. The saved skills use `REST = [0, 0.5, 1.0, -1.0, 0, 0]`. At
that bent pose the wrist is 6 cm from the first joint axis and the elbow
21 cm behind the base. The smallest singular value is 0.012, so damping
slows lateral motion. Earlier measurements of that pose do not describe park.

## The arm model

The [model](src/sparklab_yam/sparklab_yam/model/README.md) derives from i2rt
v1.2.4. The physical elbow stops around 3.0 rad, so the joint 3 upper limit
is lower than upstream π. Keep MJCF and URDF consistent.

| Gripper | Mass | Finger length | Tip beyond `tool0` |
|---|---|---|---|
| Stock LINEAR_4310 | 0.553 kg | 8 cm | 1 cm |
| [Fin-ray](https://github.com/sparklabutah/YAM-iPhUMI) | 0.953 kg | 14.5 cm | 7.5 cm |

The long fingers returned on 2026-11-10. The grasp site stayed 0.1347 m out
so TF and wrist calibration would remain consistent. The coding agent adds
`FINGERTIPS`. The Isaac and cap-x models still represent stock fingers.
The longer hand adds 0.4 kg, obscures the wrist view and limits top-down
reach. Its 4 cm wide fingers also reduce clearance for handovers.

## Cameras

One node owns each USB device. Quest, recorders and policies subscribe to
the same frames. [Profiles](src/sparklab_yam/config/README.md) select the
capture host, resolution and depth mode.

### Wireless transport and power

Three uncompressed 424×240 RGB streams at 30 fps need about 220 Mbit/s before
overhead. On the lab network, JPEG quality 92 reduced queueing while preserving
the RGB topic names, timestamps and frame IDs. JPEG is lossy.

| Test | Observed result |
|---|---|
| Pi SDK capture over passive USB 2 cables, 30 s | 29.56–29.76 fps per camera, no sequence gaps |
| Raw RGB over Wi-Fi | 24.0–24.4 fps, 448–457 ms median frame age |
| JPEG with simulated arms, 10 s | 30.0–30.1 fps, 14 ms median age per view |

The Pi logged three undervoltage events in an initial combined test. In a
repeat, cameras alone reached 4.81 V and simulated arms alone 4.89 V without
warnings. Combined load reached a sampled 4.77 V and triggered a new warning
about 8 s in. Sampling can miss dips. These are Pi input readings. Battery
charge, voltage at the cameras and the cause of earlier CAN failures remain
unknown. [Power checks](HANDOVER_LINEARBOT.md#power-and-usb).

### RGB-D processing

- Aligned depth shares color intrinsics. Convert sensor units to millimeters
  (D435F 1 mm, D405 0.1 mm). Alignment cost 1.9 ms per wrist and 6.6 ms
  for the top camera in the workstation test.
- A D405 exposure sweep yielded 6 fps at 89.8 ms, 15 fps at 33 ms and
  30 fps at up to 16 ms. The 8 ms, gain 64 setting preserved board detail.
  Gain 96 began clipping and 128 lost the holes. Reload presets on startup
  because power loss resets them.
- At 720p, assigning bytes to `Image.data` cost about 90 ms. An
  `array.array("B")` took 0.1 ms. Build clouds in the capture node only
  for subscribers. Sampling every fourth pixel at up to 10 Hz cost
  0.45 ms per wrist and 0.9 ms for the top view.

## Camera calibration

The driver handles zero gravity because it owns CAN. Hand guidance zeros arm
kp, retains kd and leaves gripper gains unchanged. The long gripper needs
the correct mass before tuning. Floating uses gravity factors of 1.0.
Holding uses separate factors for friction and tracking.

The [calibration workflow](src/sparklab_yam/README.md#calibrating-a-camera)
pairs 100 Hz joint data with slower images. Capture requires less than 1 mm
and 0.2° of motion in 0.5 s. Rotate about at least two axes. Spread under 30°
produces a warning. OpenCV's Park solver recovered synthetic poses within
2 mm and 0.3° at 0.3 px noise. Rendered tests measured 1.1 mm and 0.28°.

**Dataset boundary, 2026-10-14.** Joint 4 was re-zeroed on both arms.
Earlier left readings were 0.0879 rad higher. The right shift was 0.0761 rad.
A 0.2–0.3 px board fit alongside 7.5 mm and 1.6° hand-eye error led to the
joint check. Fitting a −6.6° left offset reduced error to 1.7 mm and 0.28°.
After physical zeroing the fitted residuals were −1.3° left and −1.6° right.
Joint 5 stayed unchanged because its fitted offset was within 0.4°.

## The Quest bridge

WebXR requires a secure origin. The certificate includes local IP addresses
as subject alternative names. USB forwarding permits a localhost HTTP origin.
H.264 uses headset hardware decoding. The bridge retains slider settings so
a late-starting teleoperator can use the current values.

## The GELLO node

The [local leader launch](src/sparklab_gello/README.md) changes the arm gains
and starts its own drivers. `ArmGuard` keeps leader-specific checks out of
the driver shared with Quest and policies.

| Event | Driver behavior |
|---|---|
| Leader stops publishing or process dies | Hold the last target, which could still be one clamped step ahead |
| Exit ARMED with fresh state | Send measured position once to hold there |
| State is stale | Suppress the hold command because its target is unreliable |

The guard scales speed by elapsed time. Integrating from the previous target
lets the position controller correct tracking error. Starting every step
from measurement capped the lead at 0.01 rad at 1 rad/s and 100 Hz, yielding
only 0.1 Nm at the wrist with kp 10. The driver still limits target lead.

### Homing the leader

Move the leader to the measured follower pose using `sign` and `zero_deg`.
A fixed zero failed when the right arm started at −0.25 rad on joint 6.
Match the measured gripper as well. Simulation may start closed while real
grippers open after calibration.

A servo dropped goals written before torque enable during the 2026-10-29
test, leaving joint 1 off by 40°. Set present pose, enable, then write the
goal with capped speed. These are RAM writes. Calibration EEPROM stays intact.

### Leader hold

Optional hold locks after 1 s stillness. A 2° push releases it. A position
threshold avoids dependence on uncertain servo load estimates.

### The leader follows the arm while disarmed

Mirror mode keeps each leader within the 0.15 rad arming tolerance as the
follower moves. Its torque limit is 300/1000 compared with 500 for homing.
A 0.5° deadband suppresses wrist buzz. The leader goes limp while armed.

### The lever does not gate arming

The left lever stopped about 13° short and failed the original 0.2 tolerance.
The full-scale tolerance of 1.0 leaves gripper motion speed-limited separately.

### Removed feedback experiments

Force feedback used a clipped 0.05 rad gap. Servo resistance and coarse
motion made the leader hard to guide. Dither at ±0.65° produced at most
0.5° peak-to-peak motion. At ±1.5–5° the center drifted, including a
13° joint 5 excursion in 2 s. Both experiments were removed.

### Wrist gains and velocity feed-forward in teleop.launch.py

With zero velocity target, damping opposes motion. Approximate lag is
`kd/kp`. The 2026-11-10 hardware bags measured the following tracking delays.

| Joints | Original | GELLO tuning |
|---|---|---|
| 1–3 | 90–132 ms | 44–52 ms |
| 4 | 58 ms | 24–26 ms |
| 5 | 134–156 ms | 30–48 ms |
| 6 | 134–156 ms | 20–24 ms |

GELLO alone sets wrist kp to 25, keeps kd at 1.5 and uses a 0.15 rad
lead cap (3.75 Nm proportional term). At kp 10, grasp loads deflected joint
5 by 0.1–0.25 rad. A kd of 2.4 chattered in replay. With the selected gains,
left joint 6 velocity RMS at rest rose from 0.15 to 0.24 rad/s.

Feed-forward is capped at `kp * max_step / kd`, written under i2rt's command
lock and cleared after 50 ms of silence. Its torque contribution can equal
the position term at maximum lead. Other controllers retain their own defaults.

## The Isaac twin

The [Isaac guide](src/sparklab_sim/README.md) distinguishes full-scene
simulation from YAM's `sim:=true`, which substitutes arm drivers only.
The ROS twin supports existing ROS clients. The HTTP server gives LeRobot
a persistent scene without linking its Python process to Isaac.

- **Timing.** Isaac updates run on the main thread. Rendering the cameras
  together reduced observation time from about 116 ms to 40 ms. Reloading
  a scene sublayer took 0.04 s compared with 0.38 s for a stage reopen.
- **Reset.** All 49 demonstrations in the reference set started at zero.
  Carrying state between episodes produced a starting pose 44 standard
  deviations from the examples. The server parks on clean disconnect and
  after 45 s idle. It mirrors hardware target clamps.
- **Projection.** Twin `tool0` matched driver FK within 0.1 mm. Use intrinsics
  for the exact stream mode. The D405's 640×480 crop had fx 392, versus
  327 from scaling an 848×480 export.
- **Appearance.** Fit ambient, ceiling and window light against six table
  regions with fixed exposure. The mean error was 12/255. Repeat renders
  differed by about 0.8/255. Lighting was brighter on the right.
- **Fingers.** In the URDF, 0 is closed and −0.04695 m is open (9.4 cm
  total separation). Reversing this made the planner treat an open hand
  as closed. The corrected geometry reduced handover retreat from 8 to 5 cm.
- **Dynamics.** The twin uses force drives and motor peak torque limits.
  Mass-scaled drives made the wrist far too soft, and the imported effort
  limit of 1 clipped every joint. Disabling link gravity approximates
  compensation. A PhysX finger mimic constraint introduced 1.5 Nm at the
  wrist, enough to trip the 0.15 rad tracking limit. Prop masses use
  BEHAVIOR category estimates. Use contact physics for grasp tests.

## Rollout control

ROS callbacks queue requests for the policy thread. The model and robot
client share mutable state. A task switch discards queued actions, which
could otherwise run for 30 ticks (1.5 s at 20 Hz). Reset holds the robot
until a task or resume arrives. Interpolating home reduced peak speed from
about 4.5 to 0.9 rad/s. The [live interface](src/lerobot_robot_sparklab/lerobot_robot_sparklab/rollout/README.md)
distinguishes acknowledgment from motion completion.

## The ABC bridge

[ABC](src/abc_bridge/README.md) runs in its own environment because of its
torch 2.11 and CUDA 12.8 dependencies. The bridge implements its msgpack
array format. A deadline clock avoids adding per-step compute time to the
30 Hz interval.

| Decision | Evidence |
|---|---|
| Transfer absolute joint targets | Across 4,618 poses the two arm models differed by about +13.4 mm in Z (1–2 mm standard deviation) and 0° orientation. |
| Preserve gripper convention | Open examples started near 0.99. During bottle grasps the opening stalled around 0.3–0.5 as the action approached zero. |
| Crop top RGB to 4:3 | ABC expects 640×480. The D435's 43° vertical field still differs from the D405's 58°. |
| Keep zero noise as the reproducible default | On eight slow requests, zero noise gave 0.0006–0.002 rad/step. With random noise 1–15 of 50 draws produced action, sometimes on different arms. |
| Configure the start pose by checkpoint | GELLO demonstrations began near park, with joints 2 and 3 at 0.01 and 0.03 rad and gripper near 0.85. |
| Abort at 0.5 rad of joint lead | Typical acting steps were about 0.025 rad. Repeated driver clipping alone could continue a divergent episode. |
| Record immediately after the ramp | The first policy request precedes the operator's Enter confirmation. The recorder runs separately so the bridge can park before closing the bag. |

## The agent harness

The [harness](src/lerobot_robot_sparklab/lerobot_robot_sparklab/harness/README.md)
runs separately from a model that took about 21 GB and 90 s to reload in
the reference run. The agent proposes tasks or completion. A generation
counter discards decisions in flight when the operator stops the agent.
**Closing the page or losing the harness does not stop the current rollout.**

## cap-x on the rig

The [cap-x wrapper](scripts/capx_python.sh) combines the legacy Humble
interpreter with cap-x's Python 3.12 GPU packages. It sources `install/`.
Keep it separate from the Pi's Jazzy client environment. The launcher
prepares LIBERO defaults to avoid an interactive first import. The rig API
works around an upstream quaternion name collision in `move_relative`
that could raise after the arm moved.

### Perception and geometry

- `YamEnv` undistorts the D405 wrist views (k1 about −0.05). Fusion needs
  one resolution and a fixed camera count. Resample to 640×480 and scale
  intrinsics. The newest color frame lacked matching depth on 11–16% of
  reads. Keeping three frames of each stream lets the node select the
  newest matched pair.
- The model generator clips base spheres at the mounting face. They once
  extended 3 cm into the table. Approximate spheres can also overlap at
  park or in a known reachable fingers-down pose 0.3 m above the table.
  Inspect the excluded collision pairs printed by each rebuild.
- GraspGenX uses the generated open-hand `coll_mesh.obj` to reject candidates
  through the table. In a marker test, 19 of 20 candidates planned with
  the mesh versus 12 without it.
- Finger compliance makes width an unreliable grasp indicator. Check images
  after closing and again after lifting. The real gripper opens at 1.
  The [stock and fin-ray geometries](#the-arm-model) differ.

### Reach and tracking limits

With the stock gripper and a 10 cm approach and lift, top-down plans reached
0.12–0.46 m ahead and 0.44 m at 0.15 m lateral offset. Available object
height dropped from about 12 cm at 25–30 cm reach to 7 cm at 42 cm.
The fin-ray test range was 0.25–0.43 m.

**The planner limits grasps to 0.35 m.** A 0.48 m reach drew 14–16 Nm at
joint 2, above the recorded DM4340 continuous rating of 9 Nm. Model turns
can hold a pose for 30 s. Predicted shoulder torques at 0.28, 0.32, 0.36
and 0.40 m were 7.0, 8.4, 9.7 and 11.0 Nm. The limit applies to
`get_grasp_poses` and TAMP picks.

Full-speed playback with the heavier gripper caused 0.16 rad of shoulder
lag, exceeding the 0.15 rad guard. Changing `velocity_scale` left the
trajectory unchanged. Doubling the waypoint count at 40 Hz halved speed.

### Handover and lift

Wrist roll spans about ±120°. A fingers-down presentation left objects near
table height. A level giver rotated 60° from forward at a meeting point
0.30 m ahead of the bases' midpoint left a feasible level receiver grasp.
Tests at 30° or 0.22 m failed.

The final descent exempts fingers from table collisions. A 1.9 cm marker
grasp placed fitted spheres at −0.022 m against a −0.010 m planner table.
Replanning from there rejected every exit. `lift` reuses the 10 cm lift
planned with that grasp. It accepts initial deviation within the 0.15 rad
guard because closing against the table deflected the wrist about 0.05 rad.

## The coding agent

The [coding agent](src/coding_agent_sparklab/README.md) exposes joint-level
functions and calibrated images. The model inspects saved PNGs and can
reuse scripts indexed by skill front matter. Session files stay separate
from versioned skills. The prompt injects the interpreter, actual API
docstrings, transforms and current skill index at runtime.

The UI binds to localhost because browser access permits code execution.
Each CLI maintains its own conversation. Stop terminates descendants before
requesting park so a surviving script cannot keep issuing targets.

`ik` iterates the same solver as teleop. `command` uses a joint ramp limited
to 0.4 rad/s. If lag exceeds 0.15 rad it requests a hold at the measured
pose and raises. The API checks state age separately. These checks do not
provide the collision planning available in cap-x.

## Gaze recording for Gaze4Collab

Infra records gaze columns and clean images. The sibling study project owns
`real/record.sh`, participant layouts, the collection UI and `derive.py`.
Its [rollout](HANDOVER_LINEARBOT.md#gaze4collab-rollout) uses the workstation
RGB-D profile.

| Constraint | Implementation |
|---|---|
| Same demonstrations for both conditions | Derive `_hand` and `_gaze` after recording. Only the latter re-encodes top video. |
| No future gaze leakage | Frame k uses samples available by k. The drawn trail covers k−23 through k. The arrival gap threshold of 0.1 s is provisional. |
| Avoid missing-gaze episodes | A start requires a recent point. A 2026-11-12 stream failure went unnoticed for an entire episode. Mid-episode loss still needs monitoring. |
| Preserve image coordinates | Only the top pixel is populated. Unmapped wrist and face coordinates remain −1. |
| Keep the operator blind to layouts | The workstation shows a QR code. The phone shows the layout and uses the recorder topics. A second keyboard listener caused duplicate X11 events. |
| Avoid accidental toggles | The keyed phone page ignores taps within 1 s and cannot quit the recorder. Port 8770 avoids Foxglove's 8765. |
| Keep capture responsive | On the reference video, x264 veryfast CRF 23 cost 0.27 CPU-s/s versus 1.14 for SVT-AV1 at similar sizes (0.54 vs 0.59 MB/s). The Aria viewer added load. |

The study shell uses job control so background ROS and Aria processes receive
SIGINT as independent groups. Inherited ignored signals once blocked shutdown
and derivation for 37 minutes.

## Recording GELLO teleop

GELLO owns arm commands. The observer uses `command_arms=false`, records
the latest command with the driver's clamp and skips parking between
episodes. Parking while armed would leave the leader out of sync when
the driver resumed accepting targets.

## Stretch 4

The workstation uses Jazzy and connects to the selected main computer's Zenoh
router. The original test used workstation rmw_zenoh 0.2.11 and robot 0.2.9.
HRC1's Jetson is a separate inference computer. Its SSH jump through the main
computer preserves the factory internal route. See the
[fleet and network guide](src/lerobot_robot_sparklab/README.md#stretch-4).

### Observation timing

The 2026-11-30 Wi-Fi test measured these simultaneous source streams.
These are historical capture sizes, distinct from the resized dataset views.

| Stream | Source | Rate | Throughput |
|---|---|---|---|
| Gripper | 640×400 | 30 Hz | 1.8 MB/s |
| Head fisheye | 1920×1200 | 30 Hz | 9.2 MB/s |
| Head center | 4032×3040 | 10 Hz | 18.6 MB/s |

No drops were observed in that run. Wi-Fi added roughly 75–100 ms with
about 50 ms clock uncertainty. Center images arrived about 0.2 s after
capture. If bandwidth is limited, examine the center stream first.

Matching every field to the slowest camera repeated each state three times
in a 30 fps dataset. Instead each row is anchored 0.3 s behind the newest
100 Hz joint state. Matching uses robot timestamps. Freshness uses local
arrival time because the clocks may differ.

The gamepad drives `stretch_driver` directly through `/joy`. There is no
complete command stream to replay. The action label is measured state 0.1 s
later, equivalent to `state[t+3]` at 30 fps.

### Quest control

The robot-side node sends joint and base velocities through the driver in
navigation mode. It sends zeros when input or joint state goes stale because
the driver lacks a velocity timeout. Clutch heading is captured at grip
time so turning the head does not change a held target.

Whole-body differential IK uses eight joints for a six-axis twist. A
secondary heading task makes sideways motion a strafe and leaves yaw to
the wrist. Holding base position instead produced unwanted turns. Copy
the Pinocchio `forward()` result before latching it because the next call
overwrites the same buffer.

## LinearBot

The vendor `flow_base_controller.py` owns the wheels, rail brake, switches
and gamepad override. The workstation bridge uses direct RPC. The vendor
client's background resend could keep motion active after an upstream link
failure. The bridge stops forwarding commands older than 0.25 s.

The installed i2rt 0.0.1 server expects normalized values and scales them
by its own velocity limits. Newer APIs may accept physical units. Verify
the server version, axis signs and rail behavior before hardware use.
[Mobile launch](src/sparklab_yam/README.md#linearbot).

## Two rules plugin discovery depends on

LeRobot imports installed packages beginning with `lerobot_robot_`.
The package `__init__.py` must export each robot and teleoperator alongside
its config class. A missing export can produce `Could not locate device class`.

## Measured on this rig

| Symptom | Evidence and decision |
|---|---|
| Slow or inaccurate inference | Forcing float16 AMP over bfloat16 degraded actions and throughput. Use the checkpoint's `config.json`. |
| Slow physical motion | A policy step corresponds to one recorded frame. CPU pinning to cores 0–5 reduced a 30 Hz loop to ~4 Hz. Try disabling Foxglove display first. |
| Preprocessing overhead | Image preprocessing took 12.5 ms per tick. Skipping it between chunks degraded policy behavior and was reverted. |
| Dropped chunks | Real-time inference needs `n_action_steps / fps` greater than inference time. Synchronous inference paused about 275 ms per 30 ticks. |
| Wrong wrist inputs | Checkpoints can use `left` and `right` instead of `left_wrist` and `right_wrist`. The [rollout script](scripts/rollout.sh) selects the rename map. |

Run [offline analysis](scripts/README.md#diagnose-a-rollout) before attributing
an error to motor tracking.

## Removed in the ROS 2 migration

| Previous interface | Replacement |
|---|---|
| Portal `arm_server` and `arm_client` | One ROS driver per arm |
| WebSocket relay and `XRFrameClient` | Quest bridge topics |
| `sparklab-rollout-ctl` | ROS topics and services |
| Single-arm scripts, `pure_sim.py` and `--robot.sim` | Teleop hand selection and launch-time `sim:=true` |
| Rerun pose viewer and `cameras/streaming.py` | TF and ROS image viewers |
| Recorder-specific DAgger hooks | B/Y from `/quest/<arm>/joy` in `record_manual` |

The unused gripper flip and force haptics were removed. Gripper effort is
available in joint states if force feedback is revisited.
