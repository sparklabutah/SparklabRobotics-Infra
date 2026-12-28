# Design notes

Why things are the way they are. The READMEs say *what* is where; this file
keeps the reasons and measurements, so decisions aren't re-argued or quietly
undone. You don't need any of it to run the robot.

## The big picture

**Why ROS 2.** Every part — arms, cameras, headset, policy — is a separate
process that publishes and subscribes. Any of them can be restarted,
replaced or inspected (`ros2 topic echo`) without touching the others.

**Jazzy on both hosts.** RoboStack provides Python 3.12 for the workstation
and ARM64 Pi. The workstation's LeRobot plugins load torch and ROS in one
process, so its conda `lib/` comes first on `LD_LIBRARY_PATH`. System SSH
uses its own libraries. The legacy Humble overlay has a different ABI.

**Transport.** The workstation starts a loopback Zenoh router and reverse
forwards a Pi loopback port over SSH. This keeps RGB-D traffic on the
workstation and the motor control loops near the CAN adapters. The Pi checks
adapter serials and holds an exclusive lock. Staggering driver startup and
compiling FK before enabling motors reduces startup contention. The supervisor
requests shutdown on heartbeat loss or a driver fault. A dead motor chain
cannot execute a park, so software shutdown cannot guarantee a parked arm.

**Package split.** The ROS packages (`sparklab_yam`, `sparklab_quest`,
`sparklab_cameras`) never import LeRobot, so they start in a second and never
load torch. That is why the teleop logic (`QuestTeleop`) lives in
`sparklab_yam` and LeRobot's teleoperator is a thin wrapper. `sparklab_sim`
runs on Isaac's Python, which has neither ROS nor LeRobot, so the rule there is
mechanical: nothing in it may import either. It reads the shared model files by
path instead.

**Standard messages only.** Custom `.msg` types need a C++ build step; every
topic here fits standard types. The two JSON-in-a-string topics
(`/quest/settings`, `/rollout/status`) are UI payloads only the UI reads.

## The arm drivers

**One process per arm.** i2rt's CAN thread must send within each motor's
watchdog window. When it shared a process (and Python's GIL) with policy
inference, it got starved and the motors reported `loss communication` (0xD)
mid-run, while every CAN error counter read zero — the wire was fine, the
frames just weren't sent in time. `scripts/can_health.sh` reads Pi counters.
Zero adapter errors alone cannot establish the cause of a motor watchdog trip.

**Two clamps.** The driver clamps every command to `max_step` from the measured
pose, so nothing — not even a typo in `ros2 topic pub` — can jump an arm. The
LeRobot robot clamps the same way first, so the action it records is the one
the arm actually got.

**Silence means dead.** When i2rt's control loop dies, `get_joint_pos()` keeps
returning the last pose, so the arm *looks* fine while ignoring commands. So the
driver stops publishing `joint_states` the moment the loop dies, and clients
refuse joint states older than 0.5 s.

**Parking.** i2rt's `close()` cuts torque wherever the arm is, so the driver
first ramps every joint to zero — the folded park pose, where every recorded
episode starts. It parks on its own shutdown because nothing else can if its
process is killed.

**Rest on start** (`rest_on_start`). The driver, the one process always there,
can ramp its arm to the rest pose when it starts, so every session begins from
the same pose, ready for teleop. The startup ramp and park share one lock: a
park asked for mid-ramp waits for it rather than interleaving its commands.

**Ramps lead the arm by at most `max_step`.** The driver's own ramps were the one
path that skipped the `max_step` clamp every client command gets; now each ramp
command is clamped to `max_step` from the measured pose, eased in and out at
100 Hz, and the ramp runs until the arm arrives or twice `park_duration_s` passes.

**i2rt hands out its live joint array.** `MotorChainRobot.get_joint_pos()` returns
its own state array, not a copy, and `np.asarray` does not copy it either. The
startup ramp wrote the rest pose into that array for its target, so its start,
read a moment later, was often the target too, and it commanded the target from
the first tick. On the rig (2026-11-10) the arms first jumped there; with the
clamp, a bag showed both reaching the rest pose in about 0.65 s at up to 3 rad/s,
against a 10 s ramp. i2rt's `SimRobot` returns a copy, so no simulated test saw it.
The driver now copies wherever it keeps or edits that array.

## Teleoperation

**Forward is where you're facing.** Each time you press grip, the mapping takes
the headset's current heading, so pushing "forward" moves the arm away from you
even after you turn around. Only yaw is used, and turning your head mid-grip
changes nothing until the next press.

**Grip re-anchors every time**, on the arm's last *commanded* pose, not its
measured one. The measured pose lags by a slightly different amount each time,
so anchoring on it made the arm drift on every press. A background re-sync
thread was tried and removed: it raced LeRobot's startup and tangled the
teleop with the robot. Now whoever moves the arms by other means calls
`seed()` (the teleop node after arm/disarm, `record_manual` after parking).

**Reach limits absorb extra motion.** The target can't run more than
`pos_reach_limit` / `rot_reach_limit` ahead of the arm; extra hand motion is
dropped, like a mouse at the edge of the screen. Without this, pushing past a
joint stop built up a huge error that made the arm shake at full speed, and
twisting far enough snapped the wrist round the other way. The cost: dropped
motion is gone, and with a rotation gain ≠ 1 curved hand paths don't map
exactly (a 60°+60° loop at 1.5× leaves ~23°). Re-gripping realigns.

## Inverse kinematics

One damped least-squares step per tick on the whole 6-D error: every joint works
on position and orientation together, orientation weighted at 0.1 m per radian.
`solve()` never fails or freezes. Three edge cases:

1. **Singularities**, shoulder or wrist (joint 5 near ±90°): damping grows as
   the Jacobian's smallest singular value falls below 0.02, so steps stay
   bounded. A 1° twist at joint 5 = 88° moves no joint more than 0.7°.
2. **Joint limits**: a joint the step would push past its limit is pinned there
   and the rest re-solve, so the shoulder and elbow make up what a stopped wrist
   cannot. With joint 5 at its stop and 15° more twist asked, the tool gives up
   6 mm; clamping after an unconstrained step gave up 32 mm.
3. **The per-tick cap** shrinks the whole step, not each joint, so the tool
   keeps its direction while the joints are rate-limited.

**The rest pose `[0, 0.5, 1.0, -1.0, 0, 0]`** (`DEFAULT_Q_REST`: where the drivers ramp
the arms on start with `rest_on_start`, the teleop's HOME and stow target, the IK seed) is compact but near the shoulder singularity: the wrist is 6 cm
from joint 1's axis and the elbow 21 cm behind the base. Sideways motion from
there is damped (smallest singular value 0.012), and an engaged controller buzzes
faintly at about 0.18.

**There is no antipode hold.** Near 180° of orientation error the shortest-way
rotation flips with tremor. The clutch's `rot_reach_limit` keeps teleop's error
under 0.6 rad of the commanded pose the step starts from, so it cannot get there.

**Replaced: the decoupled solver** (`archive/decoupled_ik.py`, until
2026-11-10). Joints 1–3 solved position at a forearm point, 4–6 orientation,
each alone. It never moved the shoulder for a twist, but it could not trade
between the groups: at a wrist limit the error just stayed. Its pull toward
rest, which kept the elbow from flipping, also left about 1 mm of bias and
3.7 mm of lag on a 5 cm circle at 100 Hz, where the full step tracks exactly.
Taken 0.45 m past the workspace and back, the full step keeps the elbow's bend
without that pull. Its wrist hold past 126° was the antipode guard above, which
`rot_reach_limit` has made unreachable since it was added.

## The arm model

Copied byte-for-byte from i2rt v1.2.4, with one deliberate change: joint 3's
upper limit is **3.0 rad**, not π, because this rig's elbow hits its stop
around 3.0. Wrong limits fail silently both ways — too tight is an invisible
wall, too loose grinds into the stop — so after any i2rt upgrade run
`python -m sparklab_yam.model.kinematics`. Meshes don't affect kinematics.

## Cameras

**One owner.** A RealSense can only be opened by one process. The old setup had
the headset relay and the recorder each opening them, so recording meant
turning off the headset video. Now the camera node owns them and everyone
subscribes.

**Depth.** Every camera also publishes depth, aligned to its colour image, so
one pixel means the same point in both and one set of intrinsics serves both.
Alignment costs 1.9 ms per wrist frame and 6.6 ms per top frame. Depth is
converted to millimetres (ROS's convention for 16-bit depth) because the
cameras disagree on units: 1 mm on the D435F, 0.1 mm on the D405s. All three
sustain colour + depth at full rate, the D405s even on USB 2.1.

**Wrist exposure: 8 ms at gain 64.** A D405's frame rate drops to fit its
exposure. Streaming both wrists together on 2026-11-12, `hand_default.json`'s
original 89.8 ms gave 6 fps and blew out the white board; 33 ms gave 15 fps,
and anything up to 16 ms held 30 fps with no skipped frames. Brightness follows
exposure × gain: 8 ms at gain 64 (63/77 of 255) keeps the board's holes, while
gain 96 starts to clip them and 128 loses them. A short exposure is the point:
under auto-exposure the wrists recorded at about 30 ms, which smeared every
frame of a fast arm move, and the darker right wrist dropped to 15 fps.
A preset lives in the camera's memory only until it loses power: after the
rig rebooted, all three cameras were silently back on auto-exposure because
nobody had rerun `apply_presets`. So the camera node now loads every preset as
it starts, before opening the camera.

**Image speed.** Assigning `bytes` to `Image.data` takes ~90 ms for a 720p
frame (rclpy copies it element by element) and capped the top camera near
4 Hz. Assigning an `array.array('B')` takes 0.1 ms; with it all three cameras
run at full rate (30/15/30 Hz, ≤ 3 ms latency) on the default DDS. CycloneDDS
was no better.

**Point clouds in the camera node.** The node already holds each aligned frame,
so building a cloud there costs 0.45 ms (wrist) / 0.9 ms (top); a separate
`depth_image_proc` node would add a dependency and a second copy of every image.
Every 4th pixel at ≤ 10 Hz keeps a cloud at 0.3 / 0.9 MB, light enough for
Foxglove over a laptop link, and nothing is built unless someone subscribes, so
recording is unaffected. TF is rooted at `left_base` because the top camera was
calibrated against the left arm; `right_base` hangs off it through the top camera.

## Camera calibration

**Zero gravity is a driver service**, because only the driver may touch the
motors. While it's on, the driver ignores commands, so a forgotten teleop can't
fight the person moving the arm. Turning it off holds the arm where it is — no
ramp anywhere.

**Zero gravity follows Raiden's tested recipe**, after i2rt's own mode let the
arm fall: arm kp to 0 with kd kept (a released arm can't run away), the
gripper's gains untouched, and the gravity factor at 1.0 while floating. The
real culprit was mass: the long gripper weighed 0.953 kg (Raiden's `arms.json`), but
i2rt models the stock 0.553 kg one. The holding factors stay separate, since
they also cancel friction and tracking error under kp. The stock gripper used i2rt's
mass and factors; with the long gripper back (see [cap-x on the rig](#cap-x-on-the-rig)),
the drivers use 0.953 kg and the factors tuned for it again.

**The left arm's joint 4 zero was 5–7° off.** Hand-eye calibration stalled at
7.5 mm / 1.6° with a 0.2–0.3 px board fit, so the camera was fine; a fitted
joint-4 offset of −6.6° brought it to 1.7 mm / 0.28°. With the gripper held
level it read +5.04°, so motor 4 on `can_left` was re-zeroed there on
2026-10-14 (shift 0.0879 rad): left joint 4 recorded before then reads 0.0879
rad higher. Joint 5 read −3.4° in that by-eye pose but the fit put it within
0.4°, so it was left alone. Recalibrating then gave 4.0 mm / 0.61°, with −1.3°
still fitted on joint 4; even with joints 2–5 free, ~3 px remain against a
0.25 px board fit — the arm's own accuracy. The right arm's joint 4 read +4.36°
with its gripper level, the same way, and was re-zeroed there the same day
(shift 0.0761 rad). Both arms erring alike points at how they were zeroed.
Calibrating afterwards still fitted −1.3° (left) and −1.6° (right) on joint 4:
a phone level on the gripper lands ~1.5° short of the model's zero.

**Captures need a still arm.** The arm pose (100 Hz) and the image (15–30 Hz,
tens of ms late) are matched by timestamp, so motion during a capture becomes
calibration error. The node refuses unless the gripper moved less than 1 mm and
0.2° in the last half second.

**How the error is measured.** The board never moves (on the table, or on the
gripper), so every capture should predict the same board pose through the
answer. The spread of those predictions (mm, °) and the reprojection error (px)
say how well the answer fits. Hand-eye calibration needs rotation about at
least two different axes, hence the warning below 30° of rotation spread.

Solved with OpenCV's Park method. Checked on synthetic captures with 0.3 px
noise (within 2 mm / 0.3°) and end to end against the sim arm with a rendered
camera (1.1 mm / 0.28°).

## The Quest bridge

**HTTPS with the right certificate.** The headset only allows VR on secure
pages, and it rejects certificates without a `subjectAltName` outright — which
a plain `openssl req -x509` produces. `make_certs.sh` puts every local IP in
it, so one cert works on the LAN, the campus network and a USB tunnel.

**H.264 video**, because the Quest decodes it in hardware; VP8 is software.

**Settings are latched.** The page sends its slider values when it connects.
Publishing them as a latched topic means a teleop that starts later still gets
them.

## The GELLO node

GELLO is an absolute leader: unlike Quest's clutch, which re-anchors on every
grip, it commands wherever the operator's hand is. Following it on start-up,
after a fault or after a restart is a jump, so the node starts DISARMED and
arms only on an explicit request whose next reading matches the measured pose.

**The guard lives in the node, not the driver.** In the pre-ROS stack it lived
in `arm_server`, the one process that outlived a crashed client. Here that
would be the driver, which Quest teleop shares; the node carries the same
`ArmGuard` instead. What that gives up: if the node is killed while ARMED,
nothing re-commands a hold, and the driver keeps its last target. Because the
driver clamps every command to `max_step` from the measured pose, that target
is at most one step (0.133–0.15 rad) from where the arm was, so the arm stops
there rather than running on. A driver-side command timeout would move that
stop to the measured pose; it was left out to keep the driver unchanged for
Quest, and is the first thing to add if that step matters on hardware.

**Three different stops.** Not publishing leaves the driver on its last target.
Leaving ARMED publishes the measured pose once, which is a hold where the arm
is. A hold is never built from stale `joint_states`: a pose the driver stopped
reporting is not where the arm is.

**Rate limits are per second, not per message.** The driver's `max_step` is
per message, so its speed bound scales with the publish rate (0.133 rad × 100 Hz
is ~13 rad/s on paper, not a measured speed). The guard scales each step by
elapsed time, and also rate-limits the gripper, which the driver only clips to
0..1.

**Steps start from the previous command, not the measured pose.** The first
version stepped from the measured pose, so a target never led the arm by more
than one step (0.01 rad at 1 rad/s and 100 Hz). Against i2rt's YAM gains
(kp 80/80/80/40/10/10) that is 0.8 Nm at the base and 0.1 Nm at the wrist: on
the real arm (2026-10-29) the base did not move and other joints crept.
The kinematic sim tracks exactly, so it never showed. A lagging or blocked joint
now sees the full error, up to the driver's `max_step`, as in i2rt's
`minimum_gello` and robots_realtime, which forward the leader pose unlimited.

**Second finger in sim.** i2rt's `SimRobot` writes `qpos[:7]` and runs only
kinematics, so the LINEAR_4310's second finger, coupled by a joint equality
that only `mj_step` enforces, never moved. The sim driver solves that joint
from the model's own equality after every command; hardware is untouched.

### Homing the leader

Posing the leader by hand to within 0.15 rad of a folded arm is slow, so the
node drives the leader there itself, as robots_realtime's `GelloLeaderAgent`
does with `drive_to_zero`. i2rt's `minimum_gello` instead ramps the follower to
the leader on a button press; that moves the real arm toward an arbitrary pose,
so the leader moves instead and the arm check stays as it was.

The target is the arm's measured pose mapped back through `zero_deg` and `sign`,
not the leader's own calibrated zero, which is up to 5 deg away and would eat
into the arm tolerance. It was YAM zero until 2026-10-30, when the real right
arm started with j6 at -0.25 rad: arming was refused until the arm was parked,
and the park closed the gripper under a lever homed open. The leader
driver's `drive_to_config` is not used because it leaves `Goal_Velocity` at its
power-up 0, the servo's maximum speed; homing caps it instead.

On this unit (2026-10-29) a `Goal_Position` written while torque was off was
dropped on enable: j1 sat 40 deg off with zero load, at full torque limit. The
first homing version wrote the goal first and passed only because the leader
started near zero. Homing now writes the present pose, enables, then writes the
goal. Goal, speed and torque limit are RAM registers, so homing writes no EEPROM.

The lever is homed too. It is free when unpowered and read 0.72, untouched,
after the wrist homed, so `~/arm` refused on the gripper. Its target is the
arm's measured gripper, not a constant: a sim arm starts closed, the real arm
open (1.0 after its gripper self-calibration, 2026-10-29).

### Leader hold

The leader hold in the robots_realtime GIF is the driver's `start_arm_hold`:
torque on at the pose, released when a joint's current rises above a sampled
baseline. Here the release is a 2 deg push read from the position the node
already polls, so there is no current baseline to sample or threshold to tune,
and no extra bus read per tick.

### The leader follows the arm while disarmed

Arming needs the leader within 0.15 rad of the arm on every joint. Homed once at
start-up and then free, it drifts off whenever the arm moves without it: a policy
run, a disarm, a park. So while DISARMED the node servos the leader to the arm's
measured pose; arming always finds them matched, and an operator can take over a
running policy without a jump. The torque limit is 300 of 1000, under homing's
500, so a hand overrides it. By the dither measurements below, the P term then
leaves it within about a degree, inside the arming tolerance. The goal is
rewritten only past 0.5 deg, so the left wrist's ~7 mrad buzz is not echoed into
the leader, and `hold` is skipped while mirroring.

Cutting a following leader's torque drops it under gravity, so at shutdown the
node first folds it to YAM zero, where the drivers park the arms, through
`home()`, and releases it there.

### The lever does not gate arming

The left lever cannot be servoed closer than ~13 deg to closed: homing ended
13.4 deg off and mirroring left it 0.228 short of a closed gripper (2026-11-10),
so every arm request was refused against `gripper_arm_tol` 0.2. A lever mismatch
only moves the gripper, at `max_gripper_speed`, so the tolerance is now 1.0, the
whole range. The joints keep `arm_tol`; a joint mismatch would swing the arm.

### Force feedback while armed: tried and removed

On 2026-11-10 the armed leader was servoed, at the mirror torque, to the arm's
measured pose plus the leader-arm gap clipped to 0.05 rad per joint, so it moved
freely near the arm and was pulled back past that. On the rig it felt like high
friction and made teleop harder: inside the deadband the goal tracked the leader
in 0.5 deg steps, and powered servos resist being back-driven, so the leader now
goes limp once ARMED. Powering a joint only while it is past the deadband was
not tried.

### Leader dither: tried and removed

robots_realtime enables the leader driver's stiction-breaking dither by default.
On this unit (5.5 V supply, 2026-10-29, hands off) it does not work: at its
±0.65 deg the joints moved 0–0.5 deg p2p for any torque limit up to 300, since
the P term on a 7-tick error stays far below the limit. At ±1.5–5 deg they
walked instead of oscillating (j5 -13 deg in 2 s): the dither re-centres on the
present pose every tick, so stiction ratchets it one way, and an armed follower
would drift with it. The driver also rewrites `P_Coefficient` in unlocked EEPROM.

### Wrist gains and velocity feed-forward in teleop.launch.py

i2rt sends every position target with a target velocity of zero, so each
motor's kd term brakes all motion, and a joint trails a moving target by about
kd/kp: 62 ms on j1–3 (kp 80, kd 5), 37 ms on j4, 150 ms on j5/j6 (kp 10, kd 1.5).
A GELLO bag on the real arms (2026-11-10) measured 90–132 ms on j1–3, 58 ms on
j4 and 134–156 ms on j5/j6, with static error under 0.025 rad. Before that
(2026-10-30) the launch doubled j5/j6 `max_step` to 0.3 rather than raise
i2rt's kp, which every client would have inherited; `kp` is now a driver
parameter, set per launch.

The launch turns on `velocity_feedforward`, so kd damps the arm's lag behind
the GELLO rather than its motion. The bag, replayed through the driver's clamp
and feed-forward into a MuJoCo model of the arm (joint damping 2/1/2/1/0.5/0
N·m·s/rad and armature fitted on the left arm, checked on the right), predicted
24–42 ms on j1–3 and 10 ms on j6. A second bag the same day measured 44–52 ms
on j1–3, 24–26 ms on j4, 30–48 ms on j5 and 20–24 ms on j6. The rest on j1–3 is
mostly gearbox drag, which feed-forward does not cancel.

- **Capped at kp·max_step/kd**, so it adds at most the torque the `max_step`
  lead already allows: a command's worst-case torque at most doubles.
- **Opt-in.** Quest teleop, ABC, LeRobot, capx and the coding agent publish
  `arm/command` at their own rates and have not been measured with it.
- **Written under i2rt's command lock**, not through `command_joint_state`,
  which installs an all-zero command, gains included, before taking its lock.
- **Dropped 50 ms after the commands stop**, so a disarmed arm settles on its
  last target rather than kd·v/kp off it.
- **Wrist kp 25, kd still 1.5, `max_step` back to 0.15.** At kp 10, j5 bent
  0.1–0.25 rad under grasp loads. kd 2.4 (the same damping ratio) gained nothing
  in the replay and, without armature, chattered at the 7 Nm limit; the left
  wrist already buzzes near 48 Hz at kd 1.5. A 0.15 rad lead at kp 25 is
  3.75 Nm, about the old 0.3 × 10. Afterwards left j6's buzz at rest rose a
  little (velocity rms 0.15 → 0.24 rad/s, 4.6 mrad peak to peak).

## Shutting down safely

**Signals.** By default, Ctrl-C makes rclpy shut ROS down immediately — after
which the teleop can't send the arms home and LeRobot can't ask the drivers to
park. So every process here handles Ctrl-C itself and ignores a second Ctrl-C
while parking. The launch files give the drivers 30 s (instead of 5) before
escalating, because parking takes `park_duration_s` (10 s on the rig) and up to
twice that when an arm lags its ramp. A background job starts with Ctrl-C
ignored, so the nodes re-enable it explicitly.

**Background spinning.** In Humble, shutting an executor down while another
thread is spinning it crashes the process ("terminate called without an active
exception"). Background spinners loop on `spin_once` and are joined first; an
`atexit` hook does the same if a process dies with one still running.

## The Isaac twin

**Poses, not physics.** The policy reads images and joint angles and outputs
joint angles; nothing asks the sim for forces. Skipping dynamics also skips
tuning friction and gains that no recording could tell us. A policy can
"grasp" through the box — good for checking actions are sane, not for judging
grasps.

**A separate robot type.** `sim:=true` on the launch only fakes the arms; the
cameras stay real. A policy without hardware needs *rendered* cameras, hence
`yam_ultra_sim`. It stays on HTTP because Isaac's Python can't load ROS.

**Same clamps as hardware.** An unclamped sim flatters the policy: a jump that
hardware would cut to 0.15 rad runs in full, hiding the bug you're looking for.

**Park between runs.** The sim server stays up between rollouts, so a run's
last pose is the next run's start — and LeRobot then restores to it. One run
that ended unparked left an arm 44 sigma away from any demo's start pose, and
the policy flailed. All 49 demos start at zero. A clean disconnect parks; the
server's idle auto-park covers crashes (only `/step` counts as activity).

**Isaac on the main thread only.** `app.update()` called from a request thread
never returns — it hangs silently while `/health` keeps answering. So requests
queue work and the main loop does it. Rendering all cameras on one update
instead of one per camera took an observation from ~116 ms to ~40 ms.

**Fast scene editing.** `live.py` loads the scene as a sublayer and reloads only
that layer: ~0.04 s per edit, against ~0.38 s to reopen the stage or a full
reboot. Reopening the root layer deletes the render products and segfaults,
hence `Renderer.close()`. The timeline is always playing (joint writes need it),
so a reload bounces it to reset physics-owned objects.

**Gravity off in the policy server.** Its URDF has no joint gains, so under gravity
the arms would sag. Two renders of the same scene differ by about 0.8 (mean absolute
error, 0–255): that is the noise floor for image comparisons.

**Not Isaac's WebRTC stream**: it has no browser client here, needs extra ports,
and uses UDP, which SSH tunnels can't carry. The MJPEG view is one TCP port.

**The digital twin speaks ROS.** The policy server stays on HTTP because Isaac's
Python can't load the workspace's rclpy. Isaac 5.1's ROS 2 bridge ships its own
Humble rclpy for Python 3.11, though, and it talks DDS to sparklab-ros like any other
node. So `twin.py` serves the drivers', camera node's and launch's topics itself, and
cap-x and VLM_TAMP run on the twin with nothing changed but `ROS_DOMAIN_ID`. Its world
frame is `left_base`, the frame every client already works in. The stage is built from
the calibration files every launch, never hand-edited, so it can't drift from them.

**Checked against the real cameras.** Forward-kinematics points projected through the
calibration land on the same gripper features in real and twin frames, and the twin's
`tool0` equals the driver's FK to 0.1 mm (`test_twin.py`). `intrinsics.yaml` had been
exported at the D4xx's default 848x480 and rescaled by width, which is wrong for the
D405: its 640x480 mode is a different crop (fx 392, against 327 rescaled). It now holds
the lens at the captured resolution.

**The finger direction was backwards.** The twin rendered "open" fingers meeting in the
middle. In the URDF a finger joint at 0 is closed, with the tips touching, and −0.04695
is open, 9.4 cm apart. cap-x had it the other way round. cuRobo's model locked the
fingers "open" at 0, so it planned with closed fingers, and the Foxglove view and the
GraspGenX collision mesh drew the hand inverted. All three are fixed. With the wider
hand modelled, the handover giver can't back out 8 cm from the meeting pose, so it backs
out 5 cm.

**Looks fitted, not guessed.** Colours are the sRGB the real top camera records. The
ambient, ceiling and window light levels were fitted with Nelder-Mead against six table
regions of a real frame, to 12/255 mean error, with auto-exposure off so the levels
mean what they did when fitted. The real table is markedly brighter on the right arm's
side, hence the window. The stock fingers take the gripper body's grey until they
are sampled from a frame.

**The twin's joints are the real motors'.** Force drives with i2rt's kp and kd
(`yam_ultra.yml`), against no link gravity, stand in for the drivers' gravity-
compensated PD, so a payload sags as on the rig. The importer's acceleration drives
had scaled with link mass: the wrists held a 0.35 kg can at about 1.5 N m/rad
instead of 10. The URDF's `effort="1"` had capped every drive at 1 N; the caps are
now the DM4340s' and DM4310s' peak torques. The real fingers share one motor through
a rack. Two drives that saturate let a gripped object float between them, and a
PhysX mimic joint coupling them pushed 1.5 N m into the wrist pitch whenever they
squeezed something: joint 5 sat 0.15 rad off, and every carry tripped the lag guard,
which the real arm never did. So each finger has its own drive, capped above
anything its stiffness asks: unsaturated, the two centre a held object. Props weigh
their BEHAVIOR category's average, not the files' 1 kg.

## Rollout control

- **A new task clears the queue.** The policy plans 30 steps at a time; without
  clearing, up to 30 old-task actions (1.5 s) run first and the arm seems to
  ignore you, then lurches.
- **Going home is a smooth move**, not one big target. Letting the clamp limit
  a single jump meant moving home at the fastest allowed speed (~4.5 rad/s),
  which felt like a jolt. Peak speed is now ~0.9 rad/s.
- **Reset holds.** Otherwise the next tick runs the policy again and the arm
  climbs straight back out, so reset looked like it did nothing.
- **ROS callbacks only queue.** Neither the robot nor the model is thread-safe;
  the control loop applies commands between ticks.

## The ABC bridge

- **ABC runs unchanged, in its own env.** It pins torch 2.11 / CUDA 12.8, and
  torch and ROS clash in one process; the websocket also lets the model restart
  (~90 s, ~3 min with fast inference) without touching the rig.
- **Its own small client**, not an import of ABC's `deploy.client`: that
  package drags in ABC's whole deploy tree via `PYTHONPATH`. The wire format
  (msgpack with ABC's ndarray encoding) is copied exactly.
- **RTC is ABC's, not redesigned.** Settings are from ABC's deploy command;
  the one change is a deadline clock instead of sleeping `dt` after each step,
  which ran slower than 30 Hz by the step's own cost.
- **Joint space transfers.** ABC outputs absolute joint targets. At 4,618 poses
  from its data, plain-YAM and YAM-Ultra FK differ by a near-constant
  +13.4 mm in z (std 1–2 mm) and 0° in orientation; ABC's joint ranges fit ours.
- **Gripper passes through.** In ABC's data the gripper starts at ~0.99 (open)
  and stalls at 0.3–0.5 on a bottle while the action drives toward 0: the same
  0 closed .. 1 open as i2rt's normalisation here.
- **Top camera is cropped to 4:3** so it matches ABC's RealSense stations'
  640x480. The D435's vertical FOV (43°) still can't reach ABC's D405 (58°).
- **`noise_seed`**: ABC's server uses zero flow-matching noise when the client
  sends none, as all of ABC's real-robot clients do; its sim eval sends fresh
  N(0, 1) noise per request. On 8 recorded slow VLA requests, zero noise gave
  the slowest chunk (0.0006–0.002 rad/step vs ~0.025 acting) and never acted,
  while 1–15 of 50 random draws acted, with either arm. With zeros a slow
  episode stays slow until its inputs change; fresh noise gives each request a
  chance to break out. Default stays -1 (zeros) so earlier recordings remain
  comparable.
- **`start_pose`** lets the bridge drive LeRobot policies trained on our GELLO
  demos (served over the same protocol from `~/abc_test/yam_bottle/deploy/`).
  Those demos start near park (first-frame j2 0.01, j3 0.03 rad, gripper
  ~0.85), not at ABC's start pose, which they never saw.
- **Dry run never parks**: it never moved the arms, and parking would move real
  ones if the real drivers are up.
- **A target 0.5 rad from the measured joint stops the episode.** Acting steps
  move about 0.025 rad, so a lead that large means the policy has diverged or
  the arm is blocked; the driver's `max_step` clamp alone would still let a
  30 Hz stream drive a joint at about 4 rad/s.
- **Recording starts after the ramp, not at Enter.** The first chunk is requested
  before the operator confirms it; starting later would lose the first
  input/output pair. The recorder runs in its own session so Ctrl-C reaches
  only the bridge, which stops it after the park.

## The agent harness

Separate from the rollout on purpose: the rollout holds a ~21 GB model and
takes ~90 s to restart, while the harness can restart any time. If it crashes,
the robot keeps doing its last task. An agent can only set a task or say it's
done — it can't park or stop the robot, so a confused agent picks a wrong step
rather than doing something drastic. A generation counter drops any decision
that was in flight when you pressed stop.

## cap-x on the rig

**One process, two environments.** cap-x needs CUDA torch, cuRobo and GraspGenX
from its own venv; ROS 2 only installs into the conda env. Both are CPython 3.12,
so `scripts/capx_python.sh` runs the conda interpreter isolated, cap-x's
site-packages first and ROS 2's after. rclpy, messages with numpy fields and tf2
all work next to cap-x's numpy 1.26: extensions built against numpy 2 target the
1.x API by default. The alternative, a bridge server between two processes, would
have brought back the `arm_server` the migration removed.

**The robot model is generated, not hand-written.** `capx_sparklab.robot.build`
starts from sparklab_yam's URDF, i2rt's stock gripper included, and adds the
planning frames; the collision spheres and GraspGenX's collision mesh are fitted
from it, so a change of hand is a rebuild. The
planners' tool frame is the gripper base (`grasp_base`), not `tool0`: GraspGenX
returns gripper-base poses, as it does `panda_hand` for the Franka. Both arms plan
in `left_base`; each arm's URDF gets a world joint set from the calibration.

**Collision at park.** The arms rest folded, so every plan starts there. cuRobo's
fitted spheres made park look like a collision twice over: the base's hung 3 cm
below its mounting face into the table (now clipped at the face), and folded
links overlap by a few millimetres as spheres, a different pair on each build.
The same happens fingers-down: one fit left link3 and link5 overlapping there, and
no fingers-down pose planned. So every pair whose spheres overlap at a pose the real
arm reaches without touching itself (parked, and fingers-down 0.3 m over the table)
is left out of self-collision, and the build prints which.

**Wrist images are undistorted in `YamEnv`.** cap-x deprojects depth as a pinhole
camera; the D405s have k1 ≈ -0.05, a few pixels at the edges.

**Handover geometry was measured on the model, not chosen.** The YAM wrist rolls
about ±120°, which rules out a lot:

- Fingers straight down must be the pitch-down of the parked orientation; the
  same direction rolled half a turn is out of reach.
- Presented fingers-down, an object held near one end hangs to table height at
  any height the arm reaches, so the giver holds it level instead.
- Level, the giver cannot point straight at the other arm or straight ahead;
  30–60° round from forward works from 0.20 m up.
- Of those, only 60° at 0.30 m in front of the bases' midpoint leaves the receiver
  a plannable level grasp: at 30°, or 0.22 m out, it has none.

**Worked around in cap-x, not fixed there** (the checkout belongs to another
account): its `move_relative` binds `quat_wxyz` to an array and then calls it, so
every successful move raised after moving — `YamSparkLabApi` carries a corrected
copy; LIBERO asks on stdin for a dataset folder the first time an account imports
it, which hung runs silently — the launcher writes its default config; cap-x's
model client loads the checkout's `.env` on import — the tests turn that off; and
`Voice` loads a TTS model and needs an audio device — lines are printed instead.

**cap-x lives next to the repo, in this account.** The checkout and its venv were
copied from the account that set them up, and the venv's editable-install paths
rewritten, so nothing here reaches into another user's home.

**The scene goes to Foxglove, not viser.** One viewer for the rig: `RosScene`
answers cap-x's drawing calls with ROS topics and publishes both arms' links on TF.
`YamEnv`'s ROS thread logs a failing callback and keeps spinning: a drawing bug
once froze the joint states every motion check reads.

**Three rig facts learnt the hard way.** The drivers' gripper is 1 open, 0 closed;
read the other way round, `open_gripper` closed it. cuRobo's fusion takes one
resolution for every camera, while the top camera is 1280x720 and the wrists
640x480, so frames are resampled to 640x480, intrinsics scaled, before fusing.
And fusion fixes its camera count on the first refresh, while the newest colour
frame lacks its depth on 11-16% of reads per camera (measured live), so a camera
that skipped one refresh failed every later one ("Expected num_cameras=2"). The
env keeps three colour frames as well as three depth, and pairs the newest match.

**The gripper has a GraspGenX collision mesh.** cap-x screens candidates against
the scene with the gripper's `coll_mesh.obj` before keeping the top 20, and skips
the screen when the mesh is missing. Without it, a marker lying flat got 20 side
grasps through the table and none planned. `build.py` now writes the open hand's
hulls. Offline, with a marker in reach: 12 of 20 planned without the mesh, 19 with.

**Top-down reach is about 0.45 m.** With the stock gripper, a grasp from above on
the table (10 cm standoff and lift) plans out to 0.46 m straight ahead of the arm's
base and 0.44 m at 15 cm across, and as close as 0.12 m. The grasp centre gets no
higher than 0.12 m at 25–30 cm out, 0.10 m at 36 cm and 0.07 m at 42 cm. With the
14.5 cm fingers it was 0.25 to 0.43 m. The prompt had once said 0.55 m, and the
agent retried a marker at 0.56 m for dozens of turns.

**Grasps stop at 0.35 m: the shoulder's rating, not the planner's reach.** With the
stock gripper the agent took a grasp 0.48 m out. Through the grasp and lift, joint 2
read 14–16 N m on the rig, and the arm whined. A DM4340 is rated 9 N m continuous
(27 N m peak), and the agent holds each pose for a model's turn, some 30 s. i2rt's
gravity model, which the driver uses, predicted 13.7 N m there against the 14.4
measured. Fingers down at the table, it puts joint 2 at 7.0 N m 0.28 m out, 8.4 at
0.32, 9.7 at 0.36 and 11.0 at 0.40; a 10 cm lift takes off about 0.5. So capx's
`get_grasp_poses` refuses objects past 0.35 m, and TAMP's `pick` does the same.

**Plans play at half speed.** cuRobo times plans at up to 0.9 rad/s per joint, the
URDF's 1 rad/s. Played in real time, the right shoulder with the 0.95 kg gripper
trailed `home` by 0.16 rad, and `YamEnv`'s 0.15 rad lag guard stopped it; the
driver's 0.133 rad `max_step` clamp fired at the same moment. The robot config's
`velocity_scale` lowered the limit cuRobo reports, but not the trajectory: still
81 waypoints at 0.8 rad/s. So `_execute` resamples each plan to twice the
waypoints and streams them at the same 40 Hz.

**Grasps are confirmed by eye.** cap-x's `close_gripper` reports `grasped` from
the closed width, and `handover` reopened the receiver on the same test. The rig's
fingers are soft with no tactile sensing, so the width does not separate an object
from nothing. Both checks are gone: `close_gripper` tells the agent to look with
`view_cameras`, before attaching and again after a short lift. Looking comes after
closing because the unattached object's cloud surrounds the gripper, and nothing
plans until it is attached.

**Back to the stock gripper.** The rig ran SparkLab's long gripper for a while: TPU
fin-rays from [YAM-iPhUMI](https://github.com/sparklabutah/YAM-iPhUMI) on the stock
sliders, 14.5 cm base to tip against 8 cm, and 0.953 kg against 0.553. What it cost,
measured in the twin and on the rig on 2026-10-15: reach from above ended at 0.43 m
and about 10 cm-tall objects; the wrists, at kp 10, carried 0.4 kg more on a longer
lever; the fitted fingertip spheres reached 1 cm past the tips, which trapped a low
marker grasp; the fingers filled the wrist views, whose ray-shadows fuse as phantom
surfaces; and the 4 cm-wide fingers left little of a held object for a handover. The
fin-rays' compliance did not outweigh that for planning work, so the rig went back
to i2rt's LINEAR_4310 on the same camera mounts.

**The long gripper again (2026-11-10).** The fin-rays went back on, on the same
sliders and camera mounts. The drivers' mass and gravity factors are the ones
tuned for them before. `tool0` stays the stock grasp site, 0.1347 m out, as it
did the first time: the drivers' TF and the wrist cameras' calibration hang off
it. The fin-ray tips end 7.5 cm past it (14.5 cm fingers where the stock ones
are 8 cm and end 1 cm past it), which the coding agent gets as `FINGERTIPS`.
cap-x's robot description, its GraspGenX gripper and both sims still model the
stock hand.

**A grasp is left by the lift planned with it.** On the rig, a GraspGenX grasp on a
1.9 cm marker put the fingertips at z ≈ −0.012. The fitted fingertip spheres
reached −0.022, 1.2 cm into the planner's table, whose top deliberately errs high
at −0.010. cap-x plans the final descent with the fingers exempt, so the grasp was
reached. From that start, though, every later motion is in collision: the
`move_relative` lift, the pregrasp and `home` all failed, and the arm was stuck.
cap-x does plan a 10 cm lift with the same exemption, to prove the grasp can be
left, but then discards it. `lift` plays that lift. The twin reproduced the
failure and the fix: the marker rose 10 cm, and `home` then planned. Closing on
an object pinned to the table deflects the wrist about 0.05 rad. So `lift`
accepts any start within the lag guard's 0.15 rad of the plan's first waypoint.

**Tests without cap-x are not imported at all.** ROS's launch_testing pytest
plugin imports every test module; a module-level `importorskip` inside it skips
the whole session, every package's tests. `conftest.py` leaves them out instead.

## The coding agent

**A few functions, no skills.** `coding_agent_sparklab` is the other end from
cap-x: the agent gets joint states, FK, IK, a joint command, camera frames and
the calibration, and builds anything bigger itself, perception included. They are a Python module rather than agent tools (MCP)
because a coding agent composes in code: a loop over `ik` and `command` is one
script, not twenty tool calls. Each script is its own ROS node, so a killed
script leaves the arm at its last waypoint.

**The agent sees through files.** Claude Code's file reader shows the model an
image (agy's is expected to; untested), so `get_image` returns pixels and the
agent saves and opens a PNG; the same pixels, and `get_depth`'s, serve its own
code. Each camera stream is subscribed only when asked for, because a script
that only moves an arm would otherwise pull about 100 MB/s of colour, and
two-thirds as much again of depth, on the rig's own machine.

**Skills stored as Claude Code stores them.** The agent saves what works, so it
does not rewrite a pick every session. Each skill is a folder with a `SKILL.md`
whose front matter carries a name and a description, and its code in `scripts/`.
Only the descriptions go into the brief; the agent reads a `SKILL.md` when one
matters and runs scripts without reading them, so the brief stays short as skills
pile up. One shared `rig-toolkit` keeps helpers from being copied into every
skill. `--add-dir` lets the agent write there and nowhere else outside its
working directory.

**The CLIs, not their SDKs.** Claude Code and Antigravity both have a headless
mode that reads NDJSON messages on stdin, streams events on stdout and stays up
across turns. Running the CLIs keeps the operator's own sign-in and gives both
agents one shape; only the event names differ. `agy` has no system-prompt flag,
so its brief opens the conversation. Its event handling follows agy's headless
docs (`init`, `step_update`, `result`) and is tested against those documented
shapes, not a live `agy`.

**Scoped permissions, not auto-approve.** Approving every tool call
(`--dangerously-skip-permissions`) was rejected for an agent on a physical rig.
The agent may edit files in its working directory and run the workspace's
interpreter, nothing else. That interpreter can still do anything Python can:
the scope narrows mistakes, not intent.

**Stop kills the process tree, then parks.** Claude Code's Bash tool starts each
command in a new session and process group (measured: the script's pgid and sid
differ from the CLI's), so killing the CLI's group would leave the script
driving the arm. psutil walks the children instead. Stop then parks both arms,
so it always ends in the same known pose; the park ignores commands while it
runs, so a script that escaped the kill cannot fight it. Stop is shown even
between turns, because a script the agent left running in the background keeps
moving the arm after the turn ends.

**Localhost only.** Whoever reaches the page gets an agent that runs code on the
rig, so unlike cap-x's dashboard it binds 127.0.0.1; `ssh -L` for remote use.

**`ik` iterates the teleop's solver** to convergence, each step capped at
0.3 rad so a far start does not overshoot. From one seed it reaches 1 mm / 0.6°
on 75% of random reachable poses; with eight random restarts, 97%. The rest
raise rather than return an approximation.

**`command` is `YamEnv`'s single-target move**: a straight-line joint ramp at
0.4 rad/s under the 0.15 rad lag guard, the values capx_sparklab runs on the rig.
The gripper moves after the arm arrives, the order a grasp needs.

## Gaze recording for Gaze4Collab

**The gaze is recorded beside a clean top camera, and drawn after.**
`record_manual --gaze=true` stores each frame's gaze columns; when the session ends,
Gaze4Collab's `derive.py` draws the trail into `<repo_id>_gaze` and leaves
`<repo_id>_hand` without it, so both conditions train on the same demonstrations.
Drawing live instead (a version that did) gives up that baseline and buys nothing:
`derive.py` draws frame k from the columns of frames k-23..k, all recorded by frame k,
so its trail is the one a live drawing, or a rollout, would show. The cost is that
`_gaze`'s top video is encoded twice. The version before that filled each frame from
the sample nearest its stamp, including samples that arrived after it, which a rollout
never has. `derive.py` runs in Gaze4Collab's own env: importing it imports its
simulator.

**A frame takes the newest sample, if it arrived within 0.1 s.** Freshness is judged
by arrival, not by the sample's stamp, because the glasses' stream and the mapping
lag by an amount not yet measured; 0.1 s is aria_ros2_bridge's `render_episode`
`gaze.max_gap`, a guess to tune on the glasses.

**H.264, and no Aria viewer.** In the first rig session (2026-11-12) GELLO teleop turned
choppy while recording: the 24-core rig ran at a load of 25, with the Aria node and its
Rerun viewer at 128% CPU. On that session's top-camera frames, LeRobot's default SVT-AV1
(preset 12, run by this build as 10) cost 1.14 CPU-s per second of video, and x264
veryfast at crf 23 cost 0.27 at about the same size (0.54 against 0.59 MB/s). Those are
the settings Gaze4Collab writes its own videos with.

**The recording script lives in Gaze4Collab** (`real/record.sh`, once `scripts/record_gaze.sh`
here). The pin layouts, the collection window and `derive.py` are the study's; this repo keeps
what any study could use: `record_manual`, the gaze columns, and the two topics below.

**The collection window is its own process.** It talks to `record_manual` only through
`/record_manual/state` and `/record_manual/command`, so a Tk and matplotlib redraw never shares
an interpreter with the 120 Hz teleop loop, and the recorder knows nothing of pins.

**The phone page is served by the collection window.** The person across the table starts and
ends episodes from a phone, and the teleoperator has both hands on the leaders. The page shows
the recorder's state and the layout, through the same topics, so the recorder is unchanged. A phone
on the glasses' Wi-Fi reaches the rig at its public address, so every path sits
under a key, and the page cannot quit the recorder. A Start tap without gaze is greyed out,
and taps within 1 s of each other are dropped: a double tap would start an episode and end it.

**The window shows only a QR code of the page.** The operator at the workstation must not see
the layout, or they could time the handover from it, so the layout and the buttons live on the
phone alone. The window had keys too, and they counted twice: under X11 the recorder's key
listener is global, so space typed into the window reached the recorder once through the window
and once directly. The page is on port 8770 because foxglove_bridge takes 8765, its default, and
the window then failed to start.

**Job control in record.sh.** A non-interactive shell starts its background jobs with
SIGINT ignored, and an ignored SIGINT stays ignored: ros2 launch installs no handler for it,
and the aria node, which leaves SIGINT to Python, never sees it. In the first rig session
the glasses' node never stopped and the script waited on it for 37 minutes, the derive step
with it. `set -m` gives each job SIGINT and a process group of its own, and ros2 launch then
escalates a node that hangs on close to SIGTERM and SIGKILL, as the SDK can.

**No episode starts without gaze.** In `test3` (2026-11-12) the glasses' stream died 47 s
into the session, silently, and a 3¾-minute episode was recorded with no gaze at all; the
`NO GAZE` on the status line went unnoticed. A start press is now refused unless a gaze point
came in within `LIVE_S`. Gaze lost mid-episode is not handled.

**Only the top camera's pixel is filled.** `derive.py` draws on the top camera alone,
and the gaze mapping node places points only on what the top camera sees; the wrist
and face pixels stay -1.

## Recording GELLO teleop

**The recorder only watches.** The GELLO nodes keep publishing straight to the drivers,
and `--teleop.type=bi_gello` reads those commands back as the action. Relaying them
through the recorder's 120 Hz loop would resample the nodes' 100 Hz stream, and the
driver's feed-forward low-passes the velocity of successive commands: the lags in
[Wrist gains and velocity feed-forward](#wrist-gains-and-velocity-feed-forward-in-teleoplaunchpy)
were measured on the direct stream. A GELLO node also refuses to arm while a second
node publishes its command topics, so `--robot.command_arms=false` creates none.

**No parking between episodes.** The driver ignores commands while it parks, but an
armed GELLO node keeps tracking its leader, so once the park ended the arm would chase
the leader back as fast as the driver's `max_step` allows.

## Stretch 4

**A second env, not Docker.** The Stretch runs ROS 2 Jazzy with rmw_zenoh; Humble cannot
talk to it. RoboStack builds Jazzy for Python 3.12 too, so `sparklab-jazzy` is the same
install from another channel, and the LeRobot process joins the robot's Zenoh router as a
client. Docker would mean passing CAN, USB cameras, Dynamixels, the GPU and X11 into a
container; kitchen_agent's Jazzy container with a socket link adds a hop per frame.
rmw_zenoh 0.2.11 (conda) talks to the robot's 0.2.9. Hello Robot's stretch4_lerobot instead
runs LeRobot on the robot itself, pinned to LeRobot 0.6.

**WiFi carries recording.** Measured 2026-11-30, all at once from the desktop: gripper
640x400 at 30 Hz (1.8 MB/s), head fisheye 1920x1200 at 30 Hz (9.2 MB/s) and head centre
4032x3040 at 10 Hz (18.6 MB/s), none dropped; frames arrived about 75-100 ms later than on
the robot, ±50 ms (clock offset), head centre ~0.2 s after capture. Ping averaged 40 ms,
max 110 ms. Lowering the head centre's resolution on the robot is the first thing to try
if the WiFi struggles.

**Observations are taken in the past.** Anchoring each observation on the newest frame
every camera had tied the whole row to the head's 10 Hz: a 30 fps dataset held each state
three times. A fixed delay behind the newest joint state (100 Hz) advances every tick, and
by 0.3 s the head's frame for that instant has arrived. All matching uses the robot's own
stamps against each other; staleness uses arrival time, as the robot has no NTP.

**Gamepad recording only watches.** In `teleop` mode `stretch_driver` acts on `/joy` itself
and the base never appears on `/cmd_vel`, so there is no command to read back. The action
is the measured state 0.1 s later, stretch4_lerobot's `action[t] = state[t+3]` at 30 fps,
so the policy learns where the operator was taking the robot, not where it already is.

**Quest teleop: our controls on Hello Robot's whole-body IK.** Hello Robot's
stretch_quest_dex_teleop moved smoothly but had no stow, put the gripper on buttons and drove
the base with one stick, and its Dex Teleop IK only turns the base, never translates it, so
the gripper could not follow the hand sideways. `stretch4_kinematics`, on the robot already,
solves all eight joints for a 6-D gripper twist (`hierarchical_differential_ik`).
`scripts/stretch_quest_teleop.py` turns the clutched pose error into that twist and adds one
secondary task, holding the base heading: without it a sideways reach is half strafe, half
turn, and a gripper yaw swings the base round; with it sideways is a strafe and yaw is the
wrist. Their `nullspace_base_control` holds the base's position instead, which made sideways a
turn again. Their `task_space_controller` node solves position only. A stow on A (`stretch_driver`'s
routine, then a ready pose on unstow) was tried and dropped for a plain mode switch.

It runs on the robot and commands through `stretch_driver` (navigation mode, the one taking
both `joint_vel` and `cmd_vel`), so recording reads the driver's joint states as with the
gamepad. The driver has no velocity timeout, so the node sends zeros itself when the Quest or
the joint states go quiet. Hand motion is in the room frame, "ahead" taken from the headset's
heading at each grip; Hello Robot's head-relative poses moved the gripper when you turned
your head.

`forward()` returns pinocchio's frame buffer, which the next call overwrites: a latched
gripper pose kept without `.copy()` moved with the robot, and the gripper never settled.

## LinearBot

**The base stays behind i2rt's server.** `flow_base_controller.py` already owns the swerve
motors, the rail's brake and limit switches and the gamepad override, so `flow_base` is only a
bridge to its RPC. It does not use `FlowBaseClient`, which re-sends the last command from its
own thread: a lost network link would leave the base driving.

**Commands are normalised.** The robot's i2rt (0.0.1) multiplies API commands by the server's
`max_vel` and rail speed, like stick values, and does not clip. Newer i2rt takes m/s, so
updating the robot's copy means changing `flow_base`.

**Clocks must agree.** `yam_ultra_bimanual` and `linearbot` judge staleness by message stamps,
and Zenoh drops stamps too far ahead.

## Two rules plugin discovery depends on

- **The package name starts with `lerobot_robot_`.** LeRobot imports every
  installed package with that prefix; that import registers our robot types.
- **The package `__init__.py` re-exports every Robot and Teleoperator class.**
  LeRobot looks for the class next to its config; without the export you get
  `Could not locate device class 'YamUltraFollower'`.

## Measured on this rig

- **Trust the checkpoint's `config.json`.** Forcing `--policy.use_amp=true` on a
  bfloat16 model wraps it in float16 autocast: slower *and* worse actions.
- **Loop speed is arm speed.** One tick = one action of a trajectory learned at
  30 fps, so a slow loop plays it in slow motion. Foxglove's `--display_data` and
  CPU pinning both slowed the arm visibly.
- **CPU pinning backfired**: 30 Hz unpinned vs ~4 Hz with `taskset -c 0-5` — a
  rollout alone uses ~400% CPU.
- **Skipping "wasted" preprocessing made the policy worse.** The sync engine
  preprocesses images every tick and uses 1 in 30 (12.5 ms each). Bypassing it
  was tried and reverted.
- **`max_relative_target` caps step size, not speed.** Speed comes from the motor
  gains; capping the step bounds the error spike.
- **RTC inference needs `n_action_steps / fps > inference time`**, or whole
  chunks get dropped and the arm doesn't move. Sync inference instead pauses
  the loop ~275 ms every 30 ticks.
- **Some checkpoints call the wrist cameras `left`/`right`**, not
  `left_wrist`/`right_wrist`, so `rollout.sh` adds `--rename_map` for the
  `--policy` choices that need it.
- **Validate a checkpoint offline first** with
  `scripts/analysis/validate_policy_pipeline.py`.

## Removed in the ROS 2 migration

So they aren't re-added without knowing why they went:

- **`arm_server` / `arm_client`** (portal RPC) → the driver node.
- **The WebSocket relay and `XRFrameClient`** → the bridge publishes topics.
- **`sparklab-rollout-ctl`** → `ros2 topic pub` / `ros2 service call`.
- **Single-arm teleop scripts and `pure_sim.py`** → the teleop node with
  `hands:=[right]`, or `sim:=true`.
- **`--robot.sim`** (the robot starting its own sim servers) → `sim:=true` on the
  launch. That also removed the "is this server sim or real?" check, which only
  existed to catch leftover servers it had started.
- **`gripper_flip`** — never used.
- **The Rerun pose viewer** — the poses are topics now; any ROS viewer shows them.
- **Gripper force haptics** — nothing ever supplied gripper torque, so it never
  ran. Gripper effort is in `/<arm>/joint_states` if it comes back.
- **The DAgger hooks** (`is_engaged`, `is_handoff_pressed`, …) — on request;
  `record_manual` reads B/Y from `/quest/<arm>/joy` instead.
- **`cameras/streaming.py`** — any ROS image viewer shows `/cameras/*`.
