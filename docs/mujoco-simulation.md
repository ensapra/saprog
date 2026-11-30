# MuJoCo simulation and walking policies

The **Simulation** tab now defaults to native MuJoCo. It runs on Windows or Linux
without ROS, WSL, or attached USB devices. MuJoCo is the preferred backend for
interactive motor control and headless reinforcement learning. The existing
passive Gazebo backend remains in the repository for direct ROS use. The desktop
uses free-body MuJoCo physics throughout; there is no Physics tab or supported-body mode.

## Install and start

From the repository root, using your project Python environment:

```sh
python -m pip install -r desktop/requirements.txt
python desktop
```

The desktop requirements include MuJoCo, Gymnasium, Stable Baselines3 and PyTorch
for simulation and walking-policy training.

1. Open **Simulation** and press **Start**, or click any saved animation to start
   automatically. The bundled URDF and offline bounds profile are used with a
   free robot, gravity and ground contact. Physics is always applied to motion.
2. **Reset / drop** cancels motion, places the robot at **Drop height** (0.30 m by
   default), clears velocity and disables all twelve motor torques. It resumes a
   paused simulation so the robot drops freely. Start also begins torque-free.
3. The embedded preview renders at up to 30 fps. Left-drag over the robot to orbit
   horizontally and vertically; scroll up to zoom in and down to zoom out. These
   controls also work while physics is paused. Orbit and camera distance fields
   remain synchronized with mouse changes. Disable the preview for headless operation.
4. **Animations** lists all snapshots and sequences, including nested recordings.
   Click once to play; use the shared filter or **Refresh files** to find new files.
   Switching animations cancels pending targets and moves from the actual pose
   through the simulated motors, without resetting or teleporting the robot.
   Snapshot speed and torque are adjustable. Sequences retain their saved
   mirroring, per-servo speed/torque, smooth transitions, waits, arrival detection,
   loop and end-torque settings. **Repeat sequences** can additionally enable looping.
5. **Pause / resume** freezes physics and the animation clock. **Stop motion**
   stops producing targets; motors hold their last targets. **Release simulated
   torque** allows gravity to move the joints. **Reset / drop** restores the
   initial joint configuration above the floor with torque disabled.
   **Stop** closes the simulation and clears pending simulation commands.

The display reports simulation time, body height/tilt, largest tracking error,
saturated motor count and contact count. Contacts count all contact points, not
the number of grounded feet. Static explanations live in tooltips on the relevant
controls instead of inline labels, keeping the simulator view and side tabs
compact. Hiding the tab suspends its rendering, while physics and existing
animation playback can continue. Reset and stop cancel policies.

## Use the same gamepad mappings

In **Controller**, explicitly select **MuJoCo simulation** or **Physical robot**.
The desktop starts Controller on simulation and does not remember a physical
destination across application launches. Existing snapshot, sequence and leg-jog
mappings are retained per controller type and use the selected destination.
Switching destination stops active producers and cancels their unpublished commands.
Already published physical servo targets can finish moving.

Only Controller is routed by this selector. Static Animator, TimeLine, Single Leg
Test and other existing hardware tabs retain their hardware behavior. The
Simulation tab always targets its own simulation. Simulation commands never
start the DYNAMIXEL node, refresh EEPROM, or publish hardware commands.

The simulation and physical robot both accept **logical servo radians**.
[saprog.yaml](../ros2/saprog_dynamixel/config/saprog.yaml) supplies the physical bus
IDs, raw encoder directions and zero positions. The hardware node applies those
encoder conversions once. Simulation validates that configuration and uses the
same logical names, without applying the raw signs again.

[Shared model calibration](../desktop/robot_calibration.py) applies the existing
Controller corrections: left-side cranks use `q_URDF = 1.1 - q_servo`;
all hips, all shoulders and right-side cranks use identity. Controller IK and MuJoCo now
read this same definition. The independent Single Leg Test editor retains its
own experimental calibration controls; those custom UI values are not imported.

Right cranks use identity because their axes and mimic signs are already reversed
in the URDF. Increasing crank servo radians folds all legs, so the saved rest pose
is folded and stand is extended. The corrected calibration changes policy
fingerprints; policies exported with the former crank signs need retraining.
The former shoulder reflection is also removed: rest and newStand have equal
crank angles and isolate the x2 direction. Positive x2 now swings the foot
backward on every leg. Policies exported with the former shoulder mapping also
need retraining.

## Train and map a walking policy

Open **Walking / RL**, choose an output JSON path, then
select any combination of **Forward / backward**, **Side to side** and
**Turn left / right**, then choose one or more speed bands. The absolute values
in the **Forward / backward speed**, **Side-to-side speed** and **Turn speed**
fields are the per-axis training maxima. Slow, medium and fast sample continuously
within the lower, middle and upper thirds of the speed range. Selecting both
translation families covers all horizontal directions, including diagonals;
turning is sampled independently so translation and yaw can occur together.
Translation stays within `(vx/forward_max)^2 + (vy/side_max)^2 <= 1`.
Standstill, pure translation and pure turns remain part of the distribution.
Commands are resampled every two simulated seconds as well as at reset, teaching
transitions and neutral input. All groups
and bands are selected by default; speed defaults are 0.1 m/s, 0.05 m/s and
0.4 rad/s, respectively. Press **Train PPO**. **Continuous training** is enabled
by default and runs until stopped, with no iteration or time limit. Disable it
only when you want an explicit additional-step budget. The CPU rollout worker
count is configurable in the UI. Automatic workers reserve
one available logical CPU and use at most four workers (one on small machines).
Numerical libraries and PyTorch use one CPU thread per process to avoid nested
thread pools. Multiple workers use Windows-compatible `spawn` on every platform;
startup errors, worker crashes and worker timeouts fail the run with diagnostics.
They never silently reduce the worker count. Each worker runs headless CPU physics.

PPO always trains on the CPU: the policy network is small enough that GPU
transfer overhead outweighs any speedup, so CUDA is not supported. Progress includes session steps, lifetime steps, elapsed seconds,
throughput (including evaluation/save overhead), selected resources, best
selection score and best mean evaluation return. Continuous progress has no
invented percentage.
Bounded runs round up to a full rollout of 512 steps per worker.

**Stop training + export**, the CLI stop file, Ctrl+C, SIGTERM, and Windows
Ctrl+Break request a safe stop. The current simulation step or optimizer update
finishes before the latest checkpoint and JSON policy are saved. A partial rollout
may be discarded; its transitions still count as collected steps. Closing the UI
requests the same stop and waits while processing UI events, rather than killing
the training process after five seconds. An unresponsive worker is bounded by the
worker timeout (120 seconds by default); its failure is reported and the latest
available model is saved. Forced process termination or power loss can only
recover the last completed periodic save.

One training run exports one shared policy conditioned on the requested forward,
side and turn speeds, not a separate file for each direction. The exported JSON
records the continuous command-space limits and selected bands, alongside
deterministic evaluation probes in `training_commands`. These include legacy
directional anchors, neutral, diagonals and combined turns. The tab uses the selected bounds profile,
bundled robot URDF, nominal pose and free body. The training bounds selector
affects training only; interactive playback uses the bundled offline baseline.
No hardware commands are produced. **Run policy in simulation** uses the three
field values as signed components of a single command; set the other axes to zero
when testing one direction by itself.

The latest resumable PPO checkpoint is `<policy-file>.ppo.zip`; the latest
portable export remains the chosen JSON path. Both are saved initially, at the
first completed rollout/update after 10,000 collected transitions **or** 60 seconds,
and when stopping. Each file is replaced atomically. The checkpoint is authoritative
if an interruption happens between checkpoint and JSON replacement. These are
boundary-based intervals, not hard wall-clock deadlines.

To resume, select the same output and **Continue previous training**, or pass
`--resume`. This restores actor, critic, optimizer, lifetime step count and
evaluation state. Simulation episodes and random streams restart; this is not a
bit-for-bit continuation. Worker count may change. JSON-only recovery is
explicitly logged as an actor warm start with a fresh critic and optimizer. Older
checkpoints without task metadata are logged as legacy and begin a new evaluation
baseline. Modern checkpoints reject changed task/reward source, robot signature,
bounds, nominal pose, command coverage or evaluation protocol; review the change
and use a new output path instead of comparing incompatible experiments. Use a
separate output path for independent runs; do not run two trainers against one path.

When such a change stops a run from continuing (for example a new trot-prior
version), **New run** can start from the previous run's policy instead of random
weights: with **New run starts from the previous run's policy** ticked (the
default), the GUI passes `--init-from <previous walk.json>`. This works for a
policy trained with an older trot prior. The PPO checkpoint beside it is copied
whole (actor, critic, learned exploration noise, optimizer, curriculum stage and
lifetime step count); only the evaluation history starts fresh in the new output
folder. Without a checkpoint only the actor is copied, and its random critic
costs a lot: in a 400k-step check the actor-only start fell from 98% to 25%
fall-free and never left the stand stage.

Every 25,000 transitions (rounded to a rollout boundary), evaluation runs the
shared environment's complete deterministic probe set (55 commands with all
families and bands enabled), deterministic actions, and two fixed randomization
seeds per command. Progress is divided by the distance requested for the **full
10-second episode**, including time lost to an early fall. Turning commands also
report signed yaw progress against the full requested rotation; ignoring yaw
fails the turning gate. Standstill drift is evaluated only for zero commands.
Each evaluation also runs command sequences without resetting between segments:
reverse and stop on every enabled axis, change direction, and enter/exit a turn.
Each segment lasts three seconds. Tracking must settle within one second, hold
for at least 0.25 seconds, and remain within tolerance for at least 80% of the
remaining segment. Moving segments require 50–150% signed progress; stopping
must cover no more than 0.02 m. All scenarios and seeds must pass without falls.

Checkpoint selection ranks policies that pass all acceptance gates first, then
fall-free percentage, then bounded progress, gait and standing quality. A one
percentage point survival improvement beats every possible quality improvement;
overspeed cannot compensate for falling. Incomplete evaluations never qualify.
A file marked "best" can still be an unsuccessful candidate: inspect its `gates`.

`deployment_gates()` requires complete coverage, 70% aggregate translation
progress, at least 50% progress in every translation and turning direction,
95% fall-free episodes in every command, at most 0.02 m standstill drift, and,
in every moving command, 60% diagonal gait coherence, at most 0.03 m/s foot slip,
and at most 0.3 body oscillation. After a two-second gait startup allowance,
mean duty-cycle error must be at most 0.2 and mean relative cadence error at most
35% of the target. Missing measurements fail acceptance. The gates
also require each probe's mean translation velocity error to be at most
the greater of 0.025 m/s or half the requested translation speed, and mean yaw
rate error to be at most the greater of 0.1 rad/s or half the requested yaw rate.
Translation and yaw progress for each nonzero command must also stay at or below
150% of the requested rate, including for very slow commands.
For translation probes, mean absolute sideways velocity must stay within half
the requested translation speed. Opposite drift samples cannot cancel.
Reports persist the individual gates and their combined `pass` result. Passing these
checks is a simulation measurement, not hardware certification.

The rollout curriculum starts with standing, then forward motion (or the first
enabled motion family), all translation directions, slow turns, and full command
coverage. It advances only after a rolling window of 40 episodes has at least
95% survival and standing must keep drift below 0.02 m in at least 95% of
episodes; stages after standing require mean delivered progress of at
least 60% and diagonal gait coherence of at least 50%. Repeated failures cannot
unlock harder commands. Curriculum state is saved with the PPO checkpoint and
restored on resume, including when worker count changes. Evaluation always tests
full coverage, regardless of the current curriculum stage.

Policy episodes start from a cached, settled nominal stand with ground contact
and zero velocity. The height reference is this grounded stand, rather than an
airborne spawn. The interactive **Reset / drop** control retains its torque-free
drop behavior; **Test all directions** uses the grounded policy reset.
Grounded policy resets settle from the same 0.16 m spawn height used in
training, regardless of the interactive drop height. The sweep sends its first
policy action at reset time and retains the supported servo state.

The reward is bounded and positive for every surviving step. Healthy command
tracking, delivered directional progress, and alternating diagonal footfalls
pay more than remaining stationary; a fall gives -5 and ends the episode.
This removes the incentive to avoid a stream of negative rewards by collapsing.
Tracking tolerances scale with requested speed. Height, tilt, vertical motion,
angular acceleration, action changes, speed error and slip reduce the score.
Movement rewards use signed translation/yaw delivery and a one-second rolling
progress window. Tracking and gait bonuses require sustained delivered movement;
reversals reduce progress credit. Completed command segments and fixed-command
episodes add signed progress bonuses, including deductions for backwards travel,
while retaining a positive survival floor. Zero-net oscillation cannot earn the
same locomotion reward as sustained travel.
Pure translation is judged along its initial world direction. Training and
execution both use IMU heading to rotate this intent into the robot's current
body frame before presenting it to the policy. A changed command establishes a
new heading; translation combined with turning remains body-relative so its path
curves. The observation contract records these semantics and rejects old actors
that expect uncorrected commands.

Gait scoring checks floor contact only, target diagonal stance/swing phases,
swing clearance, and duty cycle over a rolling two-second contact history.
Static diagonal support cannot count as a trot: measured coherence requires
actual changes between the diagonal support pairs in the preceding two seconds.
Coherence directly contributes to the reward, and old alternations expire if
stepping stops. Foot slip uses velocity at
actual contact points, so rotating a lower-leg mesh about a planted toe does not
count as sliding. Reported cadence measures diagonal-pair transitions; the
target clock frequency is logged separately. The clock runs from 0.8 to 1.4 Hz
to keep stepping compatible with the AX speed-250 target limit.

Training randomizes bounded joint strength, latency/deadband, base mass and
centre of mass, floor stiffness/friction, initial pose, sensor noise and stale
joint feedback. A stale joint sample does not freeze the command, previous action
or gait clock. Training and runtime use the same four-frame observation history,
reset padding, and clock update order.

**Start a fresh run at the default `policies/walk-v3.json` path.** New runs refuse
to overwrite existing outputs. Schema 1/2 policies remain available for legacy
inference, but cannot initialize the new balance/history actor. Evaluation
protocol version 8, the heading-corrected observation contract, and the task-source
fingerprint prevent resuming incompatible
checkpoints. Existing `walk.json` artifacts are not migrated or overwritten.

Artifacts for an output named `walk.json` are:

- `walk.json` and `walk.json.ppo.zip`: latest exported policy and recovery checkpoint.
- `walk.best.json` and `walk.best.json.ppo.zip`: highest selection score policy and its checkpoint.
- `walk.json.best-evaluation.json`: best selection score and return, acceptance gates, task/protocol, run ID and step count.
- `walk.json.evaluations.jsonl`: append-only evaluation history, including per-command results.

Best artifacts are written only after a complete evaluation. A new run has a new
run ID; historical evaluation rows and any prior best artifacts at a reused path
remain identifiable by run ID until replaced. Resume preserves the best selection
score and mean return.
Nothing deploys policies to the physical robot or changes controller assignments.

### Live policy preview during training

**Preview each saved policy in the simulator** is a purely visual tracker that can
be enabled or disabled at any point, before or while training. Training continues
in its own process: the preview never pauses it, changes its settings, or feeds
any value back. The preview creates an independent headless `WalkingEnv` and a
read-only policy loader. Each time the exported JSON checkpoint is replaced, it
starts a fresh sweep: every episode resets to the nominal pose and follows one of
the deterministic commands saved in that export, repeating the whole sweep until
a newer checkpoint appears. While enabled, the embedded 3D view follows the
preview simulation; disabling the checkbox returns it to the interactive
simulation. Turning **Render preview** off keeps the numeric scores without
rendering.

The status line and two bars report:

- **Fall-free episodes**: percentage of completed episodes that did not end in a
  fall.
- **Directional progress**: net displacement along each commanded direction
  divided by the distance a perfect policy would cover in the same time.
  100% means it kept traveling where requested; 0% means it ended where it began
  even if instantaneous speed looked good, and negative means it moved the
  wrong way. This is a simulation measurement, not a hardware guarantee.
- Mean episode return, its change from the previous completed sweep, and the best
  completed sweep, plus instantaneous tracking %, measured versus commanded
  horizontal speed (m/s) and net progress in metres.
- **Per-direction policy results**: a table in the **Walking / RL** tab with one
  row per saved probe, showing tracking %, directional progress %, net progress
  in metres, measured and target speed, Gait %, Slip m/s, Cadence Hz, Body osc
  and fall-free %. For the zero-command probe the net column shows total drift
  instead. Gait % is diagonal support coherence; Slip m/s is grounded-foot
  sliding; Body osc combines vertical and roll/pitch oscillation. The completed
  status line also reports aggregate gait, slip, cadence and oscillation. The
  table sits inside the left tab, so the simulator preview keeps its original
  size, and it is enabled only while a training process is running. Every moving
  row should show real displacement in the requested direction, not just speed.
  This prevents one strong direction from hiding a failing one in the aggregate
  average.

Scores are published only after a complete sweep of every saved probe, two
episodes per command by default. Until then the status line shows completed
episodes, partial return, partial tracking, partial progress and partial speed;
the progress bar and the per-direction table also show partial values. The sweep
is intentionally long: with the full probe set it takes far longer than the
default 60-second/10,000-step checkpoint interval, so continuous training will
usually restart the preview before a completed score is reached. This does not
alter training or its evaluation protocol. Progress is reported separately from
return and instantaneous speed so an idle or oscillating policy cannot look
successful just by staying upright or matching speed.

### Testing every direction manually

**Test all directions** is a separate manual visual check. It reads the same
`training_commands` probes saved in the selected policy export and drives the
interactive simulator through them one at a time, for about ten seconds each or
until a fall. Before every probe the policy runner is stopped, the simulation is
reset to the nominal pose with a fresh feedback stamp, and then the next saved
command is applied. This uses the same `PolicyRunner` as **Run policy in
simulation**, not a second headless environment, and it never writes to the
policy or the trainer. It is a visual check rather than the official two-episode
evaluation score.

The same **Per-direction policy results** table in the **Walking / RL** tab fills
in as the sweep runs, although it stays disabled unless a training process is
active. It shows velocity tracking, directional progress %, net travel in metres,
mean and target horizontal speed, gait %, grounded-foot slip, measured cadence,
body oscillation and fall-free percentage for each command, including the
zero-command standstill probe. **Stop policy** ends both the single-command
runner and the manual sweep; enabling the live preview or stopping the
simulation also ends the sweep. To test a single direction instead, set the two unused spinboxes to zero
and use **Run policy in simulation**; the three fields are one signed command
vector, so their defaults combine forward, side and turn motion.

Equivalent PowerShell command (continuous):

```powershell
$env:PYTHONPATH = 'desktop'
python -m simulation.train --workers 0 --seed 0 --output policies/walk-v3.json `
  --forward-speed 0.1 --side-speed 0.05 --turn-speed 0.4
```

Add `--resume` to restore the latest checkpoint. Use `--steps 1000000` only for a
bounded run; it is the additional budget on resume. `--workers 1` runs one local
CPU environment, and larger allowed values use spawned processes. Save/evaluation intervals are
configurable with `--checkpoint-steps`, `--checkpoint-seconds`, `--eval-steps`,
`--eval-episodes` and `--eval-seed`. `--worker-timeout` controls the worker response
timeout. `--stop-file PATH` stops when that file exists (including at startup).

On Linux, prefix with `PYTHONPATH=desktop`. Use `--bounds PATH` for an explicit
alternative bounds profile. `--forward-speed`, `--side-speed` and `--turn-speed`
set the existing training maxima. The trainer also accepts `--motions
forward_backward side_to_side turning` and `--speed-levels slow medium fast`;
omit either option to use all of its choices. No pretrained or hardware-certified
walking policy is bundled.

The Gymnasium task has twelve continuous actions, a 50 ms control period and
1 ms physics steps. Schema 3 uses four frames of 47 values (188 inputs total):
twelve logical positions, twelve finite-difference joint velocities, twelve
previous actions, three command components, body-frame projected gravity,
three angular velocities scaled by 5 rad/s, and sine/cosine gait phase. The
47-value frames are ordered oldest to newest and padded with the initial frame
at reset. History gives the actor a short window for estimating motion; there
is no synthetic root velocity or foot-contact input on hardware.

Schema 3 execution requires fresh, timestamp-compatible joint feedback plus
`/saprog/imu/data_raw` and `/saprog/imu/orientation`. The simulator supplies these
same topics. Missing, invalid, stale or unsynchronized IMU samples stop output.
The IMU axes must be aligned with the robot base axes: the current provider has
no measured mounting transform. Verify mounting before physical use. Projected
gravity ignores world heading and does not require a magnetometer. Schema 1/2
policies keep their legacy joint-only input contracts.

The reward and evaluation rules above apply to both training and the headless
preview. Standing is a valid survival baseline, but a requested gait earns
substantially more when it actually delivers motion without falling.

Rollouts vary bounded motor strength, command latency/deadband, base mass and
centre of mass, floor contact stiffness and friction, initial pose, sensor noise
and stale feedback. These are still baseline proprioceptive-task imperfections,
not a full terrain, supply, cable or firmware model. The knee links have
configurable compliance, as described below.

Each action offsets the nominal pose by at most 0.35 radians. The shared action
adapter limits target changes to the equivalent of AX speed 250 and clips to the
valid bounds. Exported JSON uses schema 3 with a 188/64/64/12 tanh network,
servo order, bounds, nominal pose, control period and robot/configuration
fingerprint. Schema 1 exports with 39 inputs are still accepted by the runtime;
new training always writes schema 3. Runtime inference uses NumPy and advances
the gait clock identically to training; it does not deserialize Python code or
require PyTorch. Changing the URDF, hardware YAML or shared calibration
invalidates the policy.

To evaluate and then use the same exported controller:

1. Start simulation, apply **stand.json** from the snapshot list, then
   choose the policy JSON in **Walking / RL**, set the desired velocities and
   press **Run policy in simulation**. Reset itself leaves torque off and drops
   the robot. Check falling, tracking, saturation and friction sensitivity.
   Stop a policy before running a snapshot or another motion.
2. In **Controller**, refresh the **Policy folder** and assign the exported file to
   **Policy forward (hold)**, **Policy backward/left/right**, or **Policy turn left/right**.
   Each action uses that direction's highest selected training speed recorded in
   the export. Legacy files without training command metadata use 0.1 m/s
   forward/backward, 0.05 m/s sideways and 0.4 rad/s turning. Inputs act while
   held, including mapped axis directions; these legacy bindings retain fixed
   velocity per action. Actions for motion families omitted
   during training are rejected.
3. Select **Physical robot** for physical execution. Current EEPROM bounds must
   be available. Apply the included [stand pose](../snapshots/stand.json), the policy nominal,
   using a snapshot action, with the robot supported and suitable speed/torque.
   The policy refuses to start more than 0.3 radians away from its nominal pose.
4. Hold the mapped policy input. The runtime uses measured joint feedback and the
   intersection of trained and live hardware bounds. The Controller torque field
   applies; policy speed stays at its training contract of 250. Release the input
   to stop sending targets. Stop motion, changed limits, another publisher, stale
   feedback, failed commands, controller loss, hiding Controller and torque release
   also stop policy output. Existing servo targets remain until another command
   or torque release replaces them.

### Continuous controller commands

In **Controller**, choose a connected controller, then open **Continuous policy
control**. Choose a policy and enable analog control. Assign any available axes to
**Translation X (forward +)** and **Translation Y (left +)**; invert either axis
as needed. Axis numbers come from the selected device; no joystick layout is
assumed. Mappings, deadzone, policy path and speed limits are saved per device GUID.

The translation deadzone is radial. Outside it, stick magnitude scales speed
continuously to full deflection. The X/Y direction is preserved and the speed is
capped by the configured forward/side ellipse, so diagonal inputs cannot exceed
the movement envelope. Policy metadata can further reduce these limits.

Assign a centered **Turn axis** for signed proportional yaw, or assign separate
**Left turn / L2** and **Right turn / R2** axes. For triggers, explicitly select
the reported range: rest -1/full +1, rest 0/full +1, or rest +1/full -1.
Released triggers then contribute zero. **Fixed-rate left/right turn** accepts
buttons; each commands the configured turn maximum. Turn sources add together,
opposite inputs cancel, and the total is capped at the turn maximum. Translation
and turning work simultaneously.

Center/release all configured controls to arm, then deflect to start. Commands
update every 50 ms without restarting the policy. Returning to neutral sends a
zero velocity command while inference continues. **Stop motion** stops inference
and cancels unpublished targets; controls must return to neutral before restart.
Disconnect, invalid axes, torque release, hidden Controller, output changes and
the existing feedback/limits/publisher checks still stop output. Existing
directional and other action bindings remain available and can take control;
avoid assigning conflicting actions to the same analog controls.

Legacy schema 1 policy files still run with continuous commands. Their command
metadata supplies conservative component limits; files without it use the
original default speeds. Compatibility does not make an older policy trained
only on cardinal directions competent at diagonals or combined turns, and it
does not add the gait phase to its observations. Start a new output run to train
schema 3, then check tracking, net
directional progress, gait metrics and balance in simulation before physical
use. Checkpoints from older task/evaluation contracts cannot be resumed.

This provides a shared execution interface, not a guarantee of physical balance.
The controller's assumptions need validation against the actual supported robot
before unrestricted walking. IMU mounting, simulated collision geometry and motor
response require validation against the physical robot.

## Model fidelity and performance

The source URDF is mass-calibrated to the reported 1.473 kg total: 0.110 kg per
leg and the remaining 1.033 kg on the base. Original link mass proportions within
each leg are retained, with inertia tensors scaled proportionally. Centres of
mass retain their CAD locations because no new balance measurements were supplied.
The single-leg URDF matches the same front-right mass distribution. Restart the
simulation to load this model; policies trained for the previous URDF must be retrained.
The default physics step is 1 ms: the lighter leg inertia exposed oscillation
in the explicit motor feedback at 2 ms during rest-pose settling.

The importer does not edit the source URDF. It preserves every link parent/child
relationship, origin, axis, mesh placement, mass, centre of mass, inertia tensor
and all four mimic multipliers/offsets. The passive knee relationships are
implemented as soft MuJoCo equality constraints; the multiplier retains the
mechanical lever ratio while the constraint impedance allows relative knee deflection.
Only twelve motor joints are actuated. Limits
come from the selected offline profile and are transformed into the calibrated
joint coordinates. The default +/-150 degree profile is an assumption, not a
mechanical-clearance or EEPROM measurement.

The offline profile contains `mechanism.knee_solref`, currently assumed to be
`0.0065 1` seconds/damping ratio. It is a deliberately soft worst case, not a
measured stiffness (at `0.005 1` the linkage flexed up to about 4 degrees while walking),
so a stiffer real knee should only perform better. The earlier `0.01 1` let
the knee flex about 6 degrees standing and 16 degrees while walking (about
30 mm at the toe, more than the gait's 25 mm lift), so feet could not leave
the ground and forward commands drifted backward. Replace it with measured
PLA/linkage deflection data when available. The URDF's `-2.4` or `2.4`
mimic multiplier is retained, so foot-link loading and the crank/x3 servo share
the mechanism kinematics and virtual-work lever effect rather than treating x3 as
an independent 1:1 hinge.

The offline profile also sets `mechanism.x3_worst_case_factor` to `1.5`.
This preserves the exact 2.4 mechanism and joint motion model while derating only
the effective x3 torque capacity from 1.8 N m to 1.2 N m. It represents a worst-case
3.6:1 effective lever/loading scenario. Actual AX-18A stall torque remains 1.8 N m;
the factor changes the simulated load requirement, not the motor specification.

Visuals use the provided CAD meshes. MuJoCo collides each mesh's convex hull with
the floor and enables contact between different legs. Contacts within the same
leg and between the chassis and legs are filtered because adjacent CAD parts
overlap. Concave clearances are therefore not modeled. A friction coefficient of
1.0 is an initial rubber-floor assumption. No leg joints are teleported during
motion; direct state assignment is reserved for reset. AX-style position servos
use a rate-limited reference, PD effort, a 1.8 N m stall cap, the 97 rpm no-load speed and an approximate
linear motoring torque-speed envelope. These are baseline actuator parameters,
not measured response curves or continuous torque ratings.

These endpoints follow the [ROBOTIS AX-18A manual](https://emanual.robotis.com/docs/en/dxl/ax/ax-18a/)
at 12 V. Torque strength is the AX Torque Limit register (0–1023), not N m:
0 removes active effort, 512 caps stationary torque at approximately 0.901 N m,
and 1023 caps it at 1.8 N m. The approximation intersects this command ceiling
with the available torque-speed envelope; it does not multiply two reductions.
Braking retains the selected torque ceiling. Supply loading, temperature,
measured servo firmware dynamics are not simulated. PLA compliance is represented
by an assumed soft constraint until measured knee deflection data is available.
The full and single-leg URDFs specify 1.8 N m and 10.1578162466 rad/s for driven
joints. The four knee mimic joints remain passive and receive no motor effort.

Headless physics is independent of rendering. The desktop advances fixed steps
on its event loop with bounded catch-up; slow rendering can reduce achieved
real-time speed. RL steps synchronously without wall-clock pacing or rendering.
Use smaller timesteps for experiments showing contact or coupling instability.

## Validation

Run `python -m unittest discover -s desktop/tests`. The optional
[MuJoCo tests](../desktop/tests/test_mujoco.py) exercise actual physics: all-leg
frame agreement with calibrated IK, unchanged parent relationships, coupling
under actuation, bounded torque/speed, gravity/contact, reset and consistency at
1 ms versus 2 ms. They also cover schema 3 export/import, 188-input PPO inference
and the shared gait clock. Qt tests cover pause, reset, existing sequence replay,
destination switching, cancellation, absence of hardware startup, the eleven
per-direction table columns and gait status text. RL checks cover Gymnasium
compatibility, reward signs, two-second segment progress, curriculum stages, gait
metric aggregation, acceptance gates, evaluation version 8, live preview and
manual sweeps, stale-feedback stops and checkpoint recovery.

The official evaluation and the full live preview deliberately keep **all 55
deterministic probes and two episodes per command**; do not shorten them to make
a score arrive faster. A full preview sweep is intentionally long (about 18
minutes at 10 simulated seconds per episode), so continuous training will often
replace the checkpoint before one completes. For a candidate release, run
multiple randomized seeds beyond the two fixed evaluation seeds, inspect every
per-direction row rather than only the aggregate, and watch gait %, foot slip,
cadence, body oscillation and standstill drift over multi-minute rollouts. Check
that the base stays level, that falls are rare, and that nonzero commands keep
producing real travel for the whole command segment. A passing gate set is a
simulation screen, not proof of hardware safety.

Before physical use, verify the current EEPROM bounds and nominal pose, use a
support stand or a spotter, start with conservative torque and short low-speed
runs, and keep an immediate stop path available. Increase translation and yaw
gradually, compare live logs with the simulation telemetry, and stop if the
robot flips, drags feet, saturates motors, or departs from the nominal stand
under zero command. Record failures and firmware/servo/floor conditions; the bounds
profile remains an assumption until measured on the actual robot. An initial
local validation held the default free-body nominal pose for 10 simulated
seconds and completed a 1,024-step PPO train/export smoke run. Those checks
establish the execution pipeline; they do not establish a learned walking gait
or hardware transfer quality.
