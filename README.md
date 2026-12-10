# Saprog

Desktop control, native MuJoCo simulation and ROS 2 Jazzy hardware backends for
a 12-servo quadruped robot.

<p align="center">
  <img src="docs/images/saprog-on-support.jpg" alt="Saprog on a workbench support, showing its servos and leg linkages" width="45%">
  <img src="docs/images/saprog-on-floor.jpg" alt="Saprog on a floor mat, viewed from above" width="45%">
</p>

*Saprog on the workbench support and on the floor mat.*

<p align="center">
  <img src="docs/images/saprog-motion-demo.gif" alt="Animated demonstration of Saprog moving on the floor" width="480">
</p>

### Desktop interface

The desktop application provides dedicated views for monitoring telemetry,
editing poses, recording motion and building timelines.

<p align="center">
  <img src="docs/images/desktop-statistics.png" alt="Saprog Statistics tab with servo telemetry and IMU orientation" width="49%">
  <img src="docs/images/desktop-static-animator.png" alt="Saprog Static Animator tab with servo pose controls and saved keyframes" width="49%">
</p>
<p align="center">
  <img src="docs/images/desktop-motion-recorder.png" alt="Saprog Motion Recorder tab" width="49%">
  <img src="docs/images/desktop-timeline.png" alt="Saprog TimeLine tab editing a motion sequence" width="49%">
</p>

Saprog combines a Qt for Python application, a robot model and hardware drivers
for developing quadruped motion. Create poses and timelines, record movements,
map a gamepad and test motion in simulation. The physical robot uses twelve
DYNAMIXEL AX-18A servos; the simulation also supports training PPO walking policies.

## What Saprog can do

| Capability | Tools |
| --- | --- |
| Monitor the robot | Live servo temperature, voltage and speed graphs, plus IMU readings and orientation |
| Create motion | Per-servo pose editing, saved snapshots, timeline sequences and layered motion recording |
| Control with a gamepad | Configurable action bindings, leg jogging and analog walking-policy commands; select simulation or the physical robot |
| Simulate the robot | Native MuJoCo physics, embedded 3D preview and replay of saved poses and sequences |
| Train walking policies | CPU-based PPO training, resumable checkpoints, evaluation and policy playback in simulation |
| Inspect individual legs | URDF previews, Cartesian foot control and servo-to-model calibration tools |

Physical robot controls and simulation are working. A small gap remains between
simulated and real behavior; simulation results still need checking on the robot.

To try it, follow the [quick start](#quick-start) and
[simulation walkthrough](#try-your-first-simulation). For physical control, see
[hardware setup](#hardware-setup). The [MuJoCo guide](docs/mujoco-simulation.md)
covers training and evaluating walking policies.

The desktop hardware bridge currently supports **Windows with WSL**. ROS nodes
can also run directly on Linux, but the desktop worker does not connect to
native Linux ROS. The retained [Gazebo backend](ros2/saprog_simulation/README.md)
is a separate, passive ROS simulation; the desktop **Simulation** tab uses MuJoCo.

## Quick start

After cloning or downloading this repository, open a terminal in its root
directory. Create a virtual environment to keep dependencies separate from
other Python projects.

**Windows PowerShell:**

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r desktop/requirements.txt
.\.venv\Scripts\python.exe desktop
```

**Linux:**

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r desktop/requirements.txt
python desktop
```

If you already have a project environment, install the same requirements there
and run `python desktop`. Run commands from the repository root.

The requirements include PySide6, plotting, gamepad support, MuJoCo, Gymnasium
and Stable Baselines3 (which brings in PyTorch). Controller support uses
**pygame-ce**, which provides the `pygame` import.

## Try your first simulation

1. Launch the desktop and open **Simulation**.
2. Press **Start**. The bundled model loads with gravity, floor contact and
   simulated motor torque disabled, so the robot initially drops freely.
3. In **Animations**, select `stand.json` to apply the bundled standing pose,
   or try a saved sequence. Motion runs through the simulated motors.
4. Drag over the preview to orbit; scroll to zoom. Use **Pause / resume** to
   pause physics and **Reset / drop** to cancel motion and drop the robot again.
5. To use a gamepad, open **Controller**, select **MuJoCo simulation** as the
   destination and configure its mappings.

Only the **Controller** destination selector switches between simulation and
hardware. Other hardware motion tabs keep their hardware behavior. On Windows,
telemetry requests can start the WSL hardware backend as the desktop opens;
startup itself does not enable servo torque.

See the [desktop guide](desktop/README.md) for all tabs and the
[MuJoCo guide](docs/mujoco-simulation.md) for replay, training, policy evaluation
and model limitations. Saved policy files are experiments: a filename such as
`best` does not establish successful walking or readiness for physical use.

## Hardware setup

The Python installation above does not install ROS or its build dependencies.
For desktop hardware control:

1. Prepare a WSL distribution with ROS 2 Jazzy, `colcon` and the dependencies
   declared by the [DYNAMIXEL](ros2/saprog_dynamixel/package.xml) and
   [IMU](ros2/saprog_imu/package.xml) packages. The default distribution name is
   `Ubuntu-24.04`; set `SAPROG_WSL_DISTRO` before launching to choose another.
2. Check the servo IDs, baud rate, device path, directions and zero positions in
   [saprog.yaml](ros2/saprog_dynamixel/config/saprog.yaml) against your robot.
3. Attach the serial adapters to WSL using the [USB setup](#usb-setup) below.
4. Launch the desktop. Its bridge reuses existing ROS publishers, or builds and
   launches missing providers from [ros2/](ros2/).

Before commanding motion, check the current EEPROM limits and calibration with
the robot supported. See [operation](docs/operation.md) for limit refresh,
torque release and cancellation behavior, the
[DYNAMIXEL guide](ros2/saprog_dynamixel/README.md) for bus configuration and ROS
interfaces, and the [IMU guide](docs/imu.md) for sensor requirements.

The IMU is optional for general desktop use. Schema 3 walking policies require
fresh joint and IMU feedback with the sensor axes aligned to the robot base.
Simulation uses approximations for motors, contacts and linkage compliance;
policy transfer to hardware requires validation on the physical robot.

## Repository layout

| Folder | Contents |
| --- | --- |
| [desktop/](desktop/) | Current Qt application, shared document models and tests |
| [ros2/](ros2/) | DYNAMIXEL, IMU and Gazebo simulation ROS packages |
| [scripts/](scripts/) | USB attachment helpers used by the ROS manager |
| [snapshots/](snapshots/) | Saved poses |
| [sequences/](sequences/) | Saved timelines |
| [policies/](policies/) | Saved policy exports, training checkpoints and evaluation records |
| [urdf/](urdf/) | Robot geometry, meshes and joint mappings |
| [solidworks/](solidworks/) | SolidWorks CAD files, including robot parts and assemblies |
| [docs/](docs/README.md) | Current operation, architecture, style and testing guides |

The legacy ROS/Tk source tree and shell launchers have been retired. Build,
install and log folders are generated when the current ROS workspace is built.

## USB setup

On native Linux, connect the serial adapters and grant the user access to their
device paths. Servo configuration is in
[saprog.yaml](ros2/saprog_dynamixel/config/saprog.yaml).
Set `SAPROG_IMU_DEVICE` to select an explicit IMU serial port.

On Windows, install `usbipd-win` to expose serial devices to WSL. Run the initial
bind from Administrator PowerShell, using the bus ID shown by `usbipd list`:

```powershell
usbipd list
usbipd bind --busid <BUSID>
usbipd attach --wsl Ubuntu-24.04 --busid <BUSID>
```

The ROS manager uses the USB helpers for the servo adapter (`0403:6014`) and IMU
(`1B4F:9D0F`). Override selection with `SAPROG_USB_BUSID` or
`SAPROG_USB_HARDWARE_ID` for servos, and `SAPROG_IMU_USB_BUSID` or
`SAPROG_IMU_USB_HARDWARE_ID` for the IMU. Gamepads are detected by the desktop
through native pygame.

## Development and tests

With the desktop dependencies installed and your project environment active,
run from the repository root. In PowerShell, use
`.\.venv\Scripts\python.exe` in place of `python` if you followed the quick start:

```sh
python -m unittest discover -s desktop/tests
```

Desktop tests use fake ROS endpoints and do not require a physical robot. See
[testing](docs/testing.md) for suite coverage, optional static checks and ROS
package tests. The [code guide](docs/code-guide.md) explains module ownership
and data flow; the [desktop guide](desktop/README.md#adding-a-tab) explains how
to add a tab. Browse the [documentation index](docs/README.md) for all guides.

## AI assistance disclaimer

Parts of this project and its documentation may have been created or refined
with assistance from AI tools. AI-generated content can be incomplete or
incorrect and does not replace engineering review, testing or safety checks.
Verify all software, wiring, servo limits and robot behavior before operating
the hardware.
