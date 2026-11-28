# Project documentation

These guides describe the current Qt desktop and the ROS packages in this
checkout. Source code and configuration take precedence when behavior changes.

- [Getting started](../README.md): install dependencies and launch the desktop.
- [Desktop](../desktop/README.md): available tabs and extension points.
- [Operation and file formats](operation.md): controls, controller mappings,
  snapshots and timelines.
- [Code guide](code-guide.md): ownership, data flow and reusable modules.
- [Desktop style](desktop-style.md): current Qt palette and presentation helpers.
- [IMU](imu.md): serial input, topics, estimation and limitations.
- [DYNAMIXEL](../ros2/saprog_dynamixel/README.md): servo configuration and ROS interfaces.
- [Robot description](../urdf/README.md): model assets, joint mapping and approximations.
- [MuJoCo simulation](mujoco-simulation.md): native physics, controller replay and walking-policy training.
- [Legacy Gazebo simulation](../ros2/saprog_simulation/README.md): passive ROS physics backend.
- [Simulation motion replay plan](simulation-motion-replay-plan.md): staged implementation,
  AX-18A assumptions, replay behavior and acceptance checks.
- [Single-leg test](single-leg-test.md): URDF calibration, sequence preview and vertical motion.
- [Testing](testing.md): current suites and their scope.

The desktop ROS worker currently supports Windows with WSL. The Qt shell and
local document editing can run without ROS; the ROS executables can also be
started directly in Linux. MuJoCo simulation runs natively; legacy Gazebo uses WSL.
There is no ROS timeline action or IMU calibration/zeroing service.
