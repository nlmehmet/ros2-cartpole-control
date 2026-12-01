# ROS 2 Cart-Pole Control

[![ROS Jazzy validation](https://github.com/nlmehmet/ros2-cartpole-control/actions/workflows/validation.yml/badge.svg?branch=main)](https://github.com/nlmehmet/ros2-cartpole-control/actions/workflows/validation.yml)

[Verified development CI](https://github.com/nlmehmet/ros2-cartpole-control/actions/runs/46373630909) · Current main status is shown by the badge.

A ROS 2 Jazzy implementation of a nonlinear cart-pole simulation with LQR and PID feedback control. The project builds on the standalone [numerical control study](https://github.com/nlmehmet/cartpole-balance-control).

[Original Turkish documentation](README.tr.md)

## Architecture

```mermaid
flowchart LR
  S["sim_node: RK4 plant, 200 Hz"] -->|"state"| C["controller_node: PID / LQR"]
  C -->|"force"| S
  S --> L["logger_node: CSV"]
  C --> L
  R["Push / reset services"] --> S
```

The simulator publishes `/cartpole/state` as a Float64MultiArray in the order x, velocity, angle, angular velocity. The controller publishes `/cartpole/force` in newtons, limited to ±30 N. The logger subscribes to both topics. The simulator waits for the first controller message by default to avoid the open-loop startup race.

## Demonstration

![Measured ROS LQR cart-pole telemetry animation](docs/media/lqr.gif)

The animation is reconstructed from the **654 recorded LQR state samples** in the passing [ROS Jazzy integration run](https://github.com/nlmehmet/ros2-cartpole-control/actions/runs/46500367530). It contains 80 frames and is not Gazebo GUI footage or physical hardware. The original archived [CSV data](docs/media/lqr.csv) is retained. The downloaded CI artifact contained only the LQR CSV; the GIF was re-rendered using the repository's `tools/render_telemetry.py`. The PID launch test also passed (602 CSV rows reported by CI), but the original PID CSV was not in the archived artifact.

Reproduce the animation from the recorded data with NumPy, Matplotlib and Pillow:

```bash
python3 tools/render_telemetry.py docs/media/lqr.csv /tmp/cartpole-demo.gif
```

Choose a fresh output path. This diagnostic trace is not a comparative controller benchmark.

## Historical plots

![LQR run](results/lqr_run.png)
![PID run](results/pid_run.png)

The recorded comparison starts with a 10° tilt and applies a disturbance during a single simulation run. The original documentation reports approximately 6 s versus 11 s for cart-position recovery after the push (LQR versus position-feedback PID), while PID exhibits smaller angular excursions in that run. These values were read from plots and are not statistical or hardware validation.

## Run with ROS 2 Jazzy

Use the included `.devcontainer/` or a configured Jazzy workspace.

```bash
colcon build --symlink-install
source install/setup.bash
ros2 launch cartpole_ros cartpole.launch.py
# Alternative:
ros2 launch cartpole_ros cartpole.launch.py controller:=pid
```

See the Turkish guide for topic inspection and push/reset services. The current plot tool validates CSV data and refuses to overwrite existing output; use a fresh path.

## Numerical tests without ROS

```bash
cd src/cartpole_ros
python3 -m pytest -q
```

The existing tests check equilibrium, linearization, open-loop instability, LQR stability and closed-loop recovery in the numerical model. They do not launch ROS nodes or test DDS.

## ROS integration smoke test

The hosted CI also builds the Jazzy workspace in its ROS container and exercises the installed LQR and PID launches. From a built and sourced workspace, in an isolated ROS domain:

```bash
ROS_DOMAIN_ID=73 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 tools/ros_launch_smoke.py
```

This smoke test checks node discovery, finite state and bounded force messages, push/reset service responses, CSV structure and process shutdown. It does not establish real-time performance, physical hardware safety or numerical convergence of the distributed feedback loop.

## Limitations

Simulation only; assumes full-state measurement. Wall-clock timers, one-step feedback delay, hand-tuned gains and single-run comparisons limit conclusions. The runtime smoke test is separate from numerical stability checks; hardware and real-time performance require further verification. The package declares MIT in metadata; a repository-wide license file and maintainer contact still require confirmation.
