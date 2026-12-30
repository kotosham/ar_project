# Wheeled-Robot Object Search

ROS 2 Jazzy navigation and execution stack for a differential-drive mobile
robot. The `robust` branch supports Gazebo simulation and a physical Raspberry
Pi 5 robot with an edge laptop. Perception and the action planner are in the
companion [object_tracking repository](https://github.com/kotosham/object_tracking/tree/robust).

## Two Search Modes

| Mode | Decision process | Mission flag |
| --- | --- | --- |
| FLAT, base vision language module | Text-conditioned detection, fixed initial scan, geometric frontier exploration, Nav2 approach. No Qwen planner. | `false` |
| VLA, vision-language-action system | Qwen interprets the request and selects atomic actions using camera, map, detections, and memory. Shares the navigation skills with FLAT. | `true` |

VLM means vision-language model. VLA here denotes the modular combination of
perception, a vision-language action planner, and a navigation executor, not a
model that directly predicts wheel velocities. Existing code, parameters, and
logs call the VLA mode `vlm`; these identifiers are retained.

## Start Here: Simulation or Physical Robot

**Choose one environment. Do not combine their bringup commands.**

| | Simulation | Physical Robot |
| --- | --- | --- |
| Instructions | [Sim section](docs/RUNBOOK.md#2-sim) | [Real section](docs/RUNBOOK.md#3-real) |
| Hosts | One Gazebo host | Raspberry Pi 5 and edge laptop |
| Clock | `use_sim_time=true`, Gazebo `/clock` | `use_sim_time=false`, synchronized host clocks |
| Sensors and odometry | Gazebo RGB-D, `/odom` | RealSense RGB-D and IMU, EKF `/odometry/filtered` |
| Detector images | `/camera/camera/*` | Laptop-local `/camera_edge/*` |
| Base launch | `flat_sim_bringup.launch.py` or `vlm_sim_bringup.launch.py` | Separate Pi hardware and laptop edge launches |

Both environments use the shared `fleet_comms send_mission` command.
The [Runbook](docs/RUNBOOK.md) is the single source for setup, terminal commands,
and mission dispatch. A detector is required in both modes: continuous tracking
for FLAT, `DetectTarget` action server for VLA.

## Repository Layout

| Directory | Responsibility |
| --- | --- |
| `ar_project/` | Robot description, hardware interface, navigation configuration, launch files, camera relay. |
| `ar_project_msgs/` | Skill actions, frontiers, map correction, heartbeat interfaces. |
| `search_coordinator/` | Mission executive, navigation skills, approach geometry, frontier extractor, map relay. |
| `fleet_comms/` | Mission CLI, QoS, health monitoring, dashboard, experiment loggers. |
| `deploy/` | Transport, clock synchronization, build helpers. |
| `docker/` | Optional container configuration; separate from native hardware bringup. |

On hardware, Pi owns motor control and Nav2. The laptop owns RTAB-Map, frontier
extraction, perception, and the optional Qwen client. One compressed RGB-D path
feeds a laptop relay; laptop consumers use its local raw topics.

## Documentation

- [Runbook](docs/RUNBOOK.md): setup, Sim and Real launch sequences, missions, and diagnostics.
- [Architecture](docs/architecture/README.md), [Modes](docs/architecture/MODES.md), and [Interfaces](docs/architecture/REPOS_INTERFACES.md).
- [Physical Validation Checklist](docs/HIL_BRINGUP_CHECKLIST.md) and [Validation Backlog](docs/ROADMAP.md).
- [Methodology](docs/VLM_METHODOLOGY.md), [Experiment Protocol and Results](docs/VLM_EXPERIMENT_PROTOCOL.md), and [Trials and Fixes](docs/VLM_HIL_TRIALS_ISSUES_LOG.md).

This is a research prototype, not a certified safety system. Collision Monitor
is optional and disabled by default in the hardware launch. Confirm the physical
stop chain and sensor freshness before autonomous motion. Loss of the laptop
also removes SLAM, perception, and frontier updates; continued autonomous search
under that condition is not guaranteed.
