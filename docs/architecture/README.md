# Implemented Architecture

This section describes the current `robust` implementation, not the original
design proposal. Launch procedures are in the
[Simulation](../RUNBOOK.md#2-sim) and [Real-Robot](../RUNBOOK.md#3-real)
sections of the shared runbook.

## Layers

```text
Perception and planning:
RGB-D -> target/context detections -> Qwen and mission memory
                                         |
                                  atomic action
                                         v
Executive and skills:
SeekObject -> scan / exploration / approach / pose goal / stop
                                         |
                                         v
Navigation and control:
Nav2 -> velocity command chain -> differential-drive controller
```

FLAT uses text-conditioned perception with an executive policy but no Qwen
planner. VLA adds semantic request interpretation and atomic-action selection.
VLA is an ensemble of models and methods, not direct prediction of motor
commands. Runtime names `vlm`, `allow_vlm`, and `VLM_*` remain unchanged.

## Host Placement

| Component | Physical Robot | Simulation |
| --- | --- | --- |
| Sensors | RealSense on Pi; local depth-derived `/scan` | Gazebo RGB-D and depth-derived `/scan` |
| Local pose | Pi EKF, `/odometry/filtered` | Gazebo `/odom` and odometry TF |
| Navigation and drive | Pi Nav2, ros2_control, EPOS4 over CAN | Nav2 and Gazebo DiffDrive by default |
| RGB-D distribution | Compressed Pi stream, one laptop relay, local `/camera_edge/*` | Local simulated `/camera/camera/*` |
| SLAM | Laptop RTAB-Map, map correction to Pi relay | RTAB-Map publishes map TF directly |
| Frontiers | Extractor on laptop; exploration skill on Pi | Extractor and skill on simulation host |
| Perception | Laptop continuous tracker or action detector | Same host, simulation time |
| Action planner | Laptop HTTP client to configurable model endpoint | Same client on simulation host |

Local obstacle processing and drive control do not wait for Qwen requests.
However, global localization corrections, maps, new frontiers, and detections
depend on laptop services in the physical deployment.

## Decisions and Execution

The model selects an action and may reference a target `mark_id`; it does not
invent map coordinates. Navigation skills compute metric goals from image
coordinates, depth, intrinsics, and TF. They check direct and intermediate
approach goals, then ask Nav2 to plan and execute. A map check is not a guarantee
that the current costmaps admit a route.

Execution guards validate or replace model actions. Deterministic initial scans,
saved-target retries, and blocked-target recovery may also generate actions
without a Qwen call. Logs must distinguish the model proposal from the executed
action; the entire trajectory is not attributable solely to Qwen.

## Documents

- [Solution Overview](SOLUTION_OVERVIEW.md): end-to-end search and approach.
- [Operating Modes](MODES.md): policies, guards, and degradation boundaries.
- [Data Flow](DATA_CONTRACTS.md): actual camera, map, detection, and control paths.
- [Repositories and Interfaces](REPOS_INTERFACES.md): package ownership and ROS definitions.
- [Gazebo Validation](GAZEBO_WSL_TESTING.md): simulation-only tests and physical limits.
- [Validation Backlog](../ROADMAP.md): implemented components versus unverified guarantees.

Collision Monitor exists but is disabled by default on hardware. Confidence
thresholds, temporal confirmation, and target locks reduce specific failures;
they do not eliminate false positives, depth errors, or collision risk.
