# Gazebo Validation

This document is simulation-only. Follow the [Sim section](../RUNBOOK.md#2-sim)
for commands and the [Physical Validation Checklist](../HIL_BRINGUP_CHECKLIST.md)
for real hardware. The current stack uses ROS 2 Jazzy and Gazebo Harmonic,
not Gazebo Classic.

## What the Full-Stack Launch Provides

`flat_sim_bringup.launch.py` starts simulated RGB-D and scan, Gazebo odometry,
RTAB-Map, Nav2, frontiers, and the executive. Its default control path is Gazebo
DiffDrive. A continuous detector and logger must be started separately.

`vlm_sim_bringup.launch.py start_edge:=true` includes that stack and starts
the action detector and VLA planner, plus monitoring and the VLA logger by
default. Use one base bringup only. Both variants use simulation time and
direct simulated image topics; they do not need the physical camera relay or
Pi map correction relay.

The lower-level `launch_sim.launch.py` also exposes `use_ros2_control` for
control integration tests. That alternative does not emulate the EPOS4 CAN
hardware interface.

## Recommended Checks

| Test | Observe |
| --- | --- |
| Clock and images | `/clock`, RGB-D timestamps, depth encoding, usable camera information. |
| Navigation readiness | Active lifecycle nodes and required TF before dispatching a mission. |
| Geometric exploration | Extractor publisher, unknown cells in `/map`, clusters, selected frontier, failure reasons. |
| Direct target approach | Correct pixel/depth transform and final standoff pose. |
| Bounded target approach | Checked intermediate goal; no mission completion at the first segment. |
| Visual loss | Saved metric target continues approach without requiring a close-up image. |
| Initial overview | Correct view sequence, post-turn settling, and target interruption. |
| Invalid model action | Explicit validation or guard rationale, not silent success. |
| API timeout | Fallback selection while the orchestrator process remains running. |
| Reset and cancellation | Old mission work cannot complete the new mission. |

A bus billboard is the default integration target; `oscillation.world` supports
frontier tests. Neither is equivalent to the physical office-scene evaluation.

## WSL and Rendering

If Gazebo rendering fails, inspect the graphics environment before diagnosing
the executive. `GZ_IP=127.0.0.1` is included in the single-host prefix. Headless
launch does not eliminate off-screen camera rendering costs. Software rendering
may help diagnosis but changes performance.

Network-loss injection and virtual CAN depend on kernel support. Check the
actual WSL kernel before using `tc netem` or `vcan`; these facilities must not
be assumed available. A local Zenoh smoke test can validate routing but does
not measure real Wi-Fi congestion or cross-host clock error.

## What Simulation Does Not Establish

Real stopping distance, drive faults, CAN bus-off recovery, physical depth
holes, Pi resource limits, and laptop-to-Pi network behavior require hardware
tests. Historical simulator detector results used different sensing and SLAM
configuration; do not attribute them to the current VLA planner.

Report simulation integration results separately from the five-scene physical
comparison. Record world, backend, device, clock configuration, model revision,
and whether the planner was real or mock.
