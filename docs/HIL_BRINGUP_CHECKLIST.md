# Physical Validation Checklist

For the real Pi and laptop deployment only. Commands are in the
[Real section](RUNBOOK.md#3-real) of the shared runbook; Gazebo uses its
[Sim section](RUNBOOK.md#2-sim). Unchecked items below are validation
tasks, not claims of observed failures.

## Before Power and Motion

- [ ] Place the robot on a stand for initial motor tests.
- [ ] Confirm an accessible physical emergency stop and a clear test area.
- [ ] Check CAN wiring, termination, drive IDs, and machine-specific configuration in `ar_project/config/epos4_diffdrive/`.
- [ ] Confirm `use_sim_time=false`, matching ROS transport/domain, and synchronized clocks on both hosts.
- [ ] Confirm no simulation or duplicate hardware launch is running.

## Drive and Stop Chain

- [ ] Verify both drives and controllers initialize without faults.
- [ ] Test small supervised commands with wheels raised, then confirm commanded zero actually stops the wheels.
- [ ] Test the command watchdog by stopping its upstream publisher.
- [ ] Verify `Stop` and cancellation terminate active Nav2 goals.
- [ ] Independently verify hardware quick-stop and coordinated fault handling; software zero velocity alone is not sufficient evidence.
- [ ] Test CAN loss and bus-off with a defined safe recovery procedure.
- [ ] Measure stop latency and stopping distance on the floor at intended test speeds.

## Collision Monitor

It is disabled by default in `hardware_bringup.launch.py`. Enable it explicitly
for validation; do not assume it is active merely because a configuration file
exists.

- [ ] Check lifecycle state, scan timestamps, and camera-to-base TF.
- [ ] Confirm the velocity chain includes `/cmd_vel_collision_safe` and reaches the drive controller without bypass.
- [ ] Verify slow-down and stop with supervised obstacle placement.
- [ ] Test rotation near obstacles and stale-scan behavior separately.
- [ ] Record whether each experiment ran with the monitor enabled.

## Sensors, Localization, and Load

- [ ] Confirm RGB and aligned depth reach the laptop relay and have matching usable timestamps.
- [ ] Confirm the local `/scan` source is fresh; at the documented 6 Hz camera profile, do not expect a guaranteed 10 to 15 Hz scan.
- [ ] Check EKF odometry, TF ownership, map correction updates, and the Pi map relay.
- [ ] Confirm RTAB-Map, detector, and planner image consumers use laptop-local `/camera_edge/*`.
- [ ] Confirm `frontier_extractor` publishes `/frontiers`; a listed topic alone is insufficient.
- [ ] Measure Pi load, frame age, network behavior, and clock offset while all consumers run.

## Navigation and Missions

- [ ] Wait for active planner, controller, and navigator lifecycle nodes.
- [ ] In FLAT, confirm continuous `rgb_tracker_node` publishes a usable target point after a prompt.
- [ ] In VLA, confirm the action detector, Qwen endpoint, and orchestrator are available.
- [ ] Test initial scan, post-turn settling, direct approach, and bounded approach separately.
- [ ] Verify intermediate arrival does not finish a mission and saved-target retries survive visual loss.
- [ ] Check a known unreachable goal and confirm the system reports failure or bounded recovery rather than unbounded retries.
- [ ] Compare automatic completion with physical arrival at the intended object.

## Failure and Logging Checks

- [ ] Test API timeout while the laptop remains running.
- [ ] Separately test laptop termination and Wi-Fi loss under supervision; require a safe outcome, not an assumed FLAT takeover.
- [ ] Inspect stale camera, map, and target behavior without bypassing safety gates.
- [ ] Confirm one logger per selected mode and distinct run IDs.
- [ ] Retain operator notes on false completion, manual termination, and ground truth.

These checks validate the physical configuration used for a run. They cannot be
replaced by passing unit tests or by earlier simulation results.
