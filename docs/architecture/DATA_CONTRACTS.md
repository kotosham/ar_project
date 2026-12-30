# Implemented Data Flow

This document describes the native physical deployment. Simulation differences
are listed separately below. Earlier event-keyframe bandwidth estimates are not
measurements of the current continuous RGB-D pipeline.

## Camera Path on the Physical Robot

```text
Pi RealSense
  raw RGB and aligned depth -> local /scan and local consumers
  compressed RGB + compressed depth + camera information
                | Wi-Fi
                v
Laptop camera relay
  /camera_edge/color/image_raw
  /camera_edge/aligned_depth_to_color/image_raw
  /camera_edge/color/camera_info
                |
                +-> RTAB-Map
                +-> continuous FLAT tracker OR VLA action detector
                +-> VLA camera observation
```

The intended path has one laptop relay receiving the compressed camera streams
and decoding them for local subscribers. It is a continuous stream, not a
`DetectTarget` request containing a keyframe. The detector action request
contains query metadata; it reads images already available on the laptop.

The hardware runbook requests RGB 640x480 at 6 Hz and native depth 424x240 at
6 Hz. Alignment reprojects depth into the color grid; do not interpret native
depth resolution as the aligned image resolution.

**Do not point laptop detector or SLAM nodes at Pi raw image topics.** That
creates an additional cross-host raw subscription. RViz, debugging tools, and
manual topic echoes can also introduce extra subscriptions. This is a launch
convention, not a network access-control guarantee.

## Main Channels

| Channel | Producer to Consumer | Representation |
| --- | --- | --- |
| Compressed RGB-D and CameraInfo | Pi camera to laptop relay | Compressed image transports and calibration metadata. |
| `/scan` | Pi depth conversion to Pi Nav2 and optional Collision Monitor | `LaserScan`, generated locally. |
| `/odometry/filtered` | Pi EKF to navigation and interested consumers | `Odometry` and local odometry TF. |
| `/map` | Laptop RTAB-Map to navigation, approach checks, frontier extractor, planner map view | `OccupancyGrid`; free, occupied, unknown. |
| `/map_odom_correction` | Laptop correction publisher to Pi `map_odom_relay` | `MapOdomCorrection`, gated then rebroadcast as TF. |
| `/frontiers` | Laptop extractor to Pi exploration skill | `FrontierArray` in map coordinates. |
| `/target_pixel` | FLAT tracker, or VLA selected-candidate bridge, to approach skill | `PointStamped`: pixel u, v, depth in metres. |
| `/seek_object` | Mission sender to coordinator | `SeekObject` action. |
| `/vlm_mission` | Coordinator to VLA orchestrator | Internal mission instruction. |
| Skill actions | Executive or orchestrator to coordinator | Pose, frontier, approach, observation, stop. |
| Health and activity | Producers to monitoring and loggers | Heartbeats, status, decisions, action results. |

`map_odom_relay` uses last-good correction and freshness/jump/uncertainty gates.
Holding the last correction cannot prevent accumulated odometry error during
long outages. ROS TF and map traffic also crosses hosts where subscribed;
the deployment does not isolate every non-camera stream to Pi.

## Target Geometry and Freshness

The approach server uses camera intrinsics, pixel depth, and TF to reconstruct
a target in `map`. In current code this is implemented in
`search_coordinator/skills.py` and `approach_geometry.py`, not by launching the
legacy `target_pixel_to_goal.py` node as the main mission executor.

A timestamped pixel is not proof of a new inference. VLA can republish a
selected candidate while a skill runs; repeated messages must not be interpreted
as independent detections. The two-call target confirmation filter likewise
does not explicitly require different source image timestamps.

Once metric localization has established a saved target and final standoff
pose, approach can continue without fresh visual confirmation at every segment.
Otherwise, a stale or depth-invalid detection must not create a new goal.

## Physical Transport and Clock

Use the same [Transport Configuration](../../deploy/transport/README.md) on Pi
and laptop. The primary deployment uses `rmw_zenoh_cpp` with a configured
router; [chrony](../../deploy/time_sync/README.md) aligns wall-clock timestamps.
QoS profiles live in `fleet_comms`; exact tolerances are node parameters, not
universal end-to-end guarantees.

Measure bandwidth, delay, dropped frames, sensor age, and host load on the
actual link. Compression ratios and model timings depend on image content and
hardware; no fixed Wi-Fi capacity budget is established by these documents.

## Simulation Is Different

The [Sim section](../RUNBOOK.md#2-sim) uses one host and Gazebo
`/clock`. Perception consumes local simulated `/camera/camera/*` raw topics.
RTAB-Map publishes map TF directly; no physical relay is added. The simulation
base provides `/odom`, not the hardware EKF topic. Single-host topic delivery
does not validate physical Wi-Fi or camera timing.

## Failure Boundary

The reactive command chain is local to Pi, but full search depends on the
laptop's map, perception, and frontier outputs. API fallback inside a live
orchestrator and loss of the entire edge host are different failure cases.
Collision Monitor is configurable and hardware-default off; freshness and stop
behavior require [physical validation](../HIL_BRINGUP_CHECKLIST.md).
