# Repositories and ROS Interfaces

This inventory describes implemented interfaces. It is not a proposed
`PlanRequest` or `PlanDecision` protocol. The current planner uses atomic
actions and skill clients.

## Package Ownership

| Repository | Package or Directory | Responsibility |
| --- | --- | --- |
| `ar_project` | `ar_project` | Hardware and simulation launches, robot description, control, navigation configuration, camera relay. |
| `ar_project` | `ar_project_msgs` | Skill actions and navigation-support messages. |
| `ar_project` | `search_coordinator` | Mission executive, skill servers, approach geometry, map relay, frontier extractor. |
| `ar_project` | `fleet_comms` | Mission sender, health, QoS, dashboard, loggers. |
| `object_tracking` | `object_tracking` | Continuous tracker, action detector, segmentation backends, Set-of-Mark. |
| `object_tracking` | `object_tracking_msgs` | Mission, detection, and planning definitions. |
| `object_tracking` | `planner_orchestrator` | Semantic resolver, Qwen client, action planning, memory, guards. |

Both interface packages are lightweight ROSIDL packages. Pi needs
`object_tracking_msgs`, not the ML weights or planner runtime. RTAB-Map and
frontier extraction run on the laptop in hardware deployment even though their
launches and extractor code belong to `ar_project`.

## Mission and Perception

Definitions in the companion repository are the field-level source of truth:
[object_tracking_msgs](https://github.com/kotosham/object_tracking/tree/robust/object_tracking_msgs).

| Interface | Main Fields and Role |
| --- | --- |
| `SeekObject.action`, `/seek_object` | Goal: `instruction`, `request_id`, `mission_epoch`, `allow_vlm`. Result: `outcome`, `final_pose`, `summary`. Feedback: state, subtask, progress, epoch. |
| `DetectTarget.action`, `/detect_target` | Query and confidence threshold; result candidates and annotated compressed image. Images are read from the detector's subscriptions, not embedded in each request. |
| `Candidate.msg` | Mark ID, label, confidence, pixel with depth, frame, timestamp, bounding box. |
| `AtomicAction.msg` | `TURN`, `DRIVE_FORWARD`, `DRIVE_TO_VISIBLE`, `DETECT_ALL`, `DONE`, with arguments and rationale. |
| `Notes.msg` | Mission epoch, summary, facts, token estimate. |
| `PlanStep.msg` | Skill-oriented compatibility interface; not the current Qwen atomic-action vocabulary. |

`/target_prompt` remains the FLAT prompt bridge. `/target_pixel` remains the
depth-backed point consumed by approach skills. These topics were not removed.
`/vlm_mission` is the internal coordinator-to-orchestrator mission channel.

## Navigation Skills

Definitions: [ar_project_msgs/action](../../ar_project_msgs/action).

| Action | Purpose and Important Result |
| --- | --- |
| `GoToPose` | Sends a pose goal through Nav2; reports outcome and reached pose. |
| `ExploreFrontier` | Selects a frontier ID, or best available when ID is -1; reports selected frontier and navigation outcome. |
| `ApproachDetection` | Uses a fresh pixel or `locked_target_point`; returns `target_point`, `final_goal_pose`, `bounded_step`, and `final_distance_m`. |
| `GetObservation` | Observation wrapper returning view, candidates, and observer pose. |
| `Stop` | Stop modes and zero-velocity feedback; physical quick-stop validation is a separate requirement. |

A skill's `SUCCEEDED` means that skill's requested segment completed. For
`ApproachDetection`, inspect `bounded_step` before interpreting it as final
mission arrival. Navigation completion is not independent object verification.

## Navigation-Support Messages

Definitions: [ar_project_msgs/msg](../../ar_project_msgs/msg).

- `Frontier`: cluster ID, centroid, size, score, and distance.
- `FrontierArray`: list, committed ID, and `source_has_unknown`.
- `MapOdomCorrection`: transform, covariance, fitness, sequence, relocalization flag.
- `Heartbeat`: producer, status, load, latency, and mission epoch.

Requests and results carry mission identifiers so resets and stale work can be
distinguished. This does not remove the need to test cancellation and Nav2
readiness.

## Deployment References

- [Sim section](../RUNBOOK.md#2-sim): simulation-time nodes and direct simulated images.
- [Real section](../RUNBOOK.md#3-real): Pi skills, laptop inference, compressed camera relay.
- [Data Flow](DATA_CONTRACTS.md): directions and data representations.
