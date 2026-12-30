# QoS and Heartbeat Policy

Reusable profile definitions live in
[fleet_comms/qos.py](../fleet_comms/fleet_comms/qos.py).
Inspect the actual endpoint with `ros2 topic info <topic> -v`; a profile name
alone does not prove every launch uses it.

## Available Profiles

| Profile | Reliability | Durability | Depth | Deadline | Purpose |
| --- | --- | --- | ---: | --- | --- |
| `control_cmd` | Reliable | Volatile | 1 | 2 s | Command and control traffic. |
| `control_cmd_latched` | Reliable | Transient local | 1 | None | Latest retained state or prompt. |
| `liveliness_status(p)` | Reliable | Volatile | 1 | 1.5 times p | Periodic heartbeat, manual liveliness lease of 3 times p. |
| `correction_lowrate` | Reliable | Volatile | 1 | 1 s | Map correction; relay retains its own last-good value. |
| `detection_stream` | Best effort | Volatile | 1 | 1.5 s | Offered periodic detection stream only. |
| `detection_stream_nodeadline` | Best effort | Volatile | 1 | None | Sporadic target-point consumption. |
| `media_besteffort` | Best effort | Volatile | 1 | None | Freshest-only image transport. |

Action result payloads do not acquire an independent QoS because they contain an
image or candidates; QoS belongs to the action's actual ROS endpoints.

## Target Points and Retained Events

`/target_pixel` is sporadic: no visible depth-backed target means no sample.
Consumers must not request a finite offered deadline the publisher cannot
satisfy. Freshness is checked in application code.

A transient-local activity publisher can replay previous mission events to a
new logger. Persistent loggers must avoid treating replay as new episodes.
Use event stamps, logger receive times, and mission identifiers to diagnose
duplication.

## Heartbeat Limitations

Heartbeat producers identify themselves by node name. The monitor can use QoS
events and timer-based stale detection. Some middleware versions do not support
all event callbacks, so a warning about timer fallback does not by itself prove
producer failure.

Heartbeat warnings are diagnostic evidence, not proof of a validated autonomous
takeover. API fallback, stale camera handling, map correction holding, and
physical stopping are separate mechanisms.

## Environment Scope

On hardware, use the configured Zenoh link and wall-clock synchronization.
Compressed images feed a single laptop relay; raw laptop-local images are then
shared with perception and SLAM. In simulation, all consumers can use local raw
images and Gazebo time. See [Data Flow](architecture/DATA_CONTRACTS.md) and the
shared [Runbook](RUNBOOK.md).
