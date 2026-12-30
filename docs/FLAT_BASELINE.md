# Historical FLAT Integration Baseline

This is an earlier simulation gate record, not the current runbook or the
five-scene physical evaluation. Use the shared runbook's
[Sim](RUNBOOK.md#2-sim) and [Real](RUNBOOK.md#3-real) sections and the
[Experiment Protocol](VLM_EXPERIMENT_PROTOCOL.md).

## Recorded Checks

- The consolidated simulator launched Gazebo, RTAB-Map, Nav2, frontier extraction, and the coordinator.
- A rotation seed in a bounded world produced 22 frontiers.
- A prior seeded FLAT search, detection, and approach cycle completed using YOLOE and Nav2.
- Logic tests covered frontier hysteresis, mission reset, and stale requests.

The base simulator did not include a continuous target detector. A standalone
`DetectTarget('bus')` response validated the action detector, not the complete
FLAT continuous-target path.

## Historical Timing Observations

| Observation | Recorded Value | Scope |
| --- | --- | --- |
| Warm YOLOE detector | Approximately 25 ms | Earlier backend observation, not current DINO telemetry. |
| Cold load and prompt change | Approximately 5.6 s and 0.87 s | Loading and reconfiguration, not steady inference. |
| One frontier transfer | Approximately 13.4 s | One seeded navigation run. |
| Reaction and approach | Approximately 20 s total | One seeded completion. |

These numbers are not matched Pi performance or a standardized comparison with
the later physical scenes.

## Integration Issue and Limits

On a resource-limited WSL host, Nav2 activation was incomplete when exploration
started. `terminal=no_server` caused valid frontiers to be treated as failed.
The case motivated checking lifecycle readiness separately from launch timers.

The current FLAT implementation additionally has an initial scan and metric
target memory. Historical claims of freshness-only success or seamless
VLA-to-FLAT operation after edge loss do not describe all current paths; see
[Modes](architecture/MODES.md). Real CAN, braking, and cross-host failure tests
require physical validation.
