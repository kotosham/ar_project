# Optional Docker Configuration

The Compose files are an integration scaffold, not the canonical physical
bringup or a validated replacement for the native instructions. Prefer
[Simulation](../docs/RUNBOOK.md#2-sim) or
[Physical Robot](../docs/RUNBOOK.md#3-real) for the current complete
sequences.

## Profiles and Scope

| Profile | Starts | Important Limitation |
| --- | --- | --- |
| `sim` | Headless `flat_sim_bringup` | No continuous FLAT detector or experiment logger. |
| `edge` | Action detector and orchestrator | Not a complete hardware edge stack; no camera relay, SLAM, or frontier producer. |
| `all` | Both groups | Does not make the action detector a continuous FLAT target publisher. |

The current Compose detector explicitly uses simulation time, while the
orchestrator command does not explicitly set it. Image subscriptions, clocks,
and ML dependencies must be checked before end-to-end use. Historical comments
calling the detector YOLOE do not select that backend; inspect its actual
parameters and node defaults.

## Build Scaffold

The build context expects sibling `ar_project` and `object_tracking`
repositories. From this directory:

```bash
docker compose --profile sim build
docker compose --profile sim up
```

This starts the base simulator, not a complete object-search experiment.
Check lifecycle readiness before sending goals. Do not bypass the executive by
publishing directly to drive-controller topics.

GPU services require the host's NVIDIA container support. Weights are mounted,
not supplied by Git. API credentials use the ignored `vlm.env` file.
Do not assume that missing credentials select mock mode; configure the planner
explicitly and inspect startup logs.

Container-local DDS configuration is separate from the physical Zenoh transport.
The Compose setup does not reproduce CAN drive faults, RealSense timing,
physical braking, or Pi resource limits.
