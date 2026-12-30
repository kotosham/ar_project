# Operating Modes and Execution Policy

The scientific comparison is between the FLAT vision language module and the
modular VLA system. The implementation names the latter `vlm`; do not rename
existing APIs or logs when interpreting the results.

## Shared Substrate

Both modes use `search_coordinator` skills and Nav2: `ExploreFrontier`,
`GoToPose`, `ApproachDetection`, `GetObservation`, and `Stop`. On the robot
these execute on Pi; in simulation they execute on the Gazebo host.
[Simulation](../RUNBOOK.md#2-sim) and [Real-Robot](../RUNBOOK.md#3-real)
bringups differ in clock, sensors, TF ownership, and image distribution.

## FLAT

```text
request -> target prompt -> initial detection window
        -> fixed scan if needed -> geometric frontier exploration
        -> depth-backed target -> approach -> final arrival or failure
```

FLAT uses the continuous tracker, not the action detector alone. It has no
semantic request resolver or Qwen corridor ranking. Frontier extraction uses
free cells bordering unknown space in the SLAM `/map`, with clustering,
size/distance scoring, hysteresis, and failed-goal handling. This is a geometric
policy, not literal random sampling.

The initial overview defaults to right 90 degrees, left 90 degrees back to
forward, then left 90 degrees to the opposite side. A target can interrupt it.
The coordinator waits for settling and a detection window at each view.

A usable point starts approach. `flat_target_lock` preserves the metric target
after a bounded step; visual loss alone must not erase it. Without valid depth,
an RGB box cannot establish that lock. False detections with plausible depth
can still produce a wrong goal and automatic success.

## VLA, Runtime Mode `vlm`

The orchestrator first asks the model to distinguish a concrete object name
from an indirect description and to generate detector-friendly search phrases.
No per-class synonym table is needed for this semantic resolution.

Each planning observation can include the target, Set-of-Mark image, strict
target marks, context marks, rendered map with robot pose, scan summaries,
history, and skill outcomes. The model-facing vocabulary is:

| Action | Meaning |
| --- | --- |
| `TURN` | Select a relative viewing-angle change. |
| `DRIVE_FORWARD` | Select a displacement along the current heading, executed as a checked pose goal. |
| `DRIVE_TO_VISIBLE` | Approach an eligible target mark. |
| `DETECT_ALL` | Refresh the fixed DINO scene-context vocabulary. |
| `DONE` | Propose mission completion. |

Qwen does not output velocity commands or arbitrary map coordinates. The
default loop is discrete: observe, plan, execute, settle if needed, observe
again. `async_replan=false` is the default; asynchronous replanning remains an
optional implementation path, not the documented experiment default.

## Deterministic Actions and Guards

These mechanisms are part of the system, not independent model reasoning:

| Mechanism | Effect |
| --- | --- |
| Initial scan | Generates the structured overview when no actionable target is available. |
| Candidate and action validation | Rejects nonexistent marks, invalid arguments, and context-as-target requests. |
| Target preference and edge handling | Can replace exploration with approach or a viewpoint correction for an eligible target. |
| Visual target recovery | Uses a recent confirmed observation to guide reacquisition within its recovery limits. |
| Metric target lock | Retries the saved map point without requiring the object to remain visible; `DRIVE_TO_LOCKED_TARGET` is internal, not a Qwen action enum. |
| Blocked-target recovery | Repositions or reveals map before retrying the saved target, within a finite budget. |
| Exploration and anti-oscillation policy | Can replace repetitive turns or unsuitable probes; context marks are cues, not destinations. |
| Minimum effective turn | Normalizes high-level turns smaller than 0.60 rad; it does not change Nav2's low-level angular corrections. |
| Completion guard | Rejects premature `DONE`; final-pose arrival and saved-target state can establish completion without a fresh close-up box. |

The planner rationale and final executed action can differ. Inspect action
sources, guard rationales, and skill results when analysing a run. In particular,
a known-free pose test does not override Nav2 costmap or collision checks.

## Degradation Boundaries

Timeouts and the circuit breaker can make the edge orchestrator select its
local `MockVlmClient` fallback policy. This is not equivalent to transferring
ownership to the standalone Pi FLAT mission FSM.

Local drive control and obstacle processing need not wait for an API response.
However, terminating the laptop or losing Wi-Fi removes detector, SLAM, and
frontier updates. A retained map correction or active Nav2 goal does not
guarantee continued accurate search. Validate stopping, freshness, recovery,
and cancellation on the physical system rather than assuming seamless fallback.

The historical [FLAT Baseline](../FLAT_BASELINE.md) and [Phase 2 Plan](../phase2_plan.md)
describe earlier gates and intentions; neither replaces the current runbook.
