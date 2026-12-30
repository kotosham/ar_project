# Object-Search Pipeline

See [Architecture](README.md) for host placement and [Modes](MODES.md) for
policy details. Commands are separated into [Simulation](../RUNBOOK.md#2-sim)
and [Physical Robot](../RUNBOOK.md#3-real).

## Mission Entry

The operator sends a `SeekObject` request using `fleet_comms send_mission`.
Its mode flag selects FLAT (`false`) or VLA (`true`); the exact command is in
the [runbook](../RUNBOOK.md#4-readiness-and-mission).
In VLA, the coordinator forwards the instruction
through internal `/vlm_mission`. The raw request, resolved target, detector
phrases, mission epoch, and request identifier support traceability.

## Perception

FLAT runs a continuous text-conditioned tracker. A detected mask with usable
aligned depth produces `/target_pixel`, where `x,y` are image coordinates and
`z` is depth in metres. No valid depth means no usable metric target, even if
the RGB detector found the correct object.

VLA requests target detections and, when needed, fixed-vocabulary office context
through `DetectTarget`. Numbered Set-of-Mark candidates, an annotated frame,
a map view, history, and notes form the planning observation. Target candidates
and context marks have different roles: only the former are approach targets.
A confirmation filter compares repeated detector responses; it does not enforce
different camera timestamps for the two calls.

## When the Target Is Absent

Both modes support an initial overview: forward, right, then left. The
opposite-side sweep is split through the forward heading to reduce the ambiguity
of a single 180-degree pose goal. After a turn, frame settling precedes detection.

FLAT then selects geometric frontiers from the SLAM occupancy grid. VLA uses
free corridors as the main exploration substrate and context objects to rank
plausible directions. It records observations by scan view. Context furniture
is not a destination to approach merely because it resembles the target's
environment.

The model receives robot pose on the map and image-side descriptions of marks.
Corridor summaries combine these observations; they are not a complete
object-level semantic map with independently localized context objects.

## When a Target Is Localized

The approach skill transforms pixel, depth, and camera intrinsics into a target
point in `map`, then computes a standoff pose. If that pose passes known-free
checks, Nav2 receives it directly. Otherwise, a bounded candidate is searched
and checked. Limited unknown-space probes are configurable; occupied and
out-of-map candidates remain invalid.

A successful bounded step means that an intermediate pose was reached, not that
the mission is complete. Both modes can retain a metric target lock and retry
toward the final goal after the object leaves view. A purely visual target memory
is weaker: it can guide reacquisition but is not a substitute for depth.

Nav2 may route around obstacles when a path exists. No policy can promise
arrival "by any means": unreachable goals, stale localization, or exhausted
recovery budgets must remain explicit failures.

## Completion and Evidence

Arrival at a saved final approach pose can be accepted without a new close-up
detection, because the object may no longer fit in the camera frame. This
criterion still depends on the original detection and localization being valid.
An automatic `DONE` event is not independent proof of semantic success.

Mission logs preserve decisions, action results, and timing. Human observation
supplies ground-truth success and progress labels in the physical evaluation.
See the [Experiment Protocol](../VLM_EXPERIMENT_PROTOCOL.md) for results and
measurement limitations.
