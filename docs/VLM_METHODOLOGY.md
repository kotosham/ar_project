# Object-Search Methodology

This document describes the physical prototype and the two evaluated system
configurations. Runtime `vlm` identifiers denote the modular VLA configuration.
Results and manual labels are in the [Experiment Protocol](VLM_EXPERIMENT_PROTOCOL.md);
debug cases are in the [Issue Log](VLM_HIL_TRIALS_ISSUES_LOG.md).

## Physical Prototype

The differential-drive robot uses a Raspberry Pi 5, Maxon EPOS4 drives over
CAN and CiA-402, and an Intel RealSense RGB-D camera. ROS 2 Jazzy and
`ros2_control` connect navigation commands to wheel control. An EKF combines
wheel odometry and inertial information into the local pose estimate.

RGB supports text-conditioned object detection. Aligned depth supports metric
target reconstruction and a local laser scan through `depthimage_to_laserscan`.
Nav2, local obstacle processing, motor control, and command monitoring run on
Pi. Collision Monitor is available but hardware-default off; its presence in
the software must not be interpreted as an enabled or certified safety layer.

A laptop runs RTAB-Map, frontier extraction, perception, logging, and the
optional Qwen client. The physical deployment sends compressed RGB-D to one
laptop relay, which republishes local `/camera_edge/*` inputs. ROS communication
uses the configured Zenoh transport and synchronized host clocks.

## Two Configurations

**FLAT, the base vision language module:** the text request conditions a
continuous detector. The coordinator performs a fixed initial scan if needed,
then geometric frontier exploration and approach to a depth-backed detection.
It does not use Qwen for request interpretation or corridor selection.

**VLA, the modular vision-language-action system:** a vision-language model
interprets the request and selects atomic actions using perception, a map, and
memory. Navigation skills execute those decisions. The action-selection stage,
rather than prediction of wheel velocities, is the action component of this
ensemble. The implementation retains names such as `allow_vlm` and
`planner_orchestrator`.

Both configurations share the physical platform, navigation skills, target
geometry, and primary GroundingDINO with MobileSAM backend. They do not use
identical detector interfaces: FLAT consumes continuous target points, whereas
VLA requests candidate lists and scene context.

## Observation and Action Representation

The VLA observation includes a numbered Set-of-Mark RGB view, strict target
candidates, lower-threshold office context marks, a top-down map with robot
pose, action history, scan summaries, and previous skill results. Context marks
indicate relevant exploration directions but are not destinations.

Before search, a semantic resolver preserves direct object descriptions or
generates detector-friendly phrases for indirect requests. These phrases are
model outputs rather than handcrafted per-object synonym rules.

The model selects `TURN`, `DRIVE_FORWARD`, `DRIVE_TO_VISIBLE`, `DETECT_ALL`,
or `DONE`. It does not generate arbitrary map coordinates. The default loop
is synchronous, with a settling interval after turns. Deterministic overview,
target preference, action validation, anti-oscillation, and recovery policies
also affect the executed trajectory. `DRIVE_TO_LOCKED_TARGET` is an internal
execution operation, not part of the model-facing action enum.

The VLA target threshold is 0.60 and the context threshold is 0.30 in the
documented configuration. Repeated-call confirmation reduces transient target
noise but does not explicitly require two different source-image timestamps.
FLAT does not have an established equivalent two-independent-frame gate.
Detector confidence is a selection score, not a calibrated probability.

## Search and Approach

When no actionable target is found, both modes can inspect forward, right, and
left views. VLA records contextual summaries and favours free corridors, using
semantic cues to choose among them. FLAT uses frontier geometry, cluster
ranking, and hysteresis without semantic corridor reasoning.

A target pixel with valid aligned depth is reconstructed in the map frame
using camera intrinsics and TF. The approach server computes a standoff pose
and checks direct or bounded goals before invoking Nav2. Intermediate arrival
does not establish mission completion. Saved metric target locks allow both
modes to continue after the object leaves the image, subject to navigation
feasibility and recovery limits.

Partial occlusion can occur when a target is outside the initial view, at an
image edge, or behind furniture. A detector can return a candidate from partial
appearance, but navigation still needs valid depth. The experiments do not
provide a separate controlled occlusion benchmark or an occlusion-rate metric.

## Simulation and Transfer to Hardware

Simulation and real deployment share the mission and skill interfaces but not
all sensors, transport, or TF ownership. Current Gazebo bringup uses simulation
time, local RGB-D, Gazebo odometry, and RTAB-Map map TF. The physical robot uses
wall-clock time, RealSense, EKF, compressed cross-host images, and a Pi map
correction relay.

Earlier simulator detector comparisons used a different SLAM and sensing
configuration. Those results should not be treated as measurements of the
current Qwen planner or evidence that physical network and motor-safety cases
have been validated. See [Gazebo Validation](architecture/GAZEBO_WSL_TESTING.md).

## Experimental Procedure and Interpretation

The physical comparison contains five scenes and five retained episodes per
mode per scene. Conditions distinguish visible reachable targets, visible
targets beyond the initial mapped region, scan-revealed targets, corridor
search, and indirect requests. Start conditions and maps were reset for
repeated runs. Scene-specific prompts and manual interventions must be retained
when interpreting apparent repeatability.

Loggers record mission boundaries, state or action events, detections, skill
outcomes, and timing. Human observation supplies semantic success and manual
progress labels; automatic `DONE` alone is insufficient.

Success is reported as successful episodes out of five. Progress is reported
as mean and sample standard deviation, with the scene-specific rubric and
exceptions preserved. Scores include strategy quality, so they are not an
objective distance-to-goal measure or a blinded evaluation. Episode duration,
API planning latency, and detector telemetry measure different intervals.
Historical FLAT timing has a known instrumentation bias and cannot establish
a matched inference-speed comparison. Full details are in the protocol.

These experiments evaluate a complete ensemble. Shared geometry, automatic
guards, depth availability, SLAM, and Nav2 contribute to outcomes alongside
model reasoning. Five episodes per condition support descriptive comparisons,
not broad statistical generalization.
