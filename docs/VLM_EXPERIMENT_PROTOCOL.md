# Wheeled-Robot Experiment Protocol

Physical comparison of FLAT, the base vision language module, and VLA, the
modular vision-language-action system. VLA retains the runtime and log name
`vlm`. There are five retained episodes per mode per scene, 50 episodes total.
Simulation results are separate and are not included in these counts.

## Data and Procedure

Raw event logs and CSV summaries are stored outside the source repositories:

```text
~/ros2_ws/experiment_logs/vlm_missions/vlm_scene_*.csv
~/ros2_ws/experiment_logs/vlm_missions/vlm_scene_*.jsonl
~/ros2_ws/experiment_logs/flat_missions/flat_scene_*.csv
~/ros2_ws/experiment_logs/flat_missions/flat_scene_*.jsonl
```

An episode is bounded by `mission_start` and `mission_end`. Warm-up or
discarded development runs are not part of the retained five. Start conditions
and maps were reset for repetition. Scene 5 FLAT includes two manually closed
unsuccessful episodes; one start time was reconstructed, so those durations
are not precise measurements.

The robot uses Pi navigation and control with laptop SLAM, frontier extraction,
and GroundingDINO with MobileSAM. FLAT uses a continuous detector and fixed
scan/frontier policy. VLA uses semantic request resolution, target/context
observations, Qwen action selection, and execution guards. Both modes can
retain a depth-backed metric target. See [Methodology](VLM_METHODOLOGY.md) and
the [Issue Log](VLM_HIL_TRIALS_ISSUES_LOG.md).

## Scenes and Observed Behavior

Raw scene numbers below are preserved; never renumber the existing filenames.
Presentations that place scan reveal before visible-unmapped search swap scenes
2 and 3 relative to these files.

| Scene | Setup | Target and Observations |
| ---: | --- | --- |
| 1 | Visible, reachable | Drawer cabinet directly ahead. Both modes complete direct approach. |
| 2 | Visible, unmapped | Distant office chair in the starting view. VLA retains the intended direction. In four FLAT runs invalid depth prevents a usable initial target; scan reveals a different chair. |
| 3 | Scan reveal | Office chair revealed by a right turn. Both modes normally approach after scan; one FLAT under-turn leads to frontier exploration and a different chair. |
| 4 | Corridor search | Office chair in the left corridor, absent during initial overview. VLA uses corridor context; FLAT follows geometric frontiers. |
| 5 | Indirect request | Mixed furniture and sitting-related descriptions, not five identical prompts. VLA resolves detector phrases; FLAT sends the raw descriptions. |

Scene 4 VLA has one failure after a visual candidate lacks usable depth and
does not establish a reliable metric lock. FLAT finds a chair in runs 1 and 5
after extended non-semantic exploration; runs 2, 3, and 4 stop at furniture or
a wall after suspicious detections and are manually unsuccessful.

Scene 5 VLA episodes are operator-labelled successful. Two furniture
descriptions resolve to `desk` and three sitting descriptions to chair-related
targets. These labels do not prove correct drawer-cabinet disambiguation for
every furniture request. FLAT's first three automatic completions are false
detections; the last two episodes are unsuccessful frontier exploration.

## Metrics and Manual Labels

**Success:** binary semantic outcome judged from observation, reported as a
count out of five. Automatic mission completion is not ground truth. The
intended object is required in scene 2; the retained scene 3 labels accept the
other chair in its exploration run. This scene-specific difference is a
limitation of the original annotation protocol, not a uniform instance-level
success criterion.

**Progress:** a retrospective manual score including task advancement and
strategy relevance. The levels used are 0, 0.25, 0.50, 0.75, and 1.00. Broadly,
0 denotes no useful progress, 0.25 search without a reliable goal, 0.50 partial
target-related progress, 0.75 substantial but incomplete or indirect progress,
and 1.00 the expected complete strategy. The actual scene-specific labels
below take precedence over that broad description. They are not blinded,
independent annotations or normalized path efficiency.

| Scene and Mode | Success Labels | Progress Labels |
| --- | --- | --- |
| 1 FLAT and VLA | [1, 1, 1, 1, 1] | [1, 1, 1, 1, 1] |
| 2 FLAT | [0, 0, 0, 1, 0] | [0.50, 0.50, 0.50, 1.00, 0.50] |
| 2 VLA | [1, 1, 1, 1, 1] | [1, 1, 1, 1, 1] |
| 3 FLAT | [1, 1, 1, 1, 1] | [1.00, 1.00, 1.00, 0.50, 1.00] |
| 3 VLA | [1, 1, 1, 1, 1] | [1, 1, 1, 1, 1] |
| 4 FLAT | [1, 0, 0, 0, 1] | [0.75, 0.25, 0.25, 0.25, 0.75] |
| 4 VLA | [1, 0, 1, 1, 1] | [1.00, 0.75, 1.00, 1.00, 1.00] |
| 5 FLAT | [0, 0, 0, 0, 0] | [0.25, 0.25, 0.25, 0.25, 0.25] |
| 5 VLA | [1, 1, 1, 1, 1] | [1, 1, 1, 1, 1] |

## Final Success and Progress

Progress is mean ± sample SD, using denominator `n - 1`. SD describes
dispersion, not a confidence interval or a range of feasible scores.

| Scene | Setup | FLAT Success | FLAT Progress | VLA Success | VLA Progress |
| ---: | --- | ---: | ---: | ---: | ---: |
| 1 | Visible, reachable | 5/5 | 1.00 ± 0.00 | 5/5 | 1.00 ± 0.00 |
| 2 | Visible, unmapped | 1/5 | 0.60 ± 0.22 | 5/5 | 1.00 ± 0.00 |
| 3 | Scan reveal | 5/5 | 0.90 ± 0.22 | 5/5 | 1.00 ± 0.00 |
| 4 | Corridor search | 2/5 | 0.45 ± 0.27 | 4/5 | 0.95 ± 0.11 |
| 5 | Indirect request | 0/5 | 0.25 ± 0.00 | 5/5 | 1.00 ± 0.00 |
| All episodes | Five scenes | 13/25 | 0.64 ± 0.33 | 24/25 | 0.99 ± 0.05 |

The overall SD is computed from the 25 individual scores per mode, not by
averaging scene SDs. Because scene sizes are equal, the overall mean also
equals the mean of the five scene means.

## Timing: Definitions and Limitation

Mission duration includes scan, frame settling, inference, map updates,
navigation, and physical motion. It is different from time to first action
and from model processing time.

VLA planning time is the mean of positive `plan.latency_ms` events; automatic
zero-latency actions are excluded. In raw scene order, the means are 1.18,
1.14, 1.16, 2.03, and 1.35 s. They exclude detector processing and motion.
Scene 5's semantic resolver is another API call before `mission_start`;
its cost is not included in those step-planning means.

Historical FLAT values were taken from `detector_runtime_mean_s`, based on
`/experiment/cv_runtime`. They were 0.48, 0.38, 0.22, 0.085, and 0.07 s.
**These are not valid matched per-frame inference latency estimates:**

- The DINO/MobileSAM backend returns zero runtime on its no-detection branch, although inference has run.
- The tracker publishes a cumulative average, and logger aggregation averages those averages rather than independent frame samples.
- Scene-dependent no-detection frequency can therefore depress the reported value, especially during prolonged unsuccessful search.

Preserve the existing telemetry, but do not use it to claim a quantified speed
advantage over VLA or compare detector speeds across scenes. A future benchmark
must time every inference including misses, retain independent samples, and
separate loading, detector, resolver, planner, and motion intervals. This
documentation update does not change instrumentation or regenerate raw logs.

## Interpretation

Visible reachable targets and scan-revealed targets give 10/10 successes in
both modes. Across the other three conditions, retained labels give FLAT 3/15
and VLA 14/15. The difference is consistent with semantic direction selection
and request interpretation helping in the tested scenes, but also reflects
depth availability, shared execution guards, and manual annotation choices.

FLAT is not unable to remember a target: it needs a valid metric point first.
VLA can use visual and contextual information to change viewpoint when that
point is unavailable, but it also needs depth for metric approach. Geometric
frontier exploration is not literally random, although it can visit irrelevant
areas without semantic ranking.

Five episodes per condition, mixed semantic prompts, non-blinded progress
scores, scene-specific success criteria, and biased FLAT timing limit
generalization. The tables describe this retained physical series rather than
a controlled isolation of Qwen's contribution.
