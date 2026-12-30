# Implementation Status and Validation Backlog

This is a current status summary, not the original phase plan. Implemented
software and completed research episodes do not establish safety certification
or validated behavior for every failure case.

## Implemented

- ROS 2 mission entry, navigation skills, mission epochs, and request handling.
- Gazebo full-stack launch paths and separate physical Pi-to-laptop deployment.
- Local depth-derived scan, EKF configuration, Nav2, command monitoring, and optional Collision Monitor.
- Compressed RGB-D reception through a laptop relay, RTAB-Map, map correction relay, and frontier extraction.
- Continuous FLAT detection with initial scan and geometric exploration.
- VLA action detector, semantic query resolver, Qwen client, notes, corridor observations, and execution guards.
- Saved metric targets, checked direct and bounded approach, and finite blocked-target recovery.
- FLAT and VLA loggers, dashboard, and physical comparison across five scenes.

The [Experiment Protocol](VLM_EXPERIMENT_PROTOCOL.md) reports the retained
physical outcomes. The [FLAT Baseline](FLAT_BASELINE.md) and
[Phase 2 Plan](phase2_plan.md) are historical documents, not current release
acceptance criteria.

## Open Validation and Measurement Work

- [ ] Measure physical stop latency, stopping distance, and the complete emergency-stop path under representative load.
- [ ] Verify real CAN bus-off, coordinated drive fault handling, and hardware quick-stop end to end.
- [ ] Validate Collision Monitor with fresh scan and TF before making it hardware-default on.
- [ ] Measure Pi CPU load, RGB-D age, cross-host delay, and clock offset during simultaneous SLAM and detection.
- [ ] Test API failure separately from laptop termination and Wi-Fi loss; do not assume seamless autonomous continuation.
- [ ] Verify repeated target confirmations use independent image timestamps if that claim is required.
- [ ] Replace zero-on-miss and cumulative-average FLAT timing with independent per-inference measurements.
- [ ] Repeat evaluation with uniform instance-level success criteria, a predefined progress rubric, and fixed prompts per condition.
- [ ] Separate model-selected actions from deterministic overrides in quantitative planner analysis.
- [ ] Revalidate documented launch sequences on each target machine after dependency changes.

Use the [Physical Validation Checklist](HIL_BRINGUP_CHECKLIST.md) for supervised
hardware checks and [Gazebo Validation](architecture/GAZEBO_WSL_TESTING.md) for
simulation checks. Do not mark an item verified solely because its code exists.
