# Build and Deployment Helper

Optional helper for the physical Pi and edge-laptop workspace. Canonical
instructions are in the shared runbook under
[Setup](../../docs/RUNBOOK.md#1-setup), [Real](../../docs/RUNBOOK.md#3-real),
and [Sim](../../docs/RUNBOOK.md#2-sim).

## Configuration

From this directory, run `make setup` to create ignored `deploy.env`.
Set `PI_HOST`, `PI_USER`, workspace paths, and repository root. Configure SSH
access and install ROS 2 Jazzy, colcon, and rosdep on the target hosts.

| Command | Actual Behavior |
| --- | --- |
| `make edge` | Builds `planner_orchestrator` and `object_tracking` with dependencies locally. |
| `make pi` | Syncs both source repositories, then builds through `search_coordinator` and `ar_project` remotely. |
| `make all` | Runs edge build, then Pi sync/build. |
| `make shell` | Opens a sourced Pi workspace shell. |
| `make doctor` | Checks configured paths, SSH, and ROS availability. |

## Important Boundaries

`make pi` is **not a minimal source transfer**. The current script copies both
repositories, excluding weights, caches, build outputs, environment files, and
databases. ML inference still runs on the laptop. For a minimal manual update,
copy `ar_project` and only `object_tracking_msgs` from its companion repository.

The script uses `rsync --delete` and includes uncommitted source edits. Review
target paths and protect Pi-specific configuration before using it. It is not a
backup or a merge operation.

`make edge` targets ML packages; it does not by itself build every launch and
frontier-extraction package needed for the complete laptop deployment. Use the
workspace build in Setup for a new machine. The helper does not install the ML
virtual environment or checkpoints.

After building, source `install/setup.bash` and follow the selected runbook section.
This helper does not start sensors, navigation, detector, or planner. Gazebo
does not require a Pi sync.
