# Physical Pi-to-Laptop Transport

The native hardware runbook uses `rmw_zenoh_cpp` with one router on the edge
laptop and client sessions configured to reach it. Camera consumers on the
laptop use the local relay rather than separate raw Pi subscriptions.
See [Data Flow](../../docs/architecture/DATA_CONTRACTS.md).

This configuration is for **physical two-host deployment**. Single-host Gazebo
has a separate environment prefix in the
[Sim section](../../docs/RUNBOOK.md#2-sim).

## Configuration Files

| Artifact | Placement |
| --- | --- |
| `zenoh_router_config.json5` | Edge router configuration under `/etc/zenoh/`. |
| `rmw-zenoh-router.service` | Edge systemd service. |
| `zenoh_session_config.json5` | Both hosts; replace the example router endpoint. |
| `transport_env.sh` | Source after ROS overlays in every hardware terminal. |
| `99-ros2-socket-buffers.conf` | Both hosts, if applying the supplied socket settings. |
| `fastdds-discovery-server.service` | Optional alternate transport only. |

From this directory, after checking the configuration for the host:

```bash
sudo cp 99-ros2-socket-buffers.conf /etc/sysctl.d/
sudo sysctl --system
sudo install -d /etc/zenoh
sudo cp zenoh_session_config.json5 /etc/zenoh/
```

On the edge router host additionally:

```bash
sudo cp zenoh_router_config.json5 /etc/zenoh/
sudo cp rmw-zenoh-router.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now rmw-zenoh-router
```

Set the correct router address in the session configuration, or use the
`ZENOH_CONFIG_OVERRIDE` example in `transport_env.sh`. All participating ROS
processes must use compatible middleware, domain, and session settings.
[Clock synchronization](../time_sync/README.md) is configured separately.

## Checks and Alternative Transport

`smoke_test_zenoh.sh` tests routing on one host. It does not establish
cross-host delay, bandwidth capacity, or behavior under camera load.

The commented Fast DDS block in `transport_env.sh` provides an alternative
using LARGE_DATA and a discovery server. Switching requires coordinated settings
on every host; do not mix the two prefixes in one experiment.

Check actual endpoint counts and stamps while SLAM and detection run.
`Unable to push non droppable network message` can indicate congestion or a
failed transport path; it is not solved solely by increasing image age limits.
