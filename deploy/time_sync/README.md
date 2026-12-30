# Physical Clock Synchronization

Pi and laptop camera, TF, and detection stamps must share synchronized
wall-clock time. These chrony configurations target native Linux hardware
deployment. Gazebo uses `/clock` and `use_sim_time=true` instead; do not apply
a physical clock remedy to simulation-time mismatches.

## Configuration

| Artifact | Host |
| --- | --- |
| `chrony-edge.conf` | Laptop time source. |
| `chrony-pi.conf` | Pi client; replace `EDGE_HOST` with the laptop address. |
| `check_offset.sh` | Offset check after synchronization. |

Review existing time services and preserve host-specific settings before
replacing the system configuration. From this directory:

```bash
# Laptop
sudo cp chrony-edge.conf /etc/chrony/chrony.conf
sudo systemctl restart chrony
```

```bash
# Pi, after editing EDGE_HOST
sudo cp chrony-pi.conf /etc/chrony/chrony.conf
sudo systemctl restart chrony
bash check_offset.sh
```

Inspect `chronyc sources -v` and `chronyc tracking`. The supplied check targets
offset and RMS no greater than 0.02 s; retain its output for physical tests.
Passing configuration parsing on one host is not proof of two-host accuracy
under load.

TF tolerance, RGB-depth matching, and target-age windows are different
parameters and vary by consumer. Do not rely on one universal freshness budget
or enlarge those windows to hide stalled frames.

WSL clock management may remain under the Windows host; do not run competing
clock services without checking that deployment. See the
[Real section](../../docs/RUNBOOK.md#3-real) for runtime prefixes.
