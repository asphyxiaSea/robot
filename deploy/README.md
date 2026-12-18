# Jetson deployment baseline

From ~/robot on the Jetson, run:

    python3 deploy/manage.py
    python3 scripts/robot_layout.py --strict
    docker exec robot_ros_humble python3 /home/ws/scripts/robot_layout.py --strict

The audit renders four systemd units and three host wrappers in a temporary
directory, checks shell and unit syntax, compares bytes with installed files,
checks enabled/active state and flags drop-ins. Docker checks selected fields
and required writable binds in docker/expected.json. Extra mounts are allowed.
The observed privileged host-network container is a baseline only. This is
not a recipe for provisioning Docker or an endorsement of its privileges.

For a reviewable staging tree use a fresh private path outside the checkout:

    python3 deploy/manage.py --stage "$HOME/robot-stage-$(date +%s)"

Staging does not install, enable or restart services. Never commit rendered
files. Keep services/deploy/local/device.json private and provision separately per robot.
services/deploy/device.example.json lists keys only. Values use systemd syntax, including
quotes if needed. The comment field is an inactive line and can be "#".
Keep templates byte-exact including TTS line endings.

Use services/deploy/systemd and services/deploy/bin as the installed baseline. Legacy package
copies of MQTT and TTS units differ. TTS uses the host ASR virtualenv;
sensor hub uses host Python; debug console and MQTT use docker exec.
Before a maintenance rollout retain a private staged copy of the last
verified baseline and back up installed units, wrappers and application
code separately. Compare changes, install reviewed files matching stage
paths under /etc/systemd/system and /usr/local/bin as root (0644 and 0755),
then daemon-reload and restart affected services only when the robot is idle.
Restore prior files and code together if validation fails. Re-run audit.
The legacy MQTT wrapper force-stops matching agents on startup. The sensor
wrapper changes serial device permissions. Do not run wrappers as tests.
