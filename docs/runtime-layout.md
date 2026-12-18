# Jetson configuration and runtime files

Run from ~/robot after provisioning the device and before checking services.

    python3 scripts/robot_layout.py --apply
    python3 scripts/robot_layout.py --strict
    docker exec robot_ros_humble python3 /home/ws/scripts/robot_layout.py --strict

The first command creates missing relative links only. Existing unexpected
paths are reported as conflicts. Strict mode also fails for absent targets,
including optional camera presence markers and files created on first use.
Run without flags to inspect a partially provisioned device.

| Location | Contents |
| --- | --- |
| config/onboard | Release hardware profile |
| config/sensors | OAK and YDLIDAR |
| config/slam | Mapping parameters |
| data/maps | OAK and fusion map databases |
| data/onboard | Active release metadata |

Business aliases are maintained separately in [services](../services/README.md).
Run python3 services/scripts/layout.py --strict from ~/robot to verify them.

data/maps is the physical directory for OAK and fusion databases. Other entries are access paths. The live files remain at their original locations.
Use readlink -f before editing; atomic rename over an alias breaks that link.
No application should use a file alias as an atomic write destination.
Do not archive these directories with symlink dereferencing or publish their
contents. The script does not copy secrets or recreate missing device settings.
Before deploying the Git removal of tracked runtime files to a different
device, back up its own services/mqtt_agent/{gimbal_state,lift_state,led_state}.json
and services/mqtt_agent/ops_log.jsonl and restore after checkout. Never transfer
actuator state from another robot. Git history still contains earlier versions.
