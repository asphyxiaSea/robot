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
| config/agent | MQTT hardware profile, sensors and local camera credentials |
| config/onboard | Release hardware profile, independent from agent profile |
| config/console | Debug console config including private settings |
| config/sensors, config/slam | Sensor hub, OAK, YDLIDAR and mapping parameters |
| config/vision, config/voice | Detection and audio settings |
| data/state | Actuator snapshots, trace, model state and presence flags |
| data/maps | Map databases and map_list |
| data/models/vision | Vision assets |
| data/onboard | Active release metadata |
| logs/ops_log.jsonl | Operations journal |

data/maps is the physical directory for OAK and fusion databases. Other entries are access paths. The live files remain at their original locations.
Use readlink -f before editing; atomic rename over an alias breaks that link.
No application should use a file alias as an atomic write destination.
Do not archive these directories with symlink dereferencing or publish their
contents. The script does not copy secrets or recreate missing device settings.
Before deploying the Git removal of tracked runtime files to a different
device, back up its own services/mqtt_agent/{gimbal_state,lift_state,led_state}.json
and services/mqtt_agent/ops_log.jsonl and restore after checkout. Never transfer
actuator state from another robot. Git history still contains earlier versions.
