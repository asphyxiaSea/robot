# MQTT agent deployment

Keep services/mqtt_agent/agent.py as the entry point. Deploy the whole mqtt_agent
directory including src/agent_*.py in one release. Installing agent.py alone
will break imports.

MqttAgent owns shared state, callbacks and startup. Mixins use the same
instance and threads. No new IPC or broker configuration is required.

- agent_control: control lease and preemption
- agent_motion: velocity, watchdog and stop commands
- agent_navigation: mission, cruise, goals, docking and cancellation
- agent_mapping: map and scan previews, mapping origin
- agent_stack: stack commands and sensor hub
- agent_health: health snapshots, odometry recovery and IMU
- agent_rosbridge: subscriptions and ROS transport
- agent_hardware: gimbal, lift and LED
- agent_voice: speech playback
- agent_vision: camera discovery and streaming
- agent_upgrade: update commands
- agent_shared: status labels and path shared across modules

Offline checks from ~/robot:
    docker exec -w /home/ws/services/mqtt_agent robot_ros_humble python3 -B tests/check_dispatch.py

For the original split only, append services/mqtt_agent backups/mqtt-split-v1/agent.py
to compare method ASTs. The baseline is device-local. Restore that file to
services/mqtt_agent/agent.py to undo the split before restarting the service.
Do not restart during active robot operation. The running process keeps
its loaded implementation until restarted.
