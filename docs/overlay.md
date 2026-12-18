# Jetson ROS 2 overlay

Run from ~/robot on the Jetson with robot_ros_humble running.

    docker exec -u 1000:1000 -e HOME=/tmp robot_ros_humble bash /home/ws/scripts/build_overlay.sh
    docker exec robot_ros_humble bash -ec 'source /home/ws/scripts/overlay.bash && ros2 launch robot_bringup robot_bringup.launch.py --show-args'

For manual mapping, use bash scripts/start_robot.sh mapping
(optionally append --rviz). Do not launch a second stack. Use ROBOT_OVERLAY=0
to use the original stack on the next start. Existing systemd services are unchanged.

The container mounts ~/robot at /home/ws. Manual mapping now defaults to the overlay.
services/ and third_party/waveshare/ are physical directories. The vendor workspace,
IMU and lidar require existing installs and are not rebuilt here. Git excludes
vendor files. Back these up separately. robot_ws/src groups four existing
source trees plus robot_bringup. Edit shared child launch files in place and
rebuild after edits. The two top-level launch files are independent.
Building a package does not activate it. The lidar YAML still lives in third_party/lidar.

## Source migration and service ownership

Camera, depth, OAK and SLAM live under robot_ws/src alongside robot_bringup. See [module services](../modules/README.md) for YOLO and speech. Pre-migration source
and scripts are archived in backups/pre-overlay-src.tar.gz (local only).

systemd xdzs-mqtt-agent and xdzs-debug-console use host wrappers to run
services/mqtt_agent/agent.py and services/debug_console/server.py in robot_ros_humble.
xdzs-sensor-hub runs on the host. xdzs-tts-http uses services/tts_http/.venv.
Keep these paths stable. xdzs_onboard/current is a container-absolute
release link. Navigation imports can use current/nav_exec; do not move it.
MQTT can launch individual nodes separately from robot_bringup.
stop_robot.sh targets only legacy and overlay bringup, never independent
launchers. It still publishes a shared zero Twist when bringup is running.
Do not use it as an emergency stop. Check independent nodes before starting.

## Vision

Run bash scripts/build_host_vision.sh from the Jetson checkout, then source
host_ws/install/setup.bash for Jazzy. The container uses robot_ws (Humble).
Run bash /home/ws/scripts/oak.sh camera or bash /home/ws/scripts/slam.sh map
in the container. Do not start a second camera on an occupied device.
The previous camera_ws, oak_ws and slam_ws are archived under
backups/phase6/cutover on this device. Update external launchers to use the
new paths. Preserve the models, virtual environments and audio scripts
under the other former workspace directories.

## Dependency paths

Jetson uses /home/jetson/robot and the Humble container uses /home/ws.
The shared tree contains physical driver workspaces under third_party/imu,
third_party/lidar and third_party/waveshare/ugv. This last directory has its
own Git repository with local changes. Keep its source and build tree together.
The container reads scripts/underlay.bash before scripts/overlay.bash.
Host Jazzy builds use scripts/build_host_vision.sh.

ASR and TTS code lives in modules/asr and modules/tts. Models live in
data/models/{asr,tts,depth}. Use modules/asr/.venv and robot_ws/src/depth/src/depth_estimation/.venv on Jetson and
services/voice_control/.venv on the host. The existing host ASR environment uses
Python 3.12. Do not source it from the Python 3.10 container.

After updating the host speech unit and restarting old driver processes,
run python3 scripts/retire_workspace_links.py to check for legacy users.
Use --apply to remove eligible links. This does not stop processes.
The device-local originals are under backups/path-migration and the
pre-migration archive is under backups/workspaces-v1.
