# 海康相机 ROS 2 图像

`hik_camera_node` 在 Jetson 宿主机读取现有 MVS 推流脚本生成的 JPEG 预览，发布到 `/camera/hik_front/image_raw/compressed`，消息类型为 `sensor_msgs/msg/CompressedImage`，使用传感器数据 QoS。

现有采集进程负责打开相机，ROS 2 节点复用其预览。通过 MQTT 启动 `hik_front` 推流后才有实时图像。推流停止后，超过两秒的缓存帧会被跳过。默认文件是 `/tmp/xdzs_hik_stream/hik_front.preview.jpg`，可以通过 ROS 参数 `preview_path` 指定其他路径。

在 Jetson 宿主机运行：

```bash
source /opt/ros/jazzy/setup.bash
cd /home/jetson/robot/camera_ws
colcon build --packages-select hik_camera
source install/setup.bash
export ROS_DOMAIN_ID=20
ros2 run hik_camera hik_camera_node
```

在相同 ROS 域监听，确认有帧：

```bash
ros2 topic echo --once --qos-reliability best_effort /camera/hik_front/image_raw/compressed sensor_msgs/msg/CompressedImage --field format
```
