# OAK-D-Lite 实时目标测距

桥接节点运行在 robot_ros_humble 容器。宿主机运行 YOLO 和 RGB-D HTTP 服务。相机已由建图等节点启动时，复用其配准数据，不重复打开 OAK。

## 网页控制

在 YOLO 面板选择 OAK 并启动采集，等待设备初始化。vision@oak 负责 HTTP 接口，oak-rgbd-feed 负责在 robot_ros_humble 内启动桥接节点。若发现已有相机话题，则复用驱动。若发现已有桥接节点，则由原启动方管理。停止采集只结束此处启动的进程。

首次部署时，在 Jetson 的 ~/robot 下执行以下命令。

    docker exec -u 1000:1000 -e HOME=/tmp robot_ros_humble bash /home/ws/scripts/oak.sh build
    d=robot_ws/src/perception/yolo_rgbd_bridge/deploy
    mkdir -p ~/.config/systemd/user/vision@oak.service.d
    cp "$d/feed.conf" ~/.config/systemd/user/vision@oak.service.d/
    cp "$d/oak-rgbd-feed.service" ~/.config/systemd/user/
    systemctl --user daemon-reload
    systemctl --user start vision@oak

查看送帧日志可执行 journalctl --user -u oak-rgbd-feed -n 30。若建图或其他程序正在独占设备，应先检查是否已发布下列三个话题。网页控制运行中无需重复手动启动。

## 独立调试

未安装网页联动配置时，启动宿主机的 vision@oak 和 yolo-service，然后运行以下两条命令之一。第一条启动相机和桥接，第二条复用现有相机。

    docker exec -it robot_ros_humble bash /home/ws/scripts/oak.sh yolo start_camera:=true
    docker exec -it robot_ros_humble bash /home/ws/scripts/oak.sh yolo

## 数据和参数

- 输入为 /oak/rgb/image_rect、/oak/stereo/image_raw、/oak/rgb/camera_info。要求相同光学坐标系、宽高及像素配准，深度为 16 位毫米，三路时间差小于 20 ms。
- 默认向 http://127.0.0.1:19467/rgbd 发送 JPEG、无损深度 PNG、投影矩阵和时间戳。可用 endpoint:=URL 调整。max_fps:=5.0 为上限，前一个请求未完成会跳过新帧。失败后继续尝试。
- 默认输出 /perception/oak/detections，类型 std_msgs/msg/String，内容为 JSON。使用 publish_results:=false 可仅更新 HTTP 结果和面板。
- 每个检测目标的 xyz_m 依次表示向右、向下、向前的坐标。桥接节点在结果话题里附加 distance_m，表示相机光心到目标可见表面的直线距离，单位米。深度不可靠时两个字段均为 null。HTTP 原始响应仍使用 xyz_m。

## 验证

    docker exec robot_ros_humble bash -c 'source /opt/ros/humble/setup.bash; ros2 topic echo --once /perception/oak/detections'
    curl -fsS http://127.0.0.1:19463/cameras
    docker exec robot_ros_humble bash -c 'source /home/ws/scripts/overlay.bash; python3 -B /home/ws/robot_ws/src/perception/yolo_rgbd_bridge/test/test_bridge.py'
