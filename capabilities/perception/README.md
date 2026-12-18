# 机器人感知

| 目录 | 职责 |
| --- | --- |
| [object_detection](object_detection/README.md) | 宿主机 YOLO 推理、网页面板、相机采集与 ROS 2 订阅 |
| [depth_estimation/oak_camera](depth_estimation/README.md) | OAK 双目相机启动文件、默认参数和检测用参数 |
| [object_ranging](object_ranging/README.md) | 检测框与深度图融合、光学坐标计算及单元测试 |
| [object_tracking](object_tracking/README.md) | 预留目标跟踪 |

ROS 2 工作区通过相对链接 robot_ws/src/oak/src/oak_camera 构建相机包。修改源码后可在 Jetson 执行以下命令。

    docker exec -u 1000:1000 -e HOME=/tmp robot_ros_humble bash /home/ws/scripts/oak.sh build

先确认没有其他进程占用 OAK，再单独启动驱动。下列命令使用 5 FPS 检测参数，按 Ctrl+C 停止驱动。

    docker exec -it robot_ros_humble bash /home/ws/scripts/oak.sh camera params_file:=/home/ws/capabilities/perception/depth_estimation/oak_camera/config/vision.yaml

在另一个终端启动识别订阅并检查输出。停止订阅后相机驱动仍可供其他节点使用。

    systemctl --user start vision@oak
    docker exec robot_ros_humble bash -c 'source /opt/ros/humble/setup.bash && ros2 topic echo --once /perception/oak/detections'
    systemctl --user stop vision@oak

宿主机的 object_detection/.venv、trt、models 和 config.json 为本机运行依赖，未纳入 Git。object_detection/oak_xyz.py 链接到 object_ranging/oak_xyz.py，修改测距逻辑只需维护后一份。
