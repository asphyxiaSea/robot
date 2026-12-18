# OAK-D-Lite 深度相机与 RGB-D 建图

宿主机 ~/robot 挂载到 robot_ros_humble 容器的 /home/ws。使用容器的 ROS 2 Humble 和 ROS_DOMAIN_ID=20。不要在宿主机 Jazzy 环境中复用这里的编译产物。

配置取自 third_party/waveshare/ugv/src/ugv_main/ugv_vision/config/oak_d_lite.yaml。启动文件按原厂 ugv_vision、ugv_slam 的话题改写，使用 DepthAI 驱动自带的 RGB 校正节点，无需加载 ugv_ws。依赖 depthai_ros_driver、image_proc、rtabmap_odom 和 rtabmap_slam。

在 Jetson 宿主机执行以下命令。修改源码或配置后重新编译。

```bash
docker exec -u 1000:1000 -e HOME=/tmp robot_ros_humble bash /home/ws/scripts/oak.sh build
```

## 单独检查相机

确保没有其他程序占用 OAK（包括 MQTT 推流）。在一个终端启动相机。

```bash
docker exec -it robot_ros_humble bash /home/ws/scripts/oak.sh camera
```

在另一个终端检查 /oak/rgb/image_rect、/oak/rgb/camera_info 和 /oak/stereo/image_raw 是否持续发布，确认深度与彩色图像对齐。

```bash
docker exec -it robot_ros_humble bash -c 'source /opt/ros/humble/setup.bash && ros2 topic hz /oak/stereo/image_raw'
```

## 独立三维建图

相机未启动时使用以下命令。如果上述相机还在运行，在命令末尾加 start_camera:=false，避免重复打开设备。

```bash
docker exec -it robot_ros_humble bash /home/ws/scripts/oak.sh map
```

使用 /oak_mapping/odom 视觉里程计，不启动底盘、雷达或导航，不依赖底盘 /odom。保持相机平稳，避免快速转动，检查跟踪是否连续。用 Ctrl+C 正常结束并等待数据库写入完成。每次默认新建 ~/robot/data/maps/oak_时间戳.db，保存 RTAB-Map 数据库，网格模型需另行导出。

默认沿用原厂 3d_camera_link 作为相机父坐标系。重新安装后的底盘到相机外参尚未标定。当前适合相机独立测试，融合机器人定位前需核实 TF 和外参。

## YOLO 实时测距

[容器内桥接节点的启动、参数和结果](../perception/yolo_rgbd_bridge/README.md)。相机已运行时只启动桥接节点。
