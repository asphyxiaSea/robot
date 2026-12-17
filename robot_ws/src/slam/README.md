# 微雪底盘 + IG2 + YDLidar + OAK 三维建图

在 robot_ros_humble 容器中使用，依赖已编译的 oak_camera。现有底盘、IG2、雷达、里程计 TF 由主系统维护。此工作区不启动电机、导航、EKF 或第二套里程计。

## 数据流

- base_node 使用 /odom/odom_raw 轮编码器及 /imu/data 航向生成 /odom。odom_tf_relay 提供 odom → base_footprint。RTAB-Map 通过 TF 取位姿，避免重复融合 IMU。
- /oak/rgb/image_rect、/oak/rgb/camera_info、/oak/stereo/image_raw 先按 20 ms 容差同步。再与 /scan 按 80 ms 容差近似同步。配准采用视觉和 ICP，位姿优化限制在平面，三维点云来自深度相机。
- 保留 AMCL 的 map → odom。RTAB-Map 不广播地图 TF，点云坐标系为 fusion_map。在 RViz 用 fusion_map 作 Fixed Frame，显示 /oak_mapping/cloud_map。当前不提供与导航 map 的坐标转换。
- 每次新建 ~/robot/data/maps/fusion_时间戳.db。不要同时运行 oak_camera 的 map 模式，两者共用 /oak_mapping 命名空间。

## 在 Jetson 宿主机操作

重新编译和查看参数

```bash
docker exec -u 1000:1000 -e HOME=/tmp robot_ros_humble bash /home/ws/scripts/slam.sh build
docker exec robot_ros_humble bash /home/ws/scripts/slam.sh map --show-args
```

确认 /scan、odom → base_footprint → base_link → laser 可用。检查有无现成的 base_link → 3d_camera_link，已有时用 mount:=external，避免重复发布。若只启动了 OAK 相机驱动，追加 start_camera:=false。

仅在没有相机外参 TF 时，按 ugv_rover.urdf 原厂值试运行

```bash
docker exec -it robot_ros_humble bash /home/ws/scripts/slam.sh map mount:=rover
```

正式建图时用 mount:=x,y,z,roll,pitch,yaw 替换 rover，填入从 base_link 到 3d_camera_link 的实测值，单位为米和弧度，前左上为正。原厂值为 0.06531,0,0.021953,0,0,0。请同时在原雷达 TF 发布端核实安装位置，避免重复发布。结束按一次 Ctrl+C，等待数据库保存完成。

先静止检查地面高度、墙面与雷达轮廓，再低速直行、转弯并返回起点，检查重影、漂移和回环。当前仅验证了静态数据链路。
