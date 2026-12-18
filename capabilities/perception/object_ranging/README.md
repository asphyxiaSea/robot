# 目标测距

用于检测框与深度图融合、目标三维坐标计算及测距验证。需要区分光轴深度和相机到目标的直线距离。

现有 [OAK 处理流程](../object_detection/camera.py) 同步订阅以下 ROS 2 话题。

- /oak/rgb/image_rect 提供校正后的彩色图像
- /oak/stereo/image_raw 提供双目深度图
- /oak/rgb/camera_info 提供相机参数

现有流程调用 [oak_xyz.py](oak_xyz.py) 的 locate 函数计算坐标，检测结果话题为 /perception/oak/detections。
