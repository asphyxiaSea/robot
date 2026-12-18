# 深度估计

本目录的 [oak_camera](oak_camera) 提供 OAK 双目相机的 ROS 2 启动文件和参数。记录深度值单位、无效值和对应的相机坐标系。

已有的 [单目深度估计节点](../../../robot_ws/src/depth/src/depth_estimation/scripts/depth_node.py) 保持原位。OAK 相机也能直接提供双目深度图。检测专用参数见 [vision.yaml](oak_camera/config/vision.yaml)。
