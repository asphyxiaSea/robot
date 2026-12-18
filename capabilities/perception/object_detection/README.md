# Jetson YOLO 独立服务

在 Jetson 宿主机以 jetson 用户执行。服务绑定 0.0.0.0:19463，无鉴权。限可信网络使用。访问 http://192.168.1.156:19463/docs 和 /cameras。

    cd ~/robot/capabilities/perception/object_detection
    systemctl --user status yolo-service
    curl http://127.0.0.1:19463/health
    curl -H "Content-Type: image/jpeg" --data-binary @bus.jpg "http://127.0.0.1:19463/detect?camera_id=front&frame_id=1&timestamp_ns=123"
    .venv/bin/python smoke.py

服务端不保存图片。单图 POST /detect，连续送帧 POST /frame，均使用原始 JPEG 或 PNG 字节，上限 8 MiB、16777216 像素。返回原图像素坐标 xyxy。相机 ID、帧号和时间戳由调用方提供，ROS 应使用原始采集时间戳。推理串行，各路建议最多一帧在途，繁忙时丢弃旧帧。

    .venv/bin/python stream.py video.mp4 front
    .venv/bin/python stream.py 0 usb
    curl -X PUT -H 'Content-Type: application/json' -d '{"model":"yolo11n","classes":[0],"confidence":0.5,"enabled":true}' http://127.0.0.1:19463/config/front
    curl -X DELETE http://127.0.0.1:19463/config/front

示例客户端使用读帧时间。Ctrl+C 结束。PUT 全量替换并持久化配置，省略字段恢复默认。enabled=false 暂停该路 /frame 并返回 409，单图仍可用。GET /models 列出文件，GET /status 查看实际后端。默认置信度 0.35，全部类别。smoke.py 使用保留 ID test_probe 并在结束后清除其配置。

## 模型与维护

默认模型来自 https://huggingface.co/webnn/yolo11n 的 onnx/yolo11n.onnx，SHA256 为 7d8fd1717d9d5bbab6986cd134afb620649c7a394303d55b1e09fc00804cc5c1。bus.jpg 来自 ultralytics wheel。上线前核对模型授权与现场准确率。仅使用可信模型。新模型需带 names 字典、固定 FP32 输入 [1,3,640,640] 和单个原始输出 [1,4+类别数,8400]。文件名仅使用英文、数字、下划线和短横线。按名称缓存，重启释放。

    bash build.sh models/yolo11n.onnx
    systemctl --user restart yolo-service
    .venv/bin/python smoke.py

缺少 engine 时使用 ONNX Runtime CPU。更换模型或 GPU 环境后重新构建。项目使用 Python 3.12 venv --system-site-packages，复用系统 OpenCV 和 NumPy。requirements.txt 记录虚拟环境增量依赖。trt 目录为本机 NVIDIA 软件包解压结果，CUDA Runtime 13.2 与 TensorRT 10.16。服务文件位于 ~/.config/systemd/user/yolo-service.service，已启用用户 linger。

    systemctl --user stop yolo-service
    systemctl --user start yolo-service
    systemctl --user disable --now yolo-service

## 三路相机

采集按需启动，不随机器重启。当前已启动。海康使用宿主机 MVS 和 ~/xdzs_hik_stream/snap_jpeg.py，USB 使用 Xitech 的 V4L2 设备。其他程序需要独占设备时先停对应实例。

    systemctl --user status vision@{oak,hik,usb}
    systemctl --user stop vision@{oak,hik,usb}
    systemctl --user start vision@{oak,hik,usb}

OAK 实例只订阅话题，停止订阅不会关闭独立相机驱动。重启后如果没有其他 OAK 驱动，在 Jetson 单独终端运行以下命令，Ctrl+C 结束驱动。不要重复启动。相机参数见 ../depth_estimation/oak_camera/config/vision.yaml。

    docker exec -it robot_ros_humble bash /home/ws/scripts/oak.sh camera params_file:=/home/ws/capabilities/perception/depth_estimation/oak_camera/config/vision.yaml

GET /cameras 读取最新检测，age_s 为缓存写入后的秒数，超过 3 秒 result 置空。OAK 同时发布 /perception/oak/detections (std_msgs/String JSON)。xyz_m 依次为右、下、前，单位米，Z 是光轴深度。依次取检测框中心宽高的 40%、20%、10% 做稳健估计，无效返回 null。只代表可见表面，中心遮挡可能误取背景。深度范围 0.15 至 8 米为软件过滤范围。相机原始时间戳和深度时间差随结果返回。普通相机用主机取帧时间。

## Web 视觉管理

浏览器打开 http://192.168.1.156:19463/ 。点击相机卡片选择设备，修改后点应用设置。停止 OAK 采集只关闭识别订阅，保留 ROS 相机驱动。点云可旋转和缩放。预览只在运行时目录缓存最新帧，海康预览缩到 960 像素宽，检测坐标仍使用原图尺寸。预览、面板与采集控制由 main.py 的 access 限制到本机和 192.168.1.154。原有配置 API 无鉴权，请仅在可信网络使用。同步部署时复制 index.html、stop-camera.sh、vision@.service 及更新后的 main.py 和 camera.py，重新加载用户服务。
