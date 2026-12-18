# Jetson YOLO 独立服务

在 Jetson 宿主机以 jetson 用户执行。服务绑定 0.0.0.0:19463，无鉴权。限可信网络使用。访问 http://192.168.1.156:19463/docs 和 /cameras。

    cd ~/robot/modules/yolo
    systemctl --user status yolo-service
    curl http://127.0.0.1:19463/health
    curl -H "Content-Type: image/jpeg" --data-binary @bus.jpg "http://127.0.0.1:19463/detect?camera_id=front&frame_id=1&timestamp_ns=123"
    .venv/bin/python smoke.py

服务端不保存图片。单图 POST /detect，连续送帧 POST /frame，均使用原始 JPEG 或 PNG 字节，上限 8 MiB、16777216 像素。返回原图像素坐标 xyxy。相机 ID、帧号和时间戳由调用方提供，请使用原始采集时间戳。推理串行，各路建议最多一帧在途，繁忙时丢弃旧帧。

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

采集按需启动，不随机器重启。海康使用宿主机 MVS 和 ~/xdzs_hik_stream/snap_jpeg.py，USB 使用 Xitech 的 V4L2 设备。其他程序需要独占设备时先停对应实例。

    systemctl --user status vision@{oak,hik,usb}
    systemctl --user stop vision@{oak,hik,usb}
    systemctl --user start vision@{oak,hik,usb}

vision@oak 启动本机 HTTP 测距接口，等待调用方提交图像。向 http://127.0.0.1:19467/rgbd POST JSON，字段如下。

- rgb_jpeg 与 depth_png 为 Base64 编码的 JPEG 彩色图和 16 位单通道 PNG 深度图，深度单位毫米，尺寸相同且已配准。
- projection 为按行排列的 3×4 投影矩阵，共 12 个数。
- frame_id 为帧序号，timestamp_ns 与 depth_timestamp_ns 为两帧采集时间戳，差值不超过 20 毫秒。optical_frame 为可选光学坐标系名称。

GET /cameras 读取最新结果，超过 3 秒失效。xyz_m 的坐标方向依次为右、下、前，单位米。Z 代表光轴深度，无法可靠估计时返回 null。点云和预览保留在用户运行目录。

## Web 视觉管理

浏览器打开 http://192.168.1.156:19463/ 。已安装桥接联动时，OAK 采集开关同时控制测距接口和容器送帧。预览、面板和采集控制限本机和 192.168.1.154 访问。

OAK 实时送帧请参阅[容器内桥接节点](../../robot_ws/src/perception/yolo_rgbd_bridge/README.md)。
