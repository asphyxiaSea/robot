# 机器人业务服务

五个业务模块共用本目录的配置、运行数据、部署文件和测试。日常开发从本目录开始，无需修改上一级的机器人配置。

| 目录 | 内容 |
| --- | --- |
| mqtt_agent | MQTT、运动控制、导航任务和设备管理 |
| debug_console | Web 调试控制台 |
| sensor_hub | 串口传感器接入 |
| tts_http | 语音识别、合成和 HTTP 接口 |
| p4_tts_bridge | P4 音频桥接 |
| config | agent、console、sensors、voice 的共享访问入口 |
| data | state 设备状态和 models/vision 模型入口 |
| logs | ops_log.jsonl 操作记录入口 |
| scripts | 业务启停和配置检查 |
| deploy | systemd 模板、启动脚本和本机部署参数 |
| tests | 配置测试和 MQTT 离线测试 |
| docs | [MQTT 模块说明](docs/mqtt-agent.md) |

## 从 services 目录执行

    bash scripts/service.sh status
    python3 scripts/layout.py --strict
    python3 -B tests/check_layout.py
    docker exec -w /home/ws/services robot_ros_humble python3 -B tests/check_mqtt_dispatch.py

缺少访问入口时运行 python3 scripts/layout.py --apply。已有文件不会被覆盖。
config、data 和 logs 下的入口都是相对软链接。编辑前用 readlink -f 确认实际文件，
需要原子替换时请写入真实路径。设备密钥、运行状态、模型和 deploy/local 不提交。

## 部署和运行

在 Jetson 上执行 python3 deploy/manage.py 核对四个服务。部署人员可用
python3 deploy/manage.py --stage "$HOME/services-stage-$(date +%s)" 在新目录生成安装文件。
实际安装需要管理员权限。脚本不会自动授予权限。

服务操作使用 bash scripts/service.sh restart sensor_hub，可将 restart 替换成 start 或 stop。
支持 mqtt_agent、sensor_hub、debug_console、tts_http。另两个模块没有独立的 systemd 服务。
容器内进程可能在 systemd 停止后继续运行，需另查 docker top robot_ros_humble。
MQTT 启动可能恢复导航任务，只在机器人空闲且现场允许时操作。

当前依赖整机提供的 ROS、Docker、地图、语音环境和硬件驱动。服务仍共用原 Git 仓库；
debug_console 和本机配置沿用原有忽略策略，首次部署须单独提供。
