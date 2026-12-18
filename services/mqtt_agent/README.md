# 机载 MQTT Agent（M1 上行 + M2 下行 + M3 stack + 推流 stream）

对齐（现行）：
- `docs/ROS2机载MQTT通信架构.md`
- `docs/ROS2机器人通信与摄像头推流.md`
- `docs/handoff/CURRENT.md`

历史实现切片（已归档，勿当现行入口）：
- `docs/archive/2026-12-10-obsolete/ROS2机载MQTT-M{1–3}实现切片.md`
- `docs/archive/2026-12-10-obsolete/ROS2机载摄像头推流-M1实现切片.md`

## 目录（与机载 `services/mqtt_agent` 对齐）

机载落点：`/home/jetson/robot/services/mqtt_agent`（容器 `/home/ws/services/mqtt_agent`）。
`agent.py` 为入口；业务按 mixin 拆分，**部署须整目录**（只推 `agent.py` 会 ImportError）：

| 文件 | 职责 |
|---|---|
| `agent.py` | 连接、共享状态、消息分发、启动 |
| `src/agent_shared.py` | 公共常量 |
| `src/agent_control.py` | 控制权租约 |
| `src/agent_motion.py` | cmd_vel / 看门狗 / 急停 |
| `src/agent_navigation.py` | 导航 / 巡航 / 对接 |
| `src/agent_mapping.py` | 建图与预览 |
| `src/agent_stack.py` | ROS 栈启停 |
| `src/agent_health.py` | 健康上报与恢复 |
| `src/agent_rosbridge.py` | rosbridge 订阅 |
| `src/agent_hardware.py` | 云台 / 升降 / 灯 |
| `src/agent_voice.py` | TTS |
| `src/agent_vision.py` | 相机 / 推流 |
| `src/agent_upgrade.py` | OTA |
| `src/nav_exec/` | 单点 / 巡航 / 对接执行层 |

## 安装

```bash
pip install -r requirements.txt
```

推流另需系统 `ffmpeg`（`apt install ffmpeg`）。

## 模拟（平台联调，无需 ROS）

```bash
python agent.py --sim --sn 1
```

上行假 pose/battery/cameras；下行 `cmd/motion`、`cmd/nav`、`cmd/stack`、`cmd/stream` 打日志并 ack。

## 运行与部署

宿主机 xdzs-mqtt-agent 通过 deploy/ 中的启动脚本进入 robot_ros_humble。入口为 agent.py，业务源码在 src/，对调试台和语音业务提供 mqtt_api.py。config/ 保存硬件、相机和 MQTT 参数，data/ 保存状态及车模，logs/ 保存运维日志。详见[架构说明](ARCHITECTURE.md)。

    systemctl status xdzs-mqtt-agent
    docker exec -w /home/ws/services/mqtt_agent robot_ros_humble python3 -B tests/check_dispatch.py

## 本机 rosbridge

```bash
python agent.py --sn 1 --rosbridge ws://127.0.0.1:9090
```

下行转到 `/cmd_vel`、`/goal_pose`、`/initialpose`；断流按 `--motion-ttl-ms`（默认 500）零速。
`cmd/stream` → `src/stream_local.py` 启停 ffmpeg → RTMP。

环境变量：`MQTT_HOST` / `MQTT_PORT` / `MQTT_USERNAME` / `MQTT_PASSWORD` / `ROBOT_SN` / `ROBOT_CAMERA_TOPIC` / **`XDZS_TTS_HOST`**（默认 `127.0.0.1`，TTS `:8020`）。
