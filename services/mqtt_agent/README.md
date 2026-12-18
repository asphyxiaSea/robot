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
| `agent_shared.py` | 公共常量 |
| `agent_control.py` | 控制权租约 |
| `agent_motion.py` | cmd_vel / 看门狗 / 急停 |
| `agent_navigation.py` | 导航 / 巡航 / 对接 |
| `agent_mapping.py` | 建图与预览 |
| `agent_stack.py` | ROS 栈启停 |
| `agent_health.py` | 健康上报与恢复 |
| `agent_rosbridge.py` | rosbridge 订阅 |
| `agent_hardware.py` | 云台 / 升降 / 灯 |
| `agent_voice.py` | TTS |
| `agent_vision.py` | 相机 / 推流 |
| `agent_upgrade.py` | OTA |
| `nav_exec/` | 单点 / 巡航 / 对接执行层 |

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

## 自启（宿主机 systemd）

容器内 **没有** systemd（PID1=bash），自启装在**宿主机**：

- 单元：`xdzs-mqtt-agent.service`
- 行为：`docker exec -i ugv_jetson_ros_humble` 前台跑 `agent.py`；进程退出则 `Restart=always`
- 等 rosbridge `:9090` 就绪后再起
- **新机全集**：`docs/ROS2机载新机安装清单.md`（bringup 自启另见 `onboard/host_autostart/`）

```bash
# 仓库根（Windows/开发机）
python scripts/deploy/_deploy_mqtt_agent.py
# 默认 INSTALL_AUTOSTART=1：同步代码 + enable/restart 自启

# 仅同步、不装 systemd
INSTALL_AUTOSTART=0 python scripts/deploy/_deploy_mqtt_agent.py
```

宿主机手工：

```bash
sudo systemctl status xdzs-mqtt-agent
sudo systemctl restart xdzs-mqtt-agent
```

容器内临时起（调试）：

```bash
bash /home/ws/services/mqtt_agent/start_agent.sh
```

## 本机 rosbridge

```bash
python agent.py --sn 1 --rosbridge ws://127.0.0.1:9090
```

下行转到 `/cmd_vel`、`/goal_pose`、`/initialpose`；断流按 `--motion-ttl-ms`（默认 500）零速。  
`cmd/stream` → `stream_local.py` 启停 ffmpeg → RTMP。

环境变量：`MQTT_HOST` / `MQTT_PORT` / `MQTT_USERNAME` / `MQTT_PASSWORD` / `ROBOT_SN` / `ROBOT_CAMERA_TOPIC` / **`XDZS_TTS_HOST`**（默认 `127.0.0.1`，TTS `:8020`）。
