# sensor_hub · 机载串口 / 传感器常驻枢纽

**造轮子落点**：占住 USB 串口，后台轮询协议，对外只暴露 HTTP JSON。  
`debug_web` / 日后 ROS2 调试台做客户端；**不要**再用 AI/SSH 灌脚本当日常收发。

## 边界

| 层 | 做什么 | 不做什么 |
|----|--------|----------|
| `serial_session` | 开/关口、锁、原始 TX/RX | 不解协议 |
| `plugins/e09` | Modbus 读 8 路 + **圆锥波束模型**（光轴≠测角） | 不占第二套串口逻辑；探头三档假定见 `config.beam` |
| `server.py` | `GET /api/ultrasonic` 等 | 不做业务任务编排 |

后续 IMU（如 LPMS-IG2）加插件挂同一 registry，不重写开串口。

## 默认端口

- 监听：`0.0.0.0:18765`
- E09：**默认自动选口**（`e09.auto=true` / `E09_PORT=auto`）@ 9600，从机 1，寄存器 `0x0106×8`
- 轮询：约 5 Hz，API 读缓存（`?force=1` 同步再读）

### USB 口序漂移（自动识别）

插拔 USB 扩展后 `ttyACM*` / `ttyUSB*` 编号会变。hub 按下列优先级选口，并在连续读失败后热重绑：

1. 配置/环境显式路径（若存在且 Modbus 探活通过）
2. udev 软链 `/dev/ttyE09`（仍推荐做，最稳）
3. `/dev/serial/by-id` 命中 CH340（默认 VID/PID `1a86:7523`）
4. 枚举 `ttyACM*` / `ttyUSB*`，**排除** `/dev/ydlidar`、by-id 含 `IG2`/`CP2102`（雷达/IMU）后 Modbus 探活

| 开关 | 说明 |
|------|------|
| `e09.auto` / `E09_PORT_AUTO` | 默认开；`0/false` 关闭自动，只开配置口 |
| `e09.port` / `E09_PORT` | 优先候选；填 `auto` 等同全自动 |
| `E09_RESOLVE_COOLDOWN_S` | 重扫冷却（默认 8s），防狂扫占口 |

手工强制重扫：`GET /api/ports?rescan=1`。

## API

| 方法 | 路径 | 说明 |
|------|------|------|
| GET | `/health` | 服务 + 口位 + E09 是否最近成功 + `e09_resolve` |
| GET | `/api/ports` | 已注册串口状态 + 最近一次解析 |
| GET | `/api/ports?rescan=1` | 强制重扫并重绑 E09 |
| GET | `/api/ultrasonic` | 8 路距离 + `beam` + `module_cfg` + `port`/`port_source` |
| GET | `/api/ultrasonic?force=1` | 立刻读一帧并刷新模组配置 |

**语义**：每路 `mm` = 波束圆锥内最近回波；`angle_deg`/`axis_deg` = 安装光轴。探头「检测角/降噪/量程」**不在 E09 寄存器**，用 `config.beam` 假定（`source=assumed_default`）。

## 本机试跑

```bash
cd /home/jetson/robot/services/sensor_hub   # 或仓内 onboard/sensor_hub
# 推荐：自动选口（默认）；或固定 udev 名
export E09_PORT=auto E09_BAUD=9600
# export E09_PORT=/dev/ttyE09 E09_PORT_AUTO=0   # 仅固定口
python3 server.py
# 另开终端
curl -sS http://127.0.0.1:18765/api/ports | python3 -m json.tool
curl -sS http://127.0.0.1:18765/api/ultrasonic | python3 -m json.tool
```

单测（无硬件）：

```bash
cd onboard/sensor_hub
python3 -m unittest discover -s tests -v
```

依赖：`python3-serial`（`apt install python3-serial`）。

## 部署（原型机 host）

```powershell
$env:ROBOT_HOST="192.168.1.176"
$env:INSTALL_AUTOSTART="1"
python scripts/deploy/_deploy_sensor_hub.py
```

落盘：`/home/jetson/robot/services/sensor_hub`；systemd：`xdzs-sensor-hub`。

## debug_web

开发机设 `SENSOR_HUB_URL=http://192.168.1.176:18765`（默认即此）。  
超声页改打 hub，**不再**每次 SSH 写临时 Modbus 脚本。

## MQTT Agent（阶段 A）

容器内 Agent 经 `proximity_local` 周期拉本机 hub，写入 `telemetry/health`：

| 字段 | 含义 |
|------|------|
| `ultrasonicPresent` | 有新鲜可读超声 |
| `proximity.present` / `ok` | 同上（结构化） |
| `proximity.channels[]` | ch/label/angleDeg/mm/ok/corner/role |
| `proximity.port` / `portSource` | hub 实际打开的口与解析来源 |
| `proximity.minRearMm` / `minFrontMm` / `minLeftMm` / `minRightMm` | 四向最近距（mm） |
| `proximity.zoneRear` / `zoneFront` / `zoneLeft` / `zoneRight` / `zone` | `clear`/`warn`/`stop`/`unknown` |

环境变量（可选）：`XDZS_SENSOR_HUB_URL` 或 `XDZS_SENSOR_HUB_HOST`（默认试 `127.0.0.1` → `172.17.0.1`）。

## 遥控闸（阶段 B）

`cmd/motion` 经 `gate_teleop_cmd`：

| 条件 | 行为 |
|------|------|
| `linear` 前后 | stop 禁线速 / warn 减速；前进可关 `gateForward` |
| `angular` 左右 | 左转看 `zoneLeft`，右转看 `zoneRight`；stop 禁转动 / warn 减速 |
| 无 `present` / `gateEnabled=false` | 原速放行 |
| 闸提示 | MQTT `event/proximity` → WS `proximity.alert`（tip/方位/mm） |

### 动态参数（调试台 · 断电保留）

| 路径 | 说明 |
|------|------|
| 调试台「调试参数」 | `warnMm` / `stopMm` / `warnScale` / `gateEnabled` / `gateForward` |
| 平台 API | `GET\|POST …/drivers/ros2/proximity/params`（**先落库**） |
| MQTT | `cmd/stack` `getProximityParams` / `setProximityParams` |
| 机载落盘 | `/home/ws/services/mqtt_agent/proximity_params.json`（Agent 启动加载） |
| 上线回推 | presence 边沿 online → 平台把库中 JSON 再下发 |

首次无库值时仍可用环境变量默认：`XDZS_PROX_WARN_MM` / `XDZS_PROX_STOP_MM` 等。
