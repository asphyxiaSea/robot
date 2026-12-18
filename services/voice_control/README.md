# 语音意图解析

向 http://127.0.0.1:19466/intent POST JSON {"text":"现在电压多少？"}。服务通过本机 Ollama 的 qwen3:4b 解析意图，使用工具参数定义校验结果。输入限 300 字符。

返回示例为 {"intent":"get_status","args":{},"reply":null,"executed":false}。支持 get_status、set_lights、drive、rotate、stop、confirm。无法判断时 intent 为空。停止与确认由明确口令直接识别。

服务无动作状态，不连接硬件。调用方需要自行查询设备、管理待确认指令、验证权限和现场安全条件。不能将解析结果当成执行授权或成功回执。

## 宿主机部署与调用

在本目录执行。使用 Python 3.12 和独立的 .venv，依赖本机 Ollama 的 qwen3:4b。首次安装时创建虚拟环境并安装 requirements.txt。

    python3 -m venv .venv
    .venv/bin/python -m pip install -r requirements.txt
    mkdir -p ~/.config/systemd/user
    cp deploy/xdzs-voice-control.service ~/.config/systemd/user/
    systemctl --user daemon-reload
    systemctl --user start xdzs-voice-control
    systemctl --user status xdzs-voice-control
    curl -fsS http://127.0.0.1:19466/health
    curl -fsS --json '{"text":"现在电池电压是多少？"}' http://127.0.0.1:19466/intent

健康检查只验证接口进程。用上面的电压查询验证模型解析，不触发设备操作。
