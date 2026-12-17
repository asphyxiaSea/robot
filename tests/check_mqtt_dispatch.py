"""Offline MQTT dispatch and optional pre-refactor method comparison."""
import ast
import json
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

root = Path(__file__).resolve().parents[1]
folder = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else root / "services" / "mqtt_agent"
sys.path.insert(0, str(folder))
from agent import MqttAgent

def methods(paths):
    result = {}
    for path in paths:
        for cls in ast.parse(path.read_text()).body:
            if not isinstance(cls, ast.ClassDef):
                continue
            for node in cls.body:
                if isinstance(node, ast.FunctionDef):
                    assert node.name not in result, node.name
                    result[node.name] = ast.dump(node)
    return result

if len(sys.argv) > 2:
    before = methods([Path(sys.argv[2])])
    after = methods([folder / "agent.py", *folder.glob("agent_*.py")])
    assert before == after, [k for k in before if before[k] != after.get(k)]
    assert all(hasattr(MqttAgent, k) for k in before)
    print(len(before), "identical methods")

commands = "motion nav stack map stream gimbal lift led tts mission upgrade control".split()
for cmd in commands:
    for allowed in (True, False):
        agent = Mock(spec=MqttAgent)
        agent._gate_control_lease.return_value = allowed
        payload = {"action": "test"}
        body = {"payload": payload, "requestId": "offline"}
        msg = SimpleNamespace(topic="test/cmd/" + cmd, payload=json.dumps(body).encode())
        MqttAgent.on_message(agent, None, None, msg)
        if cmd == "control":
            agent._gate_control_lease.assert_not_called()
        else:
            agent._gate_control_lease.assert_called_once_with("cmd/" + cmd, "test", body, payload, "offline")
        expected = allowed or cmd == "control"
        calls = [c for c in agent.method_calls if c[0].startswith("_handle_")]
        assert len(calls) == int(expected), calls
        if expected:
            args = [payload, "offline"]
            if cmd != "motion":
                args.append(body)
            getattr(agent, "_handle_" + cmd).assert_called_once_with(*args)
print("24 dispatch cases passed")
