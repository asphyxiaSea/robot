"""Build or audit the Jetson layout without reading device secrets."""
import argparse
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LINKS = {'config/console': 'debug_console/config',
 'config/sensors/hub.json': 'sensor_hub/config.json',
 'config/voice/voice_audio.json': 'tts_http/voice_audio.json',
 'data/models/vision': 'mqtt_agent/visual_models',
 'logs/ops_log.jsonl': 'mqtt_agent/ops_log.jsonl',
 'config/agent/cameras.yaml': 'mqtt_agent/cameras.yaml',
 'config/agent/hw_profile': 'mqtt_agent/hw_profile',
 'config/agent/lidar_params.json': 'mqtt_agent/lidar_params.json',
 'config/agent/proximity_params.json': 'mqtt_agent/proximity_params.json',
 'config/agent/hik_ssh.env': 'mqtt_agent/hik_ssh.env',
 'config/agent/oak_ssh.env': 'mqtt_agent/oak_ssh.env',
 'data/state/gimbal_state.json': 'mqtt_agent/gimbal_state.json',
 'data/state/lift_state.json': 'mqtt_agent/lift_state.json',
 'data/state/led_state.json': 'mqtt_agent/led_state.json',
 'data/state/path_trace.json': 'mqtt_agent/path_trace.json',
 'data/state/visual_models_state.json': 'mqtt_agent/visual_models_state.json',
 'data/state/oak.present': 'mqtt_agent/oak.present',
 'data/state/hik.present': 'mqtt_agent/hik.present'}


def audit(root, apply=False):
    errors = []
    missing = []
    for alias, target in LINKS.items():
        link, source = root / alias, root / target
        if not link.parent.resolve().is_relative_to(root):
            errors.append(alias)
            continue
        relative = os.path.relpath(source, link.parent)
        if apply and not link.is_symlink() and not link.exists():
            link.parent.mkdir(parents=True, exist_ok=True)
            link.symlink_to(relative)
        if not link.is_symlink() or os.readlink(link) != relative:
            errors.append(alias)
        elif not source.exists():
            missing.append(alias)
        elif not link.samefile(source):
            errors.append(alias)
    return errors, missing


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--apply", action="store_true", help="create missing aliases only")
    parser.add_argument("--strict", action="store_true", help="require all device files")
    args = parser.parse_args()
    errors, absent = audit(ROOT, args.apply)
    print("Aliases:", len(LINKS), "conflicts:", errors, "absent targets:", absent)
    raise SystemExit(bool(errors or (args.strict and absent)))
