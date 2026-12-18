"""Local API for the debug console and voice controls. Load drivers on demand."""
import importlib
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "src"))


def mqtt_config_path():
    return os.environ.get("DEBUG_CONSOLE_MQTT_CONFIG") or str(ROOT / "config" / "mqtt.json")


_EXPORTS = {
    'MAP_LIST_BASE': ('map_local', 'MAP_LIST_BASE'),
    '_hub_base_candidates': ('proximity_local', '_hub_base_candidates'),
    '_materialize_jpeg_local': ('stream_local', '_materialize_jpeg_local'),
    '_safe_dir': ('map_local', '_safe_dir'),
    'apply_params': ('proximity_local', 'apply_params'),
    'available': ('dock_local', 'available'),
    'build_health': ('health_local', 'build_health'),
    'calibrate_gyroscope': ('imu_calib_local', 'calibrate_gyroscope'),
    'current_version_info': ('upgrade_local', 'current_version_info'),
    'discover_cameras': ('stream_local', 'discover_cameras'),
    'dock_to_pose': ('dock_local', 'dock_to_pose'),
    'fetch_proximity': ('proximity_local', 'fetch_proximity'),
    'gate_teleop_cmd': ('proximity_local', 'gate_teleop_cmd'),
    'get_params': ('proximity_local', 'get_params'),
    'get_peer_acl': ('peer_acl_local', 'get_peer_acl'),
    'gimbal_execute': ('gimbal_local', 'execute'),
    'hw_profile_name': ('health_local', 'hw_profile_name'),
    'lidar_apply_params': ('lidar_params_local', 'apply_params'),
    'lidar_params_snapshot': ('lidar_params_local', 'params_snapshot'),
    'lidar_restore_factory': ('lidar_params_local', 'restore_factory'),
    'lift_execute': ('lift_local', 'execute'),
    'list_entries': ('ops_log_local', 'list_entries'),
    'load_layout': ('us_layout_local', 'load_layout'),
    'map_execute': ('map_local', 'execute'),
    'mic_asr': ('tts_play_local', 'mic_asr'),
    'mic_echo': ('tts_play_local', 'mic_echo'),
    'note_action': ('ops_log_local', 'note_action'),
    'params_snapshot': ('proximity_local', 'params_snapshot'),
    'play_tts': ('tts_play_local', 'play_tts'),
    'register_from_bytes': ('visual_local', 'register_from_bytes'),
    'remove_model': ('visual_local', 'remove_model'),
    'reset_heading': ('imu_calib_local', 'reset_heading'),
    'reset_layout': ('us_layout_local', 'reset_layout'),
    'resolve_model_file': ('visual_local', 'resolve_model_file'),
    'revive_odom': ('stack_local', 'revive_odom'),
    'save_layout': ('us_layout_local', 'save_layout'),
    'set_active': ('visual_local', 'set_active'),
    'set_gyro_autocalibration': ('imu_calib_local', 'set_gyro_autocalibration'),
    'set_home': ('onboard_state', 'set_home'),
    'set_led': ('led_local', 'set_led'),
    'snapshot_for_health': ('onboard_state', 'snapshot_for_health'),
    'stack_execute': ('stack_local', 'execute'),
    'status_hint': ('imu_calib_local', 'status_hint'),
    'stop_audio': ('tts_play_local', 'stop_audio'),
    'stream_execute': ('stream_local', 'execute'),
    'tts_execute': ('tts_play_local', 'execute'),
    'upgrade_execute': ('upgrade_local', 'execute'),
    'visual_snapshot': ('visual_local', 'snapshot'),
}


def __getattr__(name):
    if name == "ros_prim_local":
        return importlib.import_module(name)
    if name not in _EXPORTS:
        raise AttributeError(name)
    module, symbol = _EXPORTS[name]
    return getattr(importlib.import_module(module), symbol)
