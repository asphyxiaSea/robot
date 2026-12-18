"""Build or audit the Jetson layout without reading device secrets."""
import argparse
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LINKS = {'config/sensors/ydlidar_4ros.yaml': 'third_party/lidar/src/ydlidar_ros2_driver-master/params/ydlidar_4ros.yaml',
 'config/sensors/oak_d_lite.yaml': 'robot_ws/src/oak/src/oak_camera/config/oak_d_lite.yaml',
 'config/slam/slam_params.yaml': 'third_party/lidar/slam_params.yaml',
 'config/onboard/hw_profile': 'xdzs_onboard/hw_profile',
 'data/onboard/active.json': 'xdzs_onboard/active.json'}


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
