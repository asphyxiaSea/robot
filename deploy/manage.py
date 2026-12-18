"""Render to a new directory or audit the running device."""
import argparse
import sys
import json
import re
import subprocess as sp
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
UNITS = ["xdzs-" + name + ".service" for name in
         ("debug-console", "mqtt-agent", "sensor-hub", "tts-http")]


def render(dest):
    services = HERE.parent / "services"
    files = {}
    for unit in UNITS:
        directory = services / unit[5:-8].replace("-", "_") / "deploy"
        env = json.loads((directory / "device.json").read_text())
        source = (directory / (unit + ".in")).read_bytes().decode()

        def value(match):
            key = match[1]
            v = env[key]
            if not isinstance(v, str) or any(c in v for c in "\r\n\0"):
                raise ValueError(unit + ": invalid " + key)
            if key == "comment" and not v.startswith("#"):
                raise ValueError("expected comment")
            return v

        files["etc/systemd/system/" + unit] = re.sub(r"@@(\w+)@@", value, source).encode()
    for unit in UNITS[:3]:
        script = unit.removesuffix(".service") + "-run.sh"
        path = services / unit[5:-8].replace("-", "_") / "deploy" / script
        sp.check_call(["bash", "-n", path])
        files["usr/local/bin/" + script] = path.read_bytes()
    dest.mkdir(mode=0o700)
    for name, content in files.items():
        path = dest / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(content)
        path.chmod(0o755 if name.endswith(".sh") else 0o644)
    return files


def audit():
    errors = []
    with tempfile.TemporaryDirectory() as tmp:
        dest = Path(tmp) / "stage"
        for name, data in render(dest).items():
            live = Path("/") / name
            if not live.is_file() or live.read_bytes() != data:
                errors.append(name)
        sp.check_call(["systemd-analyze", "verify", *sorted((dest / "etc/systemd/system").glob("*.service"))])
    for unit in UNITS:
        if sp.check_output(["systemctl", "show", "-p", "DropInPaths", "--value", unit]).strip():
            errors.append(unit + " drop-in")
        for test in ("is-enabled", "is-active"):
            if sp.call(["systemctl", test, "--quiet", unit]):
                errors.append(unit + " " + test)
    print("Deployment drift:", errors)
    return int(bool(errors))


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("--stage", type=Path, help="render only into a new directory")
    args = cli.parse_args()
    if args.stage:
        print("Staged files:", len(render(args.stage)))
        sys.exit(0)
    else:
        drift = audit()
    errors = []
    expected = json.loads((HERE / "docker/expected.json").read_text())
    obj = json.loads(sp.check_output(["docker", "inspect", expected["container"]]))[0]
    host = obj["HostConfig"]
    actual = dict(image=obj["Config"]["Image"], runtime=host["Runtime"],
                  network=host["NetworkMode"], privileged=host["Privileged"],
                  restart=host["RestartPolicy"]["Name"])
    for key, value in actual.items():
        if expected[key] != value:
            errors.append("Docker " + key)
    if not obj["State"]["Running"]:
        errors.append("container stopped")
    for dst, src in expected["binds"].items():
        if not any(m["Destination"] == dst and m["Source"] == src and m["RW"]
                   and m["Type"] == "bind" for m in obj["Mounts"]):
            errors.append("mount " + dst)
    print("Docker drift:", errors)
    sys.exit(bool(errors) or drift)
