"""Check Docker and the separately maintained service deployment."""
import json
from pathlib import Path
import subprocess as sp
import sys
HERE = Path(__file__).resolve().parent
manager = HERE.parent / "services/deploy/manage.py"
if __name__ == "__main__":
    sp.run([sys.executable, manager, *sys.argv[1:]], check=True)
    if len(sys.argv)>1:
        sys.exit(0)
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
    sys.exit(bool(errors))
