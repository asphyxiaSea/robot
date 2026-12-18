"""Retire only verified aliases after old consumers have exited."""
from pathlib import Path
import argparse
import subprocess as sp
import os

root = Path(__file__).resolve().parents[1]
targets = {"ugv_ws":"third_party/waveshare/ugv", "imu_ws":"third_party/imu",
           "lidar_ws":"third_party/lidar", "asr_ws":"modules/asr", "tts_ws":"modules/tts"}
cli = argparse.ArgumentParser()
cli.add_argument("--apply", action="store_true")
args = cli.parse_args()
probe = """
from pathlib import Path
for p in Path('/proc').glob('[0-9]*/cmdline'):
    try:
        raw = p.read_bytes() + (p.parent/'environ').read_bytes()
        for name in ('ugv','imu','lidar','asr','tts'):
            if ('/home/ws/'+name+'_ws/').encode() in raw:
                print(name+'_ws')
    except FileNotFoundError:
        pass
"""
busy = set(sp.check_output(["docker","exec","robot_ros_humble","python3","-c",probe],text=True).split())
unit = "xdzs-tts-http.service"
command = sp.check_output(["systemctl","show",unit,"-p","ExecStart","-p","Environment"],text=True)
pid = int(sp.check_output(["systemctl","show",unit,"-p","MainPID","--value"]))
if pid:
    command += (Path('/proc')/str(pid)/'cmdline').read_bytes().decode(errors="replace")
if not pid or "asr_ws/" in command or "tts_ws/" in command or "/services/tts_http/.venv/bin/python" not in command:
    busy.update(["asr_ws","tts_ws"])
for name,dest in targets.items():
    p = root/name
    if not os.path.lexists(p):
        continue
    if not p.is_symlink() or not p.samefile(root/dest):
        raise RuntimeError("Unexpected path: "+name)
    if name in busy:
        print("In use:",name)
    elif args.apply:
        p.unlink()
        print("Removed alias:",name)
    else:
        print("Eligible:",name)
