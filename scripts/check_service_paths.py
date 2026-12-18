"""Retire old service aliases only after deployed paths and consumers have switched."""
from pathlib import Path
import subprocess as sp
import sys
import json
import urllib.request

root = Path(__file__).resolve().parents[1]
names = ['mqtt_agent', 'debug_console', 'sensor_hub', 'tts_http']
sp.run([sys.executable, 'deploy/manage.py'], cwd=root, check=True)
sp.run([sys.executable, 'scripts/robot_layout.py', '--strict'], cwd=root, check=True)
sp.run([sys.executable, "services/scripts/layout.py", "--strict"], cwd=root, check=True)
for path in ['/usr/local/bin/xdzs-frpc-ctl','/etc/systemd/system/frpc.service']:
    if '/home/jetson/robot/debug_console/' in Path(path).read_text():
        sys.exit('Old FRP path in '+path)
for unit, entry in [('tts-http','tts_http/tts_http_bridge.py'),('sensor-hub','sensor_hub/server.py')]:
    pid = int(sp.check_output(['systemctl','show','xdzs-'+unit,'-p','MainPID','--value']))
    if str(root/'services'/entry).encode() not in Path(f'/proc/{pid}/cmdline').read_bytes():
        sys.exit('Old host process: '+unit)
probe = """
from pathlib import Path
found = set()
for p in Path('/proc').glob('[0-9]*/cmdline'):
    try:
        argv = p.read_bytes().split(b'\\0')
    except FileNotFoundError:
        continue
    for arg in argv:
        if arg.startswith((b'/home/ws/mqtt_agent/',b'/home/ws/debug_console/')):
            raise SystemExit('Old container process: '+p.parent.name)
        if arg in (b'/home/ws/services/mqtt_agent/agent.py',b'/home/ws/services/debug_console/server.py'):
            found.add(arg)
if len(found)!=2: raise SystemExit('New container services not ready')
"""
sp.run(['docker','exec','-i','robot_ros_humble','python3','-'], input=probe, text=True, check=True)
health=json.load(urllib.request.urlopen('http://127.0.0.1:8020/healthz',timeout=10))
if not (health.get('ready') and health.get('asrReady')):
    sys.exit('Speech not ready')
for name in names:
    link=root/name
    if not link.is_symlink():
        continue
    if not link.samefile(root/'services'/name):
        sys.exit('Unexpected alias: '+name)
    if '--apply' in sys.argv:
        link.unlink()
        print('Removed alias',name)
    else:
        print('Eligible',name)
