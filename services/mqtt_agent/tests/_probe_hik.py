import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

import json
from stream_local import discover_cameras, _hik_host_ctl
print('DISC', json.dumps(discover_cameras(), ensure_ascii=False)[:500])
ok,msg=_hik_host_ctl('status')
print('CTL', ok, msg[:300] if msg else msg)
