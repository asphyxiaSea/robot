"""Exercise runtime aliases on temporary files only."""
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from robot_layout import LINKS, audit

with TemporaryDirectory() as tmp:
    root = Path(tmp)
    for path in LINKS.values():
        target = root / path
        target.parent.mkdir(parents=True, exist_ok=True)
        target.touch()
    assert audit(root, True) == ([], [])
    assert audit(root, True) == ([], [])
    alias = "config/slam/slam_params.yaml"
    link = root / alias
    replacement = root / "new"
    replacement.write_text("updated")
    replacement.replace(root / LINKS[alias])
    assert link.read_text() == "updated"
    link.unlink()
    link.write_text("keep")
    assert audit(root, True) == ([alias], [])
    assert link.read_text() == "keep"
print("Layout tests passed")
