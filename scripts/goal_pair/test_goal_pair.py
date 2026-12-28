"""Check that the published demonstration cannot pass with inconsistent evidence."""

import json
from pathlib import Path
from shutil import copytree

import pytest

from scripts.goal_pair.verify import verify


ARCHIVE = Path(__file__).resolve().parents[2] / "docs/evidence/goal-pair"


@pytest.mark.parametrize(
    ("file", "change", "error"),
    [
        ("planner/plan.json", lambda d: d["calls"].insert(1, d["calls"][1]), "Tool count"),
        ("states.json", lambda d: d[100].update(step=99), "Physics discontinuity"),
        ("call-2/B/00/report.json", lambda d: d["execution"].update(calls=159), "Execution count"),
        ("repeat/end.json", lambda d: d.update(step=322), "Read-only repeat"),
        ("open-hand.json", lambda d: d[0].__setitem__(-1, 1), "gripper was not open"),
        ("planner/after-1.png", None, "Image mismatch"),
        ("continuous.mp4", None, "Video mismatch"),
    ],
)
def test_altered_copy_rejected(tmp_path, file, change, error):
    archived = copytree(ARCHIVE, tmp_path / "sample")
    target = archived / file
    if change:
        data = json.loads(target.read_text())
        change(data)
        target.write_text(json.dumps(data))
    else:
        target.write_bytes(b"wrong file")
    with pytest.raises(ValueError, match=error):
        verify(archived, showcase=True)
