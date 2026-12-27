#!/usr/bin/env bash
# Requires the first synchronous System 1 smoke episode as a clean reference.
set -euo pipefail
cd "$(dirname "$0")/../.."
out=artifacts/phase06/20hz
python="${VLA_PYTHON:-${VLA_EXPERIMENT_ROOT:-$HOME/Documents/Codex/expert-rl-cpu-walkthrough}/.venv/bin/python}"
test -f "$out/smoke/B/00/first.npz" || scripts/phase06/mac.sh --group B
scripts/phase06/mac.sh --group C --delay-ms 700 --steps 21 --output "$out/slow"
scripts/phase06/mac.sh --group C --reset-in-flight --ids 1 0 --steps 10 --output "$out/reset"
"$python" - <<'PY'
import json
from pathlib import Path

import numpy as np

root = Path('artifacts/phase06/20hz')
slow, clean, fresh = root / 'slow/C/00', root / 'smoke/B/00', root / 'reset/C/00'
r = json.loads((slow / 'report.json').read_text())
assert r['status'] == 'exhausted' and r['steps'] == 21
assert np.isclose(r['simulation_s'], 1.05) and len(r['waits_s']) == 2
assert [e['activation_step'] for e in r['events']] == [0, 10, 20]
assert all(e['first_index'] == e['activation_step'] - e['request_step'] for e in r['events'])
actions = np.load(slow / 'executed.npy')
assert len(actions) == 21 and np.all(np.any(np.diff(actions, axis=0) != 0, axis=1))
np.testing.assert_allclose(actions[:10], np.load(clean / 'executed.npy')[:10], atol=1e-5, rtol=0)
print('PASS slow', r['steps'], 'steps, simulation', r['simulation_s'], 's, waits', r['waits_s'])
with np.load(fresh / 'first.npz') as new, np.load(clean / 'first.npz') as reference:
    for key in reference:
        np.testing.assert_allclose(new[key], reference[key], atol=1e-5, rtol=0)
np.testing.assert_allclose(np.load(fresh / 'executed.npy')[0],
                           np.load(clean / 'executed.npy')[0], atol=1e-5, rtol=0)
print('PASS reset: fresh inputs, first prediction and first dispatched action match clean B')
PY
