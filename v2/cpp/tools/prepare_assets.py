#!/usr/bin/env python3
"""Copy the one-time reference capture for the native runtime."""
from pathlib import Path
import shutil, sys
src=Path(sys.argv[1]).resolve()
dst=Path(sys.argv[2]).resolve()
dst.mkdir(parents=True, exist_ok=True)
for name in ('black-bowl.mjb', 'integration.bin', 'initial_joint.txt', 'gripper_current_action.txt'):
    shutil.copy2(src/name, dst/name)
