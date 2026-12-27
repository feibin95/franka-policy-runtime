#!/usr/bin/env bash
# RPent supports Python 3.10–3.12. Keep it out of Pixi and the ACT environment.
set -euo pipefail
cd "$(dirname "$0")/.."
if [[ ! -x .rpent-venv/bin/python ]]; then
    uv venv --python 3.11 .rpent-venv
fi
export RPENT_WHEEL_SCOPE=core
export UV_HTTP_TIMEOUT="${UV_HTTP_TIMEOUT:-600}"
uv pip install --python .rpent-venv/bin/python -r scripts/rpent-requirements.txt
uv pip check --python .rpent-venv/bin/python
.rpent-venv/bin/python -E -c 'from rpent.planner.api_loop import ApiAgentLoop
from rpent.planner.codex import CodexPlanner
from rpent.tools import Toolkit, ToolResult'
