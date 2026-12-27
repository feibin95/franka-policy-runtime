#!/usr/bin/env bash
# Isolated real RPent sessions. Scene, scoring and language are independent inputs.
set -eu
cd "$(dirname "$0")/../.."
export RPENT_MODEL=codex CODEX_MODEL=gpt-6.2-sol
pair='LIVING_ROOM_SCENE2_put_both_the_cream_cheese_box_and_the_butter_in_the_basket'
mkdir -p artifacts/phase09b
where="${1:-$(mktemp -d "$PWD/artifacts/phase09b/paired-XXXXXXXX")}"
mkdir -p "$where"
echo "BATCH $where"
case_run() {
    local label="$1" code=0
    shift
    if [[ -e "$where/$label.log" ]]; then echo "Already recorded: $label" >&2; exit 2; fi
    .rpent-venv/bin/python -B -u -m scripts.phase09a.live \
      --inspection-size 900 --steps 280 --initial-state 0 --vision-check "$@" \
      >"$where/$label.log" 2>&1 || code=$?
    echo "$label exit=$code"
    grep -E '^(OUTPUT |REPLY |INSPECTION )' "$where/$label.log"
}
case_run T0 --instruction '把黄油放进篮子。'
case_run T1 --suite libero_10 --task-name "$pair" --score-target butter --instruction '把黄油放进篮子。'
case_run T2 --suite libero_10 --task-name "$pair" --score-target cream_cheese --instruction '把奶油奶酪盒放进篮子。'
.rpent-venv/bin/python -B -m scripts.phase09b.review "$where"
echo "Evidence: $where/review.json"
