#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$(realpath "$0")")/.."

ITERATIONS="${1:-25}"
if [[ ! "$ITERATIONS" =~ ^[1-9][0-9]*$ ]]; then
    echo "Usage: $0 [positive-iteration-count]" >&2
    exit 2
fi
if (( ITERATIONS > 1000 )); then
    echo "ERROR: iteration count is capped at 1000" >&2
    exit 2
fi

command -v cargo >/dev/null || { echo "ERROR: cargo is required" >&2; exit 127; }
cargo build --release -p constantine-runtime
TARGET_DIR="${CARGO_TARGET_DIR:-target}"
if [[ "$TARGET_DIR" != /* ]]; then TARGET_DIR="$PWD/$TARGET_DIR"; fi
RUNTIME="$TARGET_DIR/release/constantine-runtime"
test -x "$RUNTIME" || { echo "ERROR: runtime executable not found: $RUNTIME" >&2; exit 1; }

WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/constantine-replay-stress.XXXXXX")"
trap 'rm -rf "$WORK_DIR"' EXIT

reference_rows=""
total_rows=0
for ((iteration=1; iteration<=ITERATIONS; iteration++)); do
    csv="$WORK_DIR/telemetry-$iteration.csv"
    replay_log="$WORK_DIR/replay-$iteration.log"
    "$RUNTIME" demo-csv "$csv" > "$WORK_DIR/export-$iteration.log"
    test -s "$csv"
    grep -q '^state_timestamp_ns,command_timestamp_ns,state_valid' "$csv"
    "$RUNTIME" replay-csv "$csv" > "$replay_log"
    grep -q '^PASS: chronological CSV replay validated;' "$replay_log"

    rows="$(awk 'END { print NR - 1 }' "$csv")"
    if [[ ! "$rows" =~ ^[1-9][0-9]*$ ]]; then
        echo "ERROR: iteration $iteration produced invalid row count: $rows" >&2
        exit 1
    fi
    if [[ -z "$reference_rows" ]]; then
        reference_rows="$rows"
    elif [[ "$rows" != "$reference_rows" ]]; then
        echo "ERROR: row count drift at iteration $iteration: $rows (expected $reference_rows)" >&2
        exit 1
    fi
    total_rows=$((total_rows + rows))
    printf 'REPLAY STRESS PASS iteration=%d rows=%s\n' "$iteration" "$rows"
done

printf 'PASS: telemetry export/replay stress completed; iterations=%d rows_per_iteration=%s total_rows=%d\n' \
    "$ITERATIONS" "$reference_rows" "$total_rows"
