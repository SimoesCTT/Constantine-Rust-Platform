#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$(dirname "$(realpath "$0")")")"
python3 ./scripts/verify-manifest.py
python3 ./scripts/test-inventory.py --check
python3 ./scripts/inventory-legacy-modules.py --check
python3 ./scripts/numerical-smoke.py
python3 ./scripts/swarm-numerical-smoke.py
python3 ./scripts/static-check.py
python3 ./scripts/package-check.py
command -v cargo >/dev/null || { echo 'ERROR: cargo is not installed in this environment.' >&2; exit 127; }
command -v rustc >/dev/null || { echo 'ERROR: rustc is not installed in this environment.' >&2; exit 127; }
echo '== Toolchain =='
rustc --version
cargo --version
echo '== Format =='
if cargo fmt --version >/dev/null 2>&1; then cargo fmt --all; python3 ./scripts/make-manifest.py; python3 ./scripts/verify-manifest.py; else echo 'SKIP: rustfmt component unavailable'; fi
echo '== Unit and integration tests =='
cargo test --workspace
./scripts/run-fault-injection-tests.sh
echo '== Release build =='
cargo build --workspace --release
echo '== Vendored AERA kernel workspace verification =='
./scripts/verify-aera-kernel.sh
echo '== Deterministic runtime scenario repeatability suite =='
python3 ./scripts/golden-scenarios.py
echo '== Timestamped telemetry CSV export smoke test =='
CSV_OUT="${TMPDIR:-/tmp}/constantine-telemetry-verify.csv"
cargo run -p constantine-runtime --release -- demo-csv "$CSV_OUT"
test -s "$CSV_OUT"
grep -q '^state_timestamp_ns,command_timestamp_ns,state_valid' "$CSV_OUT"
echo '== CSV telemetry replay smoke test =='
REPLAY_LOG="${CSV_OUT}.replay.log"
cargo run -p constantine-runtime --release -- replay-csv "$CSV_OUT" > "$REPLAY_LOG"
grep -q '^PASS: chronological CSV replay validated' "$REPLAY_LOG"
echo '== Timestamp-paced CSV telemetry replay smoke test =='
PACED_REPLAY_LOG="${CSV_OUT}.paced-replay.log"
cargo run -p constantine-runtime --release -- replay-csv-paced "$CSV_OUT" 1000 > "$PACED_REPLAY_LOG"
grep -q '^PASS: paced chronological CSV replay completed' "$PACED_REPLAY_LOG"
echo '== Telemetry export/replay repeated-cycle stress test =='
./scripts/telemetry-replay-stress.sh 25
echo '== PASS: verification sequence completed =='
