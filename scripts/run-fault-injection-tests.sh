#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$(realpath "$0")")/.." && pwd)"
cd "$ROOT"
echo '== AERA bootstrap fault-injection regression tests =='
cargo test -p constantine-aera-bootstrap
echo '== AERA service actuator-failure recovery regression tests =='
cargo test -p constantine-aera-service
echo 'PASS: targeted AERA fault-injection and recovery tests completed.'
