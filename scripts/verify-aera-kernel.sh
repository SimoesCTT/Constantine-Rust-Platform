#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$(realpath "$0")")/.." && pwd)"
AERA_ROOT="$ROOT/vendor/aera-kernel"
cd "$AERA_ROOT"
command -v cargo >/dev/null || { echo 'ERROR: cargo is required to verify the vendored AERA workspace.' >&2; exit 127; }
command -v rustup >/dev/null || { echo 'ERROR: rustup is required to install/check the bare-metal target.' >&2; exit 127; }
if ! rustup target list --installed | grep -qx 'x86_64-unknown-none'; then
  rustup target add x86_64-unknown-none
fi
echo '== AERA nested workspace formatting =='
cargo fmt --all -- --check
echo '== AERA nested workspace tests =='
cargo test --workspace
echo '== AERA bare-metal kernel release build =='
cargo build --release -p aera-kernel --target x86_64-unknown-none
test -s target/x86_64-unknown-none/release/aera-kernel
echo 'PASS: vendored AERA workspace tests and bare-metal kernel build completed.'
