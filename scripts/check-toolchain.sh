#!/usr/bin/env bash
set -euo pipefail
for tool in cargo rustc; do
  if command -v "$tool" >/dev/null 2>&1; then "$tool" --version
  else echo "MISSING: $tool" >&2; exit 127
  fi
done
