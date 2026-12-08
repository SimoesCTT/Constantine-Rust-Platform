#!/usr/bin/env python3
"""Run runtime scenarios twice and verify byte-for-byte deterministic stdout."""
from __future__ import annotations

import hashlib
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCENARIOS = (
    ("ugv-demo", ["demo"], (
        "Constantine deterministic UGV demo",
        "endpoint error=",
        "telemetry retained=",
    )),
    ("quintic-trajectory", ["trajectory-demo"], (
        "Constantine quintic XYZ trajectory demo",
        "PASS: quintic trajectory endpoint constraints reproduced.",
    )),
    ("four-agent-swarm", ["swarm-demo"], (
        "Constantine four-agent formation demo",
        "PASS: bounded formation simulation converged; collision separation monitored each step.",
    )),
    ("3d-spatial-stack", ["spatial-demo"], (
        "CONSTANTINE SPATIAL DEMO PASS",
        "collision-aware 3D path cells=",
        "SIMULATION ONLY:",
    )),
    ("aera-ipc-codec", ["aera-ipc-demo"], (
        "AERA",
        "PASS",
    )),
)

def run(label: str, args: list[str]) -> str:
    command = ["cargo", "run", "-p", "constantine-runtime", "--release", "--", *args]
    result = subprocess.run(command, cwd=ROOT, text=True, stdout=subprocess.PIPE,
                            stderr=subprocess.PIPE, check=False)
    if result.returncode:
        print(f"FAIL: {label} exited {result.returncode}", file=sys.stderr)
        if result.stderr:
            print(result.stderr, file=sys.stderr)
        if result.stdout:
            print(result.stdout, file=sys.stderr)
        raise SystemExit(result.returncode)
    return result.stdout

def main() -> int:
    for label, args, markers in SCENARIOS:
        first = run(label, args)
        second = run(label, args)
        if first != second:
            print(f"FAIL: {label} stdout differs across repeated runs", file=sys.stderr)
            print("first SHA-256:  " + hashlib.sha256(first.encode()).hexdigest(), file=sys.stderr)
            print("second SHA-256: " + hashlib.sha256(second.encode()).hexdigest(), file=sys.stderr)
            return 1
        missing = [marker for marker in markers if marker not in first]
        if missing:
            print(f"FAIL: {label} missing expected acceptance marker(s): {missing}", file=sys.stderr)
            return 1
        digest = hashlib.sha256(first.encode()).hexdigest()
        print(f"PASS: {label} repeatable stdout SHA-256 {digest}")
    print("PASS: all deterministic runtime scenarios repeated byte-for-byte.")
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
