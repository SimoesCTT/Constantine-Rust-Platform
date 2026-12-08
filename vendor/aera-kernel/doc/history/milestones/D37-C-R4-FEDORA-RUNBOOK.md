# D37-C-R4 Fedora 45 build and QEMU runbook

Run from the extracted project root (`AERA-D36-B-R1`) on Fedora 45.

```bash
python3 scripts/verify-d37c-r4-percpu-idle.py
python3 scripts/verify-d37c-r3-accounting.py
python3 scripts/verify-d37c-r3-input-lifecycle.py
python3 scripts/verify-d37c-r2-input-lifecycle.py
python3 scripts/verify-d37c-input-lifecycle.py
python3 scripts/verify-d37b2-input-fanout.py
python3 scripts/verify-d37b-input-ipc.py

rustup target add x86_64-unknown-none
cargo clean
cargo build --release -p aera-kernel --target x86_64-unknown-none
./scripts/mkimg.sh
```

Then launch the existing full regression QEMU harness used by the workspace.
Do not substitute a one-vCPU smoke test for the four-vCPU D24/D25/D26/D27
regression.

## Required review points

- APs publish `idle_sleeping` only after their local queue is observed empty,
  with interrupts disabled, immediately before `sti; hlt`.
- The common interrupt entry consumes `idle_sleeping` before dispatching the
  IPI/timer/device vector.
- A pending scheduler IPI must not be lost between queue observation and HLT.
- Per-CPU `scheduler_time_accounting()` must satisfy
  `total_ticks == active_ticks + idle_ticks` for every CPU that received timer
  interrupts during the run.
- The legacy BSP scheduler accounting tuple must still match the global PIT
  tick count and preserve the existing preemption checks.
- D24/D25/D26/D27, TheLevel, CopperList, IPC endpoint and Ring-3 input lifecycle
  regressions must remain intact.
- Confirm there is no panic or triple fault.

## Acceptance boundary

Static source verification is not a build or runtime pass. Record the Cargo
build transcript and paired QEMU serial/debugcon logs. This patch does not
change the BSP-only Ring-3 and legacy kernel-thread scheduler policy. It does
not implement or prove actual Ring-3 input broker restart/replacement.
