# D37-C-R2 Fedora 45 runbook

From the extracted workspace root:

```bash
python3 scripts/verify-d37c-r2-input-lifecycle.py
python3 scripts/verify-d37c-input-lifecycle.py
python3 scripts/verify-d37b2-input-fanout.py
python3 scripts/verify-d37b-input-ipc.py
python3 scripts/verify-d36c1-input-broker.py
rustup target add x86_64-unknown-none  # only if needed
cargo clean
cargo build --release -p aera-kernel --target x86_64-unknown-none
./scripts/mkimg.sh
```

Use the established four-vCPU QEMU configuration and capture serial and debugcon separately. The explicit target is mandatory; plain `cargo build --release` selects the Fedora host target and is not a valid kernel build.

Inspect lifecycle evidence:

```bash
grep -E '\[INPUT-LIFECYCLE\]|\[PROCESS\] PID .* exited and was reaped|\[INPUT-IPC\] PASS: D37-C|\[IPC-ENDPOINT\] PASS' qemu.log
grep -E 'PANIC|triple fault|invalid lock|queue corruption|\[SYSCALL\] nr=' qemu.log
```

A lifecycle PASS requires a real process exit and a matching `[INPUT-LIFECYCLE]` line with a non-zero removal count. Do not treat the in-kernel self-test marker alone as process-exit acceptance. Preserve all D36-B, D27, TheLevel, CopperList, graphics and SMP regression checks. The scheduler remains BSP-only for Ring-3 and legacy kernel threads; four online CPUs do not imply SMP Ring-3 scheduling.
