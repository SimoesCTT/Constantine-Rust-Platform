# D37-C Fedora 45 runbook

From the extracted AERA workspace root:

```bash
python3 scripts/verify-d37c-input-lifecycle.py
python3 scripts/verify-d37b2-input-fanout.py
python3 scripts/verify-d37b-input-ipc.py
python3 scripts/verify-d36c1-input-broker.py
rustup target add x86_64-unknown-none  # only if the target is not installed
cargo clean
cargo build --release -p aera-kernel --target x86_64-unknown-none
```

The explicit target is essential: a bare `cargo build --release` selects Fedora's host target and attempts to link a Linux executable (which fails with undefined `main` and `__libc_start_main`). The kernel's `.cargo/config.toml` linker flags apply only to `x86_64-unknown-none`.

Rebuild the boot image with the workspace's normal script and run the same
four-vCPU QEMU configuration used for D37-B2. `scripts/mkimg.sh` itself builds the correct target with `-p aera-kernel --target x86_64-unknown-none`. Capture serial and debugcon
separately. Check:

```bash
grep -E '\[INPUT-IPC\] PASS: D37-C|\[INPUT-BROKER\]|AERA INPUT READY|AERA INPUT EVENT|AERA INPUT CLIENT EVENT|AERA INPUT CLIENT B EVT' qemu.log
grep -E 'PANIC|triple fault|invalid lock|queue corruption|\[SYSCALL\] nr=' qemu.log
```

The first command must show the D37-C lifecycle PASS marker, both client
markers, and live broker activity. The second must produce no matches. Retain
all D36-B keyboard/mouse, D27, TheLevel, CopperList, graphics and IPC regression
checks. Run explicit client-exit-during-publish and broker-exit/restart probes;
long-lived boot clients alone do not satisfy those runtime gates.
