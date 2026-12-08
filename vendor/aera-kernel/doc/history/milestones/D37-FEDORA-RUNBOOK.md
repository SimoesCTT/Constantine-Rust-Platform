# D37-A / D37-B2 Fedora 45 Runbook

From the AERA workspace root:

```bash
rustup target add x86_64-unknown-none  # only if the target is not installed
cargo clean
cargo build --release -p aera-kernel --target x86_64-unknown-none
```

Do not omit `--target x86_64-unknown-none`: without it Cargo selects Fedora's Linux host target, causing the kernel link to request `main` and `__libc_start_main`.

Then rebuild the boot image using the workspace's normal image script and run
the same four-vCPU QEMU configuration used for the D36-C1 regression. Capture
serial and debugcon separately. Verify:

```bash
grep -c '\[SYSCALL\] nr=' qemu.log
 grep -E '\[INPUT-BROKER\]|AERA INPUT READY|AERA INPUT EVENT|\[INPUT\].*PASS|\[INPUT-MOUSE\].*PASS|\[IPC\].*PASS|\[COPPERLIST\].*PASS|\[THELEVEL\].*PASS' qemu.log
```

The first command must return zero matches. The second should retain the
existing subsystem acceptance markers. The user-provided 095143 run already
confirms the quiet-syscall behavior and positive broker event markers. Exercise keyboard and mouse input; do
not infer hardware input acceptance merely from controller initialization.

D37-A logging cleanup and D37-B1 broker-to-client IPC have positive user
QEMU results. The 2026-11-27 10:05:43 run showed 32 broker events and 32 client
events. D37-B2 adds two-client fan-out but remains source-only until the clean
Fedora build and QEMU checks below pass.


## D37-B1 IPC delivery checks

After rebuilding and launching QEMU, exercise keyboard and mouse input. Confirm
that the serial log contains both broker and client markers:

```bash
grep -c 'AERA INPUT EVENT' qemu.log
grep -c 'AERA INPUT CLIENT EVENT' qemu.log
grep -E '\[INPUT-IPC\]|\[INPUT-BROKER\]|\[INPUT-CLIENT\]|\[IPC-ENDPOINT\] PASS|\[COPPERLIST\] PASS|\[THELEVEL\] PASS' qemu.log
```

The client marker must be nonzero and follow broker input activity. The
D37-B1 log accepted this single-client path; D37-B2 requires both subscribers
to receive their independent copies. Negative authorization and process-exit
runtime checks remain explicit gates.

The D37-B1 implementation changes the shared IPC ABI layout to 48 bytes and
bumps `ABI_VERSION` to 4. Rebuild all ABI consumers together; do not mix ABI v3
user binaries with this kernel.


## D37-B2 runtime acceptance

After extracting the package, run the normal clean release build and QEMU
script used for the D37-B1 run. Confirm:
- `[IPC]`/D37-B2 fan-out self-test completes without a fatal marker.
- `[INPUT-BROKER] D37-B2 subscriptions active` names two distinct client PIDs.
- Both `AERA INPUT CLIENT EVENT` and `AERA INPUT CLIENT B EVT` appear after
  `AERA INPUT EVENT` broker markers, proving each client independently receives
  the fan-out.
- Existing D36-B hardware input, D37-A quiet syscall, D27, TheLevel and
  CopperList checks still pass.
- No panic, triple fault, invalid lock-rank diagnostic or queue corruption.
- Process-exit tests revoke the exiting client's endpoint and preserve delivery
  to remaining subscribers. The current long-lived boot clients require a
  dedicated exit probe for this final runtime gate.
