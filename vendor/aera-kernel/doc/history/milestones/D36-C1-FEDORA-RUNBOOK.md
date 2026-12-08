# D36-C1 Fedora 45 build and runtime runbook

From the extracted project root:

```bash
python3 scripts/verify-d36c1-input-broker.py
bash scripts/verify-d36b.sh
./scripts/mkiso.sh
./run-qemu.sh
```

Keep the QEMU serial and debugcon logs together. Once the guest reaches the
input-ready marker, send keyboard keys and move/click the PS/2 mouse in the
QEMU window. Expected broker markers are `AERA INPUT READY` at startup and
`AERA INPUT EVENT` after either source produces an event. Preserve the existing
D35-R5/D27/IPC/graphics/CPU regression output in the same run.

The broker intentionally remains alive and polls with a one-tick sleep, so
QEMU may remain at the kernel's running/idle state rather than exiting. That
is expected for this input-service bring-up. Record the serial/debugcon pair
and run the negative capability/buffer tests before marking D36-C1 runtime
accepted.

This package has not been built or run under QEMU in the authoring environment;
these commands are the required Fedora acceptance steps, not claimed results.
