# D35-R2 Fedora 45 acceptance

Run from the extracted `AERA-D35-R2` project root:

```bash
cargo test -p aera-qre
cargo check -p aera-qre --no-default-features
bash scripts/verify-d35.sh
cargo build --release --target x86_64-unknown-none
bash scripts/mkiso.sh
./run-qemu.sh
```

When QEMU reaches permanent kernel idle, use the timestamp printed by
`run-qemu.sh` in a second terminal:

```bash
bash scripts/verify-d35.sh logs/qemu-YYYYMMDD-HHMMSS.log
```

Expected QRE test count is 26. The source verifier must report the D35 surface
layout, IPC waiter, user-range and QRE contracts passing. The boot log must
retain the existing D27/D31/D34 regression markers and include:

```text
[GPU-RESOURCES] PASS: Surface pitch, byte length, page rounding and 254-page DMA request boundary verified.
```

The new GPU layout check is a pre-allocation safety boundary. It does not
implement native guest mode switching, EDID-selected modes, or 640x480 / larger
surface backing. The current one-page VirtIO attach-backing request is limited
to 254 page entries. Do not infer display resizing from GTK zoom-to-fit.

QRE remains a separate host-side crate: a successful kernel boot does not run
its tests. Keep the Cargo test and no-default-features check as independent
acceptance gates.
