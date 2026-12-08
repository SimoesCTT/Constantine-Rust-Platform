# D35-R4 Fedora 45 acceptance

From the extracted project root, first ensure the real AHCI/FAT32 test disk exists. The QEMU launcher defaults to `aera-data.img`; if your disk has another name, set `AERA_QEMU_DISK` to that exact path when launching QEMU. The disk builder refuses to overwrite an existing image.

```bash
if [[ ! -f aera-data.img ]]; then bash scripts/mkdisk-data.sh; fi
cargo test -p aera-qre
cargo check -p aera-qre --no-default-features
bash scripts/verify-d35.sh
cargo build --release --target x86_64-unknown-none
bash scripts/mkiso.sh
AERA_QEMU_DISK=aera-data.img ./run-qemu.sh
```

Leave QEMU running until AERA reaches permanent kernel idle. In another
terminal, pass the exact timestamped serial log path:

```bash
bash scripts/verify-d35.sh logs/qemu-YYYYMMDD-HHMMSS.log
```

Expected QRE result: **33 passed, 0 failed**. Expected source-verifier result:
D35 and nested D34/D33/D32 source checks pass. The D32 runtime verifier must
accept the expanded D30 `[IPC-ENDPOINT] PASS:` marker while still requiring
FIFO and process-exit evidence.

Display expectations:

- VirtIO scanout discovery may report 640x480 (device mode).
- AERA's primary GPU resource should report 640x400, 32 bpp, 2,560-byte
  pitch, 1,024,000-byte backing, and 250 TheLevel pages.
- CopperList presentation should complete against that 640x400 resource.
- QEMU zoom-to-fit changes the host window presentation only; it does not
  change guest scanout or resource dimensions.

Do not claim native guest display mode switching, 640x480 resource backing,
Ring-3 QRE service integration, or a general SMP Ring-3 scheduler from this
acceptance run. The current Ring-3 process scheduler remains BSP-only.
