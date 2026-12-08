# D35-R5 Fedora 45 acceptance

Run from the extracted AERA project root. Keep the SATA/FAT32 test disk attached
as in the D35-R4 setup.

```bash
cargo test -p aera-qre
cargo check -p aera-qre --no-default-features
bash -n scripts/verify-d35.sh
bash scripts/verify-d35.sh
cargo build --release --target x86_64-unknown-none
bash scripts/mkiso.sh
AERA_QEMU_DISK=aera-data.img ./run-qemu.sh
```

Leave QEMU running until AERA reaches permanent kernel idle. Then run the
runtime verifier against the exact serial log:

```bash
bash scripts/verify-d35.sh logs/qemu-YYYYMMDD-HHMMSS.log
```

Expected standalone QRE suite: **33 passed, 0 failed**.

Expected graphics/resource acceptance:

- Primary GPU resource: 640x400, pitch 2,560, backing 1,024,000 bytes, 250 pages.
- Ring-3 bytecode contract self-test passes before process launch.
- Ring-3 staging-buffer Fill, overlapping Copy and Present complete.
- Malformed and foreign-owner CopperList submissions remain rejected.
- Ring-3 `CreateGpuSurface` creates a process-owned 64x64 surface.
- Ring-3 `PresentSurface` reaches VirtIO-GPU and completes synchronously.
- Ring-3 `DestroyGpuSurface` restores the persistent primary scanout and reclaims
  the process-owned backing.
- Aggregate syscall totals: `(31, 2, 2, 2, 2, 3, 2, 1)`.
- Ring-3 CopperList totals: `sync=1, submit=4, rejected=2`.
- TheLevel process resource count returns to zero and global active resources
  return to the pre-process baseline.

This acceptance does not claim full 640x480 backing, native guest mode setting,
Ring-3 SMP scheduling, or a Ring-3 QRE service. Full 640x480 still requires
300 backing pages and a revised TheLevel/VirtIO attach-backing design.

## Accepted Fedora/QEMU result — 2026-11-27

The subsequent user-provided four-vCPU run `qemu-20261127-031552.log`
confirms the R5 repair. The Ring-3 totals are `syscalls=(31, 2, 2, 2, 2, 3,
2, 1)`, `CopperList sync=1, submit=4, rejected=2`, and TheLevel process-owned
resources return to `process_remaining=0` with `global_active=1` matching the
persistent primary-surface baseline. The managed surface was created,
presented through VirtIO-GPU, and destroyed; the primary scanout was restored.
D34 blocking IPC and D27 multi-AP stress also passed.

The run had no SATA test disk attached, so AHCI/FAT32 was not exercised in this
R5 session. The prior R4 run separately demonstrated AHCI controller/disk
initialization, GPT discovery, FAT32 mount, file reads and directory listing.
The standalone QRE test suite was reported as 33/33 passing separately from the
QEMU kernel run. The active primary display remains 640x400/250 pages; 640x480
backing remains open work.
