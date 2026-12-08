# T11-A — Live AHCI and FAT32 QEMU storage gate

## Purpose

The first D26 acceptance run (19:16:34) used q35 without a separate SATA disk,
so it did not exercise the live AHCI/FAT32 path. T11-A added an optional q35
SATA disk attachment. Its first live attempt (19:29:08) initialized AHCI and
found the GPT EFI partition, but FAT32 mount failed. R2 corrects and validates
the test-disk geometry without changing the existing AHCI/GPT/FAT32 drivers.

**Status: RUNTIME VERIFIED — 2026-11-26.** The historical R1 128 MiB fixture
failure remains documented below. The corrected R2 512 MiB fixture passed the
user's Fedora 45/QEMU run `logs/qemu-20261126-204111.log`: AHCI initialization,
real GPT EFI partition discovery, FAT32 mount with 130,299 clusters, both test
file reads and long-filename directory enumeration all passed. The full D27
acceptance verifier, which invokes this storage gate, returned PASS.

## Create the disk

From the project root:

```bash
bash scripts/mkdisk-data.sh
```

The script creates `aera-data.img` (512 MiB by default), writes a GPT with an
EFI System Partition, and formats the partition as FAT32 with 8 sectors per
cluster (4 KiB clusters). The 512 MiB minimum gives the existing AERA FAT32
reader more than 65,525 data clusters, its explicit FAT32 classification
threshold. After formatting, the script reads the BPB and refuses to proceed
unless bytes/sector, sectors/cluster, FAT geometry and the computed cluster
count meet the kernel's mount requirements. It then creates exactly these
test files:

- `/AERA.TXT` — `AERA FAT32 READ TEST OK\n` (24 bytes)
- `/Aera Long Filename Read Test.txt` — `AERA LONG FILENAME TEST OK\n` (27 bytes)

The script refuses to overwrite an existing image. To choose another image:

```bash
AERA_QEMU_DISK=my-test-disk.img bash scripts/mkdisk-data.sh
```

It requires `parted`, `dosfstools` (`mkfs.fat`), `util-linux` loop support,
mount tools, and sudo authorization for loop-device setup and mounting.

## Build and boot

```bash
./scripts/mkiso.sh
./run-qemu.sh
```

`run-qemu.sh` attaches `aera-data.img` as a SATA disk on q35's `ide.0` AHCI
port when the file exists. Set `AERA_QEMU_DISK=/path/to/image.img` to use a
different image. Set `AERA_QEMU_DISK=` to disable the optional data disk.

The kernel should then report native AHCI initialization, the real GPT EFI
partition, FAT32 mount, exact short-name and long-name file contents, and root
directory enumeration. Existing D24-D26 regression tests must still complete.

## Acceptance

When AERA reaches permanent kernel idle, leave QEMU running. From a second
terminal, run the verifier against the timestamped log pair (the launcher writes
both files while QEMU remains open):

```bash
bash scripts/verify-t11-storage.sh \
  logs/qemu-YYYYMMDD-HHMMSS.log \
  logs/debugcon-YYYYMMDD-HHMMSS.log
```

The verifier first runs the complete D26/D25 regression verifier. It then
requires all of:

1. `[AHCI] PASS: Native SATA disk initialized.`
2. Real GPT EFI partition discovery.
3. FAT32 mount.
4. Exact 24-byte `/AERA.TXT` read.
5. Exact 27-byte long-filename read.
6. Directory enumeration returning the complete long filename.

Any AHCI, GPT or FAT32 failure marker rejects acceptance. The verifier also
parses the mounted-volume marker and independently requires `clusters > 65525`.
A synthetic verifier fixture is useful only for testing the verifier logic; it
is not hardware or runtime evidence and must never be described as a T11-A
pass.

## R1 failure analysis and R2 correction

The user's 2026-11-26 19:29:08 run reported AHCI disk initialization and GPT
EFI partition discovery as PASS, followed by `[FAT32] FAIL: Could not mount the
GPT partition.` D25 R3 and D26 R1 have byte-identical `ahci.rs`, `gpt.rs`,
`fat32.rs`, and `vfs.rs`; the D25 runtime baseline had no SATA disk attached,
so it did not establish a live FAT32 pass. The R1 builder's 128 MiB default used formatter-selected cluster geometry
without checking the kernel's `cluster_count > 65,525` guard. That guard is a
plausible cause, but R1 did not log the concrete `FsError` and its disk image
was not retained, so the exact cause remains unproven. R2 uses 512 MiB and
explicit 4 KiB clusters, validates the BPB before creating the test files, and
reports the concrete `FsError` if the kernel mount still fails. The R1 log is retained in `logs/baseline-d26-runtime-qemu-20261126-192908.log` and is
classified as a fixture failure, not a D26 scheduler failure.

## Boundaries

T11-A proves a single QEMU AHCI disk and read-only FAT32 file access through
the existing `BlockDevice` and `FileSystem` paths. It does not yet provide a
persistent mounted VFS service, write support, file-handle syscalls, process
working directories, executable loading from disk, or a shell. Those require
subsequent T13 user-space/VFS work.


## Accepted R2 runtime evidence — 2026-11-26 20:41:11

The accepted QEMU run used four vCPUs and attached `aera-data.img` as a SATA
disk through q35 AHCI. It reported:

- `[AHCI] PASS: Native SATA disk initialized.`
- `[GPT] PASS: Real disk EFI partition LBA 2048..1046527 (1044480 sectors).`
- `[FAT32] PASS: Mounted volume; root cluster=2, clusters=130299, sectors=1044477.`
- `[FAT32] PASS: Read AERA.TXT; 24 bytes verified.`
- `[FAT32] PASS: Long filename read; 27 bytes verified.`
- `[FAT32] PASS: Directory listing returned the full long filename.`

The exact storage gate and the enclosing D27 verifier both returned PASS against
`logs/qemu-20261126-204111.log` and
`logs/debugcon-20261126-204111.log`. QEMU remained at permanent kernel idle;
shutting it down is not part of the acceptance procedure.
