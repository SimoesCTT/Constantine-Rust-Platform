# D35-R5 change record

**Base source:** D35-R4, SHA-256 `388173e32ec4e7679c279f6a941a5169a6ff17c1fa408d7dcfa901bedb45c12e`.

## Root cause traced

The R4 Ring-3 graphics bytecode retained 320x240 staging geometry (307,200
bytes, 1,280-byte pitch) after the primary VirtIO-GPU resource moved to 640x400
(1,024,000 bytes, 2,560-byte pitch). The backend correctly rejected the stale
Present dimensions. The user test branched to its failure exit, skipping the
remaining Copy/Present/release operations. This explains the observed aggregate
shortfall; process-exit cleanup still returned process-owned resources to the
baseline.

## Changes

- Update the embedded Ring-3 program's allocation, Fill, Present geometry and
  overlapping Copy length for 640x400.
- Add a kernel-side bytecode contract self-test before process launch and a
  standalone Python verifier for the exact embedded byte sequence and branch
  targets.
- Exercise the public Ring-3 managed-surface ABI: `CreateGpuSurface(64,64)`,
  CopperList `PresentSurface`, and `DestroyGpuSurface`.
- On destruction of a user-owned surface that occupies scanout zero, restore
  the persistent kernel-owned primary surface before detaching, unpinning and
  freeing the user backing.
- Extend the kernel dynamic-surface regression to destroy a still-presented
  process surface directly and assert that the primary resource owns scanout
  zero afterwards.
- Add specific backend/surface diagnostics and update the aggregate acceptance
  expectations to 31 syscalls and four successful CopperList submissions.
- Update README, D35 change record, technical explanation, and Fedora
  acceptance instructions.

## Verification status

The original R4 archive SHA-256 and ZIP integrity were verified before edits.
The new bytecode was assembled with GNU `as` and inspected with `objdump`.
`python3 scripts/verify-d35-ring3-bytecode.py`, `bash -n scripts/verify-d35.sh`,
and `bash scripts/verify-d35.sh` pass in the authoring environment. No `cargo`
or `rustc` executable is available here; no Rust compilation, QRE test run,
ISO build, or QEMU runtime acceptance is claimed. Run `D35-R5-ACCEPTANCE.md`
on Fedora 45.

## Explicit remaining limit

The primary resource remains 640x400 (250 pages). Full 640x480 backing requires
300 pages and a revised TheLevel/VirtIO attach-backing design. No arbitrary
native guest mode setting is claimed.

## Subsequent Fedora acceptance addendum

The user's 2026-11-27 03:15:52 UTC four-vCPU QEMU run confirms the R5 expected
syscall aggregate `(31, 2, 2, 2, 2, 3, 2, 1)`, CopperList aggregate
`sync=1, submit=4, rejected=2`, TheLevel process cleanup baseline, and managed
surface create/PresentSurface/destroy path. D34 blocking IPC and D27 multi-AP
stress passed. The 33 standalone QRE tests passed separately. This R5 run did
not attach a SATA test disk; R4's separate run remains the evidence for AHCI,
GPT and FAT32 acceptance. Full 640x480 backing is still not implemented.
