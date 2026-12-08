# D35-R1 change record

## Scope

D35-R1 is the first implementation slice of adaptive display presentation,
IPC/syscall hardening, and QRE validation. It preserves AERA's Rust-native
TheLevel/CopperList design and keeps QRE outside Ring 0.

## Changes

- `run-qemu.sh`: GTK `zoom-to-fit=on` by default, optional `AERA_QEMU_FULLSCREEN=1`,
  and `AERA_QEMU_ZOOM_TO_FIT=0` opt-out. No guest resolution change is implied.
- `kernel/src/virtio_gpu.rs`: reject empty scanout sets and invalid/overflowing
  enabled scanout geometry from `GET_DISPLAY_INFO`.
- `kernel/src/ipc.rs`: add an allocation-free waiter FIFO/capacity/recovery test
  to the existing endpoint self-test.
- `kernel/src/syscall.rs`: centralize checked user byte-range to page-range
  conversion for read and write pointer validation; add arithmetic boundary
  self-test.
- `kernel/src/usermode.rs`: run the pointer-range self-test before Ring-3 tests.
- `quantum/src/lib.rs`: add three deterministic tests for maximum qubit/shot
  histogram conservation, known-state Pauli-Z values, and zero-norm rejection
  without PRNG advancement. Expected QRE test count: 21.
- `scripts/verify-d35.sh`: static D35 source-contract verifier plus D34 regression
  source-contract verification.
- `AERA-README.md`: record implementation boundaries and future terminal/userland
  sequence.

## Acceptance boundary

No Rust compilation, QRE Cargo test, ISO build, QEMU execution, or visual display
check is claimed from the authoring environment. The GTK option is a host-side
scaling feature; native guest resolution selection, EDID handling, multi-page
VirtIO attach-backing requests, and safe live mode replacement remain open.


# D35-R2 change record

## Scope

D35-R2 advances the display-resource safety boundary and standalone QRE
validation. It does not claim native guest mode switching, EDID mode selection,
or surfaces larger than the current TheLevel/one-page attach-request limits.

## Changes

- `kernel/src/virtio_gpu.rs`: add `checked_gpu_surface_layout` to validate
  dimensions, pitch, byte length, rounded page count, TheLevel cap and complete
  VirtIO attach-backing request size before allocation/pinning. `create_surface`
  compares the actual pinned page count with the validated count before issuing
  `RESOURCE_CREATE_2D`.
- `kernel/src/virtio_gpu.rs`: add a boot-path self-test for the 320x240 baseline,
  exact 254-page request boundary, 255-page rejection, backing cap, zero sizes
  and overflow inputs.
- `quantum/src/lib.rs`: add five deterministic tests for finite unitary matrices,
  complex-state norm preservation, two-boundary scale invariance, maximum
  ten-qubit/4,096-shot histogram conservation, and invalid-shot rejection
  without PRNG advancement. Expected QRE unit-test count: 26.
- `scripts/verify-d35.sh`: require the new display-layout contracts and all
  eight accumulated D35 QRE tests; require 26 QRE tests.
- `doc/D35-ADAPTIVE-DISPLAY-KERNEL-QRE.md` and `AERA-README.md`: record the
  implemented boundary and explicitly preserve remaining native-mode work.

## Acceptance boundary

The D35 source verifier passes in the authoring environment. Rust/Cargo are not
installed there, so no Cargo test, no-std check, release build, ISO build or QEMU
run is claimed for R2. Fedora acceptance remains required. QRE stays `no_std`,
allocation-free, bounded to ten qubits and 4,096 shots, and outside Ring 0.


# D35-R5 change record

## Root cause traced

The R4 Ring-3 test bytecode retained 320x240 staging geometry (307,200 bytes,
1,280-byte pitch) after the primary VirtIO-GPU resource had moved to 640x400
(1,024,000 bytes, 2,560-byte pitch). The backend correctly rejected the stale
Present dimensions. The user test branched to its failure exit, skipping the
remaining Copy/Present/release syscalls. This explains the observed aggregate
shortfall; the R4 resource counts showed process resources returned to baseline
through process-exit cleanup.

## Changes

- `kernel/src/usermode.rs`: update Ring-3 machine-code allocation, Fill, Present
  geometry and overlapping Copy length for 640x400; add a source-level bytecode
  contract self-test that runs before process launch.
- `kernel/src/usermode.rs`: extend the same Ring-3 test to create a 64x64
  process-owned GPU surface, submit `PresentSurface`, and destroy it through
  the public syscall ABI.
- `kernel/src/virtio_gpu.rs`: when a user-owned surface being destroyed occupies
  scanout zero, restore the persistent kernel-owned primary surface before
  detaching/unpinning/freeing the user backing.
- `kernel/src/syscall.rs`: report specific backend and managed-surface failures;
  emit explicit success diagnostics for Ring-3 create, PresentSurface and destroy.
- `kernel/src/process.rs`: update aggregate expectations to 31 syscalls and four
  successful CopperList submissions, retaining two intentional rejections.
- `scripts/verify-d35.sh`, `AERA-README.md`, and this record: add source/runtime
  acceptance checks and document the root cause and remaining 640x480 limit.

## Verification boundary

The uploaded R4 ZIP integrity and original SHA-256 were verified before editing.
This authoring environment has no `cargo` or `rustc`; therefore no Rust compile,
QRE test, ISO build or QEMU runtime pass is claimed for R5. GNU assembler and
objdump were used to assemble and disassemble the new relocation-free Ring-3
managed-surface routine; its control-flow targets and syscall arguments were
inspected. The source verifier, shell syntax, archive integrity and checksums
are run separately before delivery. Fedora 45 acceptance is required.
