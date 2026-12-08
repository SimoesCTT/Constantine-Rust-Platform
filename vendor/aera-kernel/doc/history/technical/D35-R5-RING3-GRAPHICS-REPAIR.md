# D35-R5 — Ring-3 graphics regression repair

## R4 failure mechanism

The primary VirtIO-GPU resource in R4 is 640x400, with a 2,560-byte pitch
and a 1,024,000-byte backing. The Ring-3 graphics program is a relocation-free
x86-64 byte array embedded in `kernel/src/usermode.rs`. R4 changed the kernel
resource geometry but left that byte array at 320x240:

- allocation and Fill length: 307,200 bytes (`0x4b000`)
- Present dimensions: 320x240
- Present pitch: 1,280 bytes

The backend's `VirtioGpuCopperBackend` validates the complete Present command
against `GPU_RESOURCE_WIDTH`, `GPU_RESOURCE_HEIGHT`, and
`GPU_RESOURCE_PITCH`. It correctly rejects the stale geometry. The Ring-3
program treats that rejection as fatal and exits before its later Copy, Present,
and explicit release operations. The observed TheLevel, syscall and CopperList
aggregate mismatches therefore share this early-exit cause; process-exit cleanup
still returned the process-owned resource count to its baseline.

## R5 staging-buffer correction

The embedded program now:

- allocates 1,024,000 bytes;
- fills the complete 640x400 backing;
- presents with 640x400 dimensions and a 2,560-byte pitch;
- performs its overlapping Copy over 1,023,996 bytes;
- retains the malformed-opcode and foreign-owner rejection probes;
- retains synchronous submission and explicit release.

A source-level bytecode contract test runs before the Ring-3 processes are
created. `scripts/verify-d35-ring3-bytecode.py` independently parses the exact
Rust byte array and checks the immediate values, bytecode length, branch targets,
and the managed-surface syscall sequence. This catches future drift between
the active display geometry and the embedded test program.

## Ring-3 managed GPU surface lifecycle

The same Ring-3 process now tests the existing public ABI rather than relying
only on kernel-side surface tests:

1. `CreateGpuSurface(64, 64)` creates a process-owned surface and returns its
   opaque TheLevel backing handle.
2. A `CopperCommand` with `COPPER_OP_PRESENT_SURFACE` is submitted through
   `SubmitCopperChain`.
3. The backend resolves the backing handle against the current process owner,
   validates the managed GPU resource and synchronously presents it.
4. `DestroyGpuSurface(backing)` tears down the user-owned resource.

The GPU has one active scanout. A user surface temporarily replaces the
persistent primary surface when presented. R5 therefore changes surface
destruction so that, after a successful unbind of a user-owned scanout surface,
the kernel rebinds and refreshes its persistent primary resource before
detaching, unpinning and freeing the user backing. This avoids leaving scanout
zero unbound after an application destroys its temporary surface. If primary
restoration fails, teardown returns an error and retains the backing rather
than freeing memory while device ownership is uncertain.

## Expected counters

After both Ring-3 processes complete, the expected aggregate counters are:

- syscall summary: `(31, 2, 2, 2, 2, 3, 2, 1)`;
- graphics summary: `sync=1, submit=4, rejected=2`;
- TheLevel process resources remaining: `0`;
- global active resources: equal to the pre-process baseline.

The two rejected CopperList submissions remain intentional: malformed opcode
and foreign-owner buffer access. The four successful submissions are the
staging Fill, overlapping Copy, staging Present and managed PresentSurface.

## Remaining display limit

R5 does not change the 640x400 primary resource. The discovered scanout may be
640x480, but a 640x480x4 backing requires 1,228,800 bytes (300 pages), beyond
the current TheLevel cap and single attach-backing request limit. A scatter /
multiple-entry attach-backing design and corresponding ownership/limit review
remain future work.

## Verification boundary

The Python bytecode verifier and `scripts/verify-d35.sh` source-contract suite
pass in the authoring environment. The new routine was assembled with GNU
`as` and disassembled with `objdump` to inspect the instruction sequence and
branch destinations. This environment has no `cargo` or `rustc`; no Rust build,
QRE test run, ISO build, or QEMU runtime acceptance is claimed. Run
`D35-R5-ACCEPTANCE.md` on Fedora 45 before treating the runtime counters and
managed-surface lifecycle as accepted.
