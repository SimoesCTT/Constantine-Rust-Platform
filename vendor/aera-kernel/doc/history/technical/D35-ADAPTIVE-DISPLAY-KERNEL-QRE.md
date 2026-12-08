# D35 — Adaptive display, kernel hardening, and QRE validation

## Architectural intent

D35 builds on the D34-R2 source baseline. It deliberately keeps AERA's
TheLevel ownership model, CopperList command sequencing, capability-protected
IPC, BSP-only Ring-3 scheduler boundary, and standalone QRE crate. It does not
introduce a conventional graphics stack or link QRE into Ring 0.

## D35-A — Display presentation

### R1 implemented

- QEMU GTK `zoom-to-fit=on` is enabled by default. It scales the guest output
  to the available host window; optional full-screen is controlled by
  `AERA_QEMU_FULLSCREEN=1`. `AERA_QEMU_ZOOM_TO_FIT=0` disables scaling.
- VirtIO-GPU `GET_DISPLAY_INFO` rejects an enabled scanout with zero dimensions,
  overflowing `x + width` / `y + height`, and a response with no enabled
  scanout.

### R2 implemented

- Centralize GPU surface pitch, byte-length, page-rounding and attach-request
  bounds in `checked_gpu_surface_layout`, before allocating or pinning any
  TheLevel pages.
- The original D35 baseline was 320x240/75 pages; D35-R4 validates the
  640x400/250-page primary surface and the exact 254-page single-DMA-page
  request ceiling, rejection at 255 pages, the existing TheLevel byte ceiling,
  zero dimensions and arithmetic-overflow inputs.
- `create_surface` now checks the allocator's returned page count against the
  prevalidated layout before issuing any GPU command. The current transport
  still supports at most 254 backing pages per resource attach request; this
  is a deliberate safe bound, not a claim of arbitrary-size surfaces.

### Still required for native adaptive guest modes

- Negotiate and query EDID only when the VirtIO-GPU device advertises the
  corresponding feature; validate EDID checksum and detailed timing data.
- Determine safe render dimensions from the advertised display mode and AERA's
  actual backing/request limits. D35-R4 raises the primary test surface to 640x400 (250 pages);
  the current one-page attach-backing request and 1 MiB TheLevel resource cap
  are not sufficient for every 640x480/large mode.
- Design bounded multi-page attach-backing command submission before raising
  the surface limit. Do not split a command across descriptors unless the
  queue/request ownership contract explicitly supports it.
- Implement transactional live replacement: unbind old scanout, create and
  attach the new resource, bind/present it, then detach/unref and release old
  backing only after confirmed completion. On uncertain completion, quarantine
  the backing rather than free memory still visible to DMA.
- Preserve the Limine framebuffer as a fallback and verify TheLevel/CopperList
  resource ownership after every resize.

## D35-B — IPC reliability

R1 adds an allocation-free self-test for the existing endpoint waiter list:
FIFO order, duplicate idempotence, full-capacity rejection, middle removal,
slot reuse, complete drain, and endpoint clear. D34's actual Ring-3 park/wakeup
path remains the runtime acceptance gate.

Further D35 coverage should exercise multiple live blocked receivers, repeated
senders, close/exit while waiting, timeout/arrival ordering if a timeout ABI is
added, and exactly-once wake/consume behavior. Do not claim AP/SMP Ring-3 IPC
until process scheduling and endpoint synchronization are designed together.

## D35-C — Syscall and process boundary

R1 factors checked user byte-range arithmetic into one helper shared by
readable and writable range validation. Its targeted test covers null, upper
user limit, integer overflow, page crossing, and zero-length compatibility.
The page-table walk still independently checks every page and writable
permissions for copy-out.

Remaining hardening includes real mapped/unmapped cross-page copy-in/out tests,
read-only and supervisor-only rejection, stack-guard faults, process exit with
active IPC/graphics resources, and stale capability/handle rejection after
cleanup. These require real temporary address spaces and lifecycle tests, not
just arithmetic tests.

## D35-D — QRE validation

R1 adds three deterministic tests: ten-qubit/4,096-shot histogram conservation,
known computational-basis Pauli-Z signs including the identity mask, and
zero-norm shot rejection without PRNG advancement. Expected unit-test count is
21. QRE remains `no_std`, allocation-free, capped at ten qubits and 4,096 shots,
and excluded from the kernel dependency graph.

## D35-E — Acceptance

Run on the Fedora 45 development host:

```bash
cargo test -p aera-qre
cargo check -p aera-qre --no-default-features
bash scripts/verify-d35.sh
cargo build --release --target x86_64-unknown-none
bash scripts/mkiso.sh
./run-qemu.sh
# In a second terminal, using the timestamp printed by run-qemu.sh:
bash scripts/verify-d35.sh logs/qemu-YYYYMMDD-HHMMSS.log
```

The QEMU log must retain the full D27/D31/D34 regressions, the D35 user-range
marker, valid scanout discovery, and completed CopperList presentation.
Visual confirmation must separately establish that the GTK window scales the
output as expected. QRE host tests are independent; a QEMU kernel boot does not
execute the QRE crate.

## Future terminal and user-space requirement

AERA needs a usable terminal, but it should be a Ring-3 application backed by
services rather than a kernel-resident shell. The existing static ELF loader,
fixed process table, and syscall ABI are only a foundation. Before a useful
terminal, AERA needs VFS-backed executable loading and process creation,
file-descriptor/standard-I/O semantics, keyboard input and event delivery,
capability-protected service IPC, and a text display path through AERA's own
resource/command interfaces. The serial console remains the early boot and
emergency diagnostic channel. This is planned after D35; no terminal or general
userspace environment is claimed by D35-R1.


## D35-R3 — IPC waiter teardown and general Pauli observables

R3 adds a synthetic multi-waiter endpoint lifecycle regression: one waiter is
removed on process-exit cleanup, close queues wakeups for the remaining
waiters, the pending queue drains, and all delegated handles are revoked.
This does not alter the current BSP-only Ring-3 scheduler boundary.

QRE adds allocation-free tensor-product Pauli expectation values using two
bitmasks. A bit in both masks denotes Y (`Y = iXZ`). The new tests validate
single-qubit X/Y eigenstates, Bell-state XX/YY/ZZ correlations, invalid masks
and zero-norm rejection. QRE remains separate from Ring 0.


## D35-R4 resolution update

The primary resource is now 640x400 (32 bpp, 2,560-byte pitch, 1,024,000
bytes, 250 pages). This is a substantial increase over 320x240 and fits both
TheLevel's 256-page allocation cap and VirtIO's current one-page attach
request. The discovered scanout can remain 640x480; the active resource does
not yet cover the final 80 rows. A future multi-page DMA request implementation
and larger TheLevel resource budget are required before advertising full
640x480 backing.

See `D35-R4-CHANGE-RECORD.md`, `D35-R4-ACCEPTANCE.md`, and
`doc/D35-R4-QRE-AS-AERA-COMPUTE-SERVICE.md`.
