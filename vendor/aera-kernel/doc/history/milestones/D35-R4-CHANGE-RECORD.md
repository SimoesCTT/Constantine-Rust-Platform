# D35-R4 change record

## Scope

D35-R4 extends QRE's mathematical analysis APIs, raises the primary VirtIO-GPU
surface from 320x240 to 640x400 within current memory/descriptor limits, and
repairs a stale nested D32 verifier assertion that rejected the expanded D30
IPC PASS marker despite the runtime log containing the required evidence.

## QRE changes

- Added normalized pure-state fidelity (`|<a|b>|^2`).
- Added fixed-capacity five-qubit density matrices (1,024 complex values /
  16 KiB), construction from a pure state, partial trace, purity, linear entropy, and
  fidelity against a pure state.
- Added four deterministic tests. Expected QRE suite: 33 tests.
- QRE remains `no_std`, allocation-free, deterministic, and outside Ring 0.

## Display changes

- Primary GPU surface is now 640x400 at 32 bits per pixel, pitch 2,560 bytes,
  1,024,000 bytes total, 250 backing pages.
- This fits TheLevel's 256-page buffer ceiling and the current single-page
  VirtIO attach-backing request ceiling of 254 page entries.
- The device's discovered scanout remains 640x480 in the supplied baseline;
  this milestone presents a 640x400 resource in that scanout. It does not
  claim native mode switching or a full 640x480 backing. A 640x480 resource
  requires 300 pages and exceeds current limits.
- QEMU host-side zoom-to-fit/fullscreen remains separate from guest resource
  dimensions.

## Verifier correction

The D24-B through D25 and D29/D30/D31 runtime verifier display assertions
were updated to the current 640x400 diagnostic marker. This prevents stale
320x240 checks from rejecting the new display path. D32 now checks the stable `[IPC-ENDPOINT] PASS:` prefix and core FIFO/process-exit
properties instead of a stale exact sentence. This accepts both the original
D30 marker and the expanded D35-R3 waiter-lifecycle marker without weakening
the required runtime evidence.

## Validation status

The source archive was inspected and edited in an environment without `cargo`
or `rustc`. No Rust compilation, QRE tests, ISO build, or QEMU run is claimed
for this package. The supplied R3 QEMU log did not attach `aera-data.img`, so
its T11 AHCI/FAT32 gate is correctly still unaccepted; R4 acceptance requires
the test disk to be attached. Run the acceptance commands in `D35-R4-ACCEPTANCE.md` on
Fedora 45.
