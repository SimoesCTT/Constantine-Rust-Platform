# D36-A change record — bounded input event core

**Base:** D35-R5 source snapshot.

## Changes

- Added `kernel/src/keyboard.rs`, a pure-Rust PS/2 Set-1 decoder with make and
  break events, E0 key identity, modifiers, Caps Lock, and bounded ASCII map.
- Added a 64-event fixed-capacity SPSC queue with acquire/release ordering,
  drop-newest overflow semantics, overflow accounting and wrap-safe counters.
- Added deterministic boot self-tests for decoder semantics, typematic Caps
  Lock, navigation keys, FIFO, capacity, overflow, recovery and counter wrap.
- Wired the module and self-test into the existing kernel startup regression
  path. No syscall numbers, ABI structures, process scheduler policy, GPU
  resource limits or QRE interfaces changed.
- Updated the README and added the D36-A design/acceptance document.

## Verification boundary

The authoring container has no `cargo`, `rustc` or `rustfmt`. No Rust compile,
workspace test, release ISO build or QEMU run is claimed for D36-A. The source
verifier and shell syntax checks are the only local acceptance gates. The user
must run the Fedora 45 commands in `D36-A-ACCEPTANCE.md`.

## Not implemented in D36-A

No 8042 hardware initialization, MADT IRQ1 override parsing, IDT/IOAPIC IRQ1
routing, keyboard IRQ handler, input broker, Ring-3 terminal, shell, or desktop
is claimed. These remain explicit kernel work, not silently treated as done.
