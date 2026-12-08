# D36-B — PS/2 mouse input path

## Scope
- Preserve the proven D36-A keyboard IRQ1/Set-1 path and correct Caps Lock/Shift semantics.
- Increase keyboard debugcon capture limit to 512 IRQ entries.
- Add a pure-Rust PS/2 auxiliary-device driver with bounded three-byte packet decoding and SPSC event queue.
- Retain MADT IRQ12 source overrides, route IRQ12 to IDT vector 0x2c, and acknowledge through the existing LAPIC EOI path.
- Keep PS/2 mouse hardware optional so boot continues without an auxiliary device.

## Decoder semantics
- Require bit 3 in the first packet byte; discard incomplete packets.
- Decode signed X/Y deltas and invert PS/2 Y to screen-oriented positive-up movement.
- Publish three button bits.
- Reject overflow packets rather than publishing saturated, misleading deltas.
- Count queue drops; never overwrite unread events.

## Verification boundary
The source package includes deterministic mouse decoder tests and source-level checks. No Rust compiler/Cargo toolchain is available in the authoring container, so no Cargo build, ISO build or QEMU run is claimed. Fedora runtime validation is required for IRQ12 delivery and real device packet flow.

## D36-B-R1 — IRQ12 observability follow-up (2026-11-27)
- Added a capped 512-entry IRQ12 debugcon trace, parallel to the proven IRQ1 trace.
- Trace tokens distinguish actual vector delivery (`|IRQ12|`), empty/spurious entries, auxiliary bytes (`|MB:xx|`), non-auxiliary bytes, and complete decoded packets (`|MP:dx,dy,buttons,Q/D|`). Movement is emitted as signed 16-bit two's-complement hex so the full PS/2 delta range is preserved.
- Added monotonic byte/auxiliary/non-auxiliary/queued-event counters to the mouse diagnostics snapshot.
- Added `scripts/verify-d36-mouse-trace.py` to separate IRQ delivery, byte arrival and complete packet acceptance.
- This is observability and source-level progress only. No Rust compiler/Cargo toolchain is installed in the authoring container; Fedora build and QEMU runtime acceptance remain outstanding.
