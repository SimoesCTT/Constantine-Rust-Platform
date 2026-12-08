# D36-A-R2 change record — native PS/2 keyboard hardware path

**Base:** D36-A-R1 (Caps Lock self-test correction).

## Implemented

- Extended MADT parsing to retain the ISA IRQ1 Interrupt Source Override GSI and electrical flags, with ISA defaults when no override exists.
- Added a validated IOAPIC ISA-source routing helper with masked programming, destination selection, readback validation and unmasking only after the route is valid.
- Added IDT vector `0x21` and a dedicated IRQ1 assembly entry/dispatch path.
- Added bounded Rust 8042 controller polling, stale-byte draining, configuration-byte setup, Set-1 translation, keyboard F5/F4 ACK protocol, and optional-controller failure handling.
- Added an IRQ1 top half that reads the controller data port, decodes keyboard bytes and publishes events to the existing fixed SPSC queue, then acknowledges through the LAPIC path.
- Added monotonic IRQ1/data/scan-code/decoded/queued/drop diagnostics and a capped first-128-IRQ ASCII debugcon trace; trace packets identify raw bytes, make/break state, ASCII translation and queue acceptance/drop. The IRQ path does not format or use the serial logger.
- Added `scripts/verify-d36-keyboard-trace.py` and extended the D36 verifier to accept the independent debugcon log and require actual make/break delivery plus queue publication.
- Updated the source verifier, README, design notes and Fedora acceptance instructions.

## Scope boundaries

This is a PS/2 keyboard driver path with bounded hardware-event diagnostics, not yet a complete input subsystem. PS/2 mouse IRQ12/packet decoding, USB HID/xHCI, capability-mediated Ring-3 input delivery and the Ring-3 terminal remain follow-on milestones. The input queue is still BSP IRQ1 SPSC. The PS/2 controller is optional and its absence must not prevent AERA boot.

## Verification boundary

The authoring environment has no Rust toolchain. Source checks, shell syntax, archive integrity and SHA-256 can be run here; Cargo tests, target build, ISO build and QEMU keyboard-event acceptance must be run on Fedora 45. The user's first R2 QEMU run observed `[PS2-KBD] PASS` after the 8042 setup and MADT IRQ1 route installation. That log did not include keypress trace packets, so end-to-end key delivery remains pending. The diagnostic follow-up in this source revision is intended to close that evidence gap. No Rust compile or QEMU result is claimed by this package revision.


## R2b follow-up — IRQ enable ordering

The 2026-11-27 04:13:07 QEMU debugcon trace contained exactly one `|IRQ1||EMPTY|` packet and no scan-code bytes. Source inspection identified an avoidable race in initialization: the IOAPIC route and 8042 IRQ1 enable were activated before sending keyboard `0xF4` (enable scanning), while `keyboard_command()` synchronously polled and consumed the command ACK. The ACK could therefore assert/latch IRQ1 while the polling path consumed its byte, leaving a later interrupt with an empty output buffer.

R2b now sends `0xF4` and consumes its `0xFA` ACK while IRQ1 remains disabled, then installs/unmasks the IOAPIC route and enables the controller's keyboard IRQ as the final step. This is a source-level race correction inferred from the observed trace; it is not yet runtime-confirmed. The next paired QEMU run must show actual `SC` and queued `EV` make/break records after keys are pressed in the focused guest window.
