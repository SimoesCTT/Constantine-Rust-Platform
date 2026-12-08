# D36-A — Bounded keyboard input event core

**Status:** decoder/queue accepted by the R1 QEMU run; R2 adds source-level 8042/IRQ1 integration, with Rust build and hardware QEMU acceptance pending.

## Purpose

D36-A establishes the allocation-free input event core and native PS/2
keyboard IRQ1 path needed by AERA's future Ring-3 input broker and terminal.
It does not put a terminal in Ring 0. R2 initialization and route setup have
been observed in the user's QEMU run; end-to-end key delivery still requires
the separate bounded debugcon event-trace gate described below.

## Implemented

- `kernel/src/keyboard.rs` decodes the common PS/2 Set-1 make/break stream.
- Left/right Shift, Control, Alt and Caps Lock state are tracked. Caps Lock
  toggles on a fresh make transition, ignores typematic make repeats while the
  key remains down, and remains latched across the break/release event. A
  subsequent fresh make toggles it again.
- E0-prefixed navigation keys retain a distinct keycode (`0x100 | make_code`)
  and do not masquerade as printable ASCII. The six-byte E1 Pause sequence is consumed without leaking its tail bytes as key events.
- Printable ASCII covers letters, number-row symbols, common punctuation,
  space, Enter, Backspace and Tab. Break events carry no ASCII character.
- A fixed 64-entry SPSC event queue uses acquire/release publication. The
  producer is intended to be the serialized BSP IRQ1 top half; one broker is
  the consumer. No allocation, lock, formatting, IPC, or wait occurs in the
  producer path.
- Overflow drops the newest event, preserves unread FIFO contents, and
  increments a monotonic diagnostic counter. The queue recovers after draining.
- Boot-time deterministic tests cover translation, modifiers, Caps Lock make,
  typematic repeat, release-without-toggle, a second press toggling the lock
  off, E0 navigation keys, make/break semantics, FIFO capacity,
  overflow accounting, drain/recovery and wrapping queue counters.

## D36-A-R2 hardware integration

R2 adds a native Rust 8042 controller path. It disables both ports while
configuring the controller, drains stale output, reads/writes the controller
configuration byte, enables Set-1 translation, disables scanning while the
interrupt route is installed, and requires ACK responses for keyboard F5/F4
commands. Every controller wait is bounded. The PS/2 controller remains
optional: if firmware omits or disables it, AERA logs an informational message
and continues booting without claiming keyboard hardware acceptance.

ACPI MADT parsing now retains the ISA IRQ1 Interrupt Source Override (GSI and
electrical flags), defaulting to ISA IRQ1/GSI 1 when no override is present.
The IOAPIC route helper validates the GSI range and polarity/trigger flags,
programs a masked entry, checks readback, and only then unmasks it. IDT vector
0x21 has a dedicated entry. The IRQ1 top half reads at most one pending controller byte, ignores
auxiliary-device bytes, feeds the existing decoder/queue, and sends LAPIC EOI.
It performs no allocation, locks, formatting, serial logging, IPC or scheduling.
It maintains monotonic atomic counters for IRQ entries, empty IRQs, controller
data bytes, auxiliary bytes, keyboard scan-code bytes, decoded events, queued
events and queue drops. `diagnostics()` snapshots those counters outside
interrupt context. A capped ASCII trace is written directly to QEMU debugcon
for only the first 128 IRQ1 entries, using `|IRQ1|`, `|SC:xx|` and
`|EV:xxx+xxQ| / |EV:xxx-xxQ| (D marks a dropped event)` records. This bounded trace is diagnostic evidence, not
an input transport or a substitute for the future broker.

## Explicit non-claims

R2 does **not** implement a PS/2 mouse driver or IRQ12 route, USB HID/xHCI,
Ring-3 input broker, input capabilities, terminal, shell or desktop. The
keyboard queue remains BSP IRQ1 SPSC. The `[PS2-KBD] PASS` serial marker proves
controller setup and route installation only. Hardware acceptance additionally
requires observed IRQ1, scan-code, decoded make/break and queue-publication
records in the independent debugcon log. A successful controller ACK alone
does not prove physical key delivery.
The queue currently has one-producer/one-consumer semantics; it is not a
multi-producer AP input queue. The terminal remains a future Ring-3 process.

## Required follow-on kernel work

1. Complete Fedora build and paired serial/debugcon acceptance for the R2 IRQ1
   event path on the supported QEMU configuration.
2. Extend hardware coverage to physical machines and firmware variants while
   preserving the optional-controller boot path.
3. Add the PS/2 mouse driver and IRQ12 route, including packet synchronization,
   movement, buttons and optional wheel packets.
4. Add USB HID/xHCI input for systems without legacy PS/2 devices.
5. Add a kernel input broker with a capability-owned endpoint. It drains the
   queue and sends validated event messages to authorized Ring-3 clients.
6. Build the Ring-3 terminal as a userspace process consuming brokered input;
   do not embed the terminal in Ring 0.

## Verification

The source verifier checks the module wiring, boot self-test, SPSC queue,
MADT IRQ1 override storage, IDT/IOAPIC route, 8042 initialization, IRQ top
half, monotonic diagnostic counters and bounded debugcon trace. Fedora
acceptance must additionally run:

```bash
cargo test --workspace
cargo build --release --target x86_64-unknown-none
bash scripts/mkiso.sh
./run-qemu.sh
```

Focus the QEMU window and press/release a few keys (for example `A`, `Shift+A`,
`Caps Lock`, and an arrow key) before the first 128 IRQ1 entries have elapsed.
Then verify both the serial and independent debugcon logs:

```bash
./scripts/verify-d36-input.sh logs/qemu-YYYYMMDD-HHMMSS.log logs/debugcon-YYYYMMDD-HHMMSS.log
```

The debugcon verifier requires IRQ1 markers, scan-code bytes, at least one
decoded make and break, and at least one event published to the SPSC queue.
The event trace is capped at 128 IRQ1 entries; atomic counters continue after
the cap. Keep this manual hardware test to fewer than 64 key events because
there is not yet a Ring-3 broker consuming the queue.

The QEMU serial log must contain:

```text
[INPUT] PASS: Set-1 make/break decoding, modifiers, Caps Lock press/repeat/release/re-press transitions, E0 navigation keys, bounded FIFO, overflow accounting and recovery verified; hardware IRQ routing remains a separate acceptance gate.
```

The `[PS2-KBD] PASS` marker proves controller setup and route installation,
not that a key was physically delivered. The paired debugcon trace is the
separate end-to-end keyboard delivery gate. It is evidence for the tested QEMU
configuration, not universal PS/2 hardware compatibility.
