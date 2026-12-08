# D36-B — PS/2 mouse input architecture

## Hardware path

The 8042 auxiliary device is optional. Initialization disables the auxiliary
port, reads and updates the controller configuration, enables the auxiliary
clock, sends device commands with bounded ACK polling, installs the MADT IRQ12
I/O-APIC route at vector `0x2c`, then enables controller IRQ12. The route uses
MADT Interrupt Source Override data when present and the ISA identity mapping
(GSI 12, conforming flags) otherwise.

## Interrupt path

The IDT has a dedicated no-error-code ISR stub at vector `0x2c`. Dispatch calls
`mouse::on_irq`, then acknowledges the local APIC. The top half reads only a
ready auxiliary byte from port `0x60`, decodes it, and publishes a completed
packet. It does not allocate, format, lock, call IPC, or schedule.

## Packet and event contract

The first byte must have bit 3 set. Three-byte packets contain button bits,
signed X and signed Y deltas. Y is inverted so positive values mean upward
screen movement. Packets with X/Y overflow bits are discarded. Incomplete
packets are never published. A fixed 32-entry SPSC queue drops the newest event
on saturation and increments a monotonic drop counter.

## Boundaries

This is standard three-byte PS/2 packet support. Wheel/five-button extensions,
USB HID/xHCI, a Ring-3 input broker, pointer acceleration, cursor composition,
input focus and a Ring-3 terminal are not implemented by this milestone.

## Verification

`mouse::self_test` covers synchronisation, partial packets, signed movement,
button bits and overflow rejection. D36-B source verifier checks the wiring and
preserves D35 source contracts. Fedora Rust compilation and QEMU/physical IRQ12
runtime validation remain required.

## D36-B-R1 trace contract

The first 512 IRQ12 entries are emitted to the independent debugcon port using
bounded, allocation-free tokens: `|IRQ12|`, `|EMPTY|`, `|MB:xx|`,
`|NONAUX:xx|`, and `|MP:xxxx,xxxx,bb,Q/D|`. The two movement fields are signed
16-bit two's-complement hexadecimal values. This lets the paired QEMU log
separate (1) an installed route with no device interrupts, (2) IRQ delivery
without an output byte, (3) bytes not marked as auxiliary, (4) auxiliary bytes
that do not form a packet, and (5) completed packets that are queued or dropped.

Run `python3 scripts/verify-d36-mouse-trace.py logs/debugcon-<same-run>.log`
after a QEMU session. This verifier intentionally reports PENDING rather than
PASS unless it sees IRQ12, auxiliary bytes and at least one complete packet.
