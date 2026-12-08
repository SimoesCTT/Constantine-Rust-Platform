# D36-B-R1 — PS/2 mouse IRQ12 observability

**Status: source change packaged; Fedora build and runtime acceptance pending.**

## Change

- Adds bounded IRQ12 trace tokens for IRQ entry, empty IRQ, auxiliary byte,
  non-auxiliary byte, and completed packet.
- Preserves the existing 3-byte packet decoder, signed movement, button bits,
  overflow rejection, 32-event SPSC queue and optional hardware init.
- Extends the diagnostics snapshot with byte and queue counters.
- Adds a log verifier which will not report hardware acceptance based only on
  driver initialisation or decoder self-tests.

## Runtime acceptance required

1. Rebuild using the repository's `scripts/mkiso.sh` and launch with
   `./run-qemu.sh` (four vCPUs retained by the launcher).
2. Move the emulated mouse and click left, right and middle buttons.
3. Exercise mouse input while typing on the keyboard.
4. Preserve the paired `logs/qemu-<timestamp>.log` and
   `logs/debugcon-<same timestamp>.log` files.
5. Run `python3 scripts/verify-d36-mouse-trace.py` on that debugcon log.

Acceptance requires actual IRQ12 entries, auxiliary bytes and complete packets.
The packet trace must show signed X/Y changes and button transitions; keyboard
IRQ1/Set-1 delivery must remain intact. Queue drops are counted and may occur
under deliberate overload, but unread events must never be overwritten.

## Validation boundary

The source package can be statically checked in the authoring environment.
It has not been compiled with Rust/Cargo, assembled into an ISO, or executed in
QEMU here. This record makes no claim that the mouse hardware path has passed.
