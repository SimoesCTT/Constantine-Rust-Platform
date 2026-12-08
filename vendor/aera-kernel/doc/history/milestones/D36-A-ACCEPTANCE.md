# D36-A Fedora 45 acceptance

From the extracted project root:

```bash
cargo test --workspace
cargo build --release --target x86_64-unknown-none
bash -n scripts/verify-d36-input.sh
bash scripts/verify-d36-input.sh
bash scripts/mkiso.sh
./run-qemu.sh
```

Wait for permanent kernel idle, then run:

```bash
bash scripts/verify-d36-input.sh logs/qemu-YYYYMMDD-HHMMSS.log logs/debugcon-YYYYMMDD-HHMMSS.log
```

Required runtime markers:

```text
[INPUT] PASS: Set-1 make/break decoding, modifiers, Caps Lock press/repeat/release/re-press transitions, E0 navigation keys, bounded FIFO, overflow accounting and recovery verified; hardware IRQ routing remains a separate acceptance gate.
[PS2-KBD] PASS: 8042 configured, Set-1 translation enabled, MADT IRQ1 route installed at IDT vector 0x21; awaiting actual key-event verification.
```

The second marker is expected only when QEMU exposes a working legacy 8042
controller. If the controller is absent, AERA logs `[PS2-KBD] INFO` and keeps
booting. R2b consumes the keyboard `0xF4` ACK before enabling IRQ1, avoiding an
initialization race where the polling path consumes an ACK after an IRQ edge
has already been latched. Focus the QEMU display and press/release several keys
before the first 128 IRQ1 entries elapse. The independent debugcon log must contain `|IRQ1|`,
`|SC:xx|` and `|EV:xxx+xxQ| / |EV:xxx-xxQ| (D marks a dropped event)` records. The trace verifier requires at
least one make, one break and one event queued successfully. The queue has no
consumer yet, so keep this hardware test below 64 events. Do not treat the
controller ACK or `[PS2-KBD] PASS` marker alone as proof of key delivery.

The D35-R5 regression remains mandatory: 33 QRE tests, no-default-features
check, release build/ISO, D27 multi-AP stress, D34 blocking IPC, Ring-3 managed
surface lifecycle and all R5 aggregate counters must remain green.

D36-A-R2 adds the native Rust PS/2 keyboard hardware path and bounded key-event
trace instrumentation. Do not report mouse hardware,
Ring-3 input delivery, terminal, shell, or desktop as accepted by this gate.


R2b specifically addresses the prior run's `|IRQ1||EMPTY|`-only trace by
reordering the scan-enable ACK and IRQ activation. This is not accepted until
a fresh Fedora build and QEMU run produce scan-code bytes plus queued make and
break events.


## D36-A keyboard runtime evidence (2026-11-27 04:26:03)

The paired user QEMU debugcon trace observed 128 IRQ1 entries and 128 scan-code bytes within the then-current 128-entry trace window. It contained 104 decoded events (52 make, 52 break), 64 queued events and 40 drops. The trace included ASCII `a`, modifier transitions, Caps Lock make/break and E0-prefixed navigation keys. The 40 drops are consistent with the fixed 64-entry queue being filled during the burst; they are accounted for rather than overwriting unread events. Caps Lock was active during the Shift sample, so lowercase output was correct. The serial log also showed the broader D35 regression path completing. This is user-provided QEMU evidence, not an assistant-run QEMU test.

## D36-B mouse source acceptance status

Implemented: three-byte packet decoder, sync recovery, signed X/Y, button bits, overflow rejection, bounded SPSC queue, decoder self-test, MADT IRQ12 override retention, IDT vector 0x2c and 8042 auxiliary-device setup/IRQ route. Pending: Fedora compile, QEMU IRQ12/event trace, simultaneous keyboard/mouse test and physical hardware validation.
