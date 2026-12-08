# D37-A Acceptance Record

## Source-level checks

- [x] Common syscall return path no longer prints every syscall number/result.
- [x] D36-C1 syscall 15 dispatch and return path are otherwise unchanged.
- [x] README ledger distinguishes positive live input evidence from pending negative tests.
- [ ] Fedora 45 `cargo build --release`.
- [x] Fresh user QEMU run `qemu-20261127-095143.log`; no per-call `[SYSCALL] nr=... result=...` flood remains.
- [x] D36-B accepted hardware baseline retained; latest debugcon also shows sustained IRQ12 mouse traffic (438 bytes / 146 complete packets).

## Evidence boundary

The supplied `qemu-20261127-094222.log` demonstrates a running Ring-3 input
broker (PID 13), `AERA INPUT READY`, event markers, and positive syscall-15
batch returns. It also contains 1,722 empty-result syscall trace lines. The
subsequent `qemu-20261127-095143.log` confirms those per-call traces are absent
while the broker event markers remain. This validates D37-A's runtime logging
change, but does not prove D36-C1 negative authorization cases or D37 IPC
delivery to independent clients. A separate clean Cargo build transcript was
not supplied.


# D37-B1 Acceptance — Pending Fedora Runtime

## Source contract implemented

- [x] IPC message carries three 64-bit payload words (24-byte event payload).
- [x] ABI version advanced to 4; existing two-word `SendIpc` remains supported.
- [x] Syscall 16 validates the complete broker event-buffer read range before
      publishing and relies on holder-bound endpoint WRITE authorization.
- [x] Kernel stamps sender PID; the broker cannot supply a forged sender.
- [x] Broker endpoint owner retains WRITE authority; client receives READ only.
- [x] Client has no InputDevice capability and blocks in `RecvIpcWait`.
- [x] Bounded endpoint queue (16) rejects overflow; drops are counted.
- [x] Existing process-exit endpoint closure and capability revocation are reused.
- [ ] Fedora 45 release build.
- [ ] QEMU confirms `AERA INPUT CLIENT EVENT` after real keyboard and mouse input.
- [ ] QEMU regression confirms D27, TheLevel, CopperList, graphics and scheduler.
- [ ] Runtime negative test: unauthorized process cannot receive on client cap.
- [ ] Runtime negative test: client cannot call syscall 15 without InputDevice READ.
- [ ] Runtime teardown test: broker exit closes endpoint and revokes client cap.

**Status:** D37-B1 source implemented; runtime acceptance pending. This is one
authorized client vertical slice, not the completed multi-client D37 service.


## D37-B1 runtime result — 2026-11-27 10:05:43 UTC

- [x] Broker ready marker observed.
- [x] 32 `AERA INPUT EVENT` markers observed.
- [x] 32 `AERA INPUT CLIENT EVENT` markers observed after broker events.
- [x] No panic, triple fault or per-call syscall trace spam.
- [x] IPC, TheLevel and CopperList regression PASS markers retained.
- [x] Debugcon includes PS/2 IRQ1 and IRQ12 traffic.
- [ ] Separate clean Cargo build transcript (not present in supplied evidence).

## D37-B2 implementation scope

- [x] Fixed-capacity subscriber registry (4 clients).
- [x] Independent bounded endpoint queue per client.
- [x] Registration attenuates to READ-only client capability.
- [x] Per-client delivered and dropped counters.
- [x] Client exit unregisters and closes its queue; broker exit removes all subscriptions.
- [x] In-kernel fan-out contract test for duplicate registration, unauthorized publish, FIFO, independent saturation, unsubscribe and remaining-client delivery.
- [x] Boot harness creates two Ring-3 clients with distinct serial event markers (`AERA INPUT CLIENT EVENT` and `AERA INPUT CLIENT B EVT`).
- [ ] Fedora 45 release build and QEMU runtime.
- [ ] Runtime evidence that both clients receive events and no regressions occur.
- [ ] Runtime process-exit/unsubscribe and stale-handle negative test.
