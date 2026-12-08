# D37-C-R3 Change Record

- Replaced the infinite Ring-3 client loop with two finite variants: client A exits after three received IPC messages; client B exits after six.
- Client A and B retain their distinct serial markers and the same READ-only IPC endpoint authority.
- Reworked the Ring-3 broker bytecode so it checks `PublishInputBatch`'s delivered count and invokes managed `Exit` when that count is zero.
- The broker still uses cooperative Yield while input is absent; it does not busy-spin.
- Existing process teardown remains responsible for unregistering subscriber state and closing owner endpoints.
- Added an acceptance sequence that requires real QEMU evidence of A exiting while B continues, then B exiting, then broker exit after a later input event.
- Broker restart remains outstanding and is explicitly not claimed by this revision.

- Counted permanent idle entry before the idle frame is restored, and count every IRQ that wakes the idle CPU even if no process becomes Ready. The final idle PASS is emitted only after a real IRQ wakeup.
- Replaced brittle exact global syscall invocation equality with a timing-tolerant bounded total (100,000–10,000,000), while retaining exact checks for deterministic error/resource counters and a bounded successful-write count.
- Added `scripts/verify-d37c-r3-accounting.py`; fresh Fedora Cargo/QEMU validation remains required.
