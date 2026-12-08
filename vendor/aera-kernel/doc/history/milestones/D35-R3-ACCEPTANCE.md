# D35-R3 Fedora 45 acceptance

Run from the extracted `AERA-D35-R3` project root:

```bash
cargo test -p aera-qre
cargo check -p aera-qre --no-default-features
bash scripts/verify-d35.sh
cargo build --release --target x86_64-unknown-none
bash scripts/mkiso.sh
./run-qemu.sh
```

Expected QRE unit-test count is 29. The source verifier must report the
multi-waiter endpoint-close/process-exit cleanup and general tensor-product
Pauli contracts. The kernel boot log must include the expanded marker:

```text
[IPC-ENDPOINT] PASS: Capability-bound endpoints, attenuated READ/WRITE delegation, kernel sender identity, FIFO, bounded saturation, queue wrap, waiter FIFO/capacity/recovery, multi-waiter close wakeups, process-exit waiter removal and endpoint cleanup verified.
```

QRE's `expectation_pauli(x_mask, z_mask)` uses the bitwise Pauli convention:
X for x-only bits, Z for z-only bits, and Y for bits set in both masks.
QRE remains a standalone host-side `no_std` crate and is not linked into
Ring 0. Cargo tests and the no-default-features check are separate from QEMU.

The IPC multi-waiter test uses synthetic PIDs to validate endpoint FIFO
registration, stale waiter removal, close wakeup fan-out and pending queue
recovery. It does not claim multi-core Ring-3 scheduling; the Ring-3 scheduler
remains BSP-only.
