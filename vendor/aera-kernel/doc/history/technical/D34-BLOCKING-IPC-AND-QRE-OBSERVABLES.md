# D34 — Blocking IPC, wakeup, and QRE sampling/observables

## Scope

D34 advances two independent tracks in one source package:

1. Kernel IPC gains an explicit blocking receive syscall while preserving D31's
   nonblocking `RecvIpc` contract and `WouldBlock` result.
2. The standalone QRE library gains bounded repeated-shot simulation and
   computational-basis Pauli-Z observable evaluation.

QRE remains a pure Rust `no_std`, allocation-free workspace crate. It is not
linked into the kernel and is not called from Ring 0, interrupt handlers,
process scheduling, or IPC dispatch.

## Microkernel IPC changes

- Adds ABI syscall `RecvIpcWait = 14`; existing syscall numbers remain stable.
- Existing `RecvIpc = 2` remains nonblocking and continues returning
  `WouldBlock` on an empty queue.
- Adds fixed-capacity per-endpoint receiver wait lists (8 waiters per endpoint).
- Blocking receive validates the entire user-writable destination before
  registering a waiter or changing process state.
- Empty receive registers the current PID against the endpoint's kernel object
  identity. Endpoint object identity is stored in the PCB wait state so stale
  notifications cannot wake a process waiting on another endpoint.
- The scheduler saves the syscall frame, marks the process `Blocked`, deactivates
  its address space, and dispatches another ready process or the permanent idle
  context.
- The saved user RIP is rewound by the two-byte `int 0x80` instruction and RAX
  is restored to `RecvIpcWait`; after wakeup the syscall is retried, revalidating
  the output mapping and consuming a message exactly once.
- Send removes one FIFO waiter after enqueuing a message, releases the endpoint
  lock, then wakes the matching blocked PCB. Stale waiter PIDs are skipped.
- Explicit endpoint close and owner-process teardown enqueue waiters for
  deferred wakeup. The timer path drains deferred notifications only after the
  process-manager borrow has ended, avoiding recursive manager acquisition.
- Process teardown removes its PID from all receiver wait lists and closes its
  owned endpoints; delegated capabilities remain subject to D30 revocation.

### Concurrency boundary

The current Ring-3 process scheduler remains BSP-only. The waiter-registration
and scheduler-park transition relies on the `int 0x80` interrupt gate keeping
local interrupts disabled, and on Ring-3 senders executing on that same BSP.
This closes the event-before-park race in the current execution model. It is
not yet a general SMP Ring-3 wait-queue protocol. Moving Ring-3 execution to APs
will require a shared scheduler/endpoint synchronization protocol and explicit
cross-core wakeup/IPI integration before claiming SMP-safe blocking IPC.

### Close and process-exit behavior

Closing an endpoint revokes its capability tree and schedules every blocked
receiver to retry. The retried syscall then observes the stale capability and
returns `BadFileDescriptor`. Owner-process teardown queues the same wakeups for
the timer-side drain because teardown runs while the process manager is already
borrowed. Terminating a receiver removes its stale PID from all endpoint wait
lists.

## QRE changes

- `StateVector::expectation_pauli_z(mask)` evaluates the expectation value of a
  product of Pauli-Z observables. Bit q in the mask selects Z on qubit q; mask
  zero evaluates the identity. Unnormalized finite states are supported by
  dividing by the total state norm.
- `ShotHistogram` stores 1,024 fixed counters and exposes counts/frequencies
  without allocation.
- `run_shots` executes a bounded set of independent simulated computational-
  basis samples, with `1 <= shots <= 4096`.
- Sampling continues to use the deterministic xorshift simulation PRNG. It is
  reproducible test/simulation randomness, not cryptographic entropy or physical
  quantum measurement.
- The ten-qubit state-vector limit and 256-operation circuit limit are unchanged.

## Verification added

QRE adds tests for Bell-state Pauli-Z correlations, observable-mask rejection,
shot histogram accounting, and the maximum shot budget. Expected QRE unit-test
count is 18 (14 D33 tests plus 4 D34 tests).

The kernel source verifier checks the blocking syscall, endpoint waiter state,
PCB blocking/wakeup path, deferred close wakeups, receiver cleanup, and the QRE
resource/test contracts. The existing D31 nonblocking IPC marker remains a
regression requirement.

The Ring-3 QEMU test now performs a real empty-queue `RecvIpcWait`. A
kernel-owned deterministic timer test hook waits until that process is actually
registered on the endpoint wait list, then publishes a fixed test message
through the normal endpoint `send` path. The blocked process must wake, retry
the syscall, validate/copy the message, and verify sender/receiver identity,
type, and payload before continuing to the graphics regression. The injected
sender identity is the receiver PID because this is a kernel test stimulus; it
is not evidence of a user-to-user IPC client/server exchange. The D31 Ring-3
nonblocking send/receive probe remains intact. The additional blocking syscall
entry and retry add two calls to the aggregate syscall counter.

**Important verification boundary:** a source verifier cannot prove runtime
scheduler correctness. The Fedora 45 Rust tests, `no_std` check, kernel/ISO
build, QEMU run, and log-aware verifier must all be completed before D34 is
accepted. The D34 QEMU log must show nonzero blocking parks and matching
endpoint wakeups. QRE remains a host-side library and must not emit a kernel
boot-time QRE marker.

## Fedora 45 acceptance commands

From the extracted `AERA-D34` directory:

```bash
cargo test -p aera-qre
cargo check -p aera-qre --no-default-features
bash ./scripts/verify-d34.sh
./scripts/mkiso.sh
./run-qemu.sh
# After QEMU has reached the expected permanent idle state:
bash ./scripts/verify-d34.sh logs/qemu-<matching-run-timestamp>.log
```

`mkiso.sh` builds the release kernel itself. Do not treat the expected permanent
kernel idle context as a QEMU hang or failure. Preserve both the matching serial
log and independent debug-console log for evidence.

## Explicit non-goals

- No QRE Ring-3 service or QRE syscalls are added.
- No QRE code is linked into the kernel.
- No general AP/SMP Ring-3 scheduling or cross-core IPC wakeup is claimed.
- No IPC message payload pointers or shared-memory shortcuts are introduced.
- No desktop, terminal, graphics shell, quantum hardware backend, or physical
  retrocausal signalling is claimed.
