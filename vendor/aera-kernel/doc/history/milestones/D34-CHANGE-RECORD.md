# D34 change record

D34 combines microkernel IPC blocking/wakeup with an independent QRE
sampling/observable extension.

## Kernel

- Added ABI `Syscall::RecvIpcWait = 14` and the `recv_ipc_wait` user wrapper.
- Preserved `RecvIpc = 2` as nonblocking for D31 compatibility.
- Added bounded endpoint waiter lists, registration/removal, FIFO wake selection,
  stale waiter cleanup, and deferred wakeups for endpoint close/process exit.
- Added PCB IPC wait identity/state, scheduler park/resume, and matching wakeup.
- Blocking receive rewinds the saved user instruction pointer to retry the
  two-byte `int 0x80` syscall after a matching wake. The user destination is
  revalidated on retry.
- Added a Ring-3 QEMU regression that blocks on an empty endpoint. An IRQ0 test
  hook publishes a fixed message only after the PCB is actually registered as
  waiting, then the test validates wakeup, retry, sender/receiver identity,
  message type and payload.
- Process teardown removes receiver wait registrations and closes owned
  endpoints; deferred notifications are drained outside the process-manager
  borrow.
- Ring-3 scheduling remains BSP-only. No general SMP wait-queue guarantee is
  claimed.

## QRE

- Added Pauli-Z product-observable expectation values.
- Added fixed-capacity shot histograms and a 4,096-shot execution cap.
- Added four QRE tests; expected total is 18.
- Kept QRE `no_std`, allocation-free, ten-qubit bounded, and outside Ring 0.

## Acceptance state

Source package prepared. No Rust compile, Cargo test, release ISO build, or QEMU
run is claimed from the authoring environment. Fedora 45 acceptance gates are
listed in `doc/D34-BLOCKING-IPC-AND-QRE-OBSERVABLES.md`.


## R2 source correction

- Added the missing `QreError::InvalidObservableMask` and
  `QreError::InvalidShotCount` variants referenced by the D34 QRE observable
  and bounded-shot APIs and their tests.
- Strengthened `verify-d34.sh` to check both error variants are declared.
- This corrects the R1 Rust compile failure reported by the Fedora 45 user run.
  Cargo tests and the `no_std` check must be rerun against R2; R1's failed
  compilation is not retroactively treated as a pass.
