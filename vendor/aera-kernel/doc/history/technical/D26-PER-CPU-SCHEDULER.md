# D26 — Per-CPU cooperative kernel-work scheduler

**Status: RUNTIME VERIFIED on Fedora 45/QEMU, 2026-11-26 19:16:34 and independently repeated 19:29:08.**

## Objective

Move beyond D25's one-off AP work probes by giving each participating AP an
independent bounded run queue, explicit work affinity, and a controlled
queued-work migration operation. The BSP retains its existing scheduler path;
APs service their own queues from their permanent AERA-owned idle stacks.

## Implementation

- `kernel/src/percpu_scheduler.rs` owns a fixed-capacity work table and one FIFO
  run queue per logical CPU (`cpu::MAX_CPUS`).
- Every work item has an ID, callback, argument, current queue owner and
  affinity bitmask.
- `enqueue` requires an Online target CPU and an affinity mask containing that
  CPU. Invalid mask bits and full queues are rejected. Callers publish all
  queue mutations before calling `wake_cpu` to notify a sleeping target.
- `migrate` moves only Queued items, checks destination Online state and
  affinity, and updates source/destination queue counters while holding the
  scheduler metadata lock. Running work cannot migrate.
- The rank-25 IRQ-save lock protects only queue/slot metadata. Callbacks execute
  after the lock is dropped.
- Fixed xAPIC vector `0xFB` is a wake/acknowledgement path only. The interrupt
  handler validates the local CPU identity, sends EOI, and increments the
  local acknowledgement. It does not take the scheduler lock or execute work.
- The AP idle loop drains its complete local queue after a wake, dispatching
  repeatedly until `run_one` observes the queue empty. It checks the queue
  with IF clear and follows the empty observation with `STI;HLT`, avoiding a
  lost wake if an IPI arrives at the idle boundary. One IPI therefore wakes an
  AP for a batch of already-published items; it does not imply one item only.
- D26 acceptance runs after the pre-existing CPU-accounting and kernel-thread
  regressions. A D26 failure is logged and does not halt before the Ring-3
  PID 11/PID 12, syscall, TheLevel, and CopperList regression suite.
- Every AP-side `run_one` error is now counted per CPU and assigned a stable
  diagnostic code. The BSP acceptance wait checks those counters rather than
  silently waiting for a completion that an AP has already rejected.
- The probe emits stage markers for queue publication, migration, IPI sends,
  acknowledgements and queue-drain progress; its spin bound is reduced from
  100 million to 20 million iterations.

## Runtime acceptance probe

The boot-time probe requires BSP plus three Online APs. It enqueues pinned work
on CPUs 1 and 2, enqueues an item on CPU2 with affinity `{CPU2, CPU3}`, migrates
that queued item to CPU3, and adds a second CPU3 item. It verifies:

- CPU2-pinned work cannot migrate to CPU3.
- The migrated item cannot migrate to CPU1, which is outside its affinity.
- Exactly one scheduler wake IPI is acknowledged by each AP.
- All four callbacks execute on the expected logical CPU and its private
  guarded idle stack, outside interrupt context.
- CPU1 dispatches one item, CPU2 dispatches one and records one migration out,
  and CPU3 dispatches two and records one migration in.
- Exactly four items complete; no callback, stack, guard or unexpected-IPI
  failures occur.

The required acceptance marker is `[SCHED-D26] PASS`.

## Explicit limits

This is a cooperative, bounded, run-to-completion kernel-work scheduler. It
is not a preemptive scheduler for arbitrary threads or processes. The existing
kernel-thread context table, wait queues, Ring-3 process table, process
scheduler and their FPU/context ownership remain BSP-only. D26 does not enable
AP local timer preemption, live-context migration, automatic work stealing,
load balancing, or user-process execution on APs. Those remain later work and
must not be inferred from the D26 callback tests.

## Acceptance procedure

On Fedora 45, from the project root, build a fresh ISO and print its SHA-256:

```bash
bash scripts/build-d26-iso.sh
./run-qemu.sh
```

After the run, verify the latest serial/debugcon pair:

```bash
bash scripts/verify-d26.sh logs/qemu-YYYYMMDD-HHMMSS.log logs/debugcon-YYYYMMDD-HHMMSS.log
```
Runtime acceptance requires all D24/D25 regression markers, `[SCHED-D26] PASS`,
and permanent kernel idle. If a run fails, retain the first `[SCHED-D26]`
progress/error lines: `DISPATCH-ERROR` includes per-CPU error counts and codes,
while `WAIT-ACK` and `WAIT-WORK` distinguish IPI receipt from queue dispatch.
Dispatch codes are: 1 wrong CPU/context, 2 invalid AP index, 3 AP not Online,
4 missing idle stack, 5 invalid queue item, 6 stack/guard violation, 7 work
ownership changed during execution, 8 lock-rank violation, and 255 other error.
The build environment used to prepare this source package does not have Cargo,
rustc or QEMU, so it cannot independently claim build or boot success. Static
source and shell checks are not a substitute for the Fedora 45 build and QEMU
acceptance run.

## Runtime acceptance — 2026-11-26 19:16:34

The user's four-vCPU serial log `qemu-20261126-191634.log` contains the D26
PASS marker and the complete prior regression sequence. All three AP queues
drained; four callbacks completed on their assigned APs; CPU2→CPU3 queued
migration, affinity enforcement, pinned-migration rejection, and exact IPI
acknowledgements passed. The same run executed the kernel-thread tests before
D26, then PID 11 and PID 12 Ring-3 execution/reaping, syscall validation,
TheLevel and CopperList tests, 1,304 timer-driven process switches with zero
preemption failures, deadline sleep/wakeup, idle IRQ wakeup, and permanent
kernel idle. The matching debugcon capture contains the expected early boot
signature.

The QEMU session remained alive at the permanent idle marker; the serial capture
does not contain the launcher's final QEMU exit-status line. This does not
invalidate the kernel acceptance markers, but it means the log does not record
a normal QEMU process exit.

D26 is accepted only for the documented cooperative bounded AP kernel-work
scheduler. It does not enable AP Ring-3 scheduling, AP kernel-thread scheduling,
timer preemption on APs, work stealing, or general live-context migration.


## Independent runtime repetition — 2026-11-26 19:29:08

The later four-vCPU run `logs/baseline-d26-runtime-qemu-20261126-192908.log` again contains the
D25 and D26 PASS markers, all legacy regression markers required by
`verify-d26.sh`, 1,304 timer-driven process switches, zero timer-preemption
failures, and permanent kernel idle. The matching debugcon capture is
`logs/baseline-d26-runtime-debugcon-20261126-192908.log`. The D26 verifier passed against this pair.

The same boot separately exposed the R1 T11 test-disk geometry failure: AHCI
initialization and GPT EFI partition discovery passed, but FAT32 mount failed.
This does not invalidate the D26 scheduler result. The FAT32, AHCI, GPT and VFS
source files are unchanged from D25 R3; see `doc/T11-A-AHCI-QEMU-DISK.md` for
the fixture comparison and corrected R2 procedure.
