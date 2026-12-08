# AERA D22 synchronization foundation

## D22-A — IRQ-save spin locks and preemption guards

D22-A provides nestable `PreemptGuard` and rank-ordered `IrqSpinLock<T>` primitives. The lock masks local interrupts for its critical section, tracks strictly increasing ranks, and restores the caller's IF state. The preemption and lock-rank counters are global because this kernel is still deliberately single-vCPU.

## D22-D — blocking and event wait queues

`KernelWaitQueue` is a static-lifetime sequence-based event queue. Waiters snapshot the sequence before testing their predicate and call `wait_event` only if the predicate is still false. Producers use `wake_all` or `wake_one`, which advance the sequence even when there is no current waiter. The sequence closes the check-to-block race; the scheduler lock protects Blocked/Ready transitions. Blocking is forbidden while a preemption guard or ranked IRQ lock is held. `sleep_ticks` adds bounded PIT-deadline blocking. All operations are fixed-capacity and allocation-free.

## D22-E — sleeping mutex and counting semaphore (runtime verified)

`KernelMutex<T>` is a sleeping, ownership-aware mutex for managed kernel worker threads. It tracks the owning thread ID, rejects recursive acquisition, supports nonblocking `try_lock`, and wakes one waiter after releasing ownership. Its guard cannot be sent to another execution context and verifies owner identity on drop. The scheduler tracks held sleeping-mutex counts per worker, rejects blocking while any sleeping mutex is held, and treats worker exit with a held mutex as fatal. Blocking requires IF enabled and is rejected in IRQ context, under an IRQ spin lock or `PreemptGuard`, or while another sleeping mutex is held.

`KernelSemaphore` is a bounded counting semaphore. `down` blocks on the embedded sequence wait queue, `try_down` is nonblocking, and `up` enforces the configured maximum while waking at most one waiter per post. Both primitives require static lifetime, because a blocked thread retains the address of the wait queue. Mutex acquisition and semaphore `down` are worker-only; semaphore `up` and wait-queue wake operations are bounded and usable from the current single-vCPU IRQ path. Do not acquire a sleeping mutex in an interrupt handler. They are single-vCPU primitives, not an SMP implementation.

The D22-E boot self-test deliberately creates mutex contention and two blocked semaphore waiters. It verifies recursive-lock rejection, owner handoff, one-at-a-time wakeups, and bounded permit accounting. The user's `qemu-20261125-093543.log` contains the D22-E `[KSYNC] PASS` line and the preceding D22-B/C/D acceptance lines; D22-E is runtime verified on that Fedora/QEMU run.

## 2026-11-25 diagnostic correction — non-blocking wait fast path

The first D22-E integration QEMU run stopped before the D22-D acceptance line. The event-before-wait probe executes on the bootstrap context with IF intentionally clear. `block_current()` originally rejected IF=0 before checking whether the wait-queue sequence had already changed, incorrectly treating an operation that should return immediately as a blocking attempt.

The corrected ordering checks an already-changed event sequence and an already-expired deadline before checking IF. If neither fast path applies, the caller must still have IF=1 before FPU save and wait publication. After `cli`, the sequence/deadline is checked again while holding the scheduler lock, preserving the lost-wakeup protection. The original error was therefore a validation-order bug, not a reason to weaken the interrupt-state requirement. A fresh Fedora/QEMU run is required to verify D22-D and D22-E after this correction.


## D22-F — condition variables and thread completion/join

`KernelCondvar` uses the D22-D event sequence. The waiter snapshots the sequence while it still owns the mutex, drops the guard, and then parks. Since a notifier must change the sequence, a notify in the unlock-to-park interval is observed by the wait fast path. Successful waits reacquire the same mutex before returning. Timed waits combine the condition queue with an absolute PIT deadline; a sequence change wins a deadline-boundary race.

The wait API is intentionally static-lifetime and currently returns a guard-bearing error when a park attempt fails after unlock, so callers do not silently lose mutex ownership. A fundamental reacquisition failure is a separate error with no guard.

Thread completion uses a global static sequence queue. `exit_current` marks the slot Exited and publishes completion/wakes joiners while holding the scheduler-table lock. `join(id)` permits one joiner per target, rejects self-join, duplicate/competing joiners and stale IDs, and lets only a managed worker block. Bootstrap can observe an already-Exited target without blocking. Reaping an Exited unclaimed worker remains supported for compatibility with earlier self-tests; a live join claim prevents reclamation. After successful join, the joiner may reap the target.

The D22-F self-test adds two condition waiters with notify-one then notify-all, PIT timeout, notification-before-deadline, mutex owner/reacquisition checks, a target plus competing joiners, self-join rejection, stale-ID rejection and post-join reaping. D22-F is source implemented but requires a fresh Fedora 45 build and QEMU run. It remains single-vCPU, fixed-capacity and without cancellation, priority inheritance, exit status, detached workers, fairness guarantees or SMP.

### D22-F first-build correction

The first Fedora compile reported E0310 because `KernelCondvarWaitError<T>` stores `KernelMutexGuard<'static, T>`. The enum and `KernelCondvar::{wait, wait_timeout}` now explicitly constrain `T: 'static`. The same patch removes the redundant Intel-syntax directive and the compiler-reported unnecessary `unsafe`/`mut` constructs. The subsequent missing-ISO message was secondary: the ISO script had exited on the Rust compile error before producing `aera-os.iso`. Rebuild and runtime verification remain pending.

D22-F compile follow-up: restored the mutable binding for the process-table
full lifecycle-test arm (`Err((mut space, "Process table is full"))`) because
address-space destruction mutates the owned value. Runtime verification is
still pending.
