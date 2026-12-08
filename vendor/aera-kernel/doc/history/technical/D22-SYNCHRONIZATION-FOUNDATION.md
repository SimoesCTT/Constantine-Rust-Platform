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

`KernelCondvar` uses the D22-D event sequence. The waiter snapshots the sequence while it still owns the mutex, drops the guard, and then parks. Since a notifier must change the sequence, a notify in the unlock-to-park interval is observed by the wait fast path. Successful waits reacquire the same mutex before returning. Timed waits combine the condition queue with an absolute PIT deadline. Each thread slot records the actual wake source: queue wake clears the timeout reason, while the IRQ0 deadline scan sets it. A notification arriving after a timeout has already made the thread Ready cannot retroactively turn the timeout into a signal. If the sequence is already changed before the thread parks, the event fast path wins.

The wait API is intentionally static-lifetime and currently returns a guard-bearing error when a park attempt fails after unlock, so callers do not silently lose mutex ownership. A fundamental reacquisition failure is a separate error with no guard.

Thread completion uses a global static sequence queue. `exit_current` marks the slot Exited and publishes completion/wakes joiners while holding the scheduler-table lock. `join(id)` permits one joiner per target, rejects self-join, duplicate/competing joiners and stale IDs, and lets only a managed worker block. Bootstrap can observe an already-Exited target without blocking. Reaping an Exited unclaimed worker remains supported for compatibility with earlier self-tests; a live join claim prevents reclamation. After successful join, the joiner may reap the target. If a joiner exits before reaping, `exit_current` releases its claims under the scheduler lock, allowing a later joiner to collect the completed target.

The D22-F self-test adds two condition waiters with notify-one then notify-all, PIT timeout, notification-before-deadline, mutex owner/reacquisition checks, a target plus competing joiners, self-join rejection, stale-ID rejection and post-join reaping. The competing-join test holds the target on a separate event gate until one joiner has claimed it and the competing joiner has been rejected, avoiding reliance on PIT timing. D22-F is runtime verified by the user's Fedora 45/QEMU run `qemu-20261125-103031.log`. It remains single-vCPU, fixed-capacity and without cancellation, priority inheritance, exit status, detached workers, fairness guarantees or SMP.

### D22-F first-build correction

The first Fedora compile reported E0310 because `KernelCondvarWaitError<T>` stores `KernelMutexGuard<'static, T>`. The enum and `KernelCondvar::{wait, wait_timeout}` now explicitly constrain `T: 'static`. The same patch removes the redundant Intel-syntax directive and the compiler-reported unnecessary `unsafe`/`mut` constructs. The subsequent missing-ISO message was secondary: the ISO script had exited on the Rust compile error before producing `aera-os.iso`. Rebuild and runtime verification remain pending.

D22-F compile follow-up: the process lifecycle self-test's expected
"Process table is full" match arm retains a mutable `AddressSpace` binding
because `destroy()` requires `&mut self`. This targeted correction avoids
reintroducing unrelated `unused_mut` warnings in the generic error arm.


### D22-F join runtime correction (2026-11-25)

The user's `qemu-20261125-100947.log` reports that the condition-variable test passed, followed by failure of the combined thread-join assertion. The log does not identify which join subcheck failed. The next source revision uses an explicit target event gate to make competing-join ordering deterministic and emits diagnostic counters if a join assertion still fails. `exit_current` also releases claims held by an exiting joiner before publishing its own completion. Fresh Fedora/QEMU verification is required.

D22-F join diagnostic follow-up (2026-11-25): the next QEMU run reported `target_waiters=1`, `completion_waiters=0`, `success=0`, `rejected=4`, `failures=0`, `active_workers=1`, `current=0`. This proves that the target entered its gate wait but both joiner workers exited without remaining on the completion queue. The log did not include the `join()` error strings, so it did not prove which internal error caused both join attempts to fail.

The next source revision stages each worker: spawn/yield the target until it parks; spawn/yield the first joiner until it blocks on completion; spawn/yield the competing joiner; then yield once more to let the first joiner re-check the completion sequence and park again after the competing worker exits. The joiner now logs the exact error returned by `join()`.

`spawn()` already sets the slot state to `Ready` while holding the scheduler-table lock. There is no separate run-queue data structure in this scheduler: `ThreadTable::next_ready()` scans the fixed slot array for Ready entries. Therefore this correction uses explicit yields to make the self-test's dispatch order deterministic; it does not add a second queue or change the scheduler architecture. Fresh Fedora 45 build and QEMU verification are still required.

D22-F join correction: the join path now snapshots the caller's IF state before acquiring the IRQ-save scheduler lock. Checking IF while holding that lock was invalid because lock acquisition deliberately disables interrupts, causing every live-target join to be rejected. The saved pre-lock state is consulted only when the target is still running and the caller would need to block; joining an already-Exited target remains nonblocking. The staged-yield test also retains its explicit target/first-joiner/competing-joiner dispatch sequence. The user's `qemu-20261125-103031.log` verifies the final condition-variable and join acceptance lines. D22-F is runtime accepted.


### D22-F final runtime acceptance (2026-11-25)

The complete user-supplied run `qemu-20261125-103031.log` includes the D22-F condition-variable PASS line and the thread-join PASS line. The preceding competing-join diagnostic (`worker 23 ... Kernel thread already has a joiner`) is the expected single-joiner rejection, not a test failure. The run also retains D22-B/C/D/E acceptance, VM/address-space/CR3 tests, TheLevel/CopperList/ELF/GPT, VirtIO-GPU surface/presentation/recovery, xAPIC/IOAPIC PIT delivery, and Ring-3 timer/sleep/idle tests. It reports 6,597 PIT ticks, 1,296 Ring-3 timer-driven switches, zero preemption failures, 2/2 processes serviced, two sleep calls/wakeups and one idle entry/IRQ wakeup. QEMU is still `-smp 1`; this is not evidence of SMP safety.

The final join correction snapshots IF before acquiring the IRQ-save scheduler lock. The previous check occurred after lock acquisition had executed `cli`, so a valid blocking join was incorrectly rejected. The staged-yield test ensures the target and joiners reach their intended states deterministically.
