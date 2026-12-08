# D37-C-R3 — Ring-3 subscriber exit and broker idle teardown

## Scope

This revision replaces the permanently looping Ring-3 test clients with finite-lifetime subscribers and changes the Ring-3 broker to exit when a publish operation reports that no subscribers received the batch.

- Client A exits after three successful blocking receives.
- Client B exits after six successful blocking receives.
- This creates a deterministic lifecycle ordering: A must be destroyed while B remains subscribed, then B exits.
- The broker continues yielding while no input is available. After the last subscriber is removed, the next real input batch causes publish to return zero and the broker exits through the normal managed process-exit path.
- Existing `ProcessControlBlock::destroy_address_space` cleanup removes subscriber registrations and broker-owned endpoints/capabilities.

## Scheduler-service role correction

The process control block now has `requires_scheduler_service`, defaulting to `true`. The two long-running scheduler acceptance workloads retain the strict timer-tick, dispatch and timer-preemption checks. The Ring-3 input broker and both short-lived input clients explicitly opt out before they can be dispatched. Exempt service processes are not included in `SCHEDULER_SERVICE_PROCESSES`, preserving the existing `2 / 2` scheduler acceptance contract.

This prevents a three-event input client from failing process exit solely because it has not yet received a timer preemption. It does not weaken the checks for the designated scheduler workloads.

## Required QEMU evidence

Capture the complete debugcon log while injecting at least six input events, then continue injecting at least one additional event after client B exits so the broker observes an empty subscriber set.

Expected evidence, in order:

1. Both clients become active and receive events.
2. Client A reaches its three-event limit and exits/reaps without `Process did not receive timer-driven scheduler service`.
3. A `[INPUT-LIFECYCLE]` teardown line reports client subscription removal for A.
4. Client B continues receiving events after A is gone.
5. Client B reaches its six-event limit and exits/reaps.
6. A `[INPUT-LIFECYCLE]` teardown line reports client subscription removal for B.
7. On a subsequent input batch, broker publish returns zero and the broker exits/reaps; a broker teardown line reports broker subscription cleanup.
8. No panic, triple fault, or syscall trace spam; existing D27, graphics, IPC and SMP regression markers remain passing.

## Explicitly not claimed

This R3 source does **not** yet implement automatic Ring-3 broker restart or replacement-client creation. A new broker generation must be implemented and separately runtime-verified before D37-C can be called fully accepted. This source package has not been built with Cargo or run in QEMU in the authoring environment.

## D37-C-R3 accounting follow-up

The QEMU lifecycle runs showed that global syscall invocation totals vary substantially with the duration of the broker/client polling workload. The acceptance gate therefore bounds the total invocation counter to 100,000–10,000,000 and independently retains exact checks for ENOSYS, EFAULT, EBADF and TheLevel allocation/release/stale-handle outcomes. Successful writes are bounded to 2–64 because service-process diagnostic output contributes to the same global counter.

The permanent idle loop is entered after the process-exit summary, so checking idle counters before that transition was premature. The permanent entry is recorded immediately before restoring the idle frame. `schedule_from_idle` counts every IRQ that wakes HLT, even when no process becomes runnable. The final idle PASS is emitted once after an actual IRQ wakeup, provided at least one idle entry has been recorded. The check deliberately does not require `wakeups == 1`, because earlier timed-sleep/IPC idle cycles may already have incremented the counter. The pre-permanent-idle summary is informational only.

These accounting changes are source-level only until rebuilt and rerun on Fedora 45. The required QEMU evidence is a bounded syscall PASS, a post-wakeup idle report with nonzero idle-entry and IRQ-wakeup counts, followed by the final idle PASS, alongside all existing regression gates.
