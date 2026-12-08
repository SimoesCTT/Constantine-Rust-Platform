# D37-C-R3 Fedora 45 Runbook

From the extracted project root:

```bash
rustup target add x86_64-unknown-none
cargo clean
cargo build --release -p aera-kernel --target x86_64-unknown-none
./scripts/mkimg.sh
```

Launch QEMU using the project's existing D37 run command. Capture the entire debugcon output. Inject at least six keyboard or mouse input events so both clients receive their configured counts. After client B exits, inject one more event so the broker attempts a publish against the now-empty subscriber set and exits. Do not count an in-kernel self-test as process-lifecycle evidence.

Before QEMU, confirm the source verifier passes. The scheduler role is assigned at process creation time, before these processes are dispatched. The scheduler acceptance benchmark must still report exactly `2 / 2`; input service processes must not increment that counter.

Check ordering and counts:

```bash
grep -nE 'INPUT-BROKER|INPUT-CLIENT|INPUT-LIFECYCLE|PROCESS.*exited|AERA INPUT (EVENT|CLIENT)' qemu.log
! grep -Ei 'PANIC|triple fault|\[SYSCALL\] nr=|Process did not receive timer-driven scheduler service' qemu.log
```

Acceptance requires A teardown before B teardown, B event output after A teardown, and broker teardown after B teardown. Broker restart is not implemented in this revision and must not be marked accepted.

## Accounting follow-up verification

After rebuilding, capture the full debugcon output and check:

```bash
grep -nE '\\[SYSCALL\\] PASS: Two processes completed all syscall tests|\\[SCHED\\] Idle sleep entries:|\\[SCHED\\] PASS: Permanent no-runnable-process idle context' qemu.log
! grep -E 'Unexpected aggregate syscall totals|Dedicated idle entry/wakeup acceptance failed' qemu.log
```

The total syscall count is expected to vary with QEMU timing and input-broker activity. The source guard is 100,000–10,000,000 calls; deterministic error/resource counters remain exact. Confirm the idle PASS appears after the permanent idle entry and a real IRQ wakeup. This follow-up still requires a fresh QEMU run; static checks do not establish runtime acceptance.
