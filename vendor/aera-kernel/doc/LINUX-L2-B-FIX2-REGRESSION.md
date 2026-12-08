# Linux ABI L2-B FIX2 regression note

## Evidence from FIX1

The uploaded FIX1 serial log reached:

```text
[LINUX-ABI] PASS: PID 12 invoked Linux exit; transferring to managed process cleanup.
[SCHED] PID 12 accounting: ticks=0, dispatches=1, timer_preemptions=0
[PROCESS] FATAL: Exit cleanup failed: Process did not receive timer-driven scheduler service
```

The earlier double fault at the shared exit trampoline did not recur.
The remaining failure came from the two-process scheduler benchmark gate
being applied to a short-lived Linux ABI test process.

## FIX2 source change

`create_linux_test_process` and `create_linux_l2b_test_process` now set
`requires_scheduler_service = false` within the same process-manager
transaction that creates each process. This occurs before the process is
published to the scheduler. The benchmark's two intended native workloads
retain the default `true` setting.

This exemption only removes the unrelated benchmark-service requirement.
It does not bypass Linux syscall checks, process exit, address-space
destruction, termination, or reaping.

## Acceptance required on the Fedora host

Run the supplied `bash build-linux-l2-b.sh` workflow. Confirm:

- The L2-A regression marker remains present.
- PID 12 exits and is reaped without a fatal scheduler-service rejection.
- The L2-B parent reaches its failed-`execve` preservation test.
- The child image replacement marker appears.
- The final script reports `AERA Linux ABI L2-B ACCEPTED in QEMU.`

This archive contains source changes only. No compilation or QEMU run was
performed while preparing FIX2.
