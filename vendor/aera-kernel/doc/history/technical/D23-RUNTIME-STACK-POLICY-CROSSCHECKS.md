# D23-K — Complete runtime stack-policy cross-checks

D23-K strengthens the D23-J live stack-guard policy.

## Runtime policy

`gdt::validate_runtime_stack_guards()` now verifies:

- Current CPU RSP0 low/high canaries.
- Current CPU double-fault IST1 low/high canaries.
- Current CPU idle-stack low/high canaries.
- A nonzero TSS.RSP0 is 16-byte aligned.
- TSS.RSP0 agrees with `CpuLocal.kernel_stack_top`, the active kernel-stack mirror.
- A nonzero TSS.IST1 is aligned and exactly matches the guarded IST stack top.

The policy is called from the common exception/IRQ dispatcher and before a
TSS.RSP0 stack switch, so the added pointer checks are exercised on live paths.

## Self-test coverage

The GDT self-test deliberately corrupts and restores both guard boundaries on
RSP0, IST1 and idle stacks. For each corruption it invokes the same runtime
policy function used by interrupt entry and requires rejection. It then checks
that policy validation succeeds after all sentinels are restored.

D23-H already tested idle canary detection locally. D23-K closes the test gap
where idle canaries were not injected through the unified D23-J policy.

## Expected diagnostic

```text
[CPU] PASS: Runtime stack policy rejects RSP0, IST1 and idle-stack guard corruption; TSS.RSP0 alignment and CPU-local active-stack agreement verified.
```

## Constraints

- Software canaries are not hardware guard pages.
- Validation occurs at explicit stack-switch and common interrupt/exception
  boundaries; it cannot prevent every possible overflow.
- The implementation remains single-vCPU; keep QEMU at `-smp 1`.
- AP startup, per-CPU scheduler queues, IPI handling and remote TLB shootdown
  remain outside this milestone.
- Build and QEMU verification must be performed on the Fedora host.
