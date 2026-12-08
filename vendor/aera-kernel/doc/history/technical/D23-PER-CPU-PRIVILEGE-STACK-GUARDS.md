# D23-I — Guarded per-CPU RSP0 and double-fault IST stacks

## Scope

D23-I applies the D23-H software-canary layout to both per-CPU privileged stack
classes managed by `gdt.rs`: the bootstrap CPL3-to-CPL0 entry stack (TSS.RSP0)
and the dedicated double-fault IST1 stack. Each has a 16 KiB usable region,
16-byte alignment, two low canary words and two high canary words. The canary
regions are outside the usable stack bounds.

## Implementation

- `GuardedStack` owns the canaries and byte array; `bounds()` exposes only the
  usable bytes, while `storage_bounds()` includes both canary regions.
- RSP0 and IST1 stack-top selection returns zero for a damaged guard; initial
  GDT/TSS setup halts rather than loading a damaged stack.
- The self-test validates all eight statically reserved CPU slots, alignment,
  usable size, guard layout, canary values and cross-class/cross-CPU non-overlap.
- The live BSP TSS.RSP0 mirror and packed TSS fields are checked against the
  bootstrap RSP0 top; IST1 is checked against its own usable top.
- Boot-time fault injection corrupts and restores each low/high canary on both
  BSP stack classes. This runs before normal interrupt operation with IF clear.

## Acceptance

Expected diagnostic:

```text
[CPU] PASS: Per-CPU RSP0 and double-fault IST stacks are distinct, aligned and guard-protected; low/high canary detection verified.
```

The complete D22-B through D22-F and D23-A through D23-H regression suite must
remain green, and the run must reach permanent kernel idle.

## Limits

These are software canaries, not hardware guard pages. They do not stop an
overflow at the point of access, and detection depends on later validation.
Only the BSP GDT/TSS is loaded. AP startup, SMP scheduling, remote wakeups,
IPI/TLB shootdown, per-CPU device queues and cross-core locking are out of scope.
Keep QEMU at `-smp 1`. Source implementation is not runtime verified until the
user's Fedora/QEMU log contains the expected diagnostic and full regressions.
