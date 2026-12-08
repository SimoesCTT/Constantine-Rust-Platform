# D25 — Multi-AP execution (runtime accepted)

**Runtime evidence:** user-provided Fedora 45/QEMU run originally named
`qemu-20261126-180449.log` with four configured vCPUs; archived in this source
snapshot as `logs/baseline-d25-qemu-20261126-180449.log`, with independent
debugcon capture `logs/baseline-d25-debugcon-20261126-180449.log`. The
`baseline-d25-` prefix protects the accepted evidence from the QEMU launcher’s
routine cleanup of prior `qemu-*.log` and `debugcon-*.log` files.

D25 preserves the complete D24 two-CPU regression first. AP2 and AP3 are
released through the Limine handoff before the global HHDM NX commit, move onto
their own guarded AERA idle stacks, and remain `Initializing` until the D25
admission point. After the D24 regression, the BSP admits them Online.

The accepted run records:

- Four CPUs discovered and matched between Limine and the ACPI MADT.
- AP1 Online through the established D24-B path.
- AP2 and AP3 at private AERA idle-stack stage 10 before HHDM NX; stage 11
  after their local TLB flush; stage 12 after Online admission.
- Global HHDM NX committed after all APs left Limine's parked bootstrap.
- Exactly three APs receive the targeted wakeup IPI and reach the READY barrier.
- Three independent CPU-indexed arithmetic workloads complete with correct
  APIC identities, stack bounds and guard integrity.
- D24-D through D24-K, D24-M and D24-N pass in the same run.
- Ring-3 and kernel-thread scheduler regressions complete; 1,306 timer-driven
  process switches and zero timer-preemption failures; permanent BSP idle.

**Scope:** four-vCPU AP execution and independent AP work dispatch. D25 does
not introduce a general SMP scheduler; Ring-3 and legacy kernel-thread
scheduling remain BSP-only.
