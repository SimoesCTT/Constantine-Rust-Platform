# D24-A — Read-only CPU topology discovery

## Scope

D24-A adds Limine SMP-response discovery and a bidirectional identity check
against the ACPI MADT. It validates the processor inventory visible to the
running kernel, including the BSP identity, processor UID/LAPIC ID pairs,
duplicate identities, response/record pointer alignment, CPU count and fixed
AERA CPU capacity.

## Explicit non-goals

D24-A does not write any Limine `goto_address`, release or execute an AP,
initialize AP-local GDT/TSS/GS/IDT/FPU state, change scheduler behavior, enable
CPU migration, or change PCI/VirtIO-GPU initialization. APs remain parked under
Limine control. x2APIC mode remains disabled.

## Integrated regression policy

D24-A must not trade away the existing working graphics and scheduler path.
The full-regression launcher is therefore fixed at one vCPU (`-smp 1`) for this
milestone. This gives a single-entry Limine/ACPI inventory (the BSP) and keeps
the complete D23-O regression, VirtIO-GPU checkerboard presentation, and
permanent-idle endpoint in the same acceptance boot.

Multi-vCPU inventory discovery is deferred. It must not be re-enabled by
setting an environment variable or by manually editing the launcher until the
two-vCPU regression issue is isolated and a complete boot can still reach the
checkerboard and permanent idle.

## Build and runtime test

The accepted run used the D24-A source revision, whose launcher was fixed at
one vCPU. The current D24-B source revision intentionally changes the launcher
to two vCPUs; use the D24-B instructions in
`doc/D24-B-SINGLE-AP-BOOTSTRAP.md` for the current tree.

The D24-A source-revision build/run sequence was:

```bash
cargo clean
./scripts/mkiso.sh
./run-qemu.sh
```

Expected topology marker (the BSP LAPIC ID is runtime-dependent):

```text
[SMP-D24A] PASS: Limine and ACPI MADT processor inventories agree; 1 CPU(s), BSP LAPIC ID=0. APs remain parked; no goto_address was written.
```

A successful D24-A run must also:

1. retain all previously accepted D23-O, D23-N and earlier regression PASS
   markers in the same boot;
2. initialize VirtIO-GPU successfully;
3. display the familiar checkerboard test image;
4. complete the remaining memory, address-space, process, scheduler,
   interrupt, graphics and synchronization regressions; and
5. reach `[SCHED] Entering permanent kernel idle context.`

A topology PASS by itself is not milestone acceptance.

## Two-vCPU diagnostic from 2026-11-26

The user's two-vCPU run reported ACPI MADT count 2 and Limine SMP count 2,
matched both processor UID/LAPIC ID pairs, and printed the D24-A topology PASS.
It then stopped after:

```text
[VIRTIO] PCI memory decoding enabled.
```

That run did not show checkerboard presentation or permanent idle and is
therefore a failed integrated test. The only deliberate launcher change from
the known-good baseline was increasing QEMU from one to two vCPUs. This
correlation justifies returning to the known-good one-vCPU setting for D24-A;
it does not prove that the vCPU count is the underlying GPU failure cause.

## Verification status

D24-A is runtime accepted for the one-vCPU read-only configuration based on
`qemu-20261126-005739.log`. This does not certify AP startup or multicore
execution; those are D24-B and later milestones.
