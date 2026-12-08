# D23-B — GS base and current-CPU access

## Objective

Replace the D23-A single-core atomic pointer lookup with a direct x86-64 GS-relative lookup, without introducing AP startup or an incomplete privilege-transition protocol.

## Layout and access

`CpuLocal.self_pointer` is the first field in the `#[repr(C, align(64))]` record and is therefore at offset zero. The BSP initializes it to the record's static address. After loading the GDT/TSS, `cpu::install_gs_base()` writes that address to `IA32_GS_BASE`; `cpu::current()` then reads `GS:[0]`. A static pointer remains available only before installation. Synchronization self-tests run after installation, exercising the GS-selected path.

## Privilege and interrupt-entry policy

This implementation intentionally does not use `SWAPGS`. `IA32_GS_BASE` remains the kernel CpuLocal address at CPL0 and CPL3. The record is mapped supervisor-only, WRMSR is privileged, and CR4.FSGSBASE is explicitly cleared so user code cannot change either FS/GS base using FSGSBASE instructions. User GS is reserved; future user TLS must use FS. Since the kernel GS base is already active when an interrupt, exception, or INT 0x80 arrives from Ring 3, the existing entry stubs need no GS transition in this milestone.

This policy is chosen to avoid the NMI-sensitive window around SWAPGS. It is not a substitute for a future user-configurable GS ABI. Before enabling FSGSBASE or exposing user GS customization, AERA must implement and validate a paranoid/NMI-safe SWAPGS protocol across all entry and return paths.

## Boot order

1. `cpu::init_bsp()` initializes and publishes the BSP record while IF is clear.
2. GDT/TSS setup completes.
3. `cpu::install_gs_base()` clears CR4.FSGSBASE, writes IA32_GS_BASE and IA32_KERNEL_GS_BASE, and verifies readback.
4. `cpu::gs_self_test()` verifies the GS-relative self pointer and CPU identity.
5. `sync::self_test()` runs after installation so preemption-depth and lock-rank state are accessed through GS.
6. Interrupts remain disabled through the remainder of boot setup as before.

## Validation required on Fedora/QEMU

Expected new diagnostics:

```text
[CPU] PASS: GS-based CPU-local selection verified; user GS override disabled and SWAPGS intentionally unused.
[SYNC] PASS: Nested preemption guards, IRQ-state restoration, lock ownership and lock-order checks verified.
```

The full D22-B through D22-F, VM, GPU, APIC, Ring-3 and idle regression suite must also pass. Keep QEMU at `-smp 1`.

## Explicit limitations

- BSP only; no AP initialization or concurrent publication.
- No `SWAPGS`, user GS base, or FSGSBASE support.
- No AP startup or concurrent CPU publication. D23-C subsequently added per-CPU GDT/TSS and interrupt nesting; D23-D added per-CPU interrupt XSTATE scratch; D23-E migrates current execution-owner and active-stack tracking only. The scheduler tables, process manager, timer and device registries are still not SMP-safe.
- No cross-core lock or SMP safety claim.
- No compilation or runtime claim from the assistant environment; target Fedora build and QEMU evidence are required.


## D23-B runtime acceptance

The user's Fedora 45/QEMU run `qemu-20261125-105254.log` confirms the GS
selection diagnostic and synchronization self-test. D22-B through D22-F,
VM/HHDM, address-space, TheLevel/CopperList, VirtIO-GPU, APIC, Ring-3 scheduler,
sleep and idle regressions also pass. The kernel reaches permanent idle with
zero timer-preemption failures. The AHCI no-ready-disk diagnostic is expected
for this QEMU configuration.
