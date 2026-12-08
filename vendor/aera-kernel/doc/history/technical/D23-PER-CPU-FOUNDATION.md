# D23 — Per-CPU execution and synchronization foundation

## D23-A: CPU-local data substrate

**Status:** runtime verified by the user's Fedora 45/QEMU run on 2026-11-25.

### Objective

Create a bounded, explicit CPU-local state layout and remove the first two
single-core synchronization globals without starting application processors or
changing the established one-vCPU runtime.

### Implementation

`kernel/src/cpu.rs` defines:

- `MAX_CPUS = 8` and a statically allocated array of `CpuLocal` records.
- A 64-byte-aligned record containing logical CPU ID, initial APIC ID,
  initialization marker, preemption depth, held lock rank, interrupt nesting,
  current kernel-thread/process IDs, kernel stack top, FPU owner, and scheduler
  tick accounting.
- BSP initialization using CPUID leaf 1's initial APIC ID.
- A bounded `by_index()` lookup, `online_count()`, and `current()` accessor.
- A structural self-test requiring exactly one initialized/published CPU.

`kernel/src/sync.rs` reads and updates `preempt_depth` and
`held_lock_rank` in `cpu::current()`. IRQ-save lock acquisition, strictly
increasing lock ranks, nested preemption guards, and restoration of the caller's
IF state are otherwise unchanged.

### Runtime evidence

The user's `qemu-20261125-104317.log` reports:

```text
[CPU] BSP local record online: logical_id=0, APIC ID=0, online CPUs=1
[CPU] PASS: Fixed-capacity CPU-local registry and bootstrap identity verified; AP startup remains disabled.
[SYNC] PASS: Nested preemption guards, IRQ-state restoration, lock ownership and lock-order checks verified.
```

The complete D22-B through D22-F and broader memory, GPU, APIC, Ring-3
scheduler, sleep, and idle regression suite also passed. The kernel reached
permanent idle. This is user-supplied runtime evidence; the assistant did not
independently build or run QEMU.

### Deliberate non-goals

This is not SMP support. Only the BSP record is published. The following
remain global or single-core-owned and require later milestones:

- Process manager and process scheduler state.
- Kernel-thread table, run-state selection, wait queues, and completion queue.
- TSS/RSP0 and interrupt/exception stack ownership.
- FPU/XSTATE save/restore ownership and per-CPU hardware configuration.
- PIT/APIC timer state and interrupt nesting/accounting.
- Physical allocator, page-table mutation, TheLevel, capabilities, VirtIO-GPU,
  and other shared registries.

No AP startup, IPI protocol, per-CPU run queue, cross-core lock handoff, or
`-smp` change is included. QEMU must remain at `-smp 1`.

## D23-B: GS-based current-CPU selection

**Status:** runtime verified by the user's Fedora 45/QEMU run
`qemu-20261125-105254.log` on 2026-11-25.

### Implementation

- `CpuLocal.self_pointer` is the first field at offset zero.
- After GDT/TSS initialization, `cpu::install_gs_base()` clears
  `CR4.FSGSBASE`, writes the BSP record pointer to `IA32_GS_BASE`, sets
  `IA32_KERNEL_GS_BASE` to zero, and validates MSR/CR4 readback with IF clear.
- `cpu::current()` uses `GS:[0]` once the GS base is verified. The global
  pointer remains only as an early bootstrap fallback.
- The synchronization self-test now runs after GS installation and therefore
  exercises GS-relative CPU-local access.
- A boot self-test checks the GS self pointer and BSP logical/APIC identity.

### Privilege and interrupt-entry policy

D23-B intentionally does not use `SWAPGS`. The same kernel GS base remains
active in CPL0 and CPL3. The CpuLocal record is supervisor-only, WRMSR is
privileged, and CR4.FSGSBASE is cleared so Ring-3 code cannot use FSGSBASE
instructions to change the GS base. User GS is reserved by the AERA ABI; future
user TLS must use FS. Existing interrupt/exception/INT 0x80 entry stubs need no
GS transition because the kernel GS base is already active when an event
arrives from Ring 3.

This avoids the NMI-sensitive transition window around `SWAPGS`; it is not a
claim that user-configurable GS is supported. Before enabling FSGSBASE or
allowing user GS customization, AERA must implement and test a fully audited,
NMI-safe `SWAPGS` protocol across all entry and return paths.

### Acceptance checklist

- [x] GS-relative current-CPU accessor implemented.
- [x] BSP GS base installed after GDT/TSS setup.
- [x] CR4.FSGSBASE cleared and readback verified in source.
- [x] GS self-pointer and CPU identity self-test added.
- [x] Synchronization regression moved after GS installation.
- [x] User's Fedora 45 build and QEMU run report `[CPU] PASS: GS-based CPU-local selection verified`.
- [x] Full D22-B through D22-F regression remains green.
- [x] QEMU remains configured with one virtual CPU.

### Explicit limits

BSP only; no AP initialization or concurrent publication; no `SWAPGS`, user GS
base, or FSGSBASE support; no per-CPU TSS/RSP0, interrupt nesting, scheduler/FPU
ownership, process-manager migration, resource-registry migration, cross-core
locks, or SMP safety claim. `-smp 1` remains mandatory.

### Next step

After D23-B compiles and passes the full one-vCPU QEMU regression, continue with
CPU-local interrupt nesting and per-CPU TSS/RSP0 ownership. Do not start APs
until CPU-local scheduling, allocator/page-table locking, interrupt routing,
shared-device ownership, and cross-core synchronization are independently
implemented and tested, and the user explicitly approves multicore execution.


## D23-D: Per-CPU interrupt extended-state scratch

**Status:** runtime verified by the user's Fedora 45/QEMU run
`qemu-20261125-131530.log` on 2026-11-25.

The initial test found that nesting slot zero has an offset of zero and that
offset was mistakenly used to choose FXSAVE versus XSAVE. The save path now
reads `AERA_XSAVE_ENABLED`, matching the restore path. The run confirms the
four-level CPU-local scratch/GS restore diagnostic and the D22-C kernel-worker
timer-preemption/XSTATE regression. D22-B through D22-F and D23-A/B/C plus the
full VM, GPU, APIC, Ring-3, sleep and idle regression suite pass. It reaches
permanent idle with 7,437 PIT ticks, 1,464 Ring-3 timer switches and zero
preemption failures.

## D23-E: Per-CPU execution-owner and active-stack tracking

**Status:** source implemented; Fedora build and QEMU runtime pending.

`CpuLocal.current_process` and `current_kernel_thread` now represent the
exclusive active owner. Process-manager attach/detach publishes the PID;
kernel-thread scheduler transitions publish the TID. The process and thread
accessors cross-check their CPU-local identity against their existing fixed
tables. Kernel-thread transitions update the BSP TSS.RSP0 to the selected
worker/bootstrap stack, while process scheduler transitions update RSP0 to the
selected process stack. `CpuLocal.kernel_stack_top` remains the mirror maintained
by `gdt::set_ring0_stack_top`.

Boot, worker-stack, and return-to-bootstrap checks validate owner/stack tuples.
Process launch, yield, sleep, idle wake, timer preemption and exit paths also
validate their selected PID and stack after RSP0 installation. This does not
move the process manager or kernel-thread table into per-CPU storage and does
not establish SMP safety. Keep `-smp 1`; do not start APs.
