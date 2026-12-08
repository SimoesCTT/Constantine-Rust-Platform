# D23-C — Per-CPU interrupt-entry and TSS/RSP0 ownership

## Objective

Build the next single-vCPU-safe layer for future AP initialization: private
GDT/TSS state, private privilege-transition and double-fault stacks, CPU-local
RSP0 tracking, and balanced common-entry nesting diagnostics. This milestone
does not start APs or claim SMP readiness.

## Implementation

- `gdt.rs` now has a fixed-capacity GDT/TSS array indexed by the logical CPU ID.
  Each CPU slot has its own TSS descriptor and TSS object.
- Every CPU slot reserves a dedicated 16 KiB RSP0 bootstrap stack and a separate
  16 KiB IST1 double-fault stack. The BSP loads only its own GDT/TSS.
- `set_ring0_stack_top()` updates the executing CPU's TSS.RSP0 and the
  `CpuLocal.kernel_stack_top` mirror while local maskable interrupts are
  disabled, restoring the prior IF state afterward. Existing process and idle
  context switches continue to select the correct kernel stack.
- `ring0_stack_top()` reads the current CPU-local RSP0 mirror. Stack-range
  validation is CPU-indexed and refers to that CPU's dedicated bootstrap stack.
- The common IDT dispatcher enters a CPU-local nesting counter before FPU
  save/dispatch and leaves it through an RAII guard on normal return. A maximum
  observed depth is retained for diagnostics. Underflow/overflow is fatal.
  The counter covers the shared exception/IRQ/syscall dispatcher; it is not a
  claim that maskable interrupts are nested while an interrupt gate has IF=0.
- Boot self-tests validate the BSP's RSP0 range, IST1 stack, and a synthetic
  two-level nesting/unwind sequence.

## Runtime verification

The user's Fedora 45/QEMU run `qemu-20261125-125111.log` reports both
expected diagnostics exactly:

```text
[CPU] PASS: Per-CPU GDT/TSS and dedicated 16 KiB RSP0 stack ownership verified.
[CPU] PASS: Per-CPU interrupt-entry nesting and balanced exit accounting verified.
```

The same run retains the D22-B through D22-F, VM/address-space, GPU, APIC,
Ring-3 scheduling, FPU/AVX and idle acceptance results. It records 8,065 PIT
ticks, 1,590 Ring-3 timer-driven switches, zero preemption failures and service
to both processes, then enters permanent kernel idle. AHCI finds the controller
but no ready SATA ATA disk. D23-C is runtime accepted on the user's machine.

## Explicit boundaries

- Only logical CPU 0 is initialized, and only its GDT/TSS is loaded. The other
  fixed slots are storage reservations for a later AP bring-up milestone.
- The IDT, scheduler, process manager, APIC timer state, and device/resource
  registries are still shared/global. D23-D subsequently moves interrupt FPU
  scratch and the restore selector into each `CpuLocal`; that alone does not
  make the remaining subsystems safe for concurrent CPUs.
- No AP trampoline, INIT/SIPI sequence, per-CPU interrupt controller routing,
  TLB shootdown, cross-core lock, or SMP scheduler exists yet.
- Keep QEMU at `-smp 1`. Do not increase vCPU count until AP startup and the
  remaining global-state migration are separately implemented and verified.
- The assistant environment cannot run Cargo/rustc/QEMU; the runtime result
  above is from the user's Fedora 45 machine.

## Expected boot diagnostics

```text
[CPU] PASS: Per-CPU GDT/TSS and dedicated 16 KiB RSP0 stack ownership verified.
[CPU] PASS: Per-CPU interrupt-entry nesting and balanced exit accounting verified.
```

The complete D22-B through D22-F and D23-A/B regression suite must remain green.
