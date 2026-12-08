# D24-B — Controlled single application-processor bootstrap

**Status:** D24-B accepted by the user-supplied 2026-11-26 04:38:18 integrated two-vCPU run. This document preserves the original D24-B design record; D24-C adds the narrowly scoped fixed-IPI receive path.

## Entry criteria and scope

D24-A is runtime verified in its one-vCPU read-only topology-discovery configuration. The user's `qemu-20261126-005739.log` records the complete single-vCPU regression, GPU test-pattern submission, and permanent BSP idle. D24-B is a controlled two-vCPU test: exactly one BSP and one AP. It does not enable general SMP scheduling.

## Startup transport

Limine owns the low-level AP release protocol and supplies the parked AP with its x86-64 execution environment, temporary stack, and SMP information record. AERA publishes `aera_ap_entry` through the selected AP's `goto_address`. AERA does not implement a real-mode trampoline or manual INIT-SIPI-SIPI sequence. The Limine SMP request selects xAPIC mode; the implementation rejects unsupported response flags and APIC IDs above 255.

The AP assembly entry writes byte `A` to I/O port `0xE9` before loading its fatal-only early IDT. This is an independent debugcon marker proving that the AP reached the published entry point. The assembly establishes the x86-64 x87/SSE control prerequisites and aligns the temporary stack before calling Rust. The Rust entry writes `R` to port `0xE9` before examining the Limine record, distinguishing assembly entry from Rust entry.

## PCI configuration transaction correction

The R5 instrumentation inserted serial logging between the CF8 address write and CFC data write. R7 removes that split sequence. Both PCI configuration reads and writes now perform their address/data operations in one `asm!` block, with no Rust or serial code between the port operations.

PCI Command updates use one dword write at configuration offset `0x04`. The lower 16 bits carry the new Command register value. The upper 16 bits are explicitly zero, so PCI Status write-one-to-clear bits are not echoed back. `write_command_register()` centralizes this rule, and memory decode, bus-master enable, and bus-master disable use the same helper. Each operation reads back the Command register and validates the requested bit.

## AP lifecycle and initialization

The AP lifecycle is:

`Offline -> Starting -> Initializing -> Online`

The BSP reserves logical slot 1 before publishing the Limine entry point. Publication writes `extra_argument=1`, applies SeqCst compiler and CPU fences, converts the assembly function pointer through `*const ()` to `usize`, performs a SeqCst atomic store to `goto_address`, and fences again.

The AP then:

1. Verifies the permanent kernel CR3 and its CPUID APIC identity.
2. Initializes its private `CpuLocal` record without using the BSP fallback.
3. Applies the BSP's immutable x87/SSE/AVX/XSAVE policy and verifies support.
4. Configures its private double-fault IST stack and GDT/TSS.
5. Installs its own IA32_GS_BASE after loading its GDT.
6. Loads AERA's shared immutable IDT and initializes its local xAPIC state.
7. Loads the shared IDT and verifies the AP's loaded IDTR.
8. Validates its live TSS descriptor, RSP0/IST guards, and the complete
   published per-CPU GDT/TSS storage set.
9. Switches to its own guarded 16 KiB AERA idle stack.
10. Reads RSP on that stack, verifies it lies inside the AP's private stack
    bounds, rechecks both canaries, and only then publishes `Online`.

The BSP wait loop reports the AP lifecycle and aggregate online count periodically. If the AP does not become Online before the bounded wait expires, the BSP emits an explicit timeout containing the last observed lifecycle state and online count. An AP that reports Failed is reported distinctly from a timeout.

## Scheduler and device boundary

At the accepted D24-B boundary, the AP ran with IF clear in a permanent `cli; hlt` loop. D24-C supersedes only that idle-loop detail: the AP now enables maskable interrupts and accepts one dedicated fixed IPI vector. It still receives no timer interrupts, executes no process or kernel worker, and does not touch shared scheduler queues, GPU resources, storage, or general kernel synchronization clients. The BSP remains the only scheduler CPU. D24-C does not add remote scheduling, TLB shootdowns, migration, work stealing, hotplug, or concurrent device ownership.

## Regression and acceptance

Run QEMU with exactly two vCPUs. The same boot must pass all previously accepted checks, including D23-N, D23-O, memory protection and page-fault recovery, address-space/CR3 switching, TheLevel/CopperList, VirtIO-GPU recovery and presentation, Ring-3 and kernel-thread scheduling, synchronization, and permanent BSP idle. The QEMU display must visibly show the existing checkerboard/test pattern.

Required serial markers include:

```text
[SMP-D24A] PASS: Limine and ACPI MADT processor inventories agree; 2 CPU(s), ...
[PCI-D24B-R7] Atomic CF8+CFC dword write returned.
[PCI-D24B-R7] Command readback=0x0003.
[VIRTIO] PCI bus mastering confirmed disabled before DMA setup.
[SMP-D24B-TRACE] AP entry point published; waiting for lifecycle transition.
[SMP-D24B] Confirmed online: logical_id=1 APIC ID=... private idle stack active
[SMP-D24B] PASS: exactly one AP initialized and parked on its private guarded idle stack; scheduler remains BSP-only.
[SMP-D24B] PASS: BSP/AP lifecycle, distinct identities, private GDT/TSS/IDT and idle-stack audits, and online count verified.
[SCHED] Entering permanent kernel idle context.
```

The separate debugcon log begins with `K` at BSP `kmain`, before COM1 setup. During the GPU's PCI bus-master shutdown, the BSP emits `P` (function entered), `R` (Command read returned), `W` (immediately before the atomic dword write), `w` (write helper returned), `V` (before readback), and `v` (readback returned). These are single-byte writes to port `0xE9`, independent of COM1. No debugcon output or Rust code is placed between the CF8 and CFC port operations. If AP startup is reached, `A` marks AP assembly entry before `LIDT` and `R` marks AP Rust entry; note that `R` can therefore appear twice in a complete trace (PCI read-return marker and AP Rust marker). The expected full byte sequence prefix is `KPRWwVv`, followed later by `A` and AP `R`. Run `./scripts/inspect-d24-b-pci-debugcon.sh logs/debugcon-<timestamp>.log` to classify the PCI boundary.
The early fatal-only IDT is prepared by the BSP but loaded only by the AP entry
stub; the BSP keeps its existing IDT until the normal AERA IDT is installed.
The AP transition IDT uses no IST before `LTR`, avoiding dependence on a TSS
that is not yet active. If only `A` appears, Limine reached AERA's AP assembly entry but Rust entry was not observed. If both appear but Online is absent, inspect the serial lifecycle and timeout messages for the failing initialization stage.

Build the ISO and launch the controlled two-vCPU run from the project root:

```bash
./scripts/mkiso.sh
./run-qemu.sh
```

After QEMU exits, run:

```bash
./scripts/verify-d24-b.sh
```

The assistant environment has no Cargo, rustc, or QEMU executable. The later user-supplied 04:38:18 two-vCPU run completed the full regression, graphics presentation, AP lifecycle and guarded idle-stack checks, BSP-only scheduler boundary, and permanent BSP idle. D24-B is accepted. The R8-era verifier and PCI debugcon sequence above are historical; use `scripts/verify-d24-c.sh` for the current D24-C acceptance test.


## D24-B integrated acceptance record

The user-supplied 2026-11-26 04:38:18 two-vCPU run showed the AP bootstrap
sequence `123456789abcdX`, AP Online publication, the per-CPU GDT/TSS/IDT and
private idle-stack audits, all GPU/CopperList tests, both Ring-3 processes,
1,315 timer-driven switches with zero preemption failures, and permanent BSP
kernel idle. This accepted run is the baseline for D24-C.

Evidence files for the accepted run: `qemu-20261126-043818(1).log` and `debugcon-20261126-043818.log`.
