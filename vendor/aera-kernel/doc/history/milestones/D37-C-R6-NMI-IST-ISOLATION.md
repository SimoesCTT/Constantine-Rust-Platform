# D37-C-R6 — Dedicated NMI IST2 isolation

## Status

**Source implementation prepared; Fedora 45 build and QEMU acceptance pending.** This record describes the changes in the source archive only. It does not claim that the kernel has compiled, booted, or received a real NMI after this update.

## Scope

Prevent an NMI from entering the shared interrupt prologue while that prologue is changing per-CPU FPU scratch bookkeeping. Keep AERA's existing exception/IRQ path, scheduler, native syscall ABI, and double-fault handling unchanged.

## Changes

- Added a separately guarded 16 KiB NMI stack for every logical CPU.
- Added `set_nmi_stack()` and `set_nmi_stack_for()` to publish each CPU's stack top in TSS.IST2 before `LTR`.
- BSP and AP bootstrap now configure IST1 (double fault) and IST2 (NMI) before loading their GDT/TSS.
- Added a dedicated `isr_nmi` assembly entry. It performs only `iretq`; it does not enter `isr_common`, access GS, save/restore FPU state, log, allocate, acquire locks, or invoke Rust.
- IDT vector 2 now targets `isr_nmi` with IST index 2. Vector 8 remains on IST1.
- Extended runtime guard validation, descriptor-storage checks, stack-layout/overlap checks, and corruption probes to include NMI stacks.
- Extended IDTR validation to verify the vector-2 handler/IST2 contract and preserve vector 8's IST1 contract.

## Safety boundary

This is intentionally a minimal NMI containment/return path. It does not yet record NMI events or perform recovery work. NMI is blocked by the processor until `iretq` completes; the handler must remain short and must not be expanded to call ordinary Rust code without a separately designed NMI-safe protocol.

The early AP and post-LGDT/pre-LTR transition IDTs install the same assembly-only NMI return stub with IST=0, so NMI remains safe before a private TSS exists. Once LTR has loaded the TSS, the full IDT replaces vector 2 with the IST2-backed gate.

## Required Fedora 45 verification

From the workspace root:

```bash
cargo fmt --all -- --check
cargo check --workspace
cargo test --workspace
cargo build --release --target x86_64-unknown-none
```

Then run the existing D37-C-R5 QEMU serial/debugcon acceptance and regression scripts. Finally, arrange a real NMI delivery to the BSP and each online AP (for example through a controlled QEMU monitor/debugger NMI injection when the test setup supports it). Confirm the CPU returns to the interrupted context, the NMI stack canaries remain intact, and ordinary interrupt/FPU/scheduler tests still pass.

A normal boot with no NMI source does **not** prove NMI entry/return correctness. Do not mark this milestone accepted until actual NMI delivery has been observed and recorded.
