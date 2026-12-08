# AERA D21 — Interrupt Infrastructure and Preemptive Scheduling

Status: D21-A/B IRQ0 and PIT source implementation prepared; build/runtime verification pending. D21-C through D21-F remain unimplemented.

This plan is normative for D21. It is deliberately staged so AERA can bring up a reliable timer and safe Ring-3 preemption before adopting ACPI/APIC routing or kernel-mode preemption.

## 1. Current baseline

The D20 QEMU log supplied on 2026-11-24 reports:
- CPU exception handlers and `int 0x80` syscall entry are installed.
- The boot log explicitly reports hardware interrupts disabled.
- The scheduler is cooperative round-robin.
- Process switching already saves/restores an interrupt frame, activates the selected CR3, and updates TSS.RSP0.
- D20 graphics resource and TheLevel/CopperList tests pass on the paths exercised.
- AHCI discovery finds `8086:2922`, but no ready SATA ATA disk is found.

D21 must preserve these verified paths.

## 2. Design constraints

- x86-64, `no_std`, no heap allocation in hard interrupt context.
- Initially single-core scheduling; no SMP claims.
- First preempt Ring-3 only. Kernel-mode IRQs set a deferred-reschedule flag and return to the interrupted kernel context.
- Preserve all GPRs and the full user IRET frame.
- Keep cooperative `Yield` and `Exit`.
- Do not reclaim a process kernel stack while an interrupt frame can still reference it.
- Do not switch CR3 or TSS.RSP0 until the next frame and stack ownership are validated.
- Do not introduce async GPU operations during first preemption bring-up.

## 3. Vector and controller map

Reserve exception vectors 0–31, syscall vector 0x80, and a dedicated hardware IRQ range beginning at 0x20. The exact vector assignments must be centralized in one module and asserted not to overlap. PIC IRQ0 maps to vector 0x20 after remapping; future APIC vectors use the same reserved range but a separate controller backend.

For each IRQ: identify source, mask state, handler, and EOI owner. Spurious IRQ7/IRQ15 handling must follow 8259 rules. Never issue both PIC and LAPIC EOI for one interrupt.

## 4. Phased implementation

### D21-A — Interrupt substrate
- [Source prepared] Add the normalized no-error-code IRQ0 stub and a dedicated vector-0x20 dispatch branch.
- [Source prepared] Remap the PIC to 0x20/0x28, unmask only master IRQ0, and keep slave IRQs masked.
- [Source prepared] Acknowledge IRQ0 exactly once and return the same saved frame.
- [Not yet implemented] General fixed-table IRQ registration, spurious IRQ7/IRQ15 handling, and a software-trigger/EOI test. These are not required by the currently unmasked IRQ0-only path, but remain part of hardening.
- [Runtime pending] Verify IRQ delivery and EOI in QEMU.

### D21-B — PIT clock
- [Source prepared] Program PIT channel 0 in mode 2 at approximately 100 Hz using divisor 11931.
- [Source prepared] Track monotonic ticks with an atomic counter; no logging or allocation in the IRQ path.
- [Source prepared] Acknowledge IRQ0 exactly once.
- [Source prepared] Report a sampled tick total at the final Ring-3 exception diagnostic.
- [Runtime pending] Confirm non-zero tick count and measure drift/granularity in QEMU.

### D21-C — Ring-3 timer preemption
- Refactor process switching into one validated frame-switch primitive shared by cooperative yield and timer preemption.
- For CPL3 timer frames: validate the frame lies on the current process's kernel stack; save it; select next Ready; deactivate current address space; activate next address space; update TSS.RSP0; return next frame.
- For CPL0 timer frames: set `need_reschedule`, EOI, and return the same frame. Reschedule only at a safe user-return boundary.
- Do not overwrite RAX on timer preemption.
- Add two CPU-bound user tasks that never call Yield and prove both advance.

### D21-D — Scheduler accounting
- Fixed-priority round-robin with configurable quantum.
- Explicit Ready/Running/Blocked/Terminated transitions.
- Tick-based quantum accounting and idle path.
- No dynamic allocations in scheduler/IRQ path.
- Add starvation and fairness tests.

### D21-E — ACPI/APIC
- Parse RSDP and MADT using a bounded physical mapper over HHDM.
- Validate signatures, lengths, checksums, entry bounds, and MMIO ranges.
- Discover LAPIC address, IOAPICs, processor IDs, and interrupt source overrides.
- Enable LAPIC only after readback and safe mapping.
- Route timer through LAPIC once calibrated; retain PIT/PIC fallback.
- Validate EOI and interrupt polarity/trigger overrides.

### D21-F — Sleep/wakeup foundation
- Add monotonic deadline queue with bounded capacity.
- Add race-safe Blocked state and wakeup.
- Test equal deadlines, wrap-safe comparisons, cancellation, and process exit while blocked.
- Only then expose a user Sleep syscall.

## 5. Crate strategy

Evaluate before adding:
- `acpi`: ACPI table parsing; mapper and bounds checks remain AERA-owned.
- `x86_64`: CPU register and descriptor helpers selectively; do not replace the proven custom VM implementation.
- `raw-cpuid`: feature discovery if it reduces duplicated unsafe code.
- `pic8259`: optional PIC abstraction; current local `pic.rs` may remain smaller.
- `spin`: only with a documented interrupt-safe locking strategy.
- `heapless`: optional bounded queues if a fixed-capacity wait queue is needed.

Do not add `std`-requiring crates, crates that assume a bootloader/API AERA does not use, or a crate solely to save trivial code. Pin dependencies and validate MSRV, target support, features, and transitive dependencies.

## 6. Test matrix

| Test | Pass condition |
|---|---|
| Exception regression | Existing vectors and page-fault recovery unchanged |
| IRQ routing | IRQ0 dispatches on the assigned vector |
| EOI | Exactly one correct EOI per delivered interrupt |
| Tick monotonicity | Tick count advances and never regresses |
| IRQ boundedness | No allocation, blocking, or unbounded work |
| CPL0 timer | Returns same frame; only marks deferred reschedule |
| CPL3 preemption | Two no-yield tasks both make progress |
| Context integrity | GPRs, RIP, RSP, RFLAGS survive preemption |
| Address-space integrity | CR3 and TSS.RSP0 match selected process |
| Lifecycle | Exit/reap cannot free a live interrupt frame stack |
| Legacy yield | Existing cooperative scheduler test remains green |
| Fallback | PIC/PIT path works without ACPI/APIC |
| APIC | MADT route, LAPIC timer, and EOI tests pass |

## 7. Release gate

D21 is not complete until the full test matrix passes in QEMU and the README records the exact build command, QEMU configuration, serial output, and any limitations. Physical hardware validation follows separately. The plan being complete does not mean D21 implementation is complete.

## Implementation status update — 2026-11-25

- D21-D per-process timer accounting is runtime-verified by the supplied Fedora/QEMU log: 6,511 PIT ticks, 1,301 timer switches, zero failures, and both Ring-3 processes timer-serviced.
- D21-E source now requests Limine base revision 2 (matching the bundled Limine 8.7.0 protocol), treats the RSDP response as HHDM virtual, and falls back to the EFI System Table configuration table when the direct RSDP response is absent. Runtime APIC activation is still pending.
- D21-F source adds the `SleepTicks` syscall, per-process deadlines, bounded IRQ wakeup scan, and a Ring-3 ten-tick sleep/resume probe. It returns `EWOULDBLOCK` when no other process is Ready because the idle context is not yet implemented.
- D21-E/F remain uncompiled and unverified until the next Fedora 45 build/QEMU run.


### 2026-11-25 source follow-up — APIC MMIO U/S handling

Latest runtime evidence reaches APIC MMIO setup but falls back on `Missing or user-accessible PML4 entry`. The follow-up source hardens all present upper-half PML4 entries to supervisor-only before capturing the kernel root and evaluates effective U/S permission correctly in the 4 KiB unmap walker. This is a source correction only; APIC route activation still requires QEMU confirmation. The same pasted output ends at first Ring-3 entry, so D21-F timed sleep/wakeup remains unverified.
