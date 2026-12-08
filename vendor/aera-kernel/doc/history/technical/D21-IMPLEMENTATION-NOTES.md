# D21 implementation notes — A/B/C source integration

## Current status

D21-A through D21-G are runtime-verified by the user's Fedora 45/QEMU runs. D21-G acceptance recorded 6,556 PIT ticks, 1,304 timer-driven switches, zero preemption failures, two timed sleeps/wakeups, one idle entry/IRQ wakeup, and all final scheduler/resource PASS messages. D21-H source-integrates per-process x87/MMX/SSE state preservation with FXSAVE/FXRSTOR; it is not yet compile- or runtime-verified and requires a fresh Fedora 45 build and QEMU acceptance.

## PIC/PIT interrupt path

- Legacy PIC remapped to master `0x20`, slave `0x28`; only master IRQ0 is unmasked.
- IDT vector `0x20` uses `isr32`, normalized through the common register-save/IRET path.
- PIT channel 0 mode 2, divisor `11931`, nominally 100 Hz (approximately 100.006 Hz).
- Each IRQ increments an `AtomicU64` tick counter and sends exactly one EOI through the active controller: LAPIC when xAPIC is active, or master PIC in fallback mode.
- Kernel mode remains non-preemptible. Initial Ring-3 contexts carry RFLAGS `0x202`; the interrupt gate clears IF while kernel dispatch runs.

## Ring-3 timer preemption

- Fixed quantum: five delivered PIT ticks (nominally 50 ms).
- At quantum expiry, the handler only considers a frame with CPL3 (`CS & 3 == 3`).
- The process manager is accessed through its existing non-waiting atomic borrow guard while IF is clear.
- The current frame must belong to the current process's permanent kernel stack.
- `save_context` copies all GPRs and user IRET state. Unlike cooperative `schedule_yield`, the timer path does **not** overwrite RAX.
- The current address space is deactivated, the process becomes Ready, the next Ready process becomes Running, TSS.RSP0 is updated, the next CR3 is activated, and the selected frame is returned to the common ISR restore path.
- If no other process is Ready, the same interrupted frame is returned unchanged.
- Both Ring-3 test payloads execute long CPU-bound loops and carry distinct XMM0/x87 markers. D21-H's assembly entry captures the 512-byte legacy FXSAVE image before Rust dispatch; the selected process image is restored immediately before IRETQ. Final cleanup reports PIT ticks, timer-driven switches, and failures.

## Important limits

- No kernel-mode preemption, SMP, priority scheduler, or load balancing. D21-F timed sleep/wakeup and D21-G's dedicated idle context are runtime-verified. xAPIC/IOAPIC PIT routing is runtime-verified on the QEMU single-core path.
- D21-H now saves/restores x87/MMX/SSE legacy state (FXSAVE 512-byte image, XMM0–XMM15 and MXCSR). AVX/AVX-512 are disabled until XSAVE/XRSTOR and XCR0 support exists. FS/GS base state, debug registers, PKRU, and other architectural thread state remain unsupported.
- The current address-space activation path validates the upper-half mapping before switching. It does not allocate or block, but it is more work than a minimal hard-IRQ handler; later scheduler hardening should move invariant checks out of the hot path where safe.
- A failed address-space/context transition halts the kernel rather than returning through a potentially inconsistent CR3/TSS state.

## AHCI / QEMU configuration clarification

The current `run-qemu.sh` command attaches OVMF and the boot ISO only. It does not attach a separate SATA disk image and does not pass through a host SSD. QEMU's chipset can expose an AHCI controller (`8086:2922`) even when no SATA device is attached. Thus `No ready SATA ATA disk found` is expected with this launcher; it is not a host SSD detection failure. To test AHCI, attach a virtual disk image to the QEMU SATA controller explicitly.

## Fedora 45 validation

From a fresh extraction:

```bash
cargo clean
cargo build --release --target x86_64-unknown-none
bash scripts/mkiso.sh
./run-qemu.sh
```

Required evidence in the final serial log:

```text
[TIMER] Delivered PIT ticks: <non-zero>
[SCHED] Timer-driven process switches: <non-zero>
[SCHED] Timer preemption failures: 0
[SCHED] PASS: Timer-driven Ring-3 preemption and round-robin scheduling verified.
```

Also require ACPI MADT discovery and APIC route activation (or a clearly logged PIC fallback), per-process scheduler accounting for both Ring-3 tasks, and the existing capability, PMM, paging, address-space, TheLevel, CopperList, VirtIO-GPU, syscall, process cleanup, and cooperative-yield checks to remain green. If the kernel halts before these lines, preserve the complete serial output; the first failure is the relevant one.


## D21-C runtime result and D21-D/E source update (2026-11-25)

### D21-C runtime result supplied by the user

The complete QEMU log reports:

- PIT ticks delivered: **6,557**
- Timer-driven process switches: **1,310**
- Timer-preemption failures: **0**
- Both Ring-3 processes complete their syscall, TheLevel, CopperList, and cleanup tests.

The setup diagnostic that previously said interrupts remained disabled was inaccurate: the kernel keeps IF clear while preparing the processes, but their initial IRET frames restore `RFLAGS.IF=1`. The timer counters and actual switches demonstrate IRQ delivery.

### D21-D source changes

- Added per-process `scheduler_ticks`, `scheduler_dispatches`, and `timer_preemptions` counters.
- IRQ0 charges one tick to the current Ring-3 process using the fixed process table. The path is single-core, bounded, allocation-free, and executes with IF clear.
- A process is counted as timer-serviced only if it has nonzero Ring-3 timer ticks, at least two dispatches, and at least one timer preemption.
- Final scheduler acceptance now requires both test processes to have received timer-driven service.
- Corrected the scheduler setup message to distinguish kernel setup with IF clear from Ring-3 execution with IRQs enabled.

This is measurable per-process service validation, not a proof of a general weighted-fair scheduler. The quantum remains fixed at five PIT ticks.

### D21-E source progress: ACPI MADT discovery and xAPIC/IOAPIC PIT routing

Added `kernel/src/acpi.rs` and the Limine RSDP request. The parser validates RSDP checksums, RSDT/XSDT and SDT checksums/lengths, and each MADT entry's bounds. It extracts the Local APIC address, first I/O APIC address and GSI base, IRQ0 source override/electrical flags, enabled processor count, and MADT flags. ACPI discovery failure is non-fatal and leaves PIC/PIT as the active path.

Added `kernel/src/apic.rs`: xAPIC feature/mode checks, UC MMIO mappings for the Local APIC and first I/O APIC, IA32_APIC_BASE enable/readback, IOAPIC redirection-range validation, IRQ0 polarity/trigger decoding, masking of unused IOAPIC pins, PIT IRQ0 routing to vector 0x20, LAPIC EOI, and a dedicated spurious vector handler that does not send EOI. The legacy PICs are masked only after the IOAPIC route is programmed; `timer::init` remaps/unmasks PIC IRQ0 only when APIC setup did not succeed.

**Scope limits:** x2APIC mode is rejected and falls back to PIC/PIT. Only the first MADT IOAPIC is used, and only PIT IRQ0 is routed. This does not implement SMP, APIC timer calibration, MSI/MSI-X, other device IRQs, or full interrupt-source management.

### Verification boundary

D21-C is runtime-verified by the user's supplied QEMU output. D21-D accounting and D21-E ACPI discovery are source-integrated only; they have not been compiled or run in this environment. The next Fedora/QEMU run should verify per-process lines of the form:

```text
[SCHED] PID <pid> accounting: ticks=<nonzero>, dispatches=<at least 2>, timer_preemptions=<nonzero>
[SCHED] Processes with timer service: 2 / 2
```

and ACPI/APIC routing:

```text
[ACPI] PASS: RSDP, root table and MADT topology validated; CPUs=<count>, MADT flags=<flags>, APIC routing not yet enabled.
[APIC] PASS: PIT IRQ0 routed through IOAPIC; LAPIC EOI active.
[TIMER] PIT configured at 100 Hz; IRQ0 delivered through IOAPIC vector 0x20.
```

The ACPI line above is emitted during discovery, before the APIC route is activated. A firmware without a usable RSDP/MADT, or a CPU in unsupported x2APIC mode, should produce an informational fallback message; PIC/PIT operation must remain intact.

### Remaining D21 work

- D21-I: the generic Ring-3 extended-state probes passed, but the supplied capture omits the FPU startup banner and therefore does not establish AVX mode. The 1 GiB HHDM demotion and APIC MMIO correction must pass a fresh Fedora/QEMU run.
- Future single-core context work: FS/GS base switching, debug-register state, and other architectural context not selected in XCR0.
- SMP remains deliberately deferred; the process-manager guard and FPU scratch/restore state are single-core, not SMP-safe. The QEMU launcher now uses `-smp 1`.


## Build correction: APIC active-state accessor (2026-11-25)

The initial D21-D/E package omitted `apic::using_apic()` even though `timer.rs`, `idt.rs`, `main.rs`, and `apic::eoi()` called it. Added the public accessor, implemented as an Acquire load of the existing `ACTIVE` atomic. It reports true only after APIC routing is committed; before that, the timer selects PIC remapping and the IDT sends PIC EOI. Removed the redundant module-level `#![no_std]` attribute from `pic.rs`.

Compilation has not been run in this environment because Cargo/rustc are unavailable. The user's next Fedora build is the required compiler verification.

## D21-D runtime evidence and D21-E/F source update (2026-11-25)

### D21-D runtime result

The user's supplied QEMU runtime log confirms the PIC/PIT path and per-process accounting:

- PID 11: 3,258 ticks, 653 dispatches, 651 timer preemptions.
- PID 12: 3,253 ticks, 653 dispatches, 650 timer preemptions.
- 6,511 total PIT ticks, 1,301 timer-driven process switches, zero preemption failures.
- Both processes received timer service (`2 / 2`).
- TheLevel, syscall, CopperList, and scheduler acceptance messages passed.

This does not confirm APIC operation. The log says MADT discovery was unavailable and the kernel retained PIC/PIT routing.

### D21-E Limine protocol correction

The bundled Limine executable identifies itself as version 8.7.0. The v8.x protocol supports base revision 2, and response pointers use HHDM semantics. The previous source requested base revision 0 and incorrectly converted the RSDP response address as though it were physical. The source now requests base revision 2, checks the bootloader's acceptance writeback, consumes the RSDP as an HHDM pointer, and continues to translate physical RSDT/XSDT/MADT addresses exactly once.

When the direct RSDP response is null, the source now tries the Limine EFI System Table response and scans at most 256 configuration-table entries for the ACPI 2.0 or ACPI 1.0 GUID. It validates the EFI table signature and bounds and normalizes the RSDP pointer before checksum validation. This fallback is source-integrated only. APIC routing remains unverified until QEMU confirms a validated MADT and IOAPIC route.

### D21-F deadline-based sleep/wakeup

The ABI adds `SleepTicks=13` and advances to ABI version 3. Each PCB now has a deadline and an armed flag. A successful sleep saves the complete interrupt context with `RAX=0`, blocks the current process, and dispatches another Ready process. IRQ0 scans the fixed PCB array and wakes any expired sleeper. The comparison is wrap-safe for the bounded sleep interval. Process teardown clears the sleep state.

The test Ring-3 payload requests a ten-tick sleep before its CPU-bound loop and traps with `UD2` if it resumes with a nonzero result. Runtime acceptance requires at least one successful sleep and one deadline wakeup. A sleep request with no other Ready process returns `EWOULDBLOCK`; there is no idle context yet. The scan is bounded and allocation-free, but this is a single-core implementation, not an SMP-safe wait queue.

### Current verification boundary

D21-D is runtime-verified. D21-E and D21-F are source-integrated and await Fedora 45 compilation and QEMU execution. The assistant environment has no Cargo/rustc, so no compile or runtime success is claimed for this update.


## D21-E follow-up — kernel-half U/S hardening for APIC MMIO (2026-11-25)

The latest supplied QEMU excerpt reports `[APIC] INFO: Missing or user-accessible PML4 entry; retaining PIC/PIT fallback.` APIC initialization reached the MMIO mapping path, so this is downstream of the earlier RSDP-null hypothesis: usable MADT APIC addresses were available to `apic::init()`. The pasted excerpt omits the ACPI discovery banner, so it does not identify whether Limine's direct RSDP response or the EFI configuration-table fallback supplied the table.

Root cause in the source path: `vm::map_mmio_4k()` removes the HHDM alias before installing a UC mapping. `unmap_4k_with_attributes()` rejected any U/S bit at any page-table level. That is stricter than x86-64 effective access semantics: user access is enabled only when U/S is set at every level. The kernel also relied on address-space cloning to clear upper-half PML4 U/S bits, without first hardening the boot-time root used by APIC mapping.

Correction in the follow-up source snapshot:

1. `enforce_kernel_half_supervisor()` clears U/S on all present upper-half PML4 entries, flushes TLB state when changed, and verifies the invariant before `capture_kernel_root()`.
2. `unmap_4k_with_attributes()` still requires present PML4/PDPT/PD/PT entries and rejects 1 GiB/2 MiB leaves, but evaluates user accessibility using the AND of all four U/S bits rather than rejecting a harmless U/S bit below a supervisor-only root.
3. The HHDM physical mapping is retained for supervisor access; only the upper-half user permission is hardened.

The latest pasted runtime ends at first Ring-3 entry. It has no sleep counters, per-process final accounting, or acceptance summary, so D21-F cannot be marked passed or failed from this excerpt. The launcher has no SATA disk attached; the AHCI no-disk message is expected.

**Verification:** source edits and archive contents checked; no Cargo/rustc available here. APIC route activation and D21-F sleep/wakeup remain pending a complete Fedora 45 build and QEMU run.


## D21-E APIC route initialization runtime result (2026-11-25)

The latest QEMU excerpt now reports:

- xAPIC enabled, Local APIC ID 0.
- IOAPIC version register `0x170020`, 24 redirection entries.
- PIT IRQ0 override routed from GSI 2 to vector `0x20`, destination Local APIC 0.
- APIC initialization reports `PASS`; PIT setup selects the IOAPIC route.

This verifies the PML4/MMIO correction at the APIC initialization layer. It does not, by itself, prove that PIT interrupts are being delivered repeatedly or that LAPIC EOI is functioning during Ring-3 scheduling: the supplied excerpt stops at the first process entry and omits all final tick/scheduler counters.

D21-F remains pending runtime verification. The current Ring-3 test is intentionally asymmetric: the ELF process is the CPU-bound peer, while the managed process executes `SleepTicks(10)` before its own CPU-bound loop. The excerpt contains no later output from which to determine whether the sleeper woke or whether the process suite completed.

The supplied launcher attaches OVMF and the ISO, VirtIO-GPU, but no SATA disk. The AHCI no-ready-disk diagnostic is expected for this launch configuration.


## D21-E/F follow-up — bounded IRQ-delivery probe (2026-11-25)

Inspection of the supplied `qemu-d21-ef-full.log` shows that the log ends at first Ring-3 entry, with no delivered tick totals or scheduler/sleep summaries. APIC route initialization is confirmed, but actual IRQ delivery after the route is unmasked is not demonstrated by this file.

The separate `qemu-d21-ef.log` contains a shell permission error. The archive metadata showed `run-qemu.sh` was mode 0644; the updated package marks it executable. The launcher also supports opt-in QEMU interrupt tracing with `AERA_QEMU_TRACE=1`.

A bounded `timer::verify_irq_delivery()` probe now runs in Ring 0 before Ring-3 entry. It enables IF, waits for three PIT ticks with a finite spin budget, disables IF, and emits a PASS/FAIL result. This directly distinguishes a route that merely initializes from one that actually delivers timer interrupts. The probe is allocation-free and does not invoke process preemption because the saved interrupt frames are CPL0.

D21-E route initialization: runtime verified. D21-E sustained timer delivery: awaiting the new probe. D21-F SleepTicks/wakeup and the complete Ring-3 suite: not yet runtime verified. No compile success is claimed; Cargo/rustc are unavailable in the assistant environment.


## D21-E/F runtime verification and D21-G implementation (2026-11-25)

### D21-E/F runtime evidence

The completed user QEMU log reports a validated EFI ACPI 2.0 RSDP fallback and MADT, xAPIC/IOAPIC initialization, PIT IRQ0 routed from GSI 2 to vector `0x20`, and a successful bounded Ring-0 three-tick delivery probe. The Ring-3 run then reports:

- PID 11: ticks 3277, dispatches 656, timer preemptions 654.
- PID 12: ticks 3285, dispatches 656, timer preemptions 654.
- 6565 delivered PIT ticks, 1308 timer-driven process switches, zero preemption failures, and timer service for 2/2 processes.
- Timed sleep calls 1 and deadline wakeups 1.
- TheLevel, syscall, CopperList, round-robin, and deadline sleep/wakeup PASS messages.

This upgrades D21-E actual IRQ delivery and D21-F sleep/wakeup from source-only to runtime verified. The trace-enabled serial file is an incomplete capture, but its QEMU debug trace records thousands of IRQ0 service events and Ring-3 vectors. Three vector-14 page faults at the deliberate VM fault-test addresses are expected test events; the trace contains no triple-fault record.

### D21-G dedicated idle context

Source changes:

1. Added a permanent 16 KiB kernel idle stack, separate from process and process-exit stacks.
2. Added a synthetic same-CPL interrupt frame that enters a minimal `sti; hlt; cli` idle loop. The same-CPL IRET path intentionally does not consume the frame's RSP/SS tail fields.
3. Changed `SleepTicks` so a process with no Ready peer is still blocked and its complete user context is saved; the kernel switches to the idle frame instead of returning `EWOULDBLOCK`.
4. Added the IRQ0 idle dispatch path. It scans the bounded PCB table after the wakeup scan, selects a Ready process only when no PID is current, sets TSS.RSP0, activates that process's CR3, and returns its Ring-3 frame.
5. Added idle-entry and idle-wakeup counters and acceptance output.
6. Extended the second Ring-3 test process with a second timed sleep after the ELF peer exits. This forces the no-runnable-process path; its return value is checked for zero. The expected aggregate syscall count changes from 21 to 22.
7. Process exit checks for armed blocked sleepers. If no Ready task remains but a timed sleeper is still armed, exit cleanup transitions to idle rather than prematurely declaring the test suite complete. The final test process exit transitions to the permanent idle loop rather than remaining in the process-exit cleanup halt loop.

Verification boundary: D21-G subsequently passed a clean user-side Fedora 45 build and QEMU run; the accepted counters and PASS messages are recorded below. Single-core only; no SMP-safe scheduler lock, extended-state support beyond the D21-H legacy FXSAVE model, FS/GS base switching, cancellation, or priority sleep queue is claimed.


## D21-G runtime acceptance (2026-11-24)

User-provided Fedora 45/QEMU run passed: timed sleep calls=2, deadline wakeups=2, idle entries=1, IRQ wakeups=1, PIT ticks=6556, timer switches=1304, preemption failures=0, and processes with timer service=2/2. The syscall summary was `(22, 2, 2, 2, 2, 3, 2, 1)`. TheLevel, syscall, CopperList, timer preemption, deadline wakeup, and no-runnable-process idle dispatch all printed PASS; execution reached the permanent kernel idle context.

## D21-H — FXSAVE/FXRSTOR context preservation (source-integrated; pending build/runtime)

The PCB now owns an aligned 512-byte FXSAVE image. `isr_common` saves the interrupted architectural FPU/SSE state before any Rust code and restores the selected task's image after dispatch, immediately before GPR restore/IRETQ. The direct `aera_resume_frame` path also restores the selected image. New processes copy a clean initial state captured after FNINIT and MXCSR=0x1f80. CPU setup requires x87/FXSR/SSE/SSE2, sets CR0.MP/NE, clears CR0.EM/TS, sets CR4.OSFXSR/OSXMMEXCPT, and clears CR4.OSXSAVE to make AVX-family instructions unavailable until XSAVE/XRSTOR is implemented.

The two Ring-3 probes retain distinct XMM0 and x87 values across timer preemption, SleepTicks and cooperative Yield. A test helper compares all four XMM0 lanes and the x87 value without destroying the tested registers. The payloads report `FPU/SSE context PASS` through their existing write call, so syscall aggregate totals remain unchanged. The managed-process helper is placed at `0x400240` to preserve the existing GPU scanout handle at `0x400200`; the ELF helper is at `0x400200`.

Scope is single-core and limited to x87/MMX/SSE legacy state (FXSAVE 512-byte image). AVX/AVX-512, XSAVE/XRSTOR/XCR0, FS/GS bases, debug registers and other extended state remain unsupported; kernel preemption and SMP remain disabled. This milestone is not accepted until a clean Fedora build and QEMU tests pass.


### D21-H runtime result and acceptance-counter correction (2026-11-24)

The user's QEMU run printed `FPU/SSE context PASS` for both PID 11 and PID 12. Both processes received 653 timer preemptions; the run also completed two timed sleeps/two wakeups and one idle entry/IRQ wakeup. This is positive runtime evidence for the FXSAVE/FXRSTOR test paths across timer preemption, sleep/wakeup and cooperative Yield.

The final aggregate syscall tuple was `(22, 0, 2, 2, 2, 3, 2, 1)` rather than `(22, 2, 2, 2, 2, 3, 2, 1)`. The D21-H payload extended its successful diagnostic write from 18 bytes to 39 bytes, but `WRITE_OK_COUNT` still counted only a return value of exactly 18. The syscall itself succeeded (`nr=7 result=39`) in both processes; this was a test-accounting bug, not a failed write. The output also incorrectly labeled TheLevel and CopperList as failed because all domains shared one aggregate `else` branch, despite resource baseline equality (`process_remaining=0`, `global_active=1`, `baseline=1`) and expected graphics totals `(1, 3, 2)`.

Correction: count any positive return from a successful `SYS_WRITE`, and report TheLevel, syscall, CopperList, timer, sleep and idle acceptance independently. The D21-H FPU/SSE probes have passed; the corrected final aggregate acceptance still needs a clean Fedora 45 build and QEMU run.


## D21-H final runtime acceptance (2026-11-24)

The user's complete QEMU acceptance run reports both PID 11 and PID 12 printing `FPU/SSE context PASS`. PID 11 completed with 3,274 ticks, 655 dispatches and 653 timer preemptions; PID 12 completed with 3,280 ticks, 656 dispatches and 653 timer preemptions. The full run reports 6,567 PIT ticks, 1,306 timer-driven switches, zero preemption failures, service to both processes, two timed sleep calls/two deadline wakeups, and one idle entry/IRQ wakeup. TheLevel reports `process_remaining=0` and `global_active=baseline=1`; syscall totals are `(22, 2, 2, 2, 2, 3, 2, 1)`; CopperList totals are `(sync=1, submit=3, rejected=2)`. All independent acceptance messages pass and execution reaches the permanent idle context. D21-H is accepted.

## D21-I — XSAVE/XRSTOR and AVX/YMM state (generic probe passed; AVX mode unconfirmed)

### CPU policy

- Detect CPUID leaf 0xD, CPUID.1:ECX.XSAVE, CPUID.1:ECX.AVX, and the supported XCR0 component mask.
- Require x87 and SSE components; select XCR0 `0x7` (x87/SSE/AVX) when AVX is supported, otherwise `0x3` (x87/SSE).
- Enable CR4.OSXSAVE before XSETBV, read XCR0 back, and reject an unexpected configuration.
- Read CPUID.0xD:0 EBX after XCR0 setup and validate the save area is at least 576 bytes, 64-byte-sized, and no larger than the 4096-byte per-context capacity.
- If XSAVE is absent, keep a 512-byte FXSAVE/FXRSTOR operation inside the larger aligned state object. AVX is not executed on this path.
- AVX-512 and all other unselected XSTATE components remain disabled.

### Context-switch integration

`FpuState` is a 4096-byte, 64-byte-aligned inline PCB image. A matching global interrupt scratch image and kernel image use the same alignment. `isr_common` pushes all GPRs before using EAX/EDX for the XSAVE mask, saves the interrupted state before Rust dispatch, and restores the selected frame's state after dispatch. `aera_resume_frame` follows the same XSAVE/XRSTOR or FXSAVE/FXRSTOR policy. The selected XCR0 mask and area size are published once during initialization; this design remains single-core and is not safe for AP execution.

### Ring-3 AVX probe

The existing per-process XMM0/x87 probe helper is replaced at the same fixed call offsets with a 166-byte routine. It preserves the existing helper entry points, initializes YMM0's upper 128 bits from the process's XMM0 marker, and validates all eight 32-bit lanes using AVX compare/movemask instructions. The two processes use distinct marker values and exercise the same timer preemption, timed sleep/wakeup, and cooperative Yield paths. On a CPU without AVX, the AVX helper entry points are patched to RET before first Ring-3 entry; no AVX instruction is executed. The user-visible diagnostic remains a generic `CPU extended-state PASS` so it is accurate for both AVX and fallback machines; CPU initialization logs identify which policy was selected.

### Logging and verification

`run-qemu.sh` now captures every run to `logs/qemu-YYYYMMDD-HHMMSS.log` with `tee`, records QEMU's exit status, defaults to CPU model `max`, and supports `AERA_QEMU_CPU` override. `AERA_QEMU_TRACE=1` writes a timestamped debug trace in `logs/`. `bash -n` passes. Static source review is complete, but this environment has no Cargo/rustc; compilation and runtime remain pending on Fedora 45.

### Known limitations

- Single-core only; scratch and kernel state are global, not per-CPU.
- No AVX-512, PKRU, AMX, supervisor XSTATE, FS/GS base, or debug-register switching.
- No kernel-mode preemption.
- XSAVE area capacity is intentionally fixed at 4096 bytes and the enabled policy is limited to XCR0 bits 0-2.
- QEMU runtime acceptance must show XCR0=0x7 and AVX/YMM state enabled on the primary `-cpu max` run, two successful process diagnostic writes, and the existing D21-H scheduler/resource acceptance results.

The latest user run passes both generic extended-state probes and all existing D21-H scheduler/resource checks, but does not include the XSAVE/AVX initialization banner. D21-I AVX-mode acceptance and the new 1 GiB HHDM/APIC fix remain pending a complete Fedora run. D21-H is runtime accepted. Multicore execution remains deferred until per-CPU state, interrupt-safe shared-state synchronization, AP startup, and per-CPU scheduling are implemented.


## D21-I follow-up — 1 GiB HHDM demotion, APIC MMIO and reliable run capture (2026-11-25)

### Runtime evidence reviewed

The user's latest D21-I console capture reports both Ring-3 processes printing `CPU extended-state PASS`. It also reports 6,986 delivered PIT ticks, 1,392 timer-driven process switches, zero preemption failures, timer service to both processes, two timed sleep calls/two deadline wakeups, one idle entry/IRQ wakeup, and passing TheLevel, syscall, CopperList, timer, sleep, idle, and permanent-idle results. Per-process accounting was PID 11: 3,493 ticks / 699 dispatches / 697 preemptions; PID 12: 3,480 ticks / 699 dispatches / 695 preemptions.

The capture begins at `[AERA MEMORY PROTECTION]` and does not include the FPU initialization banner. It therefore does not establish whether the run selected XSAVE+AVX (`XCR0=0x7`), XSAVE without AVX (`XCR0=0x3`), or FXSAVE fallback. Generic extended-state probes passed; AVX-specific acceptance remains open pending a complete log.

### Root cause: 1 GiB HHDM leaves

The same run reports `HHDM PDPT entry missing or unexpectedly huge` during kernel alias hardening and `Unsupported huge HHDM mapping for MMIO page` during APIC setup. `paging::inspect()` already supports 1 GiB PDPTE leaves, but the HHDM mutators only knew how to split a 2 MiB PDE leaf. The direct map can therefore be valid and readable while permission changes or precise alias removal fail.

### Implemented correction

- Added `PAGE_1G_SIZE` and `split_hhdm_1g(physical_address)`.
- Validate the PML4 and PDPT entries, confirm the 1 GiB physical base, allocate a page directory, and populate all 512 PDEs with contiguous 2 MiB physical ranges.
- Preserve large-page leaf attributes, including RW/US, PWT/PCD, accessed/dirty, huge-page bit, global/software bits, NX, and PAT bit 12. Preserve effective USER/NX policy in the new non-leaf PDPTE and make the intermediate table writable so child entries can express the original leaf write policy.
- Flush translations and verify that the target now resolves as a 2 MiB mapping with the expected physical base.
- Make `split_hhdm_2m()` demote a containing 1 GiB leaf before splitting the target 2 MiB leaf into 4 KiB PTEs.
- Make `remove_hhdm_alias()` accept 1 GiB mappings and use the same demotion path before removing an exact MMIO page alias.
- Kernel `.text`/`.rodata` alias protection now uses the same 1 GiB → 2 MiB → 4 KiB sequence.

Expected runtime evidence is: HHDM text/rodata aliases become RO/NX, no HHDM alias-protection error appears, APIC MMIO pages are installed UC, xAPIC/IOAPIC PIT routing succeeds, the bounded IRQ-delivery probe passes, and all scheduler/resource acceptance lines remain green. This is still single-core work.

### QEMU logging correction

`run-qemu.sh` now creates the log directory and opens a timestamped `tee` capture before checking prerequisites. It captures early script errors as well as QEMU output, records the exit status, prints the absolute log path, and keeps optional QEMU interrupt tracing in a separate timestamped file. It also uses `-smp 1` so the test environment is explicitly single-core until AERA's AP startup path is ready.

### Verification boundary

The user-supplied run verifies the generic extended-state probes and D21-H scheduler/resource regressions, but not the exact XSAVE/AVX policy. The new 1 GiB demotion and APIC recovery changes are source-integrated only and require a Fedora 45 build and QEMU run. This environment does not have Cargo/rustc, so no compilation or runtime claim is made. SMP/AP startup/per-CPU scheduling are deliberately excluded.
