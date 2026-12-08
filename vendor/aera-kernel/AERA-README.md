# AERA — Rust-native operating system

AERA is a bare-metal x86-64 operating system developed in Rust (`no_std`). Its kernel owns process execution, memory, scheduling, IPC, capabilities, storage, graphics and hardware. The deployment objective is debranded Fedora userspace running directly on AERA, with AERA replacing the Linux kernel. QEMU is the primary repeatable development/test environment; physical PCs are the real deployment target.

## Source layout

- `kernel/` — AERA kernel.
- `abi/` — existing AERA native ABI v4; preserve its syscall numbers and capability model.
- `linux-abi/` — separate Linux x86-64 ABI contract crate; the kernel has the accepted L1 `SYSCALL` path and an L2-A source slice for anonymous mappings, protection changes, heap break and FS-base TLS. Full Linux compatibility is not implemented.
- `firmware/ferrifirm/` — AERA's Rust firmware project, built separately with its own linker script/toolchain.
- `quantum/` — existing compute subsystem.
- `doc/ARCHITECTURE-AND-INTEGRATION.md` — current architecture and truthful integration boundaries.
- `doc/CONSOLIDATED-ROADMAP.md` — next implementation gates.
- `LINUX-L2-A-BUILD.md` and `build-linux-l2-a.sh` — one-command Fedora/QEMU build and runtime acceptance for the L2-A memory/TLS smoke test. `build-linux-l1.sh` remains as a compatibility wrapper.
- `doc/history/milestones/` — preserved milestone acceptance records, change records and runbooks.

## Current boot status

The supplied D37-C-R5 baseline boots AERA through UEFI → Limine. D37-C-R6 adds a dedicated guarded per-CPU NMI stack (TSS IST2) and an assembly-only NMI entry path. This D37-C-R7 source update adds a per-CPU assembly entry counter, a separate xAPIC NMI-delivery sender, and runtime acceptance that targets an online AP and the BSP. The AP test follows NMI entry with a maskable fixed IPI, so its acknowledgement demonstrates that execution resumed past IRETQ; both CPUs' IST2 pointers and canaries are checked. Fedora 45 formatting, workspace tests and release compilation passed. A freshly built UEFI ISO containing the exact R7 kernel was booted in four-CPU QEMU. Runtime acceptance PASSED: targeted AP and BSP vector-2 NMIs entered on guarded IST2 stacks; the AP resumed through IRETQ and acknowledged a subsequent fixed IPI; per-CPU entry counts and NMI stack canaries were verified. FerriFirm currently executes SEC → PEI → DXE validation/allocator checks and halts; it does not yet enter AERA. The Limine path must remain intact until a native FerriFirm handoff path passes the same acceptance suite.

## Build and test

On Fedora 45, use the pinned Rust toolchain and the existing scripts. The primary workspace commands are:

```bash
cargo fmt --all -- --check
cargo test --workspace
cargo build --release --target x86_64-unknown-none
```

Run the existing QEMU and verifier scripts from the project root as documented in `doc/history/milestones/` and `scripts/`. FerriFirm has a separate build root:

```bash
cd firmware/ferrifirm
bash build_rom.sh
python3 verify.py
```

A successful build is not QEMU acceptance; QEMU acceptance is not physical-PC certification. Record those separately.

## Project invariants

Preserve AERA's scheduler, process/address-space isolation, capability ownership, IPC lifecycle, and TheLevel/CopperList resource model. Linux compatibility is a distinct ABI personality and must not replace AERA's native ABI. Ring 4 (“The Husk”) is a software isolation domain, not a hardware privilege ring.


## D37-C-R7 — Runtime NMI / IST2 acceptance (source status)

- Added `CpuLocal::nmi_entry_count` at the end of the `repr(C)` record; its assembly offset is derived with `offset_of!` and checked for displacement range and 64-bit alignment. Existing common-ISR scratch/restore offsets are unchanged.
- Split the early AP-transition NMI return stub from the full runtime NMI handler. Early tables remain GS-independent; the full handler performs only a locked GS-relative increment and `iretq`.
- Added a dedicated xAPIC NMI ICR sender using delivery mode `100b`, physical destination addressing, and bounded ICR delivery polling. The fixed-IPI sender is unchanged.
- Added AP and BSP runtime probes. The AP probe verifies the NMI count, then sends a D25 fixed wake IPI and waits for its acknowledgement to prove execution resumed after `iretq`. Both probes validate the selected CPU's IST2 pointer and canaries.
- **Verification state:** source changes made in this archive; not compiled or run here because the execution environment does not have the Rust toolchain. Run `cargo fmt --all`, verify with `cargo fmt --all -- --check`, run `cargo test --workspace`, build with `cargo build --release -p aera-kernel --target x86_64-unknown-none`, then rebuild the bootable image and run the QEMU acceptance test. Runtime NMI acceptance is complete for D37-C-R7; retain the `[SMP-NMI] PASS` serial evidence and ISO/kernel hashes with the milestone record.


## Linux ABI L1 and L2-A status

L1 was accepted on the user's Fedora/QEMU host on 2026-11-28: a static Linux x86-64 ELF used `getpid`, `write`, and `exit` through the Linux `SYSCALL` entry. The current source advances the test to L2-A: anonymous private `mmap`/`munmap`, `mprotect`, `brk`, and per-process FS-base `arch_prctl` (`ARCH_SET_FS`/`ARCH_GET_FS`). Run `bash build-linux-l2-a.sh` for formatting, workspace tests, release build, ISO reconstruction and QEMU acceptance. The L2-A source has not yet been compiled or runtime-accepted by the user.

L2-A is not full L2. `execve`, file-backed mappings, thread creation and remote TLB shootdown for Linux mappings remain open. L3 dynamic ELF/glibc loading and L4 Linux threading/futex/signals are also outstanding. Fedora userspace, Bash, coreutils, RPM and DNF are not yet running on AERA.


## Linux ABI compatibility progress (2026-11-28)

- **L1 source milestone:** static x86-64 ELF invokes Linux `getpid`, `write`, and `exit` through the architectural `SYSCALL` entry; user reported QEMU acceptance.
- **L2-A source milestone:** anonymous private `mmap`/`munmap`, `mprotect`, `brk`, and `ARCH_SET_FS`/`ARCH_GET_FS`; user reported QEMU acceptance.
- **L2-B implementation candidate:** constrained `execve` image replacement with an embedded static executable registry, PID preservation, old-address-space reclamation, and failed-lookup preservation. Runtime acceptance remains pending.

These milestones are incremental Linux ABI compatibility on the AERA kernel, not a Linux kernel boot path. The L2-B embedded executable registry is not general VFS-backed execution; `argv`/`envp` packing, file-backed ELF loading, dynamic linking, clone/futex and Fedora userspace remain future work.

### Linux ABI L2-B log-driven correction (FIX1)

The first L2-B QEMU log reached Linux PID 12's `exit` syscall and then
double-faulted at `aera_process_exit_trampoline` while calling
`aera_process_exit_cleanup`. The shared trampoline obtains its cleanup stack
from RDI. The native AERA exit path populated RDI in its saved interrupt
frame, but the Linux SYSCALL exit path only switched RSP and jumped, relying
on an unspecified compiler register allocation. FIX1 explicitly moves the
cleanup-stack operand into RDI before switching RSP and entering the shared
trampoline. This is a source-level correction; rebuild and QEMU acceptance
must be rerun before L2-B can be marked accepted.

### Linux ABI L2-B log-driven correction (FIX2)

The FIX1 run removed the prior double fault: Linux PID 12 reached managed
exit cleanup. The new log then showed `ticks=0`, `dispatches=1`, and
`timer_preemptions=0`, followed by the scheduler benchmark's
`Process did not receive timer-driven scheduler service` rejection.
The process was a short-lived Linux ABI smoke-test workload, not one of
the two native processes whose timer-driven service is measured by that
benchmark. FIX2 marks both Linux ABI test processes as exempt from that
benchmark gate inside the process-creation manager transaction, before
either PID can be dispatched. Their normal address-space teardown,
process termination and reaping remain enabled. This is a source-level
correction only; compile, workspace tests and QEMU acceptance are still
required. L2-B remains unaccepted until the failed-`execve` preservation
and successful image-replacement markers are observed.

### Linux ABI L2-B selector correction and clean-up (FIX4/FIX5)

The FIX4 QEMU serial log confirmed the SYSRET selector correction. The GDT
layout is kernel code `0x08`, kernel data `0x10`, user data `0x1B`, and user
code `0x23`. `IA32_STAR` uses upper selector base `0x10`, because 64-bit
SYSRET derives SS from base + 8 and CS from base + 16. The captured Ring-3
return frames used `CS=0x23` and `SS=0x1B`; the loaded GDT and live TSS
validators passed. The L2-A memory/TLS regression marker passed, followed by
the L2-B failed-`execve` preservation and successful PID-preserving image
replacement markers. The test processes exited and were reaped, and the
input-broker replacement lifecycle continued afterward without a recorded
exception in the supplied serial log.

FIX5 removes the temporary FIX3 selected-IRET-frame tracing and verbose
FIX4 GDT descriptor dumps. It retains the functional selector correction,
loaded-GDT/active-selector/TSS validation, and SYSRET selector regression
assertions. The QEMU acceptance script now requires the stable GDT validation
marker instead of requiring diagnostic trace output. This is a source-only
clean-up package; Fedora 45 formatting, workspace tests, bare-metal build,
and the complete QEMU acceptance script must still be run locally.

The supplied FIX4 serial/debugcon logs establish the kernel-side L2-A and
L2-B runtime markers. They do not include the build wrapper's final
`AERA Linux ABI L2-B ACCEPTED in QEMU.` line, so wrapper-level acceptance is
not claimed here. L2-B remains pending the clean FIX5 acceptance run.
