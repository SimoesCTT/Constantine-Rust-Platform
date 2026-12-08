# Consolidated roadmap

| Track | Current state | Next gate |
|---|---|---|
| D37 kernel | D37-C-R7 ACCEPTED: guarded per-CPU NMI IST2, GS-relative entry counters, xAPIC NMI injection, BSP/AP runtime probes, AP IRETQ return and follow-up IPI, and stack-canary verification passed in four-CPU QEMU | D37-C-R7 Fedora 45 formatting, 51 workspace tests, release build, exact-kernel ISO verification and `[SMP-NMI] PASS` QEMU runtime acceptance completed |
| FerriFirm | SEC/PEI/DXE source integrated under `firmware/ferrifirm`; current DXE halts | Versioned boot handoff + AERA native entry |
| Native boot | Limine is still the active AERA boot contract | Keep Limine path while implementing and testing FerriFirm handoff |
| Linux ABI | L1 accepted on host QEMU (2026-11-28); L2-A source adds anonymous private mmap/munmap, mprotect, brk and per-process FS-base arch_prctl with a static smoke ELF | Run `bash build-linux-l2-a.sh` and obtain L2-A QEMU acceptance; then complete execve, file-backed mappings, thread TLS and SMP TLB safety before calling L2 complete |
| Fedora userspace | Not yet running on AERA | Build compatibility incrementally from static ELF to glibc/Bash/coreutils, then RPM/DNF and services |
| Physical PC | Not established by supplied QEMU evidence | UEFI/platform discovery and staged real-hardware matrix |

## Immediate sequence

1. Verify the D37-C-R7 NMI entry counter, APIC NMI sender and runtime probes with formatting, workspace tests and a release build on Fedora 45.
2. Rebuild the boot image from that exact kernel and re-run the established serial/debugcon regression suite.
3. Require the `[SMP-NMI] PASS` marker proving AP/BSP vector-2 entry, AP IRETQ resumption, and IST2 guard integrity.
4. Design and implement a versioned FerriFirm boot-information ABI shared by firmware and kernel.
5. Add a second AERA entry path that consumes the new handoff; do not remove Limine yet.
6. L1 is host-QEMU accepted: static Linux ELF `write/getpid/exit`.
7. L2-A source adds anonymous private `mmap`/`munmap`, `mprotect`, `brk`, and FS-base `arch_prctl`; host QEMU acceptance is pending.
8. Finish L2 with `execve`, file-backed mappings, process/thread creation, and SMP TLB safety; then L3 ELF interpreter/glibc and L4 concurrency before attempting Fedora base userspace.


## Linux ABI implementation update — 2026-11-28

- **L1:** user-reported QEMU acceptance for static ELF `getpid`/`write`/`exit`.
- **L2-A:** user-reported QEMU acceptance for anonymous private mappings, protection changes, `brk`, and FS-base TLS access.
- **L2-B:** source implementation candidate for `execve` failure preservation and replacement into an embedded static ELF while preserving PID. It is not yet runtime accepted.
- **Next gates:** general `argv`/`envp` stack construction; persistent VFS mount ownership and VFS-backed executable lookup; file-backed mappings; ELF PIE/`ET_DYN` and interpreter support; `clone`/thread lifecycle and `futex`; then glibc and Fedora base userspace.
