# AERA platform architecture and integration status

## Target

AERA is the operating-system kernel. The target environment is debranded Fedora userspace (glibc, RPM/DNF, Bash, GNU tools, libraries and applications) running directly on AERA. AERA is not a Linux kernel hosted in a VM. QEMU is the repeatable development platform; installable physical x86-64 PCs are the deployment objective.

## Current boot chain and transition

**Accepted D37 baseline:** UEFI → Limine → AERA kernel. The kernel currently contains Limine request structures and uses Limine-provided memory, framebuffer and SMP information. The accepted baseline must remain bootable while a native path is developed.

**FerriFirm status:** reset/SEC → PEI → DXE HOB validation and allocator checks → halt. PEI currently uses QEMU `fw_cfg`/E820 interfaces. There is no FerriFirm-to-kernel transfer yet.

**Required destination:** platform firmware (FerriFirm or supported external UEFI initially) → versioned AERA boot handoff → native AERA entry → existing kernel initialization. Limine remains the compatibility boot path until native boot passes the same regression suite.

## ABI separation

- `abi/` is AERA's existing version-4 native syscall and capability ABI. Do not renumber or repurpose it for Linux.
- `linux-abi/` is a separate `no_std` crate defining Linux x86-64 syscall numbers, basic wire types and return conventions. It is currently a contract scaffold; no complete Linux syscall dispatcher is claimed.
- Linux compatibility must preserve AERA process ownership and capability enforcement. Linux file descriptors, process IDs, memory mappings and device operations need explicit AERA-backed objects and validation.

## Compatibility milestones

1. **L1 — syscall entry:** x86-64 Linux syscall register convention, validated user pointers, error translation and a minimal static ELF test program (`write`, `getpid`, `exit`).
2. **L2 — process and memory:** `execve`, `mmap`, `munmap`, `mprotect`, `brk`, `arch_prctl`, TLS and process lifecycle semantics.
3. **L3 — filesystem and dynamic loading:** `openat`, `read`, `write`, `close`, `newfstatat`, `readlink`, ELF interpreter, glibc loader and shared-library resolution.
4. **L4 — concurrency/runtime:** `clone`, `futex`, signals, clocks, `wait4`, robust lists and thread-local state.
5. **L5 — Fedora base userspace:** static and dynamic coreutils, Bash, RPM database and DNF dependencies.
6. **L6 — system services and devices:** procfs/sysfs/devfs, sockets, networking, service management and hardware interfaces. systemd compatibility is a later, separate gate because it depends on extensive Linux-specific kernel interfaces.

The syscall list in `linux-abi/` is a planning/number contract, not a promise that every listed call is implemented. Unsupported calls must return the correct Linux error until implemented.

## Physical PC requirements

The platform layer must not assume QEMU devices. Required areas include UEFI boot and memory-map handling, ACPI, CPU feature discovery, APIC, SMP startup, PCI/PCIe, NVMe/AHCI, USB input, graphics, networking, and installer/recovery workflows. Drivers should bind to discovered device identities and documented interfaces rather than QEMU-only assumptions. Maintain a supported-hardware matrix; do not claim universal PC compatibility without evidence.

## Security and architectural invariants

Preserve the D37 process lifecycle, per-process capability ownership, IPC authority, address-space isolation, scheduler invariants, and CopperList/TheLevel opaque resource handles. A Linux ABI personality may translate Linux semantics, but must not expose kernel pointers, raw device registers, or bypass capability checks. Ring 4 (“The Husk”) remains a software containment domain, not an x86 privilege ring.

## Verification policy

QEMU build/runtime evidence and physical-machine evidence are distinct. A source-level verifier is not a runtime acceptance test. Every milestone records exact commands, source revision, logs and PASS criteria. Do not label FerriFirm native boot, Linux ABI, Fedora userspace, or physical-PC installation as complete until their respective tests pass.
