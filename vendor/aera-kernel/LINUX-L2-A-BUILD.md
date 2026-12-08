# AERA Linux ABI L2-A build and QEMU acceptance

This milestone extends the accepted D37-C-R7 L1 Linux x86-64 syscall path. It continues to boot the native AERA kernel through the existing UEFI → Limine path; it does not boot a Linux kernel.

## L2-A implementation

- Linux x86-64 syscall 9: anonymous, private, zero-filled `mmap` (`MAP_PRIVATE | MAP_ANONYMOUS`, fd `-1`, offset zero).
- Linux syscall 10: `mprotect` protection transitions, including `PROT_NONE`, with local TLB invalidation.
- Linux syscall 11: `munmap` of fully mapped user ranges, with PTE invalidation and frame release.
- Linux syscall 12: per-process `brk` query, growth and shrink over a dedicated heap range.
- Mapping state belongs to the current process address space. Partial `mmap`/heap growth failures roll back newly created pages.
- `arch_prctl(ARCH_SET_FS/ARCH_GET_FS)` manages per-process FS-base TLS; FS_BASE is restored on process dispatch and cleared when leaving the process. GS remains reserved for AERA per-CPU entry state.
- The existing `getpid`, `write`, and `exit` path remains in the smoke program.
- The native AERA `int 0x80` ABI is unchanged.

The smoke ELF checks `getpid`, maps an anonymous page, sets and reads back FS-base, changes page permissions read-only then read-write, writes to the page, unmaps it, grows the process break by one page, writes to the heap, shrinks the break, writes its acceptance marker, and exits. The assembly source is `doc/linux-l2-a-smoke.S`; the same assembled bytes are embedded in `kernel/src/elf.rs`.

## Build and QEMU test (Fedora 45)

Install host tools if needed:

```bash
sudo dnf install -y rust cargo xorriso qemu-system-x86 edk2-ovmf
```

Run the complete formatting, workspace test, bare-metal release build, ISO rebuild and four-vCPU QEMU acceptance loop:

```bash
bash build-linux-l2-a.sh
```

The acceptance script requires the userspace marker `AERA Linux ABI L2-A: mmap/munmap/mprotect/brk/TLS PASS` and the kernel's managed Linux exit marker in the serial log. It writes `aera-linux-l2-a.iso` and logs under `linux-l2-a-logs/`.

## Explicit compatibility boundary

**L2-A is a memory-management/TLS slice, not full L2.** It does not yet implement `execve`, fork/clone, file-backed mmap, shared mappings, MAP_FIXED, dynamic ELF loading, glibc, Bash, or Fedora userspace. Unsupported calls must return Linux `-ENOSYS`; do not infer support from syscall numbers present in the ABI constants.

The active-address-space map/protect/unmap paths perform local `invlpg`. They rely on the current process not executing concurrently on multiple CPUs; remote TLB shootdown for Linux mappings remains a required SMP hardening gate before general multithreaded workloads. FS-base is restored at scheduler dispatch, but Linux thread creation and per-thread TLS switching are not implemented until clone/thread support.

## Evidence policy

A successful compile is not runtime acceptance. Acceptance is recorded only when the script sees both required markers after booting the rebuilt ISO in QEMU. This authoring environment does not provide rustc/Cargo/QEMU, so this archive has not been compiled or runtime-tested here.
