# AERA Linux ABI L2-B — `execve` process-image replacement

L2-B builds on the accepted L1 and L2-A tests. It adds Linux x86-64 syscall 59 for a constrained, testable static ELF image-replacement path.

## Implemented in this slice

- Validate and copy a bounded user executable path.
- Validate empty `argv` and `envp` vectors (null pointers or pointers to a null terminator).
- Return Linux `-ENOENT` for an absent path without changing the running image.
- Load and validate an embedded static ELF64 `ET_EXEC` image using the existing ELF loader.
- Replace the current process address space while preserving its PID.
- Switch CR3 safely through the permanent kernel root, destroy the inactive old address space, and activate the replacement.
- Reset process user context, FPU state, Linux `brk`/`mmap` state and FS-base; set SYSRET RIP/RFLAGS and the per-CPU user RSP to enter the replacement image.
- Verify that a failed `execve` leaves the caller running, followed by a successful replacement into a child image that writes an acceptance marker and exits.
- Keep the existing L1 and L2-A runtime tests in the same QEMU run.


## x86-64 privilege-return selector invariant

The active GDT layout is kernel code `0x08`, kernel data `0x10`, user data
`0x1B`, and user code `0x23`. `IA32_STAR` upper selector base is `0x10`:
SYSCALL enters with kernel CS/SS `0x08`/`0x10`, while 64-bit SYSRET returns
with user CS/SS `0x23`/`0x1B`. The kernel validates the loaded GDT, active
kernel selectors and TSS descriptor during GDT initialization. The QEMU
wrapper requires the resulting `[GDT] descriptor and selector validation PASS`
marker in addition to the L2-A/L2-B workload markers.

## Explicit boundary

The L2-B executable registry is deliberately embedded in the kernel at `/bin/aera-l2b-child`. This proves image replacement and failure atomicity, but it is **not yet VFS-backed executable lookup**. `argv` and `envp` are currently accepted only when empty. Arbitrary file-backed ELF loading, ELF PIE/`ET_DYN`, interpreter loading, `execveat`, credentials, close-on-exec descriptors, clone/futex and glibc are not implemented by this milestone. Unsupported non-empty argument vectors return `-ENOSYS`.

The existing VFS drivers are not yet owned by a persistent global mount namespace, so this milestone does not pretend that the embedded registry is a general filesystem executable loader. The next storage integration stage must make mounted VFS state persistently accessible to process services before file-backed `execve` is claimed.

## Build and QEMU acceptance (Fedora 45)

```bash
bash build-linux-l2-b.sh
```

The script formats and tests the workspace, builds `aera-kernel` for `x86_64-unknown-none`, reconstructs the UEFI ISO from the accepted D37-C-R7 Limine image, and runs four-vCPU QEMU for the finite acceptance window. It requires the L2-A regression marker, the L2-B failed-execve/image-replacement marker, the kernel replacement marker, and managed process exit.

A successful compile or ISO write alone is not acceptance. The script prints `AERA Linux ABI L2-B ACCEPTED in QEMU` only after all required serial markers are present.

This authoring environment does not include Rust/Cargo/QEMU, so this archive is source-prepared but not compiled or runtime-tested here.
