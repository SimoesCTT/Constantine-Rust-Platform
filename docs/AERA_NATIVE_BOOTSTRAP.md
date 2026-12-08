# AERA Native Service Bootstrap (0.2.7)

## Flow

1. Validate service name, ELF image non-empty and at most 1 MiB, and delegated rights.
2. Create an owner IPC endpoint (kernel-created capability includes READ, WRITE, GRANT).
3. Spawn the static ELF64 service from caller-resident memory with AERA syscall 6.
4. Delegate only requested READ and/or WRITE rights to the child PID using syscall 18.
5. Keep the owner handle in the bootstrap coordinator and return PID plus both handles.

On spawn/delegation failure, the owner endpoint is closed; close syscall 19 revokes descendants. The policy layer rejects GRANT from recipient rights. Kernel capability attenuation and live PID validation remain authoritative.

## Important lifecycle caveat

The current AERA syscall surface does not include a terminate/reap operation. A child process that was successfully spawned but then could not receive a delegated endpoint may remain alive. The bootstrap helper therefore reports the syscall error and closes the endpoint, but does not claim process rollback. A later milestone should add a kernel-verified lifecycle syscall or a supervised child startup handshake.

## Verification state

Mock-backed tests cover sequence order, rights policy, image bounds, and cleanup branches. They are authored, not executed in this artifact environment. Source structure and package manifests can be checked locally; compilation and QEMU launch verification require Rust tooling and the patched AERA boot setup.
