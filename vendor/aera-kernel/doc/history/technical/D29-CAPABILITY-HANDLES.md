# D29-A — Object-bound capability handles

**Status:** D29 capability and GPU diagnostic markers were observed in the user-supplied Fedora/QEMU serial log on 2026-11-26. The corresponding build transcript and D29 verifier output were not supplied with that run. This is the first implementation stage of T12, not completion of IPC.

## Implemented

- Replaced the PID-plus-rights-only capability records with a fixed-capacity 64-entry kernel capability table protected by an IRQ-save ranked spin lock (rank 15).
- Added opaque 64-bit handles containing a 32-bit generation and a 32-bit slot selector. Generation zero is invalid; a slot is retired rather than wrapping its generation.
- Bound each live handle to holder PID, object type, object identity, rights mask, and parent handle.
- Added `grant_object`, `validate`, `delegate`, and `revoke` operations. Delegation requires `GRANT`, rejects empty rights, and rejects any rights amplification.
- Revocation walks the bounded parent/child graph and invalidates descendants. Process-exit `revoke_owner` removes all capabilities held by the exiting process and delegated descendants.
- Preserved the existing `grant(pid, GRAPHICS_SUBMIT)` and `allows(pid, GRAPHICS_SUBMIT)` kernel interface by binding it to an explicit kernel graphics-service object. No existing ABI layout or syscall number changed.
- Expanded the boot-time capability contract test to cover invalid grants (including unknown rights bits), wrong holder, wrong object type, wrong object identity, missing rights, attenuation, missing `GRANT`, amplification rejection, wrong-holder revocation, descendant revocation, stale handles, slot reuse, generation-overflow policy, and owner cleanup.
- Replaced the subtle gradient/checker GPU test image with an unmistakable 320×240 diagnostic: an AERA wordmark, contrasting title band, white frame, and eight saturated colour blocks. The display marker is emitted only after the transfer/flush path completes. This is still a diagnostic surface, not a full-screen compositor or desktop.

## Security and concurrency boundary

- User-visible values are opaque integers; no kernel pointer, physical address, PCI resource, or device ID is returned.
- The capability table is serialized across CPUs by the ranked IRQ-save lock. D30-A adds a separately locked endpoint registry and atomic capability-to-endpoint operations; neither change makes the process table or Ring-3 scheduler SMP-safe.
- The legacy graphics grant remains kernel-issued to every new process to preserve the existing test ABI. User-controlled delegation and least-privilege process policy are not yet exposed through syscalls.
- `ObjectType::IpcEndpoint` was introduced for the subsequent endpoint stage. D30-A now creates kernel-owned endpoints and implements the bounded kernel queue; Ring-3 `SendIpc`/`RecvIpc` remain unimplemented.

## Warning cleanup in this revision

The D28 Fedora build transcript reported 53 kernel warnings plus one workspace-manifest warning. D29 addresses the reported categories as follows:

- Uses `license.workspace = true` in both workspace members.
- Renames intentionally retained assembly/DMA backing fields with leading underscores.
- Replaces the two kernel-thread bootstrap function-item casts with explicit `as *const () as usize as u64` conversions. The 15 shared IDT handler casts and D26 diagnostic accessor remain unchanged to preserve the accepted D24–D26 interrupt/AP-scheduler source boundary.
- Removes genuinely unused CopperList error variants/accessor, FAT32 cached fields and unused whole-cluster helper, ownership-pool introspection accessors, and unused usermode syscall aliases. The stale pre-GDT loader and D26 diagnostic accessor are deliberately retained because they live in the frozen shared IDT/AP-scheduler source files.
- Exercises retained TheLevel buffer accessors and GPT GUID fields in existing self-tests; logs decoded PCI BAR attributes; consumes condition-variable diagnostic strings in error-path probes.
- Removes unused VirtIO transport snapshot fields after initialization.
- Marks only intentionally staged code as dead-code-allowed: the optional ISO9660 module, the generic TheLevel device-transition contract, and future VFS write/flush outcomes. Each allowance has a local explanation.

**Verification boundary:** this authoring environment has no `cargo`, `rustc`, `rustfmt`, or QEMU executable. The changes have not been compiled here. The previous 53-warning transcript is the baseline, not evidence that D29 is warning-free. The shared IDT file contributes 15 function-pointer-cast warnings and the frozen D26 scheduler file contributes one unused diagnostic accessor warning; these 16 are deliberately left untouched. The remaining reported categories were addressed or locally documented. The next Fedora build must confirm the actual count; any new compiler diagnostic is a D29 defect to resolve rather than suppress blindly.

## Runtime verification command

After the Fedora build and QEMU run, verify the captured serial log with:

```bash
./scripts/verify-d29.sh logs/qemu-YYYYMMDD-HHMMSS.log
```

The verifier requires the D29-A capability marker, high-contrast display submission marker, D27 stress regression, Ring-3 TheLevel/CopperList and timer-scheduler regressions, and the expected permanent-idle endpoint. It does not require QEMU to exit.

## Next stage

D30-A now implements kernel-owned IPC endpoints bound to `IpcEndpoint` object capabilities, bounded FIFO message queues, kernel-stamped sender identity, close/exit cleanup, and deterministic boot-time positive/negative tests. D30-B should integrate the existing Ring-3 syscall numbers with user-memory validation/copying; blocking/wakeup remains a separate acceptance gate.
