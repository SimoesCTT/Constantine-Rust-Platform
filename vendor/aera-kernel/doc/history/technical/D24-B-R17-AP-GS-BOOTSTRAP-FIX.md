# D24-B R17 — AP GS-bootstrap safety and staged diagnostics

**Status:** Integrated two-vCPU runtime PASS in the user-supplied 2026-11-26 04:38:18 run.

## Evidence from R16 runtime

The 2026-11-26 04:28:11 run reached the AP:
- `B` / `b`: BSP published the Limine AP entry point.
- `A`: AP assembly entry executed.
- `R`: AP Rust entry executed.
- Serial polling continued to report logical CPU 1 as `Initializing`, `online_count=1`, and `nx_committed=false`.
- The run did not show the AP's private-idle-stack audit or the HHDM NX commit.

This narrows the stop to the AP Rust initialization path before its private idle stack. It does not identify the exact faulting instruction; no matching QEMU exception trace was supplied for this run.

## Source-level defect corrected

`GS_BASE_READY` was a single global flag. Once the BSP installed its GS base, it became true for the whole machine. `cpu::current()` then unconditionally read `GS:[0]` on every CPU. An AP that had entered AERA but had not yet installed its own `IA32_GS_BASE` could therefore dereference Limine's inherited GS base as though it were an AERA `CpuLocal` pointer.

The AP's pre-GS GDT preparation called `validate_reserved_stack_guards(index)`, which checked the selected AP's RSP0 and IST stacks but obtained the idle-stack record through `cpu::current()`. That was the wrong lookup during AP bootstrap.

R17 makes two corrections:

1. `cpu::current()` reads `IA32_GS_BASE` and accepts it only when it exactly matches an initialized entry in AERA's fixed `CPU_LOCALS` array. The shared BSP readiness flag can no longer authorize dereferencing an arbitrary AP GS base.
2. `validate_reserved_stack_guards(index)` checks the idle-stack guards through `cpu::by_index(index)`, matching the explicitly selected CPU rather than using the not-yet-installed GS base.

The BSP fallback remains available before a CPU has installed its own GS base. AP bootstrap code that needs the AP record uses the explicit logical index.

## AP diagnostics and serial isolation

R17 adds debugcon-only stage markers after:
- AP information and logical ID validation (`1`);
- permanent kernel CR3 validation (`2`);
- `CpuLocal` initialization (`3`);
- AP FPU/XSAVE initialization (`4`);
- double-fault stack setup (`5`);
- AP GDT/TSS load (`6`);
- AP GS-base installation (`7`);
- shared IDT load and validation (`8`);
- AP-local xAPIC initialization (`9`);
- stack-guard validation (`a`);
- per-CPU GDT/TSS audit (`b`);
- immediately before switching to the AP idle stack (`c`);
- successful AP idle-stack bounds/canary validation (`d`).

`!` marks an exception delivered to the AP's early/transition fatal IDT. `X` remains the marker after the AP observes the BSP's HHDM NX commit and flushes its local TLB.

AP-side COM1 formatting was removed from the pre-online path, including GDT initialization diagnostics and AP status messages. The BSP remains the owner of serial progress output; AP stage diagnostics use independent debugcon bytes. This avoids concurrent unprotected writes to the shared COM1 UART.

## Expected next diagnostic

After the existing BSP `...Bb` publication markers and AP `AR` entry markers, a complete AP path should show the ordered suffix:

```text
123456789abcdX
```

Interpretation:
- A missing digit identifies the last completed AP initialization stage.
- `!` indicates an exception reached the early/transition fatal handler.
- `d` means the AP reached its guarded private idle stack and published the idle-stack audit.
- `X` means the BSP committed global HHDM NX and the AP flushed its local TLB.
- The serial log must then show the AP Online state and the D24-B audits.

These markers are diagnostic evidence, not a milestone pass by themselves.

## Build and validation

The assistant environment does not provide Cargo, rustc, or QEMU. The PASS below is based on the user-supplied Fedora/QEMU runtime log, not a local assistant build.

From the project root on Fedora:

```bash
cargo build --release -p aera-kernel --target x86_64-unknown-none
./scripts/mkiso.sh
./run-qemu.sh
```

The ISO build script also invokes Cargo, intentionally rebuilding the kernel before packaging it. The explicit first build above makes the requested build → ISO → boot sequence visible.

The user-supplied 04:38:18 two-vCPU boot completed the AP online/private-stack audits, graphics presentation, BSP-only scheduler regression and permanent BSP idle. D24-B is accepted.


## Integrated runtime acceptance — 2026-11-26 04:38:18

The subsequent user-supplied two-vCPU run reached the complete AP stage suffix
`123456789abcdX`, published the AP Online state, passed the private GDT/TSS/IDT
and idle-stack audits, completed the GPU/CopperList and Ring-3 process tests,
recorded 1,315 timer-driven switches with zero preemption failures, and ended
at permanent BSP kernel idle. This is the integrated D24-B acceptance run.

Evidence files: `qemu-20261126-043818(1).log` and the matching `debugcon-20261126-043818.log`.
