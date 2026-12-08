# D24-M — AP execution-context isolation

## Acceptance objective

D24-M wraps each of the 64 bounded D24-L AP work items in an architectural
state boundary. The BSP remains the sole scheduler CPU.

## Per-item boundary

1. Save the AP's current architectural state into its dedicated per-CPU
   original image.
2. Install a deliberate non-initial x87, MXCSR, SSE and policy-enabled AVX
   sentinel state.
3. Save the sentinel to the dedicated per-CPU verification image.
4. Run the Rust work callback on the AP's private idle stack.
5. Restore the sentinel, save the observed state into AP interrupt scratch
   slot zero, and compare the complete 4,096-byte images.
6. Restore the original AP state before returning to the work dispatcher.

The two dedicated images are 4-KiB and 64-byte aligned for every CPU index.
The ownership audit checks their separation from one another and from all
initialized per-CPU interrupt scratch slots. The AP scratch observation image
is used only with IF clear and interrupt depth zero.

The 4-KiB images are zeroed before each architectural save. This makes
unwritten capacity and reserved/header bytes deterministic for the bytewise
comparison; the XSAVE/FXSAVE instruction writes the selected architectural
state into the defined portions of the image.

## Stack and accounting checks

RSP is sampled before the boundary, in the Rust callback and after the
boundary. All three values must be within the AP's private idle-stack bounds.
The idle-stack guards are checked before, during and after callback execution.

The BSP checks exactly 64 additional XSTATE passes, exactly 192 successful RSP/guard checks and zero stack failures,
exact IPI wakeups, executions and completion sequences, the independent
arithmetic result, and AP identity. No AP scheduler, process migration,
work-stealing or interrupt-context work execution is introduced.

## Build and runtime verification

On Fedora 45, from the project root:

```bash
cargo clean
./scripts/mkiso.sh
./run-qemu.sh
```

Retain both the serial and debugcon logs, then run:

```bash
./scripts/verify-d24-m.sh logs/qemu-YYYYMMDD-HHMMSS.log logs/debugcon-YYYYMMDD-HHMMSS.log
```

The required kernel acceptance marker is:

```text
[SMP-D24M] PASS: 64 AP work items; per-CPU 4-KiB XSTATE save/verify images; x87/SSE/MXCSR/policy AVX sentinel restored and compared; AP original XSTATE restored; RSP and idle-stack guards verified before/inside/after callback; exact wakeup/execution/completion accounting; BSP-only scheduler retained.
```

## Runtime acceptance — 2026-11-26

Accepted from the user's Fedora/QEMU two-vCPU run `qemu-20261126-144527.log`.
The log contains the exact D24-M PASS marker, 64 callback XSTATE clobber/restore
checks, RSP and guard checks, D24-A through D24-L regression markers, zero
timer-preemption failures and permanent BSP idle. AHCI discovery still reports
no ready SATA ATA disk; this is tracked separately from D24-M. The graphics
test pattern still requires visual confirmation in the QEMU window.

D24-N extends this accepted boundary with an asynchronous fixed IPI during the
callback; see `doc/D24-N-AP-INTERRUPT-STATE-PRESERVATION.md`.
