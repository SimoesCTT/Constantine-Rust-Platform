# D24-B R10 — 16-bit Command-register readback isolation

## R9 runtime evidence (2026-11-26)

The user's two-vCPU run (`qemu-20261126-025412.log`) completed D23-N,
D23-O, D24-A two-CPU topology validation, memory protection, address-space
and CR3 switching, TheLevel/CopperList, ELF and GPT checks. It discovered the
VirtIO-GPU and completed PCI memory decoding. The serial log then stopped at
`[VIRTIO] PCI memory decoding enabled.`

The independent debugcon file contained exactly:

```text
KPRWwV
```

The markers establish that the initial Command read returned, the atomic
CF8/CFC dword write helper returned, and execution reached the readback-start
marker. The post-write readback did not reach its return marker. This is a
boundary observation only: it does not establish the reason the readback
failed, and the run did not reach AP release or the remaining regression
suite.

## R10 change

R10 adds `read_command_register()`, a dedicated PCI mechanism-#1 16-bit read
of offset `0x04` using `in ax, dx`. Both the initial Command value and the
post-write verification in `disable_bus_mastering()` now use this helper.
The CF8 address selection and CFC data transfer remain in one `asm!` block;
there is no Rust code, serial output, or debugcon output between the two port
operations. The dword write path is unchanged: it writes `command as u32`,
leaving the adjacent Status halfword zero to avoid Status W1C effects.

This is a controlled read-width experiment, not a proven root-cause fix.
The expected trace remains `KPRWwVvXXXXS` when the Command register reads back
with Bus Master Enable clear, or `KPRWwVvXXXXF` when the bit remains set.
If the trace ends at `KPRWwV`, the dedicated 16-bit read did not return.

## Acceptance status

R10 is source-level only and has not been compiled or boot-tested in this
environment. D24-B remains unaccepted. Acceptance still requires one complete
two-vCPU boot with the previous regressions, GPU initialization and visible
test pattern, AP assembly and Rust entry, AP online lifecycle, per-CPU stack
guard checks, BSP-only scheduling, and permanent BSP idle all passing.


## Status superseded by later milestone evidence

This note records the diagnostic state at its own revision. The subsequent R17 integrated two-vCPU run accepted D24-B; the pending/unaccepted wording above is historical and is not the current project status. See `AERA-README.md` and `doc/D24-B-R17-AP-GS-BOOTSTRAP-FIX.md`.
