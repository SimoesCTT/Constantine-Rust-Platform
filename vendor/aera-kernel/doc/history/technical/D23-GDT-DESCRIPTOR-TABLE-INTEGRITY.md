# D23-N — Loaded GDT descriptor-table integrity

## Goal

Extend D23-M's hardware-visible TSS descriptor validation to the complete
fixed GDT contract used by the current CPU. Validate both the in-memory table
and the processor's loaded descriptor-table state; do not infer correctness
from Rust-side constants alone.

## Implementation

- Validate the null descriptor exactly and validate all architectural code/data
  descriptor fields in GDT slots 1–4 while allowing only the processor-managed
  Accessed bit (descriptor bit 40) to be either clear or set.
- Preserve the TSS descriptor in slots 5–6 as a separately decoded 16-byte
  descriptor; D23-M continues to validate its base, limit, busy/present access
  byte, flags and reserved bits.
- Read GDTR with `SGDT` and require its base and limit to identify the current
  CPU's GDT object and the seven-entry table extent.
- Read back CS, DS, ES, FS, GS, SS and TR. Require CS=`0x08`, all data selectors
  to equal `0x10`, and TR=`0x28`.
- Run loaded-table validation immediately after `LGDT`/segment reload/`LTR`.
- Exercise both legal Accessed-bit states for every code/data descriptor, then
  exercise negative cases against local copies of each fixed descriptor. The
  live GDT is never corrupted during the test.

## Expected diagnostic

```text
[GDT] PASS: Loaded GDT base/limit, null and code/data descriptors, active segment selectors and task register validated; corrupted descriptor images rejected.
```

## Runtime acceptance (2026-11-25)

The user's Fedora/QEMU run `qemu-20261125-232710.log` prints the expected
loaded-table PASS diagnostic, validates GDTR base/limit and active selectors,
passes the live TSS descriptor validator, retains the previous CPU/memory/
process/GPU/scheduler regression checks, and reaches permanent kernel idle.
The processor-managed Accessed bit is the only masked field; all other fixed
descriptor bits remain exact. D23-N is runtime accepted for the single-vCPU
configuration.

## Verification boundary and limitations

The test validates the currently executing BSP's loaded GDT. It does not load
or activate AP GDTs, add AP startup, prove cross-core descriptor mutation safe,
or enable SMP. Keep QEMU at `-smp 1`. Runtime acceptance is based on the
user-supplied log; no independent build or boot is claimed here.
