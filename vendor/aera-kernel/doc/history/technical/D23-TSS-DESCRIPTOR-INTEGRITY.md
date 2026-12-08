# D23-M — Per-CPU TSS descriptor integrity

## Goal

Validate the hardware-visible 64-bit Task State Segment descriptor, not only
the Rust `Tss` fields it references. The GDT descriptor is part of the CPU's
privilege-transition control plane; a correct `TSS.RSP0` value is insufficient
if the descriptor base, limit, type, presence or flags are corrupted.

## Implementation

- Decode the 16-byte TSS descriptor from GDT slots 5 and 6.
- Verify the decoded base equals the current CPU's actual `Tss` address.
- Verify the descriptor limit equals `size_of::<Tss>() - 1`.
- Require access byte `0x8B`: present, DPL 0, 64-bit busy TSS after `LTR`.
- Require descriptor flags/granularity to remain zero and the upper reserved
  half of the high descriptor word to remain zero.
- Validate immediately after `LTR`, from the common runtime stack-policy
  validator, and in the GDT self-test.
- Keep pre-`LTR` IST setup separate: before `gdt::init()` loads the descriptor,
  it validates reserved stack canaries directly and does not demand a live GDT
  descriptor. Once `LTR` has run, runtime stack-policy checks require the
  descriptor to be valid.
- Exercise negative cases on local descriptor copies: damaged low base, limit,
  access/type, flags and high base. The live GDT is never deliberately
  corrupted during the test.

## Expected diagnostic

```text
[CPU] PASS: Live per-CPU TSS descriptor base, limit, busy/present access byte and reserved flags validated; corrupted descriptor images rejected.
```

## Verification boundary and limitations

Source-level implementation only until a Fedora release build and QEMU run
show the expected diagnostic. The first bring-up exposed an ordering defect:
pre-`LTR` double-fault IST setup called the post-`LTR` descriptor validator.
The source now separates pre-load stack-canary checks from post-load descriptor
validation; this correction still requires user-side build and QEMU verification. The runtime check covers the currently loaded
BSP GDT/TSS; reserved AP slots are not loaded and AP startup remains disabled.
This does not introduce SMP, NMI-safe descriptor mutation, or physical-hardware
certification. Keep QEMU at `-smp 1`.
