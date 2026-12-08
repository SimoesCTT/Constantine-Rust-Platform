# D37-C-R7 — Runtime NMI / IST2 acceptance

## Scope

Exercise the dedicated vector-2 NMI path at runtime without entering the common ISR/FPU dispatcher.

## Changes

- Append an atomic NMI entry counter to `CpuLocal`; derive its assembly offset with `core::mem::offset_of!` and compile-time alignment/range assertions.
- Keep early AP-transition NMI handling GS-independent (`isr_nmi_early: iretq`).
- Full runtime `isr_nmi` performs a single locked GS-relative increment followed by `iretq`. It does not call Rust, log, acquire locks, touch FPU state, or issue an APIC EOI.
- Add `apic::send_nmi` using xAPIC ICR delivery mode `100b`, physical destination, and bounded delivery-status polling. Existing fixed-IPI behavior is unchanged.
- Add selected-CPU IST2 pointer/canary validation.
- Add a runtime probe after D25 admits all APs: target logical CPU 1, observe its NMI counter, then deliver the D25 fixed wake vector and wait for its acknowledgement. Since the fixed interrupt is maskable, its acknowledgement proves the AP returned from the NMI handler. Then inject an NMI into the BSP and verify its counter and stack guards.

## Acceptance

Expected serial marker:

```text
[SMP-NMI] PASS: targeted AP and BSP vector-2 NMIs entered on guarded IST2 stacks; AP resumed through IRETQ and acknowledged a subsequent fixed IPI; per-CPU entry counts and NMI stack canaries verified.
```

## Verification status

Source implementation only in this snapshot. Fedora 45 formatting, workspace tests, release build, image rebuild, and QEMU runtime execution have not been performed by this editing environment. Runtime acceptance remains pending until the marker above appears in a log from the rebuilt image.
