# D23-H — Per-CPU idle-stack guard integrity

## Purpose

D23-G gave each fixed `CpuLocal` slot its own 16 KiB idle stack. D23-H adds
boundary-integrity checks so a damaged stack cannot silently be installed as
TSS.RSP0 during a later idle transition.

## Layout

Each `CpuIdleStack` is 16-byte aligned and contains:

1. Two low-boundary `AtomicU64` canaries.
2. A 16 KiB usable byte array.
3. Two high-boundary `AtomicU64` canaries.

The stack grows down. The low canary is therefore the critical overflow
boundary. The high canary detects an incorrect write above the initial stack
top. The usable bounds exclude both guard regions; full-storage bounds include
them and are used for cross-slot overlap checks.

## Enforcement

`CpuLocal::idle_stack_top()` checks all four canaries before returning the
usable stack top. On corruption it returns zero. Every idle entry installs
that top through `gdt::set_ring0_stack_top`, which rejects zero and misaligned
stack pointers. The caller's existing fatal/error path therefore refuses to
install a damaged idle stack.

The boot self-test checks all eight reserved slots for:

- Exactly 16 KiB of usable stack bytes.
- 16-byte start and end alignment.
- Correct guard/usable/full-storage ordering and total size.
- Intact low and high canaries.
- Pairwise non-overlap of the complete storage regions.

It also flips and restores a low and high canary on the BSP slot and verifies
that each corruption is detected. This test runs during boot before the idle
stack is used as an execution stack.

## Limitations

Canaries are boundary sentinels, not unmapped guard pages. They detect boundary
corruption when checked, but do not detect arbitrary writes that remain within
the usable stack. This milestone does not implement AP startup, per-CPU run
queues, remote wakeups, IPI handling, cross-core scheduler synchronization or
SMP-safe device/resource ownership. Keep QEMU at `-smp 1`.

## Runtime acceptance

Pending a complete Fedora 45/QEMU run with the D23-H diagnostic and all prior
D22-B through D22-F and D23-A through D23-G regression checks passing.
