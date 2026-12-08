# D24-B R15 — PCI caller and MMIO mapping boundary probe

## Purpose

R14's independent debug console ended at `KPRWwS`. In `pci::disable_bus_mastering`,
`S` is emitted after the atomic PCI write helper returns and immediately before
the function returns `Ok(())`. The serial log stopped at the preceding
`[VIRTIO] PCI memory decoding enabled.` line. R15 therefore does not alter the
PCI transaction or AP startup. It instruments the caller return and the next
MMIO mapping operations.

## Marker definitions

- `C`: `disable_bus_mastering` returned to `map_and_probe` (the result is then
  checked with `?`).
- `c`: the following COM1 `kprintln!` returned.
- `L`: common-region length validation completed.
- `M` / `m`: immediately before / after the common-region `map_region` call.
- `N` / `n`: immediately before / after the notify-region mapping call.
- `I` / `i`: immediately before / after the ISR-region mapping call.
- `D` / `d`: immediately before / after the optional device-region mapping call.
- Within `map_region`, slots 0–3 emit three markers each. The middle marker
  is emitted whenever `vm::map_mmio_range` returns, whether it returned `Ok`
  or `Err`; an error then propagates to the caller:
  - common: `0` before `vm::map_mmio_range`, `1` after it returns, `2` after
    the `[VIRTIO-MMIO]` serial diagnostic returns;
  - notify: `3`, `4`, `5` in the same order;
  - ISR: `6`, `7`, `8`;
  - device: `9`, `a`, `b`.

No diagnostic is inserted between PCI CF8 and CFC operations. All new markers
use the independent ISA debug console at port 0xE9, not COM1.

## Interpretation

- `...S` without `C`: stop at or immediately after the PCI helper's return
  boundary; investigate generated caller/return path next.
- `...SC` without `c`: caller resumed, but its COM1 message did not return.
- `...SCcLM0` without `1`: common-region `vm::map_mmio_range` did not return.
- `...SCcLM01` without `2`: common-region mapping returned `Ok` or `Err`;
  if the serial log reports a mapping error, it returned `Err`; otherwise its
  COM1 diagnostic did not return.
- `...SCcLM012m`: common region mapped and logged successfully.
- Later marker triplets localize notify, ISR and optional device mapping in the
  same way.

These markers locate execution only. They do not establish that the PCI
Bus Master Enable bit is clear; R12 still intentionally omits post-write
readback. AP startup is not changed and D24-B remains unaccepted until the
full two-vCPU regression, GPU presentation, AP Online checks and permanent BSP
idle all pass in one boot.


## Status superseded by later milestone evidence

This note records the diagnostic state at its own revision. The subsequent R17 integrated two-vCPU run accepted D24-B; the pending/unaccepted wording above is historical and is not the current project status. See `AERA-README.md` and `doc/D24-B-R17-AP-GS-BOOTSTRAP-FIX.md`.
