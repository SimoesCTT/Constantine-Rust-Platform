# D24-B R16 — PCI callee/caller return-boundary probe

## R15 evidence

The supplied R15 debug console was exactly `KPRWwS`. The serial log ended
after `[VIRTIO] PCI memory decoding enabled.`. In the R15 source, `S` is the
last marker inside `pci::disable_bus_mastering`; `C` is the first statement
after the call in `virtio_gpu::map_and_probe`. No caller/MMIO markers appeared.

This does not prove whether the callee failed during its epilogue, whether a
CPU exception/reset occurred at the call boundary, or whether the caller marker
was not reached for another reason. It does establish that `map_region` was
not reached in the observed execution.

## R16 markers

- `Q`: immediately before calling `disable_bus_mastering`.
- `P`: entered `disable_bus_mastering`.
- `R`: initial PCI configuration read returned.
- `W`: immediately before the PCI command write helper.
- `w`: PCI write helper returned.
- `S`: final marker inside the callee's unsafe block.
- `T`: after leaving that block and constructing `Ok(())` in the callee.
- `C`: first marker in the caller after the call returns.
- `c`, `L`, `M`, and later MMIO markers retain their R15 meanings.

Expected sequence: `QPRWwSTC`. The first absent marker narrows the boundary.
The PCI CF8+CFC sequence remains atomic in one asm block. No serial output is
inserted into that transaction.

`S`/`T` only show software progress; R12's post-write PCI Command readback
remains intentionally omitted, so the device's bus-master bit is not verified.
R16 is not runtime-verified until built and run on the user's Fedora setup.
