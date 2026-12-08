# D24-B R11 — In-assembly PCI read boundary probe

## Purpose

R9 and R10 both ended at `KPRWwV`. R10 changed the Command-register read to
a 16-bit `in ax, dx`, but the post-write read still did not emit its Rust-side
return marker (`v`). R11 adds one raw debugcon byte from inside the PCI read
assembly block, immediately after `in ax, dx` has completed.

## What changed

- Retains the R10 16-bit Command-register read and atomic dword write.
- Emits raw byte `r` from inside `read_command_register`, after the CFC input.
- Saves AX in R8W while emitting the marker, then restores AX before leaving
  the assembly block.
- The CF8 address write and CFC data read remain in the same assembly block.
  No Rust code or extra port I/O is inserted between those two PCI operations.
- The marker is emitted on both the initial read and the post-write read.
- Updates the debugcon inspector for the R11 marker sequence.

## Expected debugcon sequence

The expected successful prefix is `KPrRWwVrv`:
- `K`: kernel entry
- `P`: enter bus-master shutdown
- first `r`: initial CFC input completed
- `R`: initial read returned to Rust
- `W`: about to write
- `w`: atomic write returned
- `V`: post-write read entered
- second `r`: post-write CFC input completed inside assembly
- `v`: post-write read returned to Rust

Interpretation:
- `KPrRWwVr`: post-write CFC input completed, but the function did not return
  to its Rust caller.
- `KPrRWwV` without the second `r`: execution did not reach the instruction
  immediately after the CFC input.
- `KPrRWwVrv` followed by four hex digits and `S`/`F`: readback returned;
  `S` means Bus Master Enable is clear, `F` means it remains set.

This is a diagnostic build only. It does not prove a root cause until a QEMU
run produces the corresponding marker sequence and the complete regression
suite passes.
