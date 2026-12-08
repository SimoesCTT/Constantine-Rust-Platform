# D23-O — Per-CPU GDT/TSS ownership and storage isolation

## Goal

Extend D23-N's loaded-BSP validation across the complete fixed-capacity
per-CPU descriptor-storage array. Before AP startup is considered, each
reserved logical CPU slot must have a distinct GDT/TSS object, the active
logical CPU must resolve to its own registered CPU-local record and GDT, and
inactive slots must remain unpublished and pristine.

## Implementation

- Walk all `MAX_CPUS` GDT objects using the same fixed slot index as the
  CPU-local registry.
- Check each GDT object's alignment and extent, the containment of its TSS
  within that GDT object, and pairwise non-overlap of all GDT/TSS storage
  objects.
- Validate the fixed null/code/data descriptor image in every slot, allowing
  only the hardware-maintained Accessed bit in code/data entries.
- Require the current CPU's TSS descriptor to decode to that slot's TSS and
  retain the D23-M busy/present, limit, flags and reserved-bit contract.
- Require every inactive slot to have no published CPU-local owner, no live
  TSS descriptor, and pristine RSP/IST/I/O-map state.
- Verify that the current GS-selected CPU-local record, logical ID, APIC
  identity, GDT array index and loaded GDTR all identify the same slot.
- Do not modify any live GDT/TSS while performing the checks. Existing D23-N
  and D23-M negative tests continue to use local descriptor copies.

## Expected diagnostic

```text
[GDT-D23O] PASS: Per-CPU GDT/TSS ownership, object isolation, active descriptor binding and pristine inactive slots verified.
```

## Runtime verification

**D23-O is runtime verified and accepted.** The user confirmed the completed
single-vCPU regression run reached permanent kernel idle. The subsequent
2026-11-26 D24-A diagnostic log independently reprinted the exact D23-O PASS
marker before the later, separate VirtIO-GPU stall. That later D24-A stall does
not invalidate the previously accepted D23-O baseline.

## Verification boundary and limitations

This milestone validates the fixed-capacity storage topology while only the BSP
is online. It does not start APs, load inactive GDTs, prove concurrent AP
publication, make shared kernel services SMP-safe, or establish NMI-safe
GDT/TSS mutation. Keep QEMU at `-smp 1`.
