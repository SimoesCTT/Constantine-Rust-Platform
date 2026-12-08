# D27 — Multi-AP queue, migration and capacity stress

## Status

**RUNTIME VERIFIED — 2026-11-26 (Fedora 45/QEMU)**

D26 is runtime verified. D27 extends its validation with repeated multi-AP
workload waves and explicit bounded-capacity/recovery checks. The user's Fedora
45/QEMU run `logs/qemu-20261126-204111.log`, paired with
`logs/debugcon-20261126-204111.log`, contains the exact D27 PASS marker and all
required storage and D24-D26 regression evidence. Running
`scripts/verify-d27.sh` against this exact pair returned PASS. The test reaches
permanent kernel idle and QEMU is intentionally left running there.

## Scope and non-goals

D27 stress-tests the D26 cooperative, bounded, run-to-completion kernel-work
scheduler. It does not schedule arbitrary kernel threads or Ring-3 processes on
APs. The legacy kernel-thread table, wait queues, Ring-3 process table and
process scheduler remain BSP-only.

D27 does not add work stealing, automatic load balancing, AP timer preemption,
live-context migration, process migration, or unrestricted AP kernel work.
Callbacks are bounded, non-blocking test functions executed on the owning AP's
private guarded idle stack.

## Multi-AP wave protocol

The BSP executes 16 waves. Each wave:

1. Publishes 24 work items: eight initially assigned to each of AP1, AP2 and
   AP3.
2. Gives the first item on each queue a two-CPU affinity mask, then performs a
   cyclic queued migration: CPU1→CPU2, CPU2→CPU3, CPU3→CPU1. The three queues
   therefore remain balanced at eight items each.
3. Verifies queue depth, arms a three-AP callback rendezvous, and sends one
   scheduler IPI (`0xFB`) to each AP. The migrated callback on each AP waits on
   its own idle stack until all three APs have entered the same wave.
4. Waits for all 24 unique work IDs to reach COMPLETE before reusing callback
   argument slots in the next wave.
5. Checks callback CPU identity, IF enabled, interrupt depth zero, RSP within
   the owning AP's private idle stack, intact stack guards, and nonzero
   deterministic workload checksum.
6. Checks exact per-AP wake acknowledgement counts and final dispatch and
   migration accounting.

Across the 16 balanced waves, 384 wave callbacks complete, with 48 successful
queued migrations, 128 dispatches per AP, 16 migrations in and out per AP, and
16 scheduler wake acknowledgements per AP. The complete acceptance marker
reports 417 callbacks overall because it also includes the separate 32-item
capacity-drain probe and the one-item slot-reuse recovery callback.

## Capacity and recovery protocol

After the wave tests have drained:

- Fill CPU1's 32-entry queue and all 32 global work-item slots.
- Require the next CPU1 enqueue to fail specifically with
  `Per-CPU run queue is full`.
- Require an enqueue to otherwise-empty CPU2 to fail specifically with
  `Per-CPU scheduler work-item table is full`.
- Wake CPU1 and drain all 32 queued items, checking CPU identity and stack
  integrity.
- Enqueue and complete one additional item to prove completed table slots can
  be reused after saturation.

The enqueue validation order was changed to check destination queue capacity
before looking for a free global work-item slot. This makes the two capacity
errors independently testable without changing either fixed capacity.

## Runtime acceptance

Create the corrected storage fixture and build/boot on Fedora 45. If the R1
`aera-data.img` still exists, preserve it for diagnosis by renaming it first;
the builder intentionally refuses to overwrite an existing image:

```bash
if [[ -f aera-data.img ]]; then mv -v aera-data.img aera-data-r1-failed-128m.img; fi
bash scripts/mkdisk-data.sh
./scripts/mkiso.sh
./run-qemu.sh
```

The launcher must report D27 enabled and use exactly four vCPUs. Then verify
the exact serial/debugcon pair:

```bash
bash scripts/verify-d27.sh \
  logs/qemu-YYYYMMDD-HHMMSS.log \
  logs/debugcon-YYYYMMDD-HHMMSS.log
```

Acceptance requires:

- all D24/D25/D26 regression markers;
- live AHCI/GPT/FAT32 storage acceptance, including both file reads and full
  long-filename directory enumeration;
- the exact `[SCHED-D27] PASS` marker, including 16 waves, three-AP concurrent
  rendezvous, and 417 completions;
- no D27 FAIL, TIMEOUT, DISPATCH-ERROR or SKIP marker;
- exact AP queue dispatch/migration/wakeup accounting as checked by the kernel;
- permanent kernel idle.

The D27 verifier invokes `verify-t11-storage.sh` first. That in turn requires
the complete D24-D26 regression suite plus a real AHCI disk, GPT EFI partition,
FAT32 mount with more than 65,525 data clusters, exact short/long filename
reads, and directory enumeration. Only after that gate passes does the D27
verifier check the stress marker and permanent idle. Thus a D27 acceptance run
cannot pass while T11 storage is failing. A synthetic fixture can test verifier
control flow only; it is not runtime evidence.

## Runtime boundary and follow-on work

Even after D27 passes, only bounded cooperative kernel-work callbacks execute
on AP1–AP3. D27 does not authorize Ring-3 scheduling, kernel-thread migration,
work stealing, AP local timer preemption, or general multi-CPU service access.
Those require separate ownership, context-switch, FPU, interrupt and
synchronization milestones.



## Accepted runtime evidence — 2026-11-26

The accepted run reports:

- `[SCHED-D27] PASS`: 16 balanced waves; 417 callbacks; 48 cyclic queued
  migrations; three-AP concurrent rendezvous; exact per-AP wakeups and
  dispatch accounting; 32-entry AP queue and global table saturation rejected;
  queue drained and slot reuse recovered; CPU affinity, interrupt state,
  private idle stacks and guards verified.
- T11-A: AHCI disk initialized; real GPT EFI partition discovered; FAT32 mounted
  with 130,299 data clusters; 24-byte short-name and 27-byte long-name file
  reads verified; full long filename returned by directory enumeration.
- `[SCHED] Entering permanent kernel idle context.`

The exact verifier command used was:

```bash
bash scripts/verify-d27.sh \
  logs/qemu-20261126-204111.log \
  logs/debugcon-20261126-204111.log
```

The verifier returned PASS for D25, D26, T11 and D27. The QEMU instance is
expected to remain running at permanent idle; no QEMU shutdown or exit status is
required for this acceptance.
