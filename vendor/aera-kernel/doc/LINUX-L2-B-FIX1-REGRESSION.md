# Linux L2-B FIX1 regression note

## Failure evidence

The first L2-B serial log showed:

- L2-B parent PID 13 was created and scheduled.
- Linux PID 12 completed the L2-A smoke test and invoked Linux `exit`.
- The CPU then raised #DF at `aera_process_exit_trampoline` (`call
  aera_process_exit_cleanup`).

The shared trampoline uses RDI as its dedicated cleanup-stack input. The
Linux SYSCALL exit path had switched RSP to the cleanup stack but had not
explicitly populated RDI. The native `int 0x80` path already populates RDI.

## FIX1

The Linux exit path now explicitly moves the cleanup-stack address into RDI,
then switches RSP, then jumps to the shared trampoline. No native ABI behavior
or trampoline calling convention is changed.

## Required host acceptance

Run `bash build-linux-l2-b.sh` on the Fedora host. Confirm that the output
contains the L1 and L2-A regression markers, then an L2-B successful image
replacement marker and child-process completion marker, and finally the
script's L2-B acceptance line. A clean compile or ISO build alone is not
runtime acceptance.
