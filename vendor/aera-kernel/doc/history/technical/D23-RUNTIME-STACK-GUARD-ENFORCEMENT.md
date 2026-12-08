# D23-J — Runtime stack-guard enforcement

**Status: RUNTIME VERIFIED — user-provided Fedora 45/QEMU run 2026-11-26 19:29:08.**

## Scope

D23-J extends the canary layouts introduced by D23-H and D23-I into the
execution path. The current CPU's reserved RSP0, double-fault IST1 and idle
stack canaries are checked by one shared policy function.

## Enforcement points

- Every common exception/IRQ entry calls `gdt::validate_runtime_stack_guards()`
  before FPU save, IRQ acknowledgement or scheduler work. A detected violation
  prints a fatal diagnostic and halts with interrupts disabled.
- Every `gdt::set_ring0_stack_top()` call validates the reserved canaries before
  publishing a new TSS.RSP0 value. This covers process, kernel-thread and idle
  stack transitions that already use the setter.
- Double-fault IST setup validates existing reserved guards before installing
  the IST1 pointer.
- The self-test deliberately corrupts/restores low and high canaries on the
  RSP0 and IST stack objects and verifies the live runtime policy rejects each
  corruption. Existing D23-H idle-stack corruption tests remain active.

## Limitations

Canaries are not unmapped guard pages and do not stop writes. Detection occurs
only at the documented validation points. If stack exhaustion triggers a
double fault before ordinary dispatch can run, this check cannot guarantee a
useful diagnostic. IST1 is checked for canary integrity and TSS pointer identity;
this does not prove the double-fault handler can recover from arbitrary stack
corruption. The D23-J guard-policy change does not itself add AP startup or scheduling.
The later integrated D25/D26 four-vCPU run exercises the same policy with all
four CPUs online; AP process and kernel-thread scheduling remain disabled.

## Acceptance

The user's 2026-11-26 19:29:08 four-vCPU QEMU log contains the runtime policy
PASS diagnostic: RSP0, IST1 and idle-stack guard corruption are rejected, and
TSS.RSP0 alignment plus CPU-local active-stack agreement are verified. The
same run completes the D24-D26 regression sequence, reports zero timer-
preemption failures and reaches permanent kernel idle.
