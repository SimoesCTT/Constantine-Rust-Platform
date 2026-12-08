# D36-C1 Acceptance Record

**Status: source implementation packaged; Fedora build and QEMU acceptance pending.**

D36-B R1 is the retained hardware-input baseline. This milestone adds the
Ring-3 ABI and a real kernel-created broker process. It is not accepted until
Fedora 45 verifies the complete keyboard IRQ1 → event queue → syscall 15 →
Ring-3 broker path and mouse IRQ12 → packet queue → syscall 15 → Ring-3 broker
path, while the existing AERA regression suite remains green.

Required serial/debugcon evidence:

- Existing D35-R5, D27, IPC, TheLevel, CopperList, graphics, storage (when the
  test disk is attached), scheduler and input initialization PASS markers.
- `[INPUT-BROKER] Created Ring-3 broker PID ... with READ-only input capability.`
- `AERA INPUT READY` after broker execution.
- `AERA INPUT EVENT` after physical/simulated keyboard and mouse events.
- No timer-preemption failures; permanent kernel idle after all test processes
  complete or the broker is deliberately left polling.

Required negative tests: wrong-PID capability, stale/invalid capability,
invalid output buffer and capacity outside 1..32. The invalid-buffer test must
prove that no input event is dequeued before the pointer check succeeds.

No Fedora compiler, QEMU, or physical input runtime result is asserted here.
