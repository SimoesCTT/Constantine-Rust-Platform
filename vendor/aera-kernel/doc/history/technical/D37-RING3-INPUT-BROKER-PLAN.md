# D37 — Ring-3 input broker fan-out and client isolation

D36-C1 now provides the first real kernel-created Ring-3 input broker and the
capability-gated syscall 15 read path. D37 is therefore no longer the broker
creation milestone; it is the next layer above the D36-C1 substrate.

## D36-C1 foundation already present

- Keyboard IRQ1 and PS/2 mouse IRQ12 remain bounded kernel producers.
- Syscall 15 returns fixed-width `abi::InputEvent` records to the authorized
  broker only.
- The kernel creates a dedicated Ring-3 broker through the existing
  `AddressSpace` / `ProcessManager` path and injects a holder-bound READ-only
  input capability into its launch page.
- The broker has a separate writable event-buffer page and polls the syscall.

## D37 implementation goals

1. Replace polling-only consumption with an event-driven wakeup or bounded
   adaptive polling policy, without doing IPC or allocation in IRQ context.
2. Create kernel-owned broker IPC endpoints and issue attenuated send/receive
   capabilities to authorized Ring-3 clients.
3. Fan out normalized keyboard and pointer events with bounded queues,
   per-client backpressure, and explicit drop accounting.
4. Add client subscription and teardown semantics; revoke endpoint descendants
   when a client exits.
5. Prove a client receives broker-forwarded events but cannot read the kernel
   input queues or invoke the privileged device-read capability itself.
6. Keep The Husk behind Ring-3 capability proxies. Husk workloads must never
   issue kernel syscalls directly or access shared memory directly.

## Constraints

- Preserve D23 GS ownership and the current no-SWAPGS contract.
- Do not move keyboard/mouse decoding, queue ownership, IPC or formatting into
  interrupt handlers.
- Do not claim SMP Ring-3 scheduling; the existing Ring-3 scheduler remains
  BSP-only.
- Preserve the D35-R5 graphics, TheLevel, CopperList, IPC and D27 regressions.

D37 acceptance requires real keyboard and mouse events to reach at least one
Ring-3 client through broker IPC, plus unauthorized-client and queue-saturation
negative tests. D36-C1's Fedora/QEMU runtime gate remains prerequisite evidence.
