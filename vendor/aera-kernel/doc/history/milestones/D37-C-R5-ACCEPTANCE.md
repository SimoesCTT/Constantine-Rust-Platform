# D37-C-R5 — Ring-3 input broker restart and client rebinding

## Objective

Exercise an actual Ring-3 broker process exit, destroy/revoke its process-owned
resources, create a replacement Ring-3 broker, and restore service for clients
that are still alive. The restart is performed by the kernel lifecycle hook
only after the old broker has been detached, terminated, and reaped.

## Runtime design

- The first Ring-3 broker uses a bounded one-successful-batch lifetime and exits
  through the ordinary `Exit` syscall. This is a deterministic lifecycle probe,
  not a kernel-forced termination.
- Client A and B store their delegated IPC READ handle in a separate user
  writable/non-executable data page at `0x00404000`. Their RX code reloads that
  handle for each blocking receive and retries if the old endpoint was closed.
- The process-exit trampoline calls `usermode::on_process_reaped(pid)` after
  the process-manager borrow has ended. This avoids recursively borrowing the
  process manager while constructing a replacement.
- When the reaped PID is the active broker, the supervisor creates a fresh
  Ring-3 broker, creates a new kernel-owned endpoint, registers each remaining
  client, and writes each newly delegated READ-only handle to that client's
  data page.
- Client exit retires its supervisor slot. A replacement broker is configured
  as the steady-state broker and is not configured for another forced restart.

## Security and ownership

- Broker input authority remains a PID-bound READ-only Device capability.
- Broker endpoint WRITE authority remains with the broker master handle.
- Each client receives only a delegated READ endpoint handle.
- The client handle is stored in a separate RW/NX page; executable code remains
  RX. The kernel writes a new handle only through its retained HHDM alias.
- Old endpoint handles are invalidated by the normal broker teardown path.
  The replacement uses a new endpoint object and fresh capability generation.
- The restart hook runs after process teardown and outside the process-manager
  critical borrow. The Ring-3 and legacy kernel-thread schedulers remain BSP-only.

## Expected QEMU evidence

The paired serial/debugcon logs must show, in order:

1. Initial broker PID and two client subscriptions.
2. Input delivery to both clients.
3. Initial broker PID exits and is reaped through the normal process-exit path.
4. `[INPUT-LIFECYCLE] Ring-3 broker PID ... exited; creating replacement generation.`
5. Replacement broker PID creation and at least one live-client rebind.
6. `[INPUT-LIFECYCLE] PASS: Ring-3 broker replaced ...; live clients rebound=...`
7. Input delivery continues to a client after the replacement marker.
8. Client teardown removes its subscriptions; final replacement broker teardown is clean.
9. Existing D27, TheLevel, CopperList, IPC, keyboard/mouse, syscall, and D37-C-R4 idle-accounting regressions remain passing.

A self-test marker from `ipc::input_lifecycle_self_test()` is not a substitute
for these process-level markers.

## Verification boundary

The static verifier checks source wiring and authority shape. This package has
not been compiled or executed in the authoring environment. Fedora 45
`x86_64-unknown-none` release build and QEMU paired-log acceptance are required.
