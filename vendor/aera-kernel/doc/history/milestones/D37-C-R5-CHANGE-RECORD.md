# D37-C-R5 change record

- Added two Ring-3 broker bytecode generations: a deterministic one-shot
  initial broker and a steady-state replacement broker.
- Moved client delegated endpoint handles out of RX code into separate RW/NX
  data pages. Client code reloads the handle on each receive and retries after
  endpoint invalidation.
- Added fixed-capacity atomic broker/client supervisor records.
- Wired process-reaped notification into both successful process-exit
  continuation paths, after the process-manager borrow is released.
- On actual broker PID reaping, create a new Ring-3 broker and endpoint,
  re-register all still-live clients, and publish fresh READ-only handles into
  their data pages.
- Client reaping clears its supervisor slot. Replacement generation is
  one-shot; the steady-state replacement is not repeatedly restarted.
- Added `D37-C-R5-ACCEPTANCE.md`, `D37-C-R5-FEDORA-RUNBOOK.md`, and
  `scripts/verify-d37c-r5-broker-restart.py`.
- Static source verification: 16/16. D37-C-R4 idle verifier: 15/15.
- Cargo build and QEMU runtime acceptance have not been run in the authoring
  environment. Do not mark this milestone runtime accepted until paired logs
  show the Ring-3 broker exit/reap, replacement PID, client rebind, and
  post-replacement input delivery.
