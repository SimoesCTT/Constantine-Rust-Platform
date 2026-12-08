# D24-B R12 — PCI no-readback and AP publication ordering

## Evidence motivating R12

The user's R11 two-vCPU run ended with debugcon `KPrRWwV`. In the R11 source,
`P` begins `disable_bus_mastering`, the pre-write `read_command_register`
emits `r` after its CFC input and returns before `R`, `W` precedes the Command
write, `w` follows the write helper, and `V` precedes the post-write read.
There is no second `r`. The serial log also stops after PCI memory decoding
enabled. Thus the pre-write read and write helper return; the post-write read
is the operation not shown to complete. This is a boundary observation, not
a diagnosis of why the post-write read fails.

## R12 changes

1. `disable_bus_mastering` obtains the pre-write Command value from the
   established dword `read_config` path.
2. It clears Bus Master Enable and calls the existing atomic dword
   `write_command_register` path, which writes zero to the adjacent PCI Status
   halfword. It performs no post-write readback.
3. Debugcon `S` means the write helper returned. It does **not** mean the
   device's Command bit was verified clear. Caller messages and comments state
   this limitation explicitly.
4. The BSP stores `goto_address` before its following `kprintln!`; debugcon
   `B`/`b` bracket the atomic store.
5. AP failure paths emit debugcon `F` only and avoid COM1 formatting.

## Expected next evidence

The PCI diagnostic prefix should progress through `P R W w S`. The AP
publication should then produce `B b`. The AP assembly entry emits `A`, and
Rust AP entry emits `R`. An AP initialization failure emits `F` without a
serial message. AP Online still requires the lifecycle and private-idle-stack
PASS evidence in the serial log.

## Safety and acceptance caveat

The absence of readback is a diagnostic workaround, not proof that PCI Bus
Master Enable is clear. The driver must continue to retain/quarantine DMA
backing appropriately across reset and recovery. D24-B is not accepted until
one two-vCPU boot passes all previous tests, GPU presentation, AP Online and
private idle, and permanent BSP idle.

## R14 compile correction

The R13 build exposed six `E0133` errors in the BSP fatal-stop paths in
`kernel/src/main.rs`: inline `cli; hlt` assembly was outside an unsafe context.
R14 wraps those six assembly invocations in explicit `unsafe` blocks. This is a
compile-safety correction only; it does not alter PCI transactions, AP startup,
interrupt state, or scheduler ownership.
