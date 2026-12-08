# Linux ABI L2-B FIX3 regression note

## FIX2 run evidence

The latest FIX2 serial output shows:

- PID 12 passed managed process exit and reaping; the scheduler benchmark
  exemption behaved as intended.
- PID 13 reached the successful `execve` image-replacement marker.
- The child completion marker did not appear.
- The kernel then reported a General Protection Fault at `iretq` in
  `isr_common`, with error code `0x10`.

The exception handler's displayed `CS=0x8` is the kernel handler CS. It is
not proof that the selector being restored by the faulting IRETQ was `0x8`.
The error code alone does not establish whether the invalid selector was CS,
SS, or another selector-related condition.

## FIX3 diagnostic change

`kernel/src/idt.rs` now calls a bounded diagnostic hook after
`exception_dispatch` selects the resume frame and before assembly restores the
selected frame's GPRs and executes `iretq`. For the first 32 selected CPL3
frames, the hook emits one `[IRET-FIX3]` record containing:

- selected frame address;
- interrupt vector and saved error-code slot;
- return RIP and CS;
- return RFLAGS;
- return RSP and SS.

This is the frame layout consumed by the existing `isr_common` restore path.
The hook does not change the selected frame, GDT, STAR, selectors, scheduler
policy, or process lifetime behavior. It is deliberately diagnostic: use the
next trace to determine the exact malformed field before implementing a
functional correction.

## Fedora 45 host verification

From the extracted project root, run:

```bash
bash build-linux-l2-b.sh
```

The script now requires at least one `[IRET-FIX3]` trace in addition to the
existing L2-A and L2-B acceptance markers. If the run still faults, preserve
both `linux-l2-b-logs/serial.log` and `linux-l2-b-logs/debugcon.log`; the
first `[IRET-FIX3]` entries immediately preceding the `#GP` are the key
artifacts. L2-B remains unaccepted until the child completion marker and the
script's final acceptance line are present.

This archive contains source changes only. It has not been compiled, tested,
or run in QEMU in the preparation environment.
