# D37-C-R6 NMI IST2 implementation notes

AERA's shared ISR path saves general registers, increments per-CPU interrupt FPU scratch depth, and saves extended state before calling Rust. An NMI can arrive at any instruction boundary, including during those bookkeeping operations. Routing vector 2 through that common path risks re-entering partially updated state.

The D37-C-R6 design therefore uses TSS.IST2 and a dedicated assembly symbol. The processor switches to the current CPU's private NMI stack and builds the interrupt-return frame; the stub executes `iretq` without touching the interrupted software state. This deliberately provides only safe containment and return. Event capture, diagnostics, and recovery are deferred until an independently proven NMI-safe design exists.

IST1 remains reserved for double fault (vector 8). IST2 is NMI (vector 2). Each CPU receives separate guarded 16 KiB stack storage. The stack pointer is installed before `LTR` for both BSP and AP startup. The ordinary runtime guard validator checks the canaries and verifies the TSS IST fields against the expected stack tops.

Both early AP transition IDTs install the same assembly-only NMI stub with IST=0. This avoids relying on a TSS before LTR. Once the private TSS is loaded, the full IDT switches vector 2 to IST2.
