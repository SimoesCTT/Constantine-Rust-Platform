//! D21-I/D23-D architectural x87/SSE/AVX context management.
//!
//! Uses XSAVE/XRSTOR with a deliberately small XCR0 policy (x87, SSE, AVX).
//! CPUs without XSAVE retain the D21-H FXSAVE fallback. AVX-512 and other
//! supervisor/extended components remain disabled until a later policy. D23-D
//! stores interrupt scratch and the restore selector in CpuLocal. D24 verifies
//! each AP supports the BSP's immutable XCR0/XSAVE policy before publication.

use core::arch::asm;
use core::sync::atomic::{AtomicBool, Ordering};

// D24-N: an assembly-only window captures architectural XSTATE immediately
// before STI and immediately after the AP's asynchronous fixed IPI returns.
// It uses GPRs only between the two saves, so the comparison measures the
// actual interrupt-entry/return preservation path rather than Rust ABI effects.
core::arch::global_asm!(
    r#"
    .section .text
    .code64
    .global aera_d24n_interrupt_window
    .type aera_d24n_interrupt_window,@function
 aera_d24n_interrupt_window:
    push rbx
    push r12
    push r13
    push r14
    push r15
    mov r12, rdi                 /* before image */
    mov r13, rsi                 /* after image */
    mov r14, rdx                 /* open-sequence pointer */
    mov r15, rcx                 /* acknowledgement pointer */
    mov rbx, r8                  /* expected sequence */

    mov rax, qword ptr [rip + AERA_XSAVE_ENABLED]
    test rax, rax
    jz 1f
    mov eax, dword ptr [rip + AERA_XSAVE_MASK]
    mov edx, dword ptr [rip + AERA_XSAVE_MASK + 4]
    xsave64 [r12]
    jmp 2f
1:
    fxsave64 [r12]
2:
    mov qword ptr [r14], rbx     /* publish interruptible window */
    mfence
    mov r10d, 100000000          /* bounded wait */
    sti
3:
    cmp qword ptr [r15], rbx
    je 4f
    dec r10d
    jnz 3b
    cli
    xor r11d, r11d              /* timeout */
    jmp 5f
4:
    cli
    mov r11d, 1                 /* exact interrupt acknowledged */
5:
    mov qword ptr [r14], 0       /* close window before returning */
    mfence
    mov rax, qword ptr [rip + AERA_XSAVE_ENABLED]
    test rax, rax
    jz 6f
    mov eax, dword ptr [rip + AERA_XSAVE_MASK]
    mov edx, dword ptr [rip + AERA_XSAVE_MASK + 4]
    xsave64 [r13]
    jmp 7f
6:
    fxsave64 [r13]
7:
    mov eax, r11d
    pop r15
    pop r14
    pop r13
    pop r12
    pop rbx
    ret
    .size aera_d24n_interrupt_window, .-aera_d24n_interrupt_window
"#
);

pub const FXSAVE_AREA_SIZE: usize = 512;
pub const XSAVE_AREA_CAPACITY: usize = 4096;
const XSAVE_HEADER_SIZE: usize = 64;
const XCR0_X87: u64 = 1 << 0;
const XCR0_SSE: u64 = 1 << 1;
const XCR0_AVX: u64 = 1 << 2;
const XCR0_BASE: u64 = XCR0_X87 | XCR0_SSE;
const XCR0_AVX_SET: u64 = XCR0_BASE | XCR0_AVX;

#[repr(C, align(64))]
#[derive(Clone, Copy)]
pub struct FpuState {
    #[allow(dead_code)]
    bytes: [u8; XSAVE_AREA_CAPACITY],
}

const _: [(); XSAVE_AREA_CAPACITY] = [(); core::mem::size_of::<FpuState>()];
const _: [(); 64] = [(); core::mem::align_of::<FpuState>()];

impl FpuState {
    pub const fn zeroed() -> Self {
        Self {
            bytes: [0; XSAVE_AREA_CAPACITY],
        }
    }
}

/// Read by the common interrupt assembly. Values are published before IDT
/// installation and remain immutable while the single CPU is running.
#[no_mangle]
#[used]
pub static mut AERA_XSAVE_MASK: u64 = XCR0_BASE;
#[no_mangle]
#[used]
pub static mut AERA_XSAVE_ENABLED: u64 = 0;

static mut INITIAL_STATE: FpuState = FpuState::zeroed();
static mut KERNEL_STATE: FpuState = FpuState::zeroed();
static AVX_ACTIVE: AtomicBool = AtomicBool::new(false);

#[inline]
pub fn avx_enabled() -> bool {
    AVX_ACTIVE.load(Ordering::Acquire)
}

unsafe fn read_xcr0() -> u64 {
    let low: u32;
    let high: u32;
    asm!("xgetbv", in("ecx") 0u32, out("eax") low, out("edx") high, options(nostack));
    ((high as u64) << 32) | low as u64
}

unsafe fn write_xcr0(value: u64) {
    asm!(
        "xsetbv",
        in("ecx") 0u32,
        in("eax") value as u32,
        in("edx") (value >> 32) as u32,
        options(nostack)
    );
}

#[inline(always)]
unsafe fn save_state(destination: *mut FpuState, mask: u64, use_xsave: bool) {
    if use_xsave {
        asm!(
            "xsave64 [{}]",
            in(reg) destination,
            in("eax") mask as u32,
            in("edx") (mask >> 32) as u32,
            options(nostack)
        );
    } else {
        asm!("fxsave64 [{}]", in(reg) destination, options(nostack));
    }
}

/// Configure CR0/CR4 and the boot-wide XSAVE policy before IDT setup.
/// XCR0 enables only x87+SSE+AVX; AVX-512 and all other components stay off.
pub unsafe fn init() -> Result<(), &'static str> {
    for pointer in [
        crate::cpu::interrupt_fpu_scratch_slot(0)
            .ok_or("CPU-local XSAVE scratch slot 0 is missing")? as usize,
        core::ptr::addr_of!(INITIAL_STATE) as usize,
        core::ptr::addr_of!(KERNEL_STATE) as usize,
    ] {
        if pointer & 0x3f != 0 {
            return Err("XSAVE storage is not 64-byte aligned");
        }
    }

    let basic = core::arch::x86_64::__cpuid(0);
    let features = core::arch::x86_64::__cpuid(1);
    const CPUID_FPU: u32 = 1 << 0;
    const CPUID_FXSR: u32 = 1 << 24;
    const CPUID_SSE: u32 = 1 << 25;
    const CPUID_SSE2: u32 = 1 << 26;
    const CPUID_XSAVE: u32 = 1 << 26;
    const CPUID_AVX: u32 = 1 << 28;
    if features.edx & (CPUID_FPU | CPUID_FXSR | CPUID_SSE | CPUID_SSE2)
        != (CPUID_FPU | CPUID_FXSR | CPUID_SSE | CPUID_SSE2)
    {
        return Err("CPU lacks required x87/FXSR/SSE/SSE2 support");
    }

    let cr0: u64;
    asm!("mov {}, cr0", out(reg) cr0, options(nomem, nostack, preserves_flags));
    let configured_cr0 = (cr0 | (1 << 1) | (1 << 5)) & !((1 << 2) | (1 << 3));
    asm!("mov cr0, {}", in(reg) configured_cr0, options(nomem, nostack, preserves_flags));

    let cr4: u64;
    asm!("mov {}, cr4", out(reg) cr4, options(nomem, nostack, preserves_flags));
    let mut configured_cr4 = (cr4 | (1 << 9) | (1 << 10)) & !(1 << 18);

    let mut use_xsave = false;
    let mut avx = false;
    let mut mask = XCR0_BASE;
    let mut area_size = FXSAVE_AREA_SIZE;

    if basic.eax >= 0x0d && features.ecx & CPUID_XSAVE != 0 {
        let supported = core::arch::x86_64::__cpuid_count(0x0d, 0);
        let supported_mask = ((supported.edx as u64) << 32) | supported.eax as u64;
        if supported_mask & XCR0_BASE != XCR0_BASE {
            return Err("XSAVE CPU does not expose required x87/SSE state components");
        }
        avx = features.ecx & CPUID_AVX != 0 && supported_mask & XCR0_AVX != 0;
        mask = if avx { XCR0_AVX_SET } else { XCR0_BASE };

        configured_cr4 |= 1 << 18; // CR4.OSXSAVE
        asm!("mov cr4, {}", in(reg) configured_cr4, options(nomem, nostack, preserves_flags));
        write_xcr0(mask);
        let actual_xcr0 = read_xcr0();
        if actual_xcr0 & mask != mask || actual_xcr0 & !mask != 0 {
            return Err("XCR0 read-back differs from the selected AERA state policy");
        }

        let enabled = core::arch::x86_64::__cpuid_count(0x0d, 0);
        area_size = enabled.ebx as usize;
        if area_size < FXSAVE_AREA_SIZE + XSAVE_HEADER_SIZE
            || area_size > XSAVE_AREA_CAPACITY
            || area_size & 0x3f != 0
        {
            return Err("CPU XSAVE area size is outside AERA's aligned 4096-byte capacity");
        }
        use_xsave = true;
    } else {
        asm!("mov cr4, {}", in(reg) configured_cr4, options(nomem, nostack, preserves_flags));
    }

    AVX_ACTIVE.store(use_xsave && avx, Ordering::Release);
    core::ptr::write_volatile(core::ptr::addr_of_mut!(AERA_XSAVE_MASK), mask);
    core::ptr::write_volatile(
        core::ptr::addr_of_mut!(AERA_XSAVE_ENABLED),
        use_xsave as u64,
    );

    // A zeroed standard-format XSAVE header has XSTATE_BV=0, so XRSTOR
    // initializes every selected component (including all XMM/YMM registers).
    // The legacy fallback explicitly initializes x87, MXCSR and XMM0-XMM15.
    core::ptr::write_bytes(
        core::ptr::addr_of_mut!(INITIAL_STATE).cast::<u8>(),
        0,
        XSAVE_AREA_CAPACITY,
    );
    if use_xsave {
        asm!(
            "xrstor64 [{}]",
            in(reg) core::ptr::addr_of!(INITIAL_STATE),
            in("eax") mask as u32,
            in("edx") (mask >> 32) as u32,
            out("xmm0") _, out("xmm1") _, out("xmm2") _, out("xmm3") _,
            out("xmm4") _, out("xmm5") _, out("xmm6") _, out("xmm7") _,
            out("xmm8") _, out("xmm9") _, out("xmm10") _, out("xmm11") _,
            out("xmm12") _, out("xmm13") _, out("xmm14") _, out("xmm15") _,
            options(nostack)
        );
    } else {
        asm!("fninit", options(nostack));
        let default_mxcsr: u32 = 0x1f80;
        asm!("ldmxcsr [{}]", in(reg) &default_mxcsr, options(readonly, nostack, preserves_flags));
        asm!(
            "pxor xmm0, xmm0", "pxor xmm1, xmm1", "pxor xmm2, xmm2", "pxor xmm3, xmm3",
            "pxor xmm4, xmm4", "pxor xmm5, xmm5", "pxor xmm6, xmm6", "pxor xmm7, xmm7",
            "pxor xmm8, xmm8", "pxor xmm9, xmm9", "pxor xmm10, xmm10", "pxor xmm11, xmm11",
            "pxor xmm12, xmm12", "pxor xmm13, xmm13", "pxor xmm14, xmm14", "pxor xmm15, xmm15",
            out("xmm0") _, out("xmm1") _, out("xmm2") _, out("xmm3") _,
            out("xmm4") _, out("xmm5") _, out("xmm6") _, out("xmm7") _,
            out("xmm8") _, out("xmm9") _, out("xmm10") _, out("xmm11") _,
            out("xmm12") _, out("xmm13") _, out("xmm14") _, out("xmm15") _,
            options(nostack, preserves_flags)
        );
    }
    save_state(core::ptr::addr_of_mut!(INITIAL_STATE), mask, use_xsave);
    core::ptr::copy_nonoverlapping(
        core::ptr::addr_of!(INITIAL_STATE),
        core::ptr::addr_of_mut!(KERNEL_STATE),
        1,
    );
    crate::cpu::set_fpu_restore_ptr(core::ptr::addr_of!(KERNEL_STATE))?;

    if use_xsave {
        crate::kprintln!(
            "[FPU] XSAVE enabled: XCR0={:#x}, area={} bytes, mask={:#x}, 64-byte aligned.",
            mask,
            area_size,
            mask
        );
        if avx {
            crate::kprintln!(
                "[FPU] AVX/YMM state enabled; AVX-512 and other XSTATE components remain disabled."
            );
        } else {
            crate::kprintln!("[FPU] XSAVE active without AVX; x87/SSE state only.");
        }
    } else {
        crate::kprintln!("[FPU] XSAVE unavailable; using 512-byte FXSAVE fallback (AVX disabled).");
    }
    Ok(())
}

/// Configure architectural extended state on a secondary CPU using the
/// immutable policy selected by the BSP. APs remain interrupt-disabled during
/// D24, so no shared scheduler/kernel-thread XSTATE image is accessed here.
pub unsafe fn init_ap(cpu_index: usize) -> Result<(), &'static str> {
    let features = core::arch::x86_64::__cpuid(1);
    const REQUIRED: u32 = (1 << 0) | (1 << 24) | (1 << 25) | (1 << 26);
    if features.edx & REQUIRED != REQUIRED {
        return Err("AP lacks required x87/FXSR/SSE/SSE2 support");
    }

    let use_xsave = core::ptr::read_volatile(core::ptr::addr_of!(AERA_XSAVE_ENABLED)) != 0;
    let mask = core::ptr::read_volatile(core::ptr::addr_of!(AERA_XSAVE_MASK));
    let cr0: u64;
    asm!("mov {}, cr0", out(reg) cr0, options(nomem, nostack, preserves_flags));
    let configured_cr0 = (cr0 | (1 << 1) | (1 << 5)) & !((1 << 2) | (1 << 3));
    asm!("mov cr0, {}", in(reg) configured_cr0, options(nomem, nostack, preserves_flags));

    let cr4: u64;
    asm!("mov {}, cr4", out(reg) cr4, options(nomem, nostack, preserves_flags));
    let mut configured_cr4 = (cr4 | (1 << 9) | (1 << 10)) & !(1 << 18);
    if use_xsave {
        if features.ecx & (1 << 26) == 0 || core::arch::x86_64::__cpuid(0).eax < 0x0d {
            return Err("BSP selected XSAVE but AP does not support XSAVE");
        }
        let supported = core::arch::x86_64::__cpuid_count(0x0d, 0);
        let supported_mask = ((supported.edx as u64) << 32) | supported.eax as u64;
        if supported_mask & mask != mask {
            return Err("AP does not support the BSP XCR0 state mask");
        }
        if mask & XCR0_AVX != 0 && features.ecx & (1 << 28) == 0 {
            return Err("BSP selected AVX state but AP does not advertise AVX");
        }
        let area_size = supported.ebx as usize;
        if area_size < FXSAVE_AREA_SIZE + XSAVE_HEADER_SIZE
            || area_size > XSAVE_AREA_CAPACITY
            || area_size & 0x3f != 0
        {
            return Err("AP XSAVE area size is outside AERA's aligned storage capacity");
        }
        configured_cr4 |= 1 << 18;
        asm!("mov cr4, {}", in(reg) configured_cr4, options(nomem, nostack, preserves_flags));
        write_xcr0(mask);
        if read_xcr0() != mask {
            return Err("AP XCR0 readback differs from the BSP state policy");
        }
        asm!("xrstor64 [{}]", in(reg) core::ptr::addr_of!(INITIAL_STATE), in("eax") mask as u32, in("edx") (mask >> 32) as u32, options(nostack));
    } else {
        asm!("mov cr4, {}", in(reg) configured_cr4, options(nomem, nostack, preserves_flags));
        asm!("fxrstor64 [{}]", in(reg) core::ptr::addr_of!(INITIAL_STATE), options(nostack));
    }
    let scratch = crate::cpu::interrupt_fpu_scratch_slot_for(cpu_index, 0)
        .ok_or("AP XSAVE scratch slot is missing")?;
    crate::cpu::set_fpu_restore_ptr_for(cpu_index, scratch as *const FpuState)?;
    Ok(())
}

/// Save the live kernel x87/SSE/AVX state into a kernel-thread-owned image.
pub(crate) fn save_kernel_thread_state(destination: *mut FpuState) -> Result<(), &'static str> {
    if destination.is_null() || (destination as usize & 0x3f) != 0 {
        return Err("Kernel-thread XSAVE destination is null or misaligned");
    }
    unsafe {
        let mask = core::ptr::read_volatile(core::ptr::addr_of!(AERA_XSAVE_MASK));
        let enabled = core::ptr::read_volatile(core::ptr::addr_of!(AERA_XSAVE_ENABLED)) != 0;
        save_state(destination, mask, enabled);
    }
    Ok(())
}

/// Restore the selected kernel thread's x87/SSE/AVX image.
pub(crate) fn restore_kernel_thread_state(source: *const FpuState) -> Result<(), &'static str> {
    if source.is_null() || (source as usize & 0x3f) != 0 {
        return Err("Kernel-thread XRSTOR source is null or misaligned");
    }
    unsafe {
        let mask = core::ptr::read_volatile(core::ptr::addr_of!(AERA_XSAVE_MASK));
        let enabled = core::ptr::read_volatile(core::ptr::addr_of!(AERA_XSAVE_ENABLED)) != 0;
        if enabled {
            asm!("xrstor64 [{}]", in(reg) source, in("eax") mask as u32, in("edx") (mask >> 32) as u32, options(nostack));
        } else {
            asm!("fxrstor64 [{}]", in(reg) source, options(nostack));
        }
    }
    Ok(())
}

// D24-M: dedicated per-CPU AP work-boundary images. These are deliberately
// separate from CpuLocal interrupt scratch slots; scratch slot zero is used
// only as the post-callback observation image while the AP has IF=0.
static mut AP_WORK_ORIGINAL: [FpuState; crate::cpu::MAX_CPUS] =
    [FpuState::zeroed(); crate::cpu::MAX_CPUS];
static mut AP_WORK_VERIFY: [FpuState; crate::cpu::MAX_CPUS] =
    [FpuState::zeroed(); crate::cpu::MAX_CPUS];
// D24-N: independent before/after images for the asynchronous AP interrupt probe.
static mut AP_INTERRUPT_BEFORE: [FpuState; crate::cpu::MAX_CPUS] =
    [FpuState::zeroed(); crate::cpu::MAX_CPUS];
static mut AP_INTERRUPT_AFTER: [FpuState; crate::cpu::MAX_CPUS] =
    [FpuState::zeroed(); crate::cpu::MAX_CPUS];

extern "C" {
    fn aera_d24n_interrupt_window(
        before: *mut FpuState,
        after: *mut FpuState,
        open_sequence: *const core::sync::atomic::AtomicU64,
        ack_sequence: *const core::sync::atomic::AtomicU64,
        sequence: u64,
    ) -> u64;
}

/// Open a bounded IF-enabled window on the AP and compare the full architectural
/// state immediately before and after one BSP-targeted fixed IPI.
pub(crate) fn ap_interrupt_xstate_probe(
    cpu_index: usize,
    open_sequence: &core::sync::atomic::AtomicU64,
    ack_sequence: &core::sync::atomic::AtomicU64,
    sequence: u64,
) -> Result<(), &'static str> {
    if cpu_index == 0 || cpu_index >= crate::cpu::MAX_CPUS || crate::cpu::interrupt_depth() != 0 {
        return Err("D24-N XSTATE probe requires an AP in non-interrupt context");
    }
    let before = unsafe { core::ptr::addr_of_mut!(AP_INTERRUPT_BEFORE[cpu_index]) };
    let after = unsafe { core::ptr::addr_of_mut!(AP_INTERRUPT_AFTER[cpu_index]) };
    if (before as usize) & 63 != 0 || (after as usize) & 63 != 0 || before == after {
        return Err("D24-N before/after XSTATE images are not distinct and aligned");
    }
    unsafe {
        core::ptr::write_bytes(before.cast::<u8>(), 0, XSAVE_AREA_CAPACITY);
        core::ptr::write_bytes(after.cast::<u8>(), 0, XSAVE_AREA_CAPACITY);
        let acknowledged =
            aera_d24n_interrupt_window(before, after, open_sequence, ack_sequence, sequence);
        if acknowledged != 1 {
            return Err("D24-N timed out waiting for the asynchronous AP interrupt");
        }
        let expected = before.cast::<u8>();
        let observed = after.cast::<u8>();
        for offset in 0..XSAVE_AREA_CAPACITY {
            if core::ptr::read_volatile(expected.add(offset))
                != core::ptr::read_volatile(observed.add(offset))
            {
                return Err("D24-N AP XSTATE changed across interrupt entry/return");
            }
        }
    }
    Ok(())
}

/// Run one AP callback behind a complete architectural-state boundary.
///
/// Sequence: snapshot live AP state; install a non-initial x87/MXCSR/SSE and,
/// when enabled, AVX sentinel; snapshot sentinel; execute Rust callback;
/// restore sentinel and capture the full 4-KiB image into the AP's reserved
/// interrupt scratch slot; compare all bytes; finally restore the AP's exact
/// pre-boundary image before returning to the caller.
pub(crate) fn ap_work_xstate_boundary(
    cpu_index: usize,
    callback: extern "C" fn(*mut ()),
    context: *mut (),
) -> Result<(), &'static str> {
    if cpu_index >= crate::cpu::MAX_CPUS || cpu_index == 0 {
        return Err("D24-M XSTATE boundary requires a valid non-BSP CPU index");
    }
    if crate::cpu::interrupt_depth() != 0 {
        return Err("D24-M XSTATE boundary cannot run inside interrupt context");
    }
    let original = unsafe { core::ptr::addr_of_mut!(AP_WORK_ORIGINAL[cpu_index]) };
    let verify = unsafe { core::ptr::addr_of_mut!(AP_WORK_VERIFY[cpu_index]) };
    let observed = crate::cpu::interrupt_fpu_scratch_slot_for(cpu_index, 0)
        .ok_or("D24-M AP observation scratch image is unavailable")?;
    if (original as usize) & 63 != 0
        || (verify as usize) & 63 != 0
        || (observed as usize) & 63 != 0
        || original as usize == verify as usize
    {
        return Err("D24-M XSTATE images are not independently 64-byte aligned");
    }

    let mask = unsafe { core::ptr::read_volatile(core::ptr::addr_of!(AERA_XSAVE_MASK)) };
    let use_xsave =
        unsafe { core::ptr::read_volatile(core::ptr::addr_of!(AERA_XSAVE_ENABLED)) != 0 };

    unsafe {
        // The original image is not byte-compared; XRSTOR consumes only
        // architectural fields selected by XSTATE_BV/XCR0. Avoid a pre-save
        // buffer clear here so no vectorized memset can perturb live AP state.
        save_state(original, mask, use_xsave);

        // Zero the destination before installing the sentinel. The sentinel
        // writes and save instruction share one asm block, preventing compiler
        // SIMD code from changing the state before capture.
        core::ptr::write_bytes(verify.cast::<u8>(), 0, XSAVE_AREA_CAPACITY);
        let mxcsr: u32 = 0x3f80;
        if use_xsave && (mask & XCR0_AVX != 0) {
            asm!(
                "fninit", "fld1", "fldz", "ldmxcsr [{mxcsr}]",
                "pcmpeqd xmm0, xmm0", "pcmpeqd xmm1, xmm1",
                "pcmpeqd xmm2, xmm2", "pcmpeqd xmm3, xmm3",
                "pcmpeqd xmm4, xmm4", "pcmpeqd xmm5, xmm5",
                "pcmpeqd xmm6, xmm6", "pcmpeqd xmm7, xmm7",
                "pcmpeqd xmm8, xmm8", "pcmpeqd xmm9, xmm9",
                "pcmpeqd xmm10, xmm10", "pcmpeqd xmm11, xmm11",
                "pcmpeqd xmm12, xmm12", "pcmpeqd xmm13, xmm13",
                "pcmpeqd xmm14, xmm14", "pcmpeqd xmm15, xmm15",
                "vpcmpeqd ymm0, ymm0, ymm0", "vpcmpeqd ymm1, ymm1, ymm1",
                "vpcmpeqd ymm2, ymm2, ymm2", "vpcmpeqd ymm3, ymm3, ymm3",
                "vpcmpeqd ymm4, ymm4, ymm4", "vpcmpeqd ymm5, ymm5, ymm5",
                "vpcmpeqd ymm6, ymm6, ymm6", "vpcmpeqd ymm7, ymm7, ymm7",
                "vpcmpeqd ymm8, ymm8, ymm8", "vpcmpeqd ymm9, ymm9, ymm9",
                "vpcmpeqd ymm10, ymm10, ymm10", "vpcmpeqd ymm11, ymm11, ymm11",
                "vpcmpeqd ymm12, ymm12, ymm12", "vpcmpeqd ymm13, ymm13, ymm13",
                "vpcmpeqd ymm14, ymm14, ymm14", "vpcmpeqd ymm15, ymm15, ymm15",
                "xsave64 [{verification}]",
                mxcsr = in(reg) &mxcsr,
                verification = in(reg) verify,
                in("eax") mask as u32,
                in("edx") (mask >> 32) as u32,
                out("xmm0") _, out("xmm1") _, out("xmm2") _, out("xmm3") _,
                out("xmm4") _, out("xmm5") _, out("xmm6") _, out("xmm7") _,
                out("xmm8") _, out("xmm9") _, out("xmm10") _, out("xmm11") _,
                out("xmm12") _, out("xmm13") _, out("xmm14") _, out("xmm15") _,
                options(nostack)
            );
        } else if use_xsave {
            asm!(
                "fninit", "fld1", "fldz", "ldmxcsr [{mxcsr}]",
                "pcmpeqd xmm0, xmm0", "pcmpeqd xmm1, xmm1",
                "pcmpeqd xmm2, xmm2", "pcmpeqd xmm3, xmm3",
                "pcmpeqd xmm4, xmm4", "pcmpeqd xmm5, xmm5",
                "pcmpeqd xmm6, xmm6", "pcmpeqd xmm7, xmm7",
                "pcmpeqd xmm8, xmm8", "pcmpeqd xmm9, xmm9",
                "pcmpeqd xmm10, xmm10", "pcmpeqd xmm11, xmm11",
                "pcmpeqd xmm12, xmm12", "pcmpeqd xmm13, xmm13",
                "pcmpeqd xmm14, xmm14", "pcmpeqd xmm15, xmm15",
                "xsave64 [{verification}]",
                mxcsr = in(reg) &mxcsr,
                verification = in(reg) verify,
                in("eax") mask as u32,
                in("edx") (mask >> 32) as u32,
                out("xmm0") _, out("xmm1") _, out("xmm2") _, out("xmm3") _,
                out("xmm4") _, out("xmm5") _, out("xmm6") _, out("xmm7") _,
                out("xmm8") _, out("xmm9") _, out("xmm10") _, out("xmm11") _,
                out("xmm12") _, out("xmm13") _, out("xmm14") _, out("xmm15") _,
                options(nostack)
            );
        } else {
            asm!(
                "fninit", "fld1", "fldz", "ldmxcsr [{mxcsr}]",
                "pcmpeqd xmm0, xmm0", "pcmpeqd xmm1, xmm1",
                "pcmpeqd xmm2, xmm2", "pcmpeqd xmm3, xmm3",
                "pcmpeqd xmm4, xmm4", "pcmpeqd xmm5, xmm5",
                "pcmpeqd xmm6, xmm6", "pcmpeqd xmm7, xmm7",
                "pcmpeqd xmm8, xmm8", "pcmpeqd xmm9, xmm9",
                "pcmpeqd xmm10, xmm10", "pcmpeqd xmm11, xmm11",
                "pcmpeqd xmm12, xmm12", "pcmpeqd xmm13, xmm13",
                "pcmpeqd xmm14, xmm14", "pcmpeqd xmm15, xmm15",
                "fxsave64 [{verification}]",
                mxcsr = in(reg) &mxcsr,
                verification = in(reg) verify,
                out("xmm0") _, out("xmm1") _, out("xmm2") _, out("xmm3") _,
                out("xmm4") _, out("xmm5") _, out("xmm6") _, out("xmm7") _,
                out("xmm8") _, out("xmm9") _, out("xmm10") _, out("xmm11") _,
                out("xmm12") _, out("xmm13") _, out("xmm14") _, out("xmm15") _,
                options(nostack)
            );
        }
    }

    callback(context);

    unsafe {
        // Restore the sentinel before comparing: this verifies that callback
        // execution is contained by the architectural-state boundary.
        core::ptr::write_bytes(observed.cast::<u8>(), 0, XSAVE_AREA_CAPACITY);
        if use_xsave {
            // Keep XRSTOR and XSAVE adjacent in one asm block: no compiler-
            // generated instruction may alter the sentinel between restore
            // and observation.
            asm!(
                "xrstor64 [{verification}]",
                "xsave64 [{observation}]",
                verification = in(reg) verify,
                observation = in(reg) observed,
                in("eax") mask as u32,
                in("edx") (mask >> 32) as u32,
                out("xmm0") _, out("xmm1") _, out("xmm2") _, out("xmm3") _,
                out("xmm4") _, out("xmm5") _, out("xmm6") _, out("xmm7") _,
                out("xmm8") _, out("xmm9") _, out("xmm10") _, out("xmm11") _,
                out("xmm12") _, out("xmm13") _, out("xmm14") _, out("xmm15") _,
                options(nostack)
            );
        } else {
            asm!(
                "fxrstor64 [{verification}]",
                "fxsave64 [{observation}]",
                verification = in(reg) verify,
                observation = in(reg) observed,
                options(nostack)
            );
        }

        let expected_bytes = verify.cast::<u8>();
        let observed_bytes = observed.cast::<u8>();
        for offset in 0..XSAVE_AREA_CAPACITY {
            if core::ptr::read_volatile(expected_bytes.add(offset))
                != core::ptr::read_volatile(observed_bytes.add(offset))
            {
                // Always restore the pre-boundary state before reporting.
                if use_xsave {
                    asm!("xrstor64 [{}]", in(reg) original,
                        in("eax") mask as u32, in("edx") (mask >> 32) as u32,
                        options(nostack));
                } else {
                    asm!("fxrstor64 [{}]", in(reg) original, options(nostack));
                }
                return Err("D24-M full 4096-byte XSTATE verification image mismatch");
            }
        }

        // This is intentionally the final architectural-state operation in
        // the boundary: restore the AP's original live context.
        if use_xsave {
            asm!(
                "xrstor64 [{}]",
                in(reg) original,
                in("eax") mask as u32,
                in("edx") (mask >> 32) as u32,
                options(nostack)
            );
        } else {
            asm!("fxrstor64 [{}]", in(reg) original, options(nostack));
        }
    }
    Ok(())
}

/// Verify that both dedicated D24-M images for every CPU are disjoint from
/// each other and from every CPU's interrupt scratch storage.
pub(crate) fn ap_work_storage_ownership_self_test() -> Result<(), &'static str> {
    for cpu_index in 0..crate::cpu::MAX_CPUS {
        let original = unsafe { core::ptr::addr_of!(AP_WORK_ORIGINAL[cpu_index]) as u64 };
        let verify = unsafe { core::ptr::addr_of!(AP_WORK_VERIFY[cpu_index]) as u64 };
        let irq_before = unsafe { core::ptr::addr_of!(AP_INTERRUPT_BEFORE[cpu_index]) as u64 };
        let irq_after = unsafe { core::ptr::addr_of!(AP_INTERRUPT_AFTER[cpu_index]) as u64 };
        for address in [original, verify, irq_before, irq_after] {
            if address & 63 != 0 {
                return Err("D24-M dedicated XSTATE image is not 64-byte aligned");
            }
            let end = address + XSAVE_AREA_CAPACITY as u64;
            for other_cpu in 0..crate::cpu::MAX_CPUS {
                for slot in 0..crate::cpu::MAX_INTERRUPT_FPU_DEPTH {
                    if let Some(scratch) =
                        crate::cpu::interrupt_fpu_scratch_slot_for(other_cpu, slot)
                    {
                        let scratch_start = scratch as u64;
                        let scratch_end = scratch_start + XSAVE_AREA_CAPACITY as u64;
                        if address < scratch_end && scratch_start < end {
                            return Err(
                                "D24-M dedicated XSTATE image overlaps interrupt scratch storage",
                            );
                        }
                    }
                }
            }
        }
        let ranges = [original, verify, irq_before, irq_after];
        for i in 0..ranges.len() {
            for j in (i + 1)..ranges.len() {
                let a = ranges[i];
                let b = ranges[j];
                if a < b + XSAVE_AREA_CAPACITY as u64 && b < a + XSAVE_AREA_CAPACITY as u64 {
                    return Err("D24-M/D24-N per-CPU XSTATE images overlap");
                }
            }
        }
        for other_cpu in (cpu_index + 1)..crate::cpu::MAX_CPUS {
            let others = [
                unsafe { core::ptr::addr_of!(AP_WORK_ORIGINAL[other_cpu]) as u64 },
                unsafe { core::ptr::addr_of!(AP_WORK_VERIFY[other_cpu]) as u64 },
                unsafe { core::ptr::addr_of!(AP_INTERRUPT_BEFORE[other_cpu]) as u64 },
                unsafe { core::ptr::addr_of!(AP_INTERRUPT_AFTER[other_cpu]) as u64 },
            ];
            for a in ranges {
                for b in others {
                    if a < b + XSAVE_AREA_CAPACITY as u64 && b < a + XSAVE_AREA_CAPACITY as u64 {
                        return Err("D24-M/D24-N XSTATE images overlap across CPUs");
                    }
                }
            }
        }
    }
    Ok(())
}

/// Copy the clean architectural initial state into a newly-created process.
pub fn initial_state() -> FpuState {
    unsafe { core::ptr::read_volatile(core::ptr::addr_of!(INITIAL_STATE)) }
}

/// Capture the interrupted context from the assembly-owned scratch area before
/// any Rust dispatch code can use or clobber SIMD state.
pub fn save_interrupted_state(saved_cs: u64) -> Result<(), &'static str> {
    let scratch = crate::cpu::interrupt_fpu_scratch_ptr()? as *const FpuState;
    if saved_cs & 0x03 == 3 {
        crate::process::save_current_fpu_state(scratch)
    } else {
        let destination = crate::kernel_threads::current_fpu_state_ptr()?;
        unsafe {
            core::ptr::copy_nonoverlapping(scratch, destination, 1);
        }
        Ok(())
    }
}

/// Select the extended-state image belonging to the frame that will resume.
pub fn select_restore_for_frame(
    frame: *mut crate::idt::ExceptionFrame,
) -> Result<(), &'static str> {
    if frame.is_null() {
        return Err("Cannot restore FPU state for a null interrupt frame");
    }
    let cs = unsafe { core::ptr::read_volatile(core::ptr::addr_of!((*frame).cs)) };
    let state = if cs & 0x03 == 3 {
        crate::process::fpu_state_ptr_for_frame(frame)? as u64
    } else {
        crate::kernel_threads::current_fpu_state_ptr()? as u64
    };
    if state == 0 || state & 0x3f != 0 {
        return Err("Selected XSAVE image is null or not 64-byte aligned");
    }
    crate::cpu::set_fpu_restore_ptr(state as *const FpuState)?;
    Ok(())
}

/// Verify the BSP's interrupt scratch and restore selector are private to its
/// CpuLocal record, aligned, and addressable through the assembly ABI offsets.
pub(crate) fn cpu_local_storage_self_test() -> Result<(), &'static str> {
    let local = crate::cpu::current();
    let base = local as *const crate::cpu::CpuLocal as u64;
    let mut previous = 0u64;
    for index in 0..crate::cpu::MAX_INTERRUPT_FPU_DEPTH {
        let slot = crate::cpu::interrupt_fpu_scratch_slot(index)
            .ok_or("CPU-local interrupt XSAVE scratch slot is missing")? as u64;
        let expected = base
            + crate::cpu::CPU_LOCAL_FPU_SCRATCH_OFFSET as u64
            + (index * XSAVE_AREA_CAPACITY) as u64;
        if slot != expected
            || slot & 0x3f != 0
            || (index != 0 && slot - previous != XSAVE_AREA_CAPACITY as u64)
        {
            return Err("CPU-local interrupt scratch slots are misaligned or overlap");
        }
        previous = slot;
    }
    if local.fpu_scratch_depth.load(Ordering::Acquire) != 0 {
        return Err("CPU-local interrupt scratch nesting depth is not zero at baseline");
    }
    // Emulate the assembly reservation sequence with IF still clear. Every
    // nested level must resolve to a distinct image and unwind to depth zero.
    for depth in 1..=crate::cpu::MAX_INTERRUPT_FPU_DEPTH {
        local
            .fpu_scratch_depth
            .store(depth as u32, Ordering::Release);
        let active = crate::cpu::interrupt_fpu_scratch_ptr()? as u64;
        let expected = base
            + crate::cpu::CPU_LOCAL_FPU_SCRATCH_OFFSET as u64
            + ((depth - 1) * XSAVE_AREA_CAPACITY) as u64;
        if active != expected {
            local.fpu_scratch_depth.store(0, Ordering::Release);
            return Err("CPU-local nested scratch selection differs from assembly slot arithmetic");
        }
    }
    local.fpu_scratch_depth.store(0, Ordering::Release);
    let expected_restore = base + crate::cpu::CPU_LOCAL_FPU_RESTORE_OFFSET as u64;
    if expected_restore & 7 != 0 {
        return Err("CPU-local FPU restore selector is misaligned");
    }
    let probe = core::ptr::addr_of!(INITIAL_STATE);
    crate::cpu::set_fpu_restore_ptr(probe)?;
    if crate::cpu::fpu_restore_ptr() != probe as u64 {
        return Err("CPU-local FPU restore selector did not retain its value");
    }
    crate::cpu::set_fpu_restore_ptr(core::ptr::addr_of!(KERNEL_STATE))?;
    if crate::cpu::fpu_restore_ptr() != core::ptr::addr_of!(KERNEL_STATE) as u64 {
        return Err("CPU-local FPU restore selector did not restore its baseline");
    }
    Ok(())
}

/// Install the Ring-3 x87/SSE/AVX preservation probe in a process code page.
/// `routine_offset` is 0x200 for the ELF process and 0x240 for the managed
/// process. The helper layout keeps the two existing call addresses stable.
pub(crate) unsafe fn install_user_test_code(
    code_page: *mut u8,
    routine_offset: usize,
) -> Result<(), &'static str> {
    const ROUTINE: [u8; 166] = [
        0x66, 0x0F, 0x6E, 0xC7, 0x66, 0x0F, 0x70, 0xC0, 0x00, 0x85, 0xF6, 0x74, 0x04, 0xD9, 0xE8,
        0xEB, 0x02, 0xD9, 0xEE, 0xE8, 0x68, 0x00, 0x00, 0x00, 0xC3, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x66, 0x0F, 0x6E, 0xD7, 0x66, 0x0F, 0x70, 0xD2, 0x00, 0x66, 0x0F, 0x76, 0xD0,
        0x66, 0x0F, 0xD7, 0xC2, 0x3D, 0xFF, 0xFF, 0x00, 0x00, 0x75, 0x29, 0xDD, 0x54, 0x24, 0xF8,
        0x85, 0xF6, 0x74, 0x13, 0x48, 0xB8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xF0, 0x3F, 0x48,
        0x39, 0x44, 0x24, 0xF8, 0x75, 0x10, 0xEB, 0x08, 0x48, 0x83, 0x7C, 0x24, 0xF8, 0x00, 0x75,
        0x06, 0xE8, 0x27, 0x00, 0x00, 0x00, 0xC3, 0x0F, 0x0B, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xC4, 0xE3, 0x7D, 0x18, 0xC0, 0x01, 0xC3,
        0xC5, 0xF9, 0x6E, 0xCF, 0xC5, 0xF9, 0x70, 0xC9, 0x00, 0xC4, 0xE3, 0x75, 0x18, 0xC9, 0x01,
        0xC5, 0xFD, 0x76, 0xD1, 0xC5, 0xFD, 0xD7, 0xC2, 0x83, 0xF8, 0xFF, 0x75, 0x01, 0xC3, 0x0F,
        0x0B,
    ];
    if code_page.is_null()
        || routine_offset
            .checked_add(ROUTINE.len())
            .map_or(true, |end| end > 4096)
    {
        return Err("Ring-3 FPU test routine exceeds its code page");
    }
    core::ptr::copy_nonoverlapping(
        ROUTINE.as_ptr(),
        code_page.add(routine_offset),
        ROUTINE.len(),
    );
    if !avx_enabled() {
        // Replace AVX init and verify entry points with RET. Calls remain in
        // place, so the same Ring-3 program also exercises the FXSAVE/XSAVE
        // x87/SSE fallback without executing unsupported AVX instructions.
        code_page.add(routine_offset + 0x80).write(0xC3);
        code_page.add(routine_offset + 0x87).write(0xC3);
    }
    Ok(())
}
