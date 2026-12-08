//! D24 AP bootstrap, fixed-IPI coordination and remote TLB shootdown integration.
//!
//! Limine performs the low-level AP bootstrap and parks each AP. AERA owns CPU
//! identity, lifecycle publication, per-CPU GDT/TSS/GS/IDT/FPU initialization
//! and the final idle context. This keeps the kernel out of fragile real-mode
//! trampoline code while it still boots through Limine. A future native boot
//! transport can replace this mechanism without changing the CPU lifecycle.

use crate::{acpi, apic, cpu, kprintln};
use core::arch::global_asm;
use core::sync::atomic::{compiler_fence, fence, AtomicBool, AtomicU64, AtomicUsize, Ordering};

const LIMINE_SMP_REQUEST_ID: [u64; 4] = [
    0xc7b1_dd30_df4c_8b88,
    0x0a82_e883_a194_f07b,
    0x95a6_7b81_9a1b_857e,
    0xa0b6_1b72_3b6a_73e0,
];
const AP_START_TIMEOUT_SPINS: usize = 500_000_000;
const AP_START_PROGRESS_INTERVAL: usize = 25_000_000;
const IPI_ACK_TIMEOUT_SPINS: usize = 100_000_000;
const NMI_ENTRY_TIMEOUT_SPINS: usize = 100_000_000;
static IPI_ACKS: [core::sync::atomic::AtomicU64; cpu::MAX_CPUS] =
    [const { core::sync::atomic::AtomicU64::new(0) }; cpu::MAX_CPUS];
static IPI_SENT: [core::sync::atomic::AtomicU64; cpu::MAX_CPUS] =
    [const { core::sync::atomic::AtomicU64::new(0) }; cpu::MAX_CPUS];
static IPI_UNEXPECTED: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
static AP_GDT_AUDIT: AtomicBool = AtomicBool::new(false);
static AP_IDLE_STACK_AUDIT: AtomicBool = AtomicBool::new(false);

// D24-E: one serialized, synchronous BSP -> AP targeted TLB invalidation.
// The AP remains parked; this mailbox is not a scheduler or general RPC queue.
const TLB_ACK_TIMEOUT_SPINS: usize = 100_000_000;
static TLB_REQUEST_LOCK: AtomicBool = AtomicBool::new(false);
static TLB_REQUEST_SEQUENCE: AtomicU64 = AtomicU64::new(0);
static TLB_ACK_SEQUENCE: AtomicU64 = AtomicU64::new(0);
static TLB_REQUEST_ADDRESS: AtomicU64 = AtomicU64::new(0);
static TLB_REQUEST_PROBE: AtomicBool = AtomicBool::new(false);
static TLB_REQUEST_INVALIDATE: AtomicBool = AtomicBool::new(true);
static TLB_PROBE_VALUE: AtomicU64 = AtomicU64::new(0);
static TLB_RECEIVED: AtomicU64 = AtomicU64::new(0);
static TLB_UNEXPECTED: AtomicU64 = AtomicU64::new(0);
static TLB_POISONED: AtomicBool = AtomicBool::new(false);

// D24-F: exercise the production IRQ-save spin-lock from both CPUs. The BSP
// deliberately holds the lock while the AP interrupt handler attempts it.
const CROSS_CORE_LOCK_TIMEOUT_SPINS: usize = 100_000_000;
const CROSS_CORE_LOCK_ROUNDS: u64 = 64;
static CROSS_CORE_TEST_LOCK: crate::sync::IrqSpinLock<u64> = crate::sync::IrqSpinLock::new(0, 10);
static CROSS_CORE_LOCK_WAITING: AtomicBool = AtomicBool::new(false);
static CROSS_CORE_LOCK_ACKS: AtomicU64 = AtomicU64::new(0);
static CROSS_CORE_LOCK_FAILURES: AtomicU64 = AtomicU64::new(0);
static CROSS_CORE_LOCK_UNEXPECTED: AtomicU64 = AtomicU64::new(0);

// D24-H: force the AP to contend on the production ownership-record pool.
const OWNERSHIP_TEST_ROUNDS: u64 = 64;
static OWNERSHIP_TEST_WAITING: AtomicBool = AtomicBool::new(false);
static OWNERSHIP_TEST_ACKS: AtomicU64 = AtomicU64::new(0);
static OWNERSHIP_TEST_FAILURES: AtomicU64 = AtomicU64::new(0);
static OWNERSHIP_TEST_UNEXPECTED: AtomicU64 = AtomicU64::new(0);

// D24-I: AP exercises the production PMM allocate/batch-free/reuse path while
// the BSP deliberately holds the allocator's real IRQ-save lock.
const PMM_TEST_ROUNDS: u64 = 64;
static PMM_TEST_WAITING: AtomicBool = AtomicBool::new(false);
static PMM_TEST_ACKS: AtomicU64 = AtomicU64::new(0);
static PMM_TEST_FAILURES: AtomicU64 = AtomicU64::new(0);
static PMM_TEST_UNEXPECTED: AtomicU64 = AtomicU64::new(0);

// D24-J: cross-core serialization of real address-space/page-table ownership.
const ADDRESS_SPACE_TEST_ROUNDS: u64 = 64;
static ADDRESS_SPACE_TEST_ROOT: AtomicU64 = AtomicU64::new(0);
static ADDRESS_SPACE_TEST_VA: AtomicU64 = AtomicU64::new(0);
static ADDRESS_SPACE_TEST_FRAME: AtomicU64 = AtomicU64::new(0);
static ADDRESS_SPACE_TEST_WAITING: AtomicBool = AtomicBool::new(false);
static ADDRESS_SPACE_TEST_ACKS: AtomicU64 = AtomicU64::new(0);
static ADDRESS_SPACE_TEST_FAILURES: AtomicU64 = AtomicU64::new(0);
static ADDRESS_SPACE_TEST_UNEXPECTED: AtomicU64 = AtomicU64::new(0);

// D24-K: one controlled AP address-space residency interval. The AP loads
// the private CR3 and caches a real user translation, remains on that CR3
// while parked, then invalidates the user VA and returns to the kernel root
// before acknowledging. No scheduler or general AP work is enabled.
const ADDRESS_SPACE_TLB_TIMEOUT_SPINS: usize = 100_000_000;
const ADDRESS_SPACE_TLB_ROUNDS: u64 = 64;
static ADDRESS_SPACE_TLB_REQUEST_LOCK: AtomicBool = AtomicBool::new(false);
static ADDRESS_SPACE_TLB_SEQUENCE: AtomicU64 = AtomicU64::new(0);
static ADDRESS_SPACE_TLB_ACK: AtomicU64 = AtomicU64::new(0);
static ADDRESS_SPACE_TLB_MODE: AtomicU64 = AtomicU64::new(0);
static ADDRESS_SPACE_TLB_ROOT: AtomicU64 = AtomicU64::new(0);
static ADDRESS_SPACE_TLB_VA: AtomicU64 = AtomicU64::new(0);
static ADDRESS_SPACE_TLB_EXPECTED: AtomicU64 = AtomicU64::new(0);
static ADDRESS_SPACE_TLB_STALE_EXPECTED: AtomicU64 = AtomicU64::new(0);
static ADDRESS_SPACE_TLB_STALE_OBSERVED: AtomicU64 = AtomicU64::new(0);
static ADDRESS_SPACE_TLB_OBSERVED: AtomicU64 = AtomicU64::new(0);
static ADDRESS_SPACE_TLB_FAILURES: AtomicU64 = AtomicU64::new(0);
static ADDRESS_SPACE_TLB_UNEXPECTED: AtomicU64 = AtomicU64::new(0);

// D24-L: one bounded, single-slot AP work mailbox. The wakeup IPI only
// interrupts the AP's idle loop; the AP executes the job on its private idle
// stack after the ISR has returned and interrupt depth is back to zero.
const AP_WORK_TIMEOUT_SPINS: usize = 100_000_000;
const AP_WORK_ROUNDS: u64 = 64;
const AP_WORK_IDLE: u64 = 0;
const AP_WORK_QUEUED: u64 = 1;
const AP_WORK_RUNNING: u64 = 2;
const AP_WORK_COMPLETE: u64 = 3;
const AP_WORK_FAILED: u64 = 4;
const AP_WORK_TERMS: u64 = 1024;
static AP_WORK_REQUEST_LOCK: AtomicBool = AtomicBool::new(false);
static AP_WORK_STATE: AtomicU64 = AtomicU64::new(AP_WORK_IDLE);
static AP_WORK_SEQUENCE: AtomicU64 = AtomicU64::new(0);
static AP_WORK_ACK_SEQUENCE: AtomicU64 = AtomicU64::new(0);
static AP_WORK_WAKE_SEQUENCE: AtomicU64 = AtomicU64::new(0);
static AP_WORK_SEED: AtomicU64 = AtomicU64::new(0);
static AP_WORK_STEP: AtomicU64 = AtomicU64::new(0);
static AP_WORK_RESULT: AtomicU64 = AtomicU64::new(0);
static AP_WORK_IPI_RECEIVED: AtomicU64 = AtomicU64::new(0);
static AP_WORK_EXECUTED: AtomicU64 = AtomicU64::new(0);
static AP_WORK_FAILURES: AtomicU64 = AtomicU64::new(0);
static AP_WORK_UNEXPECTED: AtomicU64 = AtomicU64::new(0);
static AP_WORK_EXECUTOR_APIC: AtomicU64 = AtomicU64::new(u64::MAX);
static AP_WORK_CONTEXT_DEPTH: AtomicU64 = AtomicU64::new(u64::MAX);
static AP_WORK_INTERRUPTS_ENABLED: AtomicU64 = AtomicU64::new(u64::MAX);
static AP_WORK_POISONED: AtomicBool = AtomicBool::new(false);
// D24-M: exact architectural-state boundary and stack-accounting totals.
static AP_WORK_XSTATE_PASSES: AtomicU64 = AtomicU64::new(0);
static AP_WORK_STACK_FAILURES: AtomicU64 = AtomicU64::new(0);
static AP_WORK_STACK_CHECKS: AtomicU64 = AtomicU64::new(0);
static AP_WORK_STACK_RSP_BEFORE: AtomicU64 = AtomicU64::new(0);
static AP_WORK_STACK_RSP_CALLBACK: AtomicU64 = AtomicU64::new(0);
static AP_WORK_STACK_RSP_AFTER: AtomicU64 = AtomicU64::new(0);
// D24-N: the AP publishes an interruptible callback window; the BSP injects
// one targeted fixed IPI and waits for the exact acknowledgement sequence.
const AP_XSTATE_IPI_TIMEOUT_SPINS: usize = 100_000_000;
static AP_XSTATE_WINDOW_SEQUENCE: AtomicU64 = AtomicU64::new(0);
static AP_XSTATE_IPI_ACK_SEQUENCE: AtomicU64 = AtomicU64::new(0);
static AP_XSTATE_IPI_RECEIVED: AtomicU64 = AtomicU64::new(0);
static AP_XSTATE_IPI_UNEXPECTED: AtomicU64 = AtomicU64::new(0);
static AP_XSTATE_PROBE_PASSES: AtomicU64 = AtomicU64::new(0);
static AP_XSTATE_PROBE_FAILURES: AtomicU64 = AtomicU64::new(0);

/// BSP publishes this after committing global HHDM NX and flushing its TLB.
static HHDM_NX_COMMIT: AtomicBool = AtomicBool::new(false);

// D25: a bounded all-AP rendezvous and independent execution probe. Additional
// APs leave Limine before HHDM NX, remain Initializing during D24 regression,
// and are admitted Online only when D25 begins. Every AP publishes READY,
// guarded idle stack, and publishes a CPU-indexed result. No scheduler queues,
// process work, allocation, or shared mutable callback context are involved.
const D25_WORK_TERMS: u64 = 4096;
const D25_START_TIMEOUT_SPINS: usize = 500_000_000;
const D25_PROGRESS_INTERVAL: usize = 10_000_000;
// Per-AP bootstrap stage: 0=not entered, 1=Rust entry, 2=CR3, 3=CpuLocal,
// 4=FPU, 5=GDT/TSS, 6=GS, 7=IDT, 8=local APIC, 9=guards,
// 10=private idle stack entered, 11=HHDM NX flushed/parked, 12=Online.
// The high bit records fail_ap().
static D25_START_STAGE: [AtomicU64; cpu::MAX_CPUS] = [const { AtomicU64::new(0) }; cpu::MAX_CPUS];
static D25_ENABLED: AtomicBool = AtomicBool::new(false);
// APs 2..N leave Limine before the global HHDM NX commit, then remain in
// AERA-owned code with lifecycle=Initializing until D25 explicitly admits them.
static D25_BOOTSTRAPPED: [AtomicBool; cpu::MAX_CPUS] =
    [const { AtomicBool::new(false) }; cpu::MAX_CPUS];
static D25_ONLINE_RELEASE: AtomicBool = AtomicBool::new(false);
static D25_RELEASE: AtomicBool = AtomicBool::new(false);
static D25_READY: [AtomicU64; cpu::MAX_CPUS] = [const { AtomicU64::new(0) }; cpu::MAX_CPUS];
static D25_DONE: [AtomicU64; cpu::MAX_CPUS] = [const { AtomicU64::new(0) }; cpu::MAX_CPUS];
static D25_RESULT: [AtomicU64; cpu::MAX_CPUS] = [const { AtomicU64::new(0) }; cpu::MAX_CPUS];
static D25_APIC_ID: [AtomicU64; cpu::MAX_CPUS] =
    [const { AtomicU64::new(u64::MAX) }; cpu::MAX_CPUS];
static D25_RSP: [AtomicU64; cpu::MAX_CPUS] = [const { AtomicU64::new(0) }; cpu::MAX_CPUS];
static D25_STACK_FAILURES: AtomicU64 = AtomicU64::new(0);
static D25_WAKE_ACKS: [AtomicU64; cpu::MAX_CPUS] = [const { AtomicU64::new(0) }; cpu::MAX_CPUS];
static D25_WAKE_UNEXPECTED: AtomicU64 = AtomicU64::new(0);

/// AP progress markers use QEMU debugcon, never the shared COM1 formatter.
#[inline(always)]
fn ap_trace(byte: u8) {
    unsafe {
        crate::serial::debugcon_byte(byte);
    }
}

#[repr(C)]
pub struct LimineSmpInfo {
    pub processor_id: u32,
    pub lapic_id: u32,
    pub reserved: u64,
    // ABI-compatible pointer-sized field; AtomicUsize supplies the release
    // publication required by the Limine MP protocol.
    pub goto_address: AtomicUsize,
    pub extra_argument: u64,
}
const _: [(); 32] = [(); core::mem::size_of::<LimineSmpInfo>()];
const _: [(); 8] = [(); core::mem::align_of::<LimineSmpInfo>()];
const _: [(); 16] = [(); core::mem::offset_of!(LimineSmpInfo, goto_address)];
const _: [(); 24] = [(); core::mem::offset_of!(LimineSmpInfo, extra_argument)];

#[repr(C)]
struct LimineSmpResponse {
    revision: u64,
    flags: u32,
    bsp_lapic_id: u32,
    cpu_count: u64,
    cpus: *mut *mut LimineSmpInfo,
}
const _: [(); 32] = [(); core::mem::size_of::<LimineSmpResponse>()];
const _: [(); 16] = [(); core::mem::offset_of!(LimineSmpResponse, cpu_count)];
const _: [(); 24] = [(); core::mem::offset_of!(LimineSmpResponse, cpus)];

#[repr(C, align(8))]
struct LimineSmpRequest {
    id: [u64; 4],
    revision: u64,
    response: *mut LimineSmpResponse,
    flags: u64,
}
const _: [(); 56] = [(); core::mem::size_of::<LimineSmpRequest>()];
const _: [(); 40] = [(); core::mem::offset_of!(LimineSmpRequest, response)];
const _: [(); 48] = [(); core::mem::offset_of!(LimineSmpRequest, flags)];

#[used]
#[link_section = ".limine_requests"]
static mut SMP_REQUEST: LimineSmpRequest = LimineSmpRequest {
    id: LIMINE_SMP_REQUEST_ID,
    revision: 0,
    response: core::ptr::null_mut(),
    // Keep xAPIC selected. The current AERA APIC driver deliberately rejects
    // x2APIC until its MSR-based IPI and topology support is implemented.
    flags: 0,
};

/// D24-A read-only topology check retained as a prerequisite for D24-B.
/// This validates both directions of the Limine/ACPI inventory and does not
/// write any AP goto_address field.
pub fn validate_topology() -> Result<(), &'static str> {
    if !acpi::madt_available() {
        return Err("ACPI MADT topology is not available");
    }
    let response_ptr = unsafe { core::ptr::addr_of!(SMP_REQUEST.response).read() };
    if response_ptr.is_null() {
        return Err("Limine did not provide the SMP response");
    }
    let response = unsafe { &*response_ptr };
    if response.revision != 0 {
        return Err("Unsupported Limine SMP response revision");
    }
    if response.flags != 0 {
        return Err("Limine returned unexpected flags; D24 currently requires xAPIC mode");
    }
    if response.cpu_count == 0 || response.cpu_count > cpu::MAX_CPUS as u64 {
        return Err("Limine CPU count is outside AERA's fixed CPU capacity");
    }
    if response.cpus.is_null()
        || (response.cpus as usize) % core::mem::align_of::<*mut LimineSmpInfo>() != 0
    {
        return Err("Limine CPU pointer array is null or misaligned");
    }
    let count = response.cpu_count as usize;
    if count != acpi::madt_cpu_count() {
        return Err("Limine and ACPI MADT CPU counts differ");
    }
    let bsp_apic_id = cpu::current()
        .apic_id()
        .ok_or("BSP APIC identity is unavailable")?;
    if response.bsp_lapic_id != bsp_apic_id {
        return Err("Limine BSP APIC ID differs from CPUID identity");
    }
    let mut seen_uid = [u32::MAX; cpu::MAX_CPUS];
    let mut seen_apic = [u32::MAX; cpu::MAX_CPUS];
    let mut bsp_seen = false;
    kprintln!(
        "[SMP-D24A] Limine response revision={}, flags={:#x}, CPU count={}, BSP LAPIC ID={}",
        response.revision,
        response.flags,
        response.cpu_count,
        response.bsp_lapic_id
    );
    for index in 0..count {
        let info_ptr = unsafe { response.cpus.add(index).read() };
        if info_ptr.is_null() || (info_ptr as usize) % core::mem::align_of::<LimineSmpInfo>() != 0 {
            return Err("Limine CPU information record is null or misaligned");
        }
        let info = unsafe { &*info_ptr };
        if info.lapic_id > 0xff {
            return Err("APIC ID exceeds the xAPIC destination width");
        }
        for prior in 0..index {
            if seen_uid[prior] == info.processor_id || seen_apic[prior] == info.lapic_id {
                return Err("Limine inventory contains duplicate processor identity");
            }
        }
        seen_uid[index] = info.processor_id;
        seen_apic[index] = info.lapic_id;
        if !acpi::madt_has_cpu(info.processor_id, info.lapic_id) {
            return Err("Limine processor UID/APIC ID has no enabled MADT match");
        }
        if info.lapic_id == bsp_apic_id {
            bsp_seen = true;
        }
        kprintln!(
            "[SMP-D24A] CPU {}: processor_id={}, LAPIC ID={} — MADT match",
            index,
            info.processor_id,
            info.lapic_id
        );
    }
    if !bsp_seen {
        return Err("Limine inventory does not contain the BSP");
    }
    for madt_index in 0..count {
        let (uid, apic_id) =
            acpi::madt_cpu_identity(madt_index).ok_or("MADT processor identity is unavailable")?;
        if !(0..count).any(|index| seen_uid[index] == uid && seen_apic[index] == apic_id) {
            return Err("Enabled MADT processor is absent from the Limine inventory");
        }
    }
    kprintln!("[SMP-D24A] PASS: Limine and ACPI MADT processor inventories agree; {} CPU(s), BSP LAPIC ID={}. APs remain parked until D24-B.", count, bsp_apic_id);
    Ok(())
}

global_asm!(
    r#"
    .section .text
    .code64
    .global aera_ap_entry
    aera_ap_entry:
        /* Independent proof that Limine transferred control to the AP. */
        mov dx, 0x00E9
        mov al, 0x41
        out dx, al
        cli
        cld
        lidt [rip + AERA_EARLY_AP_IDT_PTR]
        /* Enable the x86-64 baseline x87/SSE execution state before Rust. */
        mov rax, cr0
        or rax, 0x22
        and rax, -13
        mov cr0, rax
        mov rax, cr4
        or rax, 0x600
        and rax, -262145
        mov cr4, rax
        /* Align the bootloader stack and establish SysV CALL entry alignment. */
        and rsp, -16
        call aera_ap_rust_entry
    1:
        cli
        hlt
        jmp 1b

    .global aera_ap_stack_enter
    aera_ap_stack_enter:
        cli
        mov rax, rsi
        mov rsp, rdi
        and rsp, -16
        mov rdi, rax
        xor rbp, rbp
        call aera_ap_idle_loop
    1:
        cli
        hlt
        jmp 1b
    "#
);

extern "C" {
    fn aera_ap_entry(info: *mut LimineSmpInfo) -> !;
    fn aera_ap_stack_enter(stack_top: u64, logical_id: usize) -> !;
}

/// The D24-L IPI is a wakeup only: no job execution, allocation, locking,
/// logging, or scheduler operation is performed in interrupt context.
pub fn handle_ap_work_interrupt() {
    ap_interrupt_enter();
    let local = cpu::current();
    let executing_apic_id = core::arch::x86_64::__cpuid(1).ebx >> 24;
    let valid_ap = local.logical_id() == Some(1)
        && cpu::lifecycle(1) == Some(cpu::CpuLifecycle::Online)
        && local.apic_id() == Some(executing_apic_id);
    if valid_ap && AP_WORK_STATE.load(Ordering::Acquire) == AP_WORK_QUEUED {
        let sequence = AP_WORK_SEQUENCE.load(Ordering::Acquire);
        AP_WORK_WAKE_SEQUENCE.store(sequence, Ordering::Release);
        AP_WORK_IPI_RECEIVED.fetch_add(1, Ordering::AcqRel);
    } else {
        AP_WORK_UNEXPECTED.fetch_add(1, Ordering::AcqRel);
    }
    apic::eoi();
    ap_interrupt_exit();
}

/// D24-N asynchronous fixed-IPI handler. It performs no allocation, logging,
/// locking, or SIMD work; the common assembly entry has already saved the
/// interrupted AP's complete extended state into its CPU-local scratch slot.
pub fn handle_ap_xstate_interrupt() {
    ap_interrupt_enter();
    let local = cpu::current();
    let executing_apic_id = core::arch::x86_64::__cpuid(1).ebx >> 24;
    let sequence = AP_XSTATE_WINDOW_SEQUENCE.load(Ordering::Acquire);
    let scratch = cpu::interrupt_fpu_scratch_ptr().ok();
    let expected_scratch = cpu::interrupt_fpu_scratch_slot_for(1, 0);
    let entry_rflags: u64;
    unsafe {
        core::arch::asm!("pushfq", "pop {}", out(reg) entry_rflags, options(nomem));
    }
    let valid = local.logical_id() == Some(1)
        && cpu::lifecycle(1) == Some(cpu::CpuLifecycle::Online)
        && local.apic_id() == Some(executing_apic_id)
        && AP_WORK_STATE.load(Ordering::Acquire) == AP_WORK_RUNNING
        && sequence != 0
        && scratch
            .map(|p| cpu::fpu_restore_ptr() == p as u64)
            .unwrap_or(false)
        && scratch == expected_scratch
        && cpu::interrupt_depth() == 1
        && entry_rflags & (1 << 9) == 0;
    if valid {
        AP_XSTATE_IPI_ACK_SEQUENCE.store(sequence, Ordering::Release);
        AP_XSTATE_IPI_RECEIVED.fetch_add(1, Ordering::AcqRel);
    } else {
        AP_XSTATE_IPI_UNEXPECTED.fetch_add(1, Ordering::AcqRel);
    }
    apic::eoi();
    ap_interrupt_exit();
}

/// Rust work callback entered only from the AP's bounded work boundary.
#[repr(C)]
struct ApWorkCallbackContext {
    seed: u64,
    step: u64,
    result: u64,
    rsp: u64,
    stack_valid: u64,
    sequence: u64,
    if_after_probe: u64,
    depth_after_probe: u64,
}

extern "C" fn ap_work_rust_callback(raw: *mut ()) {
    if raw.is_null() {
        AP_WORK_STACK_FAILURES.fetch_add(1, Ordering::AcqRel);
        return;
    }
    let context = unsafe { &mut *raw.cast::<ApWorkCallbackContext>() };
    let rsp: u64;
    unsafe {
        core::arch::asm!("mov {}, rsp", out(reg) rsp,
            options(nomem, nostack, preserves_flags));
    }
    context.rsp = rsp;
    let (stack_start, stack_end) = match cpu::idle_stack_bounds_for(1) {
        Some(bounds) => bounds,
        None => {
            context.stack_valid = 0;
            return;
        }
    };
    context.stack_valid =
        (rsp >= stack_start && rsp < stack_end && cpu::idle_stack_guards_valid_for(1)) as u64;

    // Deliberately destroy the installed sentinel. The boundary must restore
    // the saved x87/SSE/MXCSR/AVX image before its byte-for-byte verification.
    let default_mxcsr: u32 = 0x1f80;
    unsafe {
        core::arch::asm!(
            "fninit",
            "ldmxcsr [{}]",
            "pxor xmm0, xmm0", "pxor xmm1, xmm1",
            "pxor xmm2, xmm2", "pxor xmm3, xmm3",
            "pxor xmm4, xmm4", "pxor xmm5, xmm5",
            "pxor xmm6, xmm6", "pxor xmm7, xmm7",
            "pxor xmm8, xmm8", "pxor xmm9, xmm9",
            "pxor xmm10, xmm10", "pxor xmm11, xmm11",
            "pxor xmm12, xmm12", "pxor xmm13, xmm13",
            "pxor xmm14, xmm14", "pxor xmm15, xmm15",
            in(reg) &default_mxcsr,
            out("xmm0") _, out("xmm1") _, out("xmm2") _, out("xmm3") _,
            out("xmm4") _, out("xmm5") _, out("xmm6") _, out("xmm7") _,
            out("xmm8") _, out("xmm9") _, out("xmm10") _, out("xmm11") _,
            out("xmm12") _, out("xmm13") _, out("xmm14") _, out("xmm15") _,
            options(nostack)
        );
        if crate::fpu::avx_enabled() {
            core::arch::asm!(
                "vpxor ymm0, ymm0, ymm0", "vpxor ymm1, ymm1, ymm1",
                "vpxor ymm2, ymm2, ymm2", "vpxor ymm3, ymm3, ymm3",
                "vpxor ymm4, ymm4, ymm4", "vpxor ymm5, ymm5, ymm5",
                "vpxor ymm6, ymm6, ymm6", "vpxor ymm7, ymm7, ymm7",
                "vpxor ymm8, ymm8, ymm8", "vpxor ymm9, ymm9, ymm9",
                "vpxor ymm10, ymm10, ymm10", "vpxor ymm11, ymm11, ymm11",
                "vpxor ymm12, ymm12, ymm12", "vpxor ymm13, ymm13, ymm13",
                "vpxor ymm14, ymm14, ymm14", "vpxor ymm15, ymm15, ymm15",
                out("xmm0") _, out("xmm1") _, out("xmm2") _, out("xmm3") _,
                out("xmm4") _, out("xmm5") _, out("xmm6") _, out("xmm7") _,
                out("xmm8") _, out("xmm9") _, out("xmm10") _, out("xmm11") _,
                out("xmm12") _, out("xmm13") _, out("xmm14") _, out("xmm15") _,
                options(nostack)
            );
        }
    }

    // D24-N: allow exactly one asynchronous BSP->AP fixed IPI while the
    // deliberately clobbered callback XSTATE is live. The assembly probe
    // compares every byte captured immediately before/after interrupt return.
    if crate::fpu::ap_interrupt_xstate_probe(
        1,
        &AP_XSTATE_WINDOW_SEQUENCE,
        &AP_XSTATE_IPI_ACK_SEQUENCE,
        context.sequence,
    )
    .is_err()
    {
        AP_XSTATE_PROBE_FAILURES.fetch_add(1, Ordering::AcqRel);
    } else {
        AP_XSTATE_PROBE_PASSES.fetch_add(1, Ordering::AcqRel);
    }
    let post_probe_rflags: u64;
    unsafe {
        core::arch::asm!("pushfq", "pop {}", out(reg) post_probe_rflags, options(nomem));
    }
    context.if_after_probe = (post_probe_rflags >> 9) & 1;
    context.depth_after_probe = cpu::interrupt_depth() as u64;

    let mut sum = 0u64;
    for index in 0..AP_WORK_TERMS {
        sum = sum.wrapping_add(context.seed.wrapping_add(context.step.wrapping_mul(index)));
    }
    context.result = sum;
}

/// Execute one finite arithmetic batch on the AP's private idle stack.
/// The interrupt handler only publishes a wake sequence; this function runs
/// after ISR return, with IF clear and interrupt nesting depth zero.
fn run_ap_work_if_queued(logical_id: usize) {
    if logical_id != 1 || AP_WORK_POISONED.load(Ordering::Acquire) {
        return;
    }
    let published_sequence = AP_WORK_SEQUENCE.load(Ordering::Acquire);
    if AP_WORK_STATE.load(Ordering::Acquire) != AP_WORK_QUEUED
        || AP_WORK_WAKE_SEQUENCE.load(Ordering::Acquire) != published_sequence
    {
        return;
    }
    unsafe {
        core::arch::asm!("cli", options(nostack));
    }
    if AP_WORK_STATE
        .compare_exchange(
            AP_WORK_QUEUED,
            AP_WORK_RUNNING,
            Ordering::Acquire,
            Ordering::Relaxed,
        )
        .is_err()
    {
        return;
    }

    let sequence = AP_WORK_SEQUENCE.load(Ordering::Acquire);
    let previous = AP_WORK_ACK_SEQUENCE.load(Ordering::Relaxed);
    let local = cpu::current();
    let executing_apic_id = core::arch::x86_64::__cpuid(1).ebx >> 24;
    let context_depth = cpu::interrupt_depth() as u64;
    let rflags: u64;
    unsafe {
        core::arch::asm!("pushfq", "pop {}", out(reg) rflags, options(nomem));
    }
    let interrupts_enabled = (rflags >> 9) & 1;
    let valid_context = local.logical_id() == Some(1)
        && cpu::lifecycle(1) == Some(cpu::CpuLifecycle::Online)
        && local.apic_id() == Some(executing_apic_id)
        && context_depth == 0
        && interrupts_enabled == 0
        && sequence == previous.wrapping_add(1);

    if !valid_context {
        AP_WORK_FAILURES.fetch_add(1, Ordering::AcqRel);
        AP_WORK_STATE.store(AP_WORK_FAILED, Ordering::Release);
        return;
    }

    let (stack_start, stack_end) = match cpu::idle_stack_bounds_for(1) {
        Some(bounds) => bounds,
        None => {
            AP_WORK_STACK_FAILURES.fetch_add(1, Ordering::AcqRel);
            AP_WORK_STATE.store(AP_WORK_FAILED, Ordering::Release);
            return;
        }
    };
    let rsp_before: u64;
    unsafe {
        core::arch::asm!("mov {}, rsp", out(reg) rsp_before,
            options(nomem, nostack, preserves_flags));
    }
    if rsp_before < stack_start || rsp_before >= stack_end || !cpu::idle_stack_guards_valid_for(1) {
        AP_WORK_STACK_FAILURES.fetch_add(1, Ordering::AcqRel);
        AP_WORK_STATE.store(AP_WORK_FAILED, Ordering::Release);
        return;
    }

    let mut callback_context = ApWorkCallbackContext {
        seed: AP_WORK_SEED.load(Ordering::Relaxed),
        step: AP_WORK_STEP.load(Ordering::Relaxed),
        result: 0,
        rsp: 0,
        stack_valid: 0,
        sequence,
        if_after_probe: u64::MAX,
        depth_after_probe: u64::MAX,
    };
    let boundary = crate::fpu::ap_work_xstate_boundary(
        1,
        ap_work_rust_callback,
        (&mut callback_context as *mut ApWorkCallbackContext).cast(),
    );
    let rsp_after: u64;
    unsafe {
        core::arch::asm!("mov {}, rsp", out(reg) rsp_after,
            options(nomem, nostack, preserves_flags));
    }
    AP_WORK_STACK_RSP_BEFORE.store(rsp_before, Ordering::Relaxed);
    AP_WORK_STACK_RSP_CALLBACK.store(callback_context.rsp, Ordering::Relaxed);
    AP_WORK_STACK_RSP_AFTER.store(rsp_after, Ordering::Relaxed);

    let stack_valid = callback_context.stack_valid == 1
        && callback_context.rsp >= stack_start
        && callback_context.rsp < stack_end
        && rsp_after >= stack_start
        && rsp_after < stack_end
        && cpu::idle_stack_guards_valid_for(1);
    if !stack_valid {
        AP_WORK_STACK_FAILURES.fetch_add(1, Ordering::AcqRel);
        AP_WORK_FAILURES.fetch_add(1, Ordering::AcqRel);
        AP_WORK_STATE.store(AP_WORK_FAILED, Ordering::Release);
        return;
    }
    if boundary.is_err() {
        AP_WORK_FAILURES.fetch_add(1, Ordering::AcqRel);
        AP_WORK_STATE.store(AP_WORK_FAILED, Ordering::Release);
        return;
    }
    if callback_context.if_after_probe != 0 || callback_context.depth_after_probe != 0 {
        AP_WORK_FAILURES.fetch_add(1, Ordering::AcqRel);
        AP_WORK_STATE.store(AP_WORK_FAILED, Ordering::Release);
        return;
    }

    AP_WORK_XSTATE_PASSES.fetch_add(1, Ordering::AcqRel);
    AP_WORK_STACK_CHECKS.fetch_add(3, Ordering::AcqRel);
    AP_WORK_RESULT.store(callback_context.result, Ordering::Relaxed);
    AP_WORK_EXECUTOR_APIC.store(executing_apic_id as u64, Ordering::Relaxed);
    AP_WORK_CONTEXT_DEPTH.store(context_depth, Ordering::Relaxed);
    AP_WORK_INTERRUPTS_ENABLED.store(interrupts_enabled, Ordering::Relaxed);
    AP_WORK_EXECUTED.fetch_add(1, Ordering::AcqRel);
    AP_WORK_ACK_SEQUENCE.store(sequence, Ordering::Release);
    AP_WORK_STATE.store(AP_WORK_COMPLETE, Ordering::Release);
}

/// D25 wakeup IPI: validate the receiving AP and acknowledge exactly one
/// targeted wakeup. The idle loop performs the actual work after IRETQ.
pub fn handle_d25_wake_interrupt() {
    ap_interrupt_enter();
    let local = cpu::current();
    let logical_id = local.logical_id().map(|id| id as usize);
    let executing_apic_id = core::arch::x86_64::__cpuid(1).ebx >> 24;
    let valid = match logical_id {
        Some(index) if index > 0 && index < cpu::MAX_CPUS => {
            cpu::lifecycle(index) == Some(cpu::CpuLifecycle::Online)
                && local.apic_id() == Some(executing_apic_id)
        }
        _ => false,
    };
    apic::eoi();
    if valid {
        D25_WAKE_ACKS[logical_id.unwrap()].fetch_add(1, Ordering::Release);
    } else {
        D25_WAKE_UNEXPECTED.fetch_add(1, Ordering::AcqRel);
    }
    ap_interrupt_exit();
}

/// D26 scheduler IPI. The interrupt only validates/acknowledges the target;
/// the AP idle loop drains its local run queue after the common ISR restores
/// the interrupted CPU state.
pub fn handle_d26_scheduler_interrupt() {
    ap_interrupt_enter();
    crate::percpu_scheduler::handle_wakeup_interrupt();
    ap_interrupt_exit();
}

/// D25 worker: every AP joins the same release barrier, then computes a
/// CPU-specific arithmetic series without touching another CPU's result slot.
/// Called from the AP idle loop and deliberately remains outside the scheduler.
fn run_d25_probe_if_enabled(logical_id: usize) {
    if logical_id == 0
        || logical_id >= cpu::MAX_CPUS
        || !D25_ENABLED.load(Ordering::Acquire)
        || D25_WAKE_ACKS[logical_id].load(Ordering::Acquire) != 1
        || D25_DONE[logical_id].load(Ordering::Acquire) != 0
    {
        return;
    }
    if D25_READY[logical_id]
        .compare_exchange(0, 2, Ordering::AcqRel, Ordering::Acquire)
        .is_err()
    {
        return;
    }

    let local = cpu::current();
    let apic_id = core::arch::x86_64::__cpuid(1).ebx >> 24;
    let (stack_start, stack_end) = match cpu::idle_stack_bounds_for(logical_id) {
        Some(bounds) => bounds,
        None => {
            D25_STACK_FAILURES.fetch_add(1, Ordering::AcqRel);
            D25_DONE[logical_id].store(u64::MAX, Ordering::Release);
            return;
        }
    };
    let rsp: u64;
    let rflags: u64;
    unsafe {
        core::arch::asm!("cli", "mov {}, rsp", "pushfq", "pop {}",
            out(reg) rsp, out(reg) rflags);
    }
    if local.logical_id() != Some(logical_id as u32)
        || local.apic_id() != Some(apic_id)
        || cpu::lifecycle(logical_id) != Some(cpu::CpuLifecycle::Online)
        || cpu::interrupt_depth() != 0
        || (rflags >> 9) & 1 != 0
        || rsp < stack_start
        || rsp >= stack_end
        || !cpu::idle_stack_guards_valid_for(logical_id)
    {
        D25_STACK_FAILURES.fetch_add(1, Ordering::AcqRel);
        D25_DONE[logical_id].store(u64::MAX, Ordering::Release);
        return;
    }
    D25_APIC_ID[logical_id].store(apic_id as u64, Ordering::Relaxed);
    D25_RSP[logical_id].store(rsp, Ordering::Relaxed);
    D25_READY[logical_id].store(1, Ordering::Release);

    while !D25_RELEASE.load(Ordering::Acquire) {
        core::hint::spin_loop();
    }

    let seed = 0xd250_0000_0000_0000u64 | logical_id as u64;
    let step = 0x9e37_79b9_7f4a_7c15u64 ^ ((logical_id as u64) << 32);
    let mut result = 0u64;
    for term in 0..D25_WORK_TERMS {
        result = result.wrapping_add(seed.wrapping_add(term.wrapping_mul(step)));
        core::hint::spin_loop();
    }
    D25_RESULT[logical_id].store(result, Ordering::Relaxed);
    D25_DONE[logical_id].store(1, Ordering::Release);
}

#[no_mangle]
pub extern "C" fn aera_ap_idle_loop(logical_id: usize) -> ! {
    // This function is entered only after switching to the AP's private
    // guarded idle stack. Verify RSP is physically within that stack before
    // publishing either the stack audit or Online lifecycle state.
    let (stack_start, stack_end) = match cpu::idle_stack_bounds_for(logical_id) {
        Some(bounds) => bounds,
        None => fail_ap(logical_id, "AP idle-stack bounds are unavailable"),
    };
    let rsp: u64;
    unsafe {
        core::arch::asm!("mov {}, rsp", out(reg) rsp, options(nomem, nostack, preserves_flags));
    }
    if rsp < stack_start || rsp >= stack_end || !cpu::idle_stack_guards_valid_for(logical_id) {
        fail_ap(
            logical_id,
            "AP RSP is outside its private guarded idle stack",
        );
    }
    ap_trace(b'd');
    if logical_id < cpu::MAX_CPUS {
        D25_START_STAGE[logical_id].store(10, Ordering::Release);
    }

    cpu::record_idle_entry();

    // Every AP must leave Limine's parked bootstrap before the BSP changes
    // the shared HHDM PML4 entry to NX. The D24 AP is the only CPU admitted
    // online during the D24 regression; D25 APs remain Initializing here.
    if logical_id == 1 {
        AP_IDLE_STACK_AUDIT.store(true, Ordering::Release);
    } else if logical_id > 1 && logical_id < cpu::MAX_CPUS {
        D25_BOOTSTRAPPED[logical_id].store(true, Ordering::Release);
    }

    // Wait until the BSP commits global HHDM NX after every parked Limine AP
    // has transferred into AERA-owned code and onto its private idle stack.
    while !HHDM_NX_COMMIT.load(Ordering::Acquire) {
        core::hint::spin_loop();
    }

    // The BSP changed shared page tables: flush this CPU's translations.
    crate::vm::flush_current_cpu_tlb();
    unsafe {
        crate::serial::debugcon_byte(b'X');
    }

    if logical_id > 1 {
        // Keep D24's exact two-online-CPU contract through its full regression.
        // AP2..N are initialized, GS-ready and parked on AERA stacks, but are
        // not admitted to the online set until the D25 milestone begins.
        D25_START_STAGE[logical_id].store(11, Ordering::Release);
        while !D25_ONLINE_RELEASE.load(Ordering::Acquire) {
            core::hint::spin_loop();
        }
    }

    if cpu::mark_ap_online(logical_id).is_err() {
        cpu::mark_ap_failed(logical_id);
        unsafe {
            crate::serial::debugcon_byte(b'F');
        }
        halt_forever();
    }
    if logical_id < cpu::MAX_CPUS {
        D25_START_STAGE[logical_id].store(12, Ordering::Release);
    }
    // The AP is now an interruptible per-CPU idle context. D26 lets it drain
    // bounded local kernel-work items; Ring-3 processes and legacy kernel
    // threads remain BSP-only. STI;HLT is the atomic idle handoff.
    loop {
        run_d25_probe_if_enabled(logical_id);
        run_ap_work_if_queued(logical_id);
        // Keep IF clear across local queue observations. Drain the complete
        // published queue after a wake; a single IPI may cover multiple items.
        // Only when run_one reports an empty queue (or a recorded invariant
        // failure) do we hand off to STI;HLT. The final empty check and HLT
        // remain atomic with respect to a new scheduler IPI.
        unsafe {
            core::arch::asm!("cli", options(nomem, nostack));
        }
        loop {
            match crate::percpu_scheduler::run_one(logical_id) {
                Ok(true) => continue,
                Ok(false) => break,
                Err(_) => {
                    // The scheduler records per-CPU failure details for the
                    // BSP acceptance probe. Never log from this AP idle loop.
                    break;
                }
            }
        }
        // Publish the sleeping state with Release ordering while IF is still
        // clear. The immediately following STI;HLT closes the lost-wakeup
        // window: a pending IPI is delivered only after HLT has executed.
        if !crate::percpu_scheduler::prepare_idle_sleep(logical_id) {
            fail_ap(
                logical_id,
                "AP idle transition owner/interrupt-state mismatch",
            );
        }
        unsafe {
            core::arch::asm!("sti; hlt", options(nomem, nostack));
        }
    }
}

fn halt_forever() -> ! {
    loop {
        unsafe {
            core::arch::asm!("cli; hlt", options(nomem, nostack));
        }
    }
}

fn fail_ap(index: usize, _error: &'static str) -> ! {
    if index < cpu::MAX_CPUS {
        D25_START_STAGE[index].fetch_or(1u64 << 63, Ordering::AcqRel);
    }
    cpu::mark_ap_failed(index);
    // Do not enter the shared COM1 logger from a failing AP. F is the
    // independent debugcon failure marker; detailed AP logging can deadlock
    // against a BSP that is reporting/waiting for this lifecycle transition.
    unsafe {
        crate::serial::debugcon_byte(b'F');
    }
    halt_forever()
}

/// Limine releases a parked AP by atomically publishing this entry point in
/// its per-CPU goto_address field. The AP arrives in the bootloader's x86-64
/// execution environment with a private temporary stack and RDI=info.
#[no_mangle]
pub extern "C" fn aera_ap_rust_entry(info: *mut LimineSmpInfo) -> ! {
    unsafe {
        core::arch::asm!(
            "cli",
            "mov dx, 0x00E9",
            "mov al, 0x52",
            "out dx, al",
            out("dx") _,
            out("al") _,
            options(nomem, nostack, preserves_flags)
        );
    }
    if info.is_null() {
        unsafe {
            crate::serial::debugcon_byte(b'F');
        }
        halt_forever();
    }
    let logical_id =
        unsafe { core::ptr::read_volatile(core::ptr::addr_of!((*info).extra_argument)) as usize };
    let apic_id = unsafe { core::ptr::read_volatile(core::ptr::addr_of!((*info).lapic_id)) };
    if logical_id == 0 || logical_id >= cpu::MAX_CPUS {
        fail_ap(logical_id, "Limine supplied an out-of-range logical ID");
    }
    ap_trace(b'1');
    D25_START_STAGE[logical_id].store(1, Ordering::Release);
    let expected_root = match crate::address_space::kernel_root() {
        Ok(root) => root,
        Err(error) => fail_ap(logical_id, error),
    };
    let observed_cr3: u64;
    unsafe {
        core::arch::asm!("mov {}, cr3", out(reg) observed_cr3, options(nomem, nostack, preserves_flags));
    }
    if observed_cr3 & 0x000f_ffff_ffff_f000 != expected_root {
        fail_ap(
            logical_id,
            "AP entered with a different CR3 than the permanent kernel root",
        );
    }
    ap_trace(b'2');
    D25_START_STAGE[logical_id].store(2, Ordering::Release);

    if let Err(error) = cpu::init_ap(logical_id, apic_id) {
        fail_ap(logical_id, error);
    }
    ap_trace(b'3');
    D25_START_STAGE[logical_id].store(3, Ordering::Release);

    // Establish the AP's x87/SSE/AVX control state before later Rust code can
    // use SIMD. This is index-addressed and does not require GS to be installed.
    if let Err(error) = unsafe { crate::fpu::init_ap(logical_id) } {
        fail_ap(logical_id, error);
    }
    ap_trace(b'4');
    D25_START_STAGE[logical_id].store(4, Ordering::Release);
    unsafe {
        crate::gdt::set_double_fault_stack_for(logical_id);
        crate::gdt::set_nmi_stack_for(logical_id);
    }
    ap_trace(b'5');
    unsafe {
        crate::gdt::init_for(logical_id);
    }
    ap_trace(b'6');
    D25_START_STAGE[logical_id].store(5, Ordering::Release);
    // Loading the AP GDT reloads GS's selector, so install the CPU-local GS
    // base only after LGDT and the segment reload have completed.
    if let Err(error) = cpu::install_gs_base_for(logical_id) {
        fail_ap(logical_id, error);
    }
    ap_trace(b'7');
    D25_START_STAGE[logical_id].store(6, Ordering::Release);
    unsafe {
        crate::idt::load_current();
    }
    if let Err(error) = crate::idt::validate_current() {
        fail_ap(logical_id, error);
    }
    ap_trace(b'8');
    D25_START_STAGE[logical_id].store(7, Ordering::Release);
    if let Err(error) = unsafe { apic::init_ap_local(apic_id) } {
        fail_ap(logical_id, error);
    }
    ap_trace(b'9');
    D25_START_STAGE[logical_id].store(8, Ordering::Release);
    if let Err(error) = crate::gdt::validate_runtime_stack_guards() {
        fail_ap(logical_id, error);
    }
    ap_trace(b'a');
    if let Err(error) = crate::gdt::descriptor_storage_self_test() {
        fail_ap(logical_id, error);
    }
    D25_START_STAGE[logical_id].store(9, Ordering::Release);
    AP_GDT_AUDIT.store(true, Ordering::Release);
    ap_trace(b'b');

    let local = cpu::current();
    if local.logical_id() != Some(logical_id as u32) || local.apic_id() != Some(apic_id) {
        fail_ap(
            logical_id,
            "GS-selected AP identity does not match its startup record",
        );
    }
    let stack_top = match cpu::idle_stack_top_for(logical_id) {
        Some(value) => value,
        None => fail_ap(
            logical_id,
            "AERA per-CPU idle stack failed guard validation",
        ),
    };
    ap_trace(b'c');
    unsafe {
        aera_ap_stack_enter(stack_top, logical_id);
    }
}

/// Start the first secondary processor for the D24 regression baseline. Any
/// additional Limine APs remain parked until the D25 multi-AP test runs after
/// all single-AP regression checks. No AP enters shared scheduler code.
pub fn start() -> Result<usize, &'static str> {
    if !apic::using_apic() {
        return Err("Validated xAPIC route is not active; AP release is withheld");
    }
    if !acpi::madt_available() {
        return Err("Validated ACPI MADT topology is unavailable");
    }

    crate::idt::prepare_early_ap_idts();
    let response_ptr = unsafe { core::ptr::addr_of!(SMP_REQUEST.response).read() };
    if response_ptr.is_null() {
        return Err("Limine did not provide the SMP response");
    }
    let response = unsafe { &*response_ptr };
    if response.revision != 0 {
        return Err("Unsupported Limine SMP response revision");
    }
    if response.flags != 0 {
        return Err("Limine returned unexpected flags; D24-B requires xAPIC mode");
    }
    if response.cpu_count < 2 || response.cpu_count as usize > cpu::MAX_CPUS {
        return Err("D24 startup requires 2..=MAX_CPUS processors");
    }
    if response.cpus.is_null()
        || (response.cpus as usize) % core::mem::align_of::<*mut LimineSmpInfo>() != 0
    {
        return Err("Limine SMP CPU pointer array is null or misaligned");
    }
    if response.cpu_count as usize != acpi::madt_cpu_count() {
        return Err("Limine SMP CPU count differs from the validated MADT topology");
    }

    let bsp_apic_id = cpu::current()
        .apic_id()
        .ok_or("BSP APIC identity is unavailable")?;
    if response.bsp_lapic_id != bsp_apic_id {
        return Err("Limine BSP APIC ID differs from CPUID identity");
    }

    let count = response.cpu_count as usize;
    let mut bsp_seen = false;
    for index in 0..count {
        let info_ptr = unsafe { response.cpus.add(index).read() };
        if info_ptr.is_null() {
            return Err("Limine SMP CPU array contains a null entry");
        }
        let info = unsafe { &*info_ptr };
        if info.lapic_id > 0xff {
            return Err("Processor APIC ID exceeds the current xAPIC 8-bit destination format");
        }
        if !acpi::madt_has_cpu(info.processor_id, info.lapic_id) {
            return Err(
                "Limine SMP processor UID/APIC ID is not present in the enabled MADT topology",
            );
        }
        for prior in 0..index {
            let prior_ptr = unsafe { response.cpus.add(prior).read() };
            if prior_ptr.is_null() {
                return Err("Limine SMP CPU array contains a null entry");
            }
            let prior_info = unsafe { &*prior_ptr };
            if prior_info.lapic_id == info.lapic_id || prior_info.processor_id == info.processor_id
            {
                return Err("Limine SMP topology contains duplicate processor identity");
            }
        }
        if info.lapic_id == bsp_apic_id {
            if info.processor_id == u32::MAX {
                return Err("BSP ACPI processor UID is invalid");
            }
            bsp_seen = true;
        }
    }
    if !bsp_seen {
        return Err("Limine SMP response does not contain the BSP");
    }

    // D24 baseline releases the first AP; D25 releases remaining APs after regression.
    let mut selected: *mut LimineSmpInfo = core::ptr::null_mut();
    for array_index in 0..count {
        let info_ptr = unsafe { response.cpus.add(array_index).read() };
        if info_ptr.is_null() {
            return Err("Limine SMP CPU array contains a null entry");
        }
        let apic_id =
            unsafe { core::ptr::read_volatile(core::ptr::addr_of!((*info_ptr).lapic_id)) };
        if apic_id != bsp_apic_id && selected.is_null() {
            selected = info_ptr;
        }
    }
    if selected.is_null() {
        return Err("D24-B topology contains no AP to start");
    }

    let apic_id = unsafe { core::ptr::read_volatile(core::ptr::addr_of!((*selected).lapic_id)) };
    let goto = unsafe { &*core::ptr::addr_of!((*selected).goto_address) };
    if goto.load(Ordering::Acquire) != 0 {
        return Err("Limine AP was already released before AERA startup publication");
    }
    AP_GDT_AUDIT.store(false, Ordering::Relaxed);
    AP_IDLE_STACK_AUDIT.store(false, Ordering::Relaxed);
    HHDM_NX_COMMIT.store(false, Ordering::Relaxed);

    cpu::prepare_ap(1)?;
    unsafe {
        core::ptr::write_volatile(core::ptr::addr_of_mut!((*selected).extra_argument), 1);
    }

    // Initialise the D25 admission gates before any AP can enter its Rust
    // path and publish a stage. This prevents the BSP from racing AP1's stage.
    D25_ONLINE_RELEASE.store(false, Ordering::Relaxed);
    for index in 0..cpu::MAX_CPUS {
        D25_BOOTSTRAPPED[index].store(false, Ordering::Relaxed);
        D25_START_STAGE[index].store(0, Ordering::Relaxed);
    }

    // Publish the Limine handoff only after the AP's logical slot and argument
    // are fully initialized. Keep the function-pointer conversion explicit,
    // and bracket the atomic publication with SeqCst compiler/CPU fences.
    compiler_fence(Ordering::SeqCst);
    fence(Ordering::SeqCst);
    let entry_address = aera_ap_entry as *const () as usize;
    // Publish before any COM1 formatting. The BSP and AP must not contend on
    // the serial logger while the AP is crossing its first instructions.
    unsafe {
        crate::serial::debugcon_byte(b'B');
    }
    goto.store(entry_address, Ordering::SeqCst);
    fence(Ordering::SeqCst);
    compiler_fence(Ordering::SeqCst);
    unsafe {
        crate::serial::debugcon_byte(b'b');
    }
    kprintln!("[SMP-D24B-TRACE] AP entry point published: logical_id=1 APIC ID={} entry={:#x}; waiting for lifecycle transition.", apic_id, entry_address);

    let mut completed = false;
    let mut nx_committed = false;
    let mut extras_released = false;

    for poll in 0..AP_START_TIMEOUT_SPINS {
        // First let the accepted D24 AP finish its GDT/GS/IDT setup and move
        // to its private AERA stack. Then release additional APs one at a
        // time, waiting for each to finish its own descriptor audit before
        // publishing the next CPU-local record. This avoids concurrent GDT
        // audits observing a partially initialised neighbour.
        if !extras_released && AP_IDLE_STACK_AUDIT.load(Ordering::Acquire) {
            let mut extra_logical_id = 0usize;
            for array_index in 0..count {
                let info_ptr = unsafe { response.cpus.add(array_index).read() };
                if info_ptr.is_null() {
                    return Err("Limine CPU array contains a null entry during early AP release");
                }
                let extra_apic_id =
                    unsafe { core::ptr::read_volatile(core::ptr::addr_of!((*info_ptr).lapic_id)) };
                if extra_apic_id == bsp_apic_id {
                    continue;
                }
                extra_logical_id += 1;
                if extra_logical_id == 1 {
                    continue;
                }
                if extra_logical_id >= count || extra_apic_id > 0xff {
                    return Err("Additional AP identity exceeds supported xAPIC topology");
                }
                let extra_goto = unsafe { &*core::ptr::addr_of!((*info_ptr).goto_address) };
                if extra_goto.load(Ordering::Acquire) != 0 {
                    return Err(
                        "Additional Limine AP was already released before AERA publication",
                    );
                }
                cpu::prepare_ap(extra_logical_id)?;
                unsafe {
                    core::ptr::write_volatile(
                        core::ptr::addr_of_mut!((*info_ptr).extra_argument),
                        extra_logical_id as u64,
                    );
                }
                compiler_fence(Ordering::SeqCst);
                fence(Ordering::SeqCst);
                extra_goto.store(entry_address, Ordering::SeqCst);
                fence(Ordering::SeqCst);
                compiler_fence(Ordering::SeqCst);
                kprintln!("[SMP-D25-TRACE] Early AP handoff published: logical_id={} APIC ID={} entry={:#x}; awaiting AERA stack before HHDM NX.", extra_logical_id, extra_apic_id, entry_address);

                let mut bootstrapped = false;
                for ap_poll in 0..D25_START_TIMEOUT_SPINS {
                    if D25_BOOTSTRAPPED[extra_logical_id].load(Ordering::Acquire)
                        && D25_START_STAGE[extra_logical_id].load(Ordering::Acquire) == 10
                    {
                        bootstrapped = true;
                        break;
                    }
                    if cpu::lifecycle(extra_logical_id) == Some(cpu::CpuLifecycle::Failed) {
                        return Err("Additional AP failed before reaching its AERA idle stack");
                    }
                    if ap_poll != 0 && ap_poll % D25_PROGRESS_INTERVAL == 0 {
                        kprintln!("[SMP-D25-TRACE] Early AP wait: logical_id={} APIC ID={} poll={} stage={:#x} lifecycle={:?}",
                            extra_logical_id, extra_apic_id, ap_poll,
                            D25_START_STAGE[extra_logical_id].load(Ordering::Acquire),
                            cpu::lifecycle(extra_logical_id));
                    }
                    core::hint::spin_loop();
                }
                if !bootstrapped {
                    return Err(
                        "Timed out moving an additional Limine AP onto its AERA-owned idle stack",
                    );
                }
                kprintln!("[SMP-D25-TRACE] AP pre-bootstrapped: logical_id={} APIC ID={} stage=10 lifecycle=Initializing", extra_logical_id, extra_apic_id);
            }
            if extra_logical_id + 1 != count {
                return Err("Early AP release count differs from Limine topology");
            }
            extras_released = true;
        }

        let extra_aps_bootstrapped = extras_released
            && (2..count).all(|index| {
                D25_BOOTSTRAPPED[index].load(Ordering::Acquire)
                    && D25_START_STAGE[index].load(Ordering::Acquire) == 10
            });
        if !nx_committed && AP_IDLE_STACK_AUDIT.load(Ordering::Acquire) && extra_aps_bootstrapped {
            crate::vm::finalize_hhdm_nx_after_ap_ready()?;

            // Release the AP only after the BSP has committed NX and
            // flushed its own translations.
            HHDM_NX_COMMIT.store(true, Ordering::Release);
            nx_committed = true;

            kprintln!("[SMP-D24B] HHDM NX commit complete; AP released for local TLB flush.");
        }

        if (2..count).any(|index| cpu::lifecycle(index) == Some(cpu::CpuLifecycle::Failed)) {
            return Err("An additional AP failed before the global HHDM NX commit");
        }

        if poll % AP_START_PROGRESS_INTERVAL == 0 {
            let stages: [u64; cpu::MAX_CPUS] =
                core::array::from_fn(|i| D25_START_STAGE[i].load(Ordering::Acquire));
            kprintln!(
                "[SMP-D24B-TRACE] AP wait poll={} lifecycle={:?} online_count={} nx_committed={} extras_released={} extra_stages={:?}",
                poll, cpu::lifecycle(1), cpu::online_count(), nx_committed, extras_released, stages
            );
        }

        match cpu::lifecycle(1) {
            Some(cpu::CpuLifecycle::Online) if cpu::online_count() == 2 && nx_committed => {
                completed = true;
                break;
            }
            Some(cpu::CpuLifecycle::Online) => core::hint::spin_loop(),
            Some(cpu::CpuLifecycle::Failed) => {
                kprintln!(
                    "[SMP-D24B] AP lifecycle reports Failed; online_count={}",
                    cpu::online_count()
                );
                return Err("AP reported an initialization failure");
            }
            _ => core::hint::spin_loop(),
        }
    }
    if !completed {
        let last_state = cpu::lifecycle(1);
        let online = cpu::online_count();
        kprintln!(
            "[SMP-D24B] TIMEOUT: AP did not reach private idle; lifecycle={:?} online_count={} APIC ID={}",
            last_state,
            online,
            apic_id
        );
        cpu::mark_ap_failed(1);
        return Err("Timed out waiting for the AP to reach its private idle context");
    }

    kprintln!(
        "[SMP-D24B] Confirmed online: logical_id=1 APIC ID={} private idle stack active",
        apic_id
    );
    if cpu::online_count() != 2 {
        return Err("D24-B online CPU count is not exactly two");
    }
    Ok(1)
}

/// Establish the per-CPU interrupt-depth and FPU-restore state required by
/// the common ISR epilogue. APs have no scheduler-owned kernel-thread FPU
/// image yet, so restore the exact scratch image captured on entry.
fn ap_interrupt_enter() {
    if cpu::interrupt_enter().is_err() {
        ap_trace(b'!');
        loop {
            unsafe {
                core::arch::asm!("cli; hlt", options(nomem, nostack));
            }
        }
    }
    let scratch = match cpu::interrupt_fpu_scratch_ptr() {
        Ok(pointer) => pointer,
        Err(_) => {
            ap_trace(b'!');
            loop {
                unsafe {
                    core::arch::asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }
    };
    if cpu::set_fpu_restore_ptr(scratch).is_err() {
        ap_trace(b'!');
        loop {
            unsafe {
                core::arch::asm!("cli; hlt", options(nomem, nostack));
            }
        }
    }
}

fn ap_interrupt_exit() {
    if cpu::interrupt_exit().is_err() {
        ap_trace(b'!');
        loop {
            unsafe {
                core::arch::asm!("cli; hlt", options(nomem, nostack));
            }
        }
    }
}

/// Minimal fixed-IPI receipt path. No allocation, logging, locks, scheduler
/// access, or device work is permitted here. The common assembly entry has
/// already saved this CPU's GPR and extended state.
pub fn handle_ipi_interrupt() {
    ap_interrupt_enter();
    let local = cpu::current();
    let logical_id = local.logical_id().map(|id| id as usize);
    let executing_apic_id = core::arch::x86_64::__cpuid(1).ebx >> 24;
    let valid_cpu = match logical_id {
        Some(0) => {
            cpu::lifecycle(0) == Some(cpu::CpuLifecycle::Online)
                && local.apic_id() == Some(executing_apic_id)
        }
        Some(1) => {
            cpu::lifecycle(1) == Some(cpu::CpuLifecycle::Online)
                && local.apic_id() == Some(executing_apic_id)
        }
        _ => false,
    };
    apic::eoi();
    if valid_cpu {
        let index = logical_id.unwrap();
        IPI_ACKS[index].fetch_add(1, Ordering::Release);
        // Every BSP request is echoed by the AP as a distinct AP->BSP IPI.
        // The BSP never echoes, so this cannot create an interrupt ping-pong.
        if index == 1 {
            if let Some(bsp) = cpu::by_index(0).and_then(|cpu| cpu.apic_id()) {
                IPI_SENT[1].fetch_add(1, Ordering::Release);
                if apic::send_fixed_ipi(bsp, apic::SMP_IPI_VECTOR).is_err() {
                    IPI_UNEXPECTED.fetch_add(1, Ordering::Release);
                }
            } else {
                IPI_UNEXPECTED.fetch_add(1, Ordering::Release);
            }
        }
    } else {
        IPI_UNEXPECTED.fetch_add(1, Ordering::Release);
    }
    ap_interrupt_exit();
}

/// D24-E targeted TLB invalidation interrupt. The request mailbox is
/// published by the BSP before the fixed IPI is submitted. The handler is
/// deliberately bounded and performs no allocation, logging, locking,
/// scheduler work, or device access.
pub fn handle_tlb_shootdown_interrupt() {
    ap_interrupt_enter();
    let local = cpu::current();
    let logical_id = local.logical_id().map(|id| id as usize);
    let executing_apic_id = core::arch::x86_64::__cpuid(1).ebx >> 24;
    let valid_ap = matches!(logical_id, Some(1))
        && cpu::lifecycle(1) == Some(cpu::CpuLifecycle::Online)
        && local.apic_id() == Some(executing_apic_id);

    if valid_ap {
        let sequence = TLB_REQUEST_SEQUENCE.load(Ordering::Acquire);
        let previous_ack = TLB_ACK_SEQUENCE.load(Ordering::Relaxed);
        let address = TLB_REQUEST_ADDRESS.load(Ordering::Relaxed);
        if sequence > previous_ack && address & 0xfff == 0 && is_kernel_canonical_address(address) {
            if TLB_REQUEST_INVALIDATE.load(Ordering::Relaxed) {
                unsafe {
                    core::arch::asm!(
                        "invlpg [{}]",
                        in(reg) address,
                        options(nostack, preserves_flags)
                    );
                }
            }
            if TLB_REQUEST_PROBE.load(Ordering::Relaxed) {
                let observed = unsafe { core::ptr::read_volatile(address as *const u64) };
                TLB_PROBE_VALUE.store(observed, Ordering::Release);
            }
            TLB_RECEIVED.fetch_add(1, Ordering::Relaxed);
            TLB_ACK_SEQUENCE.store(sequence, Ordering::Release);
        } else {
            TLB_UNEXPECTED.fetch_add(1, Ordering::Relaxed);
        }
    } else {
        TLB_UNEXPECTED.fetch_add(1, Ordering::Relaxed);
    }

    apic::eoi();
    ap_interrupt_exit();
}

#[inline]
fn is_canonical_address(address: u64) -> bool {
    let upper = address >> 47;
    upper == 0 || upper == 0x1ffff
}

#[inline]
fn is_kernel_canonical_address(address: u64) -> bool {
    is_canonical_address(address) && address >> 47 == 0x1ffff
}

/// Synchronously invalidate one page on the online AP after the BSP has
/// changed the shared kernel page tables. The caller must perform the page
/// table update and its local invalidation before calling this function.
pub fn remote_tlb_shootdown(virtual_address: u64) -> Result<(), &'static str> {
    remote_tlb_request(virtual_address, false, true).map(|_| ())
}

fn remote_tlb_probe(virtual_address: u64) -> Result<u64, &'static str> {
    remote_tlb_request(virtual_address, true, true)
}

/// Read through the AP's current translation without invalidating it. This is
/// used only to prove the test has created a stale cached translation.
fn remote_tlb_read_cached(virtual_address: u64) -> Result<u64, &'static str> {
    remote_tlb_request(virtual_address, true, false)
}

fn remote_tlb_request(
    virtual_address: u64,
    probe: bool,
    invalidate: bool,
) -> Result<u64, &'static str> {
    if !is_kernel_canonical_address(virtual_address) {
        return Err("D24-E TLB request must target a canonical shared-kernel address");
    }
    if virtual_address & 0xfff != 0 {
        return Err("D24-E TLB request address is not page aligned");
    }
    if cpu::current().logical_id() != Some(0) {
        return Err("D24-E remote TLB requests must originate on the BSP");
    }
    if cpu::interrupt_depth() != 0 {
        return Err("D24-E remote TLB requests are forbidden in interrupt context");
    }
    if cpu::lifecycle(1) != Some(cpu::CpuLifecycle::Online) {
        // Before the AP is online there is no remote translation cache to
        // invalidate. This makes existing early-boot VM setup safe.
        return Ok(0);
    }
    if TLB_POISONED.load(Ordering::Acquire) {
        return Err("D24-E TLB channel is poisoned after a prior delivery failure");
    }
    if TLB_REQUEST_LOCK
        .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
        .is_err()
    {
        return Err("D24-E TLB request channel is already in use");
    }

    let result = (|| -> Result<u64, &'static str> {
        let ap = cpu::by_index(1).ok_or("D24-E AP CPU-local record is unavailable")?;
        let apic_id = ap
            .apic_id()
            .ok_or("D24-E APIC destination is unavailable")?;
        let before_received = TLB_RECEIVED.load(Ordering::Acquire);
        let before_unexpected = TLB_UNEXPECTED.load(Ordering::Acquire);
        if before_unexpected != 0 {
            TLB_POISONED.store(true, Ordering::Release);
            return Err("D24-E TLB channel has recorded an unexpected delivery");
        }
        let sequence = TLB_REQUEST_SEQUENCE
            .load(Ordering::Relaxed)
            .checked_add(1)
            .ok_or("D24-E TLB request sequence exhausted")?;

        TLB_PROBE_VALUE.store(0, Ordering::Relaxed);
        TLB_REQUEST_ADDRESS.store(virtual_address, Ordering::Relaxed);
        TLB_REQUEST_PROBE.store(probe, Ordering::Relaxed);
        TLB_REQUEST_INVALIDATE.store(invalidate, Ordering::Relaxed);
        TLB_REQUEST_SEQUENCE.store(sequence, Ordering::Release);

        if let Err(error) = apic::send_fixed_ipi(apic_id, apic::SMP_TLB_IPI_VECTOR) {
            TLB_POISONED.store(true, Ordering::Release);
            return Err(error);
        }

        let mut acknowledged = false;
        for _ in 0..TLB_ACK_TIMEOUT_SPINS {
            if TLB_ACK_SEQUENCE.load(Ordering::Acquire) == sequence {
                acknowledged = true;
                break;
            }
            if TLB_ACK_SEQUENCE.load(Ordering::Acquire) > sequence {
                TLB_POISONED.store(true, Ordering::Release);
                return Err("D24-E observed an out-of-sequence TLB acknowledgement");
            }
            core::hint::spin_loop();
        }
        if !acknowledged {
            TLB_POISONED.store(true, Ordering::Release);
            return Err("D24-E timed out waiting for the AP TLB invalidation acknowledgement");
        }
        if TLB_RECEIVED.load(Ordering::Acquire) != before_received + 1 {
            TLB_POISONED.store(true, Ordering::Release);
            return Err("D24-E AP TLB interrupt count did not advance exactly once");
        }
        if TLB_UNEXPECTED.load(Ordering::Acquire) != before_unexpected {
            TLB_POISONED.store(true, Ordering::Release);
            return Err("D24-E observed an unexpected TLB IPI delivery");
        }
        Ok(TLB_PROBE_VALUE.load(Ordering::Acquire))
    })();

    TLB_REQUEST_LOCK.store(false, Ordering::Release);
    result
}

/// D24-E integration test: populate the AP's TLB with frame A, replace the
/// shared PTE with frame B without notifying the AP, then prove the dedicated
/// IPI invalidates the stale AP translation before the AP reads frame B.
pub fn tlb_shootdown_self_test() -> Result<(), &'static str> {
    const TEST_VA: u64 = 0xffff_a200_0000_0000;
    const VALUE_A: u64 = 0xD24E_AAAA_1111_0001;
    const VALUE_B: u64 = 0xD24E_BBBB_2222_0002;

    if cpu::online_count() != 2
        || cpu::lifecycle(0) != Some(cpu::CpuLifecycle::Online)
        || cpu::lifecycle(1) != Some(cpu::CpuLifecycle::Online)
    {
        return Err("D24-E requires exactly one online BSP and one online AP");
    }
    if crate::paging::inspect(TEST_VA).is_some() {
        return Err("D24-E test virtual address is already mapped");
    }
    let received_before = TLB_RECEIVED.load(Ordering::Acquire);
    let unexpected_before = TLB_UNEXPECTED.load(Ordering::Acquire);
    if unexpected_before != 0 {
        return Err("D24-E TLB channel recorded an unexpected delivery before the test");
    }

    let frame_a = crate::memory::allocate_frame().ok_or("D24-E could not allocate frame A")?;
    let frame_b = match crate::memory::allocate_frame() {
        Some(frame) => frame,
        None => {
            let _ = crate::memory::free_frame(frame_a);
            return Err("D24-E could not allocate frame B");
        }
    };

    let result = (|| -> Result<(), &'static str> {
        let pointer_a = crate::hhdm::phys_to_virt(frame_a)
            .ok_or("D24-E frame A has no HHDM address")?
            .cast::<u64>();
        let pointer_b = crate::hhdm::phys_to_virt(frame_b)
            .ok_or("D24-E frame B has no HHDM address")?
            .cast::<u64>();
        unsafe {
            core::ptr::write_volatile(pointer_a, VALUE_A);
            core::ptr::write_volatile(pointer_b, VALUE_B);
        }

        crate::vm::map_4k(
            TEST_VA,
            frame_a,
            crate::vm::PageFlags {
                writable: true,
                executable: false,
            },
        )?;

        if remote_tlb_probe(TEST_VA)? != VALUE_A {
            return Err("D24-E AP did not read frame A after the initial invalidation");
        }

        crate::vm::replace_4k_for_tlb_self_test(TEST_VA, frame_a, frame_b)?;

        if remote_tlb_read_cached(TEST_VA)? != VALUE_A {
            return Err("D24-E AP did not retain the expected stale frame-A translation");
        }

        if remote_tlb_probe(TEST_VA)? != VALUE_B {
            return Err("D24-E AP observed a stale translation after remote invalidation");
        }

        crate::vm::unmap_4k(TEST_VA)?;
        if TLB_RECEIVED.load(Ordering::Acquire) != received_before + 5 {
            return Err("D24-E did not observe exactly five ordered AP TLB requests");
        }
        if TLB_UNEXPECTED.load(Ordering::Acquire) != unexpected_before {
            return Err("D24-E observed an unexpected AP TLB interrupt");
        }
        Ok(())
    })();

    if result.is_ok() {
        crate::memory::free_frame(frame_a)?;
        crate::memory::free_frame(frame_b)?;
    }
    result
}

/// D24-K AP handler. Mode 1 loads the real private CR3 and reads the user
/// VA to populate the AP TLB, then deliberately leaves that CR3 active while
/// returning to its shared-kernel idle loop. Mode 2 invalidates that exact
/// user VA, reads the replacement frame, restores the permanent kernel CR3,
/// and only then publishes its acknowledgement.
pub fn handle_address_space_tlb_interrupt() {
    ap_interrupt_enter();
    let local = cpu::current();
    let executing_apic_id = core::arch::x86_64::__cpuid(1).ebx >> 24;
    let valid_ap = local.logical_id() == Some(1)
        && cpu::lifecycle(1) == Some(cpu::CpuLifecycle::Online)
        && local.apic_id() == Some(executing_apic_id);
    let sequence = ADDRESS_SPACE_TLB_SEQUENCE.load(Ordering::Acquire);
    let previous_ack = ADDRESS_SPACE_TLB_ACK.load(Ordering::Relaxed);
    let mode = ADDRESS_SPACE_TLB_MODE.load(Ordering::Relaxed);
    let root = ADDRESS_SPACE_TLB_ROOT.load(Ordering::Relaxed);
    let virtual_address = ADDRESS_SPACE_TLB_VA.load(Ordering::Relaxed);
    let expected = ADDRESS_SPACE_TLB_EXPECTED.load(Ordering::Relaxed);
    let stale_expected = ADDRESS_SPACE_TLB_STALE_EXPECTED.load(Ordering::Relaxed);
    let mut success = false;

    if valid_ap
        && sequence > previous_ack
        && root != 0
        && root & 0xfff == 0
        && virtual_address >= 0x1000
        && virtual_address < 0x0000_8000_0000_0000
        && virtual_address & 0xfff == 0
    {
        let current_cr3: u64;
        unsafe {
            core::arch::asm!("mov {}, cr3", out(reg) current_cr3, options(nomem, nostack, preserves_flags));
        }
        let current_root = current_cr3 & 0x000f_ffff_ffff_f000;
        let cr4: u64;
        unsafe {
            core::arch::asm!("mov {}, cr4", out(reg) cr4, options(nomem, nostack, preserves_flags));
        }
        let kernel_root = match crate::address_space::kernel_root() {
            Ok(value) => value,
            Err(_) => 0,
        };
        let paging_mode_supported =
            cr4 & (1 << 17) == 0 && cr4 & (1 << 12) == 0 && cr4 & (1 << 21) == 0; // SMAP is not enabled by this controlled test.
        if paging_mode_supported && mode == 1 && current_root == kernel_root && root != kernel_root
        {
            let target_cr3 = root | (current_cr3 & 0x18);
            unsafe {
                core::arch::asm!("mov cr3, {}", in(reg) target_cr3, options(nostack, preserves_flags));
            }
            let observed = unsafe { core::ptr::read_volatile(virtual_address as *const u64) };
            ADDRESS_SPACE_TLB_OBSERVED.store(observed, Ordering::Release);
            success = observed == expected && (read_current_cr3_root() == root);
            // Keep the target CR3 active: returning to the parked AP idle loop
            // preserves the cached non-global user translation until mode 2.
        } else if paging_mode_supported && mode == 2 && current_root == root && kernel_root != 0 {
            // Before invalidating, prove the AP still consumes the stale TLB
            // entry that points at the retired frame. Then invalidate and
            // prove the very same VA resolves to the replacement frame.
            let stale_observed = unsafe { core::ptr::read_volatile(virtual_address as *const u64) };
            ADDRESS_SPACE_TLB_STALE_OBSERVED.store(stale_observed, Ordering::Release);
            unsafe {
                core::arch::asm!("invlpg [{}]", in(reg) virtual_address, options(nostack, preserves_flags));
            }
            let observed = unsafe { core::ptr::read_volatile(virtual_address as *const u64) };
            ADDRESS_SPACE_TLB_OBSERVED.store(observed, Ordering::Release);
            let kernel_cr3 = kernel_root | (current_cr3 & 0x18);
            unsafe {
                core::arch::asm!("mov cr3, {}", in(reg) kernel_cr3, options(nostack, preserves_flags));
            }
            success = stale_observed == stale_expected
                && observed == expected
                && (read_current_cr3_root() == kernel_root);
        }
    }

    if success {
        ADDRESS_SPACE_TLB_ACK.store(sequence, Ordering::Release);
    } else {
        ADDRESS_SPACE_TLB_FAILURES.fetch_add(1, Ordering::AcqRel);
        ADDRESS_SPACE_TLB_UNEXPECTED.fetch_add(1, Ordering::AcqRel);
        // Best-effort safety recovery: never leave the AP executing idle code
        // on a possibly retired user root after a failed mode-2 transaction.
        let kernel_root = crate::address_space::kernel_root().unwrap_or(0);
        if kernel_root != 0 {
            let current: u64;
            unsafe {
                core::arch::asm!("mov {}, cr3", out(reg) current, options(nomem, nostack, preserves_flags));
            }
            unsafe {
                core::arch::asm!("mov cr3, {}", in(reg) (kernel_root | (current & 0x18)), options(nostack, preserves_flags));
            }
        }
        if sequence > previous_ack {
            ADDRESS_SPACE_TLB_ACK.store(sequence, Ordering::Release);
        }
    }
    apic::eoi();
    ap_interrupt_exit();
}

#[inline(always)]
fn read_current_cr3_root() -> u64 {
    let value: u64;
    unsafe {
        core::arch::asm!("mov {}, cr3", out(reg) value, options(nomem, nostack, preserves_flags));
    }
    value & 0x000f_ffff_ffff_f000
}

fn address_space_tlb_request(
    apic_id: u32,
    root: u64,
    virtual_address: u64,
    expected: u64,
    stale_expected: u64,
    mode: u64,
) -> Result<u64, &'static str> {
    if ADDRESS_SPACE_TLB_REQUEST_LOCK
        .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
        .is_err()
    {
        return Err("D24-K address-space TLB mailbox is already in use");
    }
    let result = (|| {
        let sequence = ADDRESS_SPACE_TLB_SEQUENCE
            .load(Ordering::Relaxed)
            .checked_add(1)
            .ok_or("D24-K sequence exhausted")?;
        ADDRESS_SPACE_TLB_ROOT.store(root, Ordering::Relaxed);
        ADDRESS_SPACE_TLB_VA.store(virtual_address, Ordering::Relaxed);
        ADDRESS_SPACE_TLB_EXPECTED.store(expected, Ordering::Relaxed);
        ADDRESS_SPACE_TLB_STALE_EXPECTED.store(stale_expected, Ordering::Relaxed);
        ADDRESS_SPACE_TLB_MODE.store(mode, Ordering::Relaxed);
        ADDRESS_SPACE_TLB_SEQUENCE.store(sequence, Ordering::Release);
        apic::send_fixed_ipi(apic_id, apic::SMP_ADDRESS_SPACE_TLB_IPI_VECTOR)?;
        let mut acknowledged = false;
        for _ in 0..ADDRESS_SPACE_TLB_TIMEOUT_SPINS {
            if ADDRESS_SPACE_TLB_ACK.load(Ordering::Acquire) == sequence {
                acknowledged = true;
                break;
            }
            core::hint::spin_loop();
        }
        if !acknowledged {
            return Err("D24-K timed out waiting for AP address-space TLB acknowledgement");
        }
        if ADDRESS_SPACE_TLB_FAILURES.load(Ordering::Acquire) != 0
            || ADDRESS_SPACE_TLB_UNEXPECTED.load(Ordering::Acquire) != 0
        {
            return Err(
                "D24-K AP address-space TLB handler reported a failure or unexpected delivery",
            );
        }
        Ok(ADDRESS_SPACE_TLB_OBSERVED.load(Ordering::Acquire))
    })();
    ADDRESS_SPACE_TLB_REQUEST_LOCK.store(false, Ordering::Release);
    result
}

/// D24-K: for each round, make the AP cache a real user translation under the
/// private CR3, replace its PTE on the BSP, synchronously invalidate the AP
/// translation, verify the replacement value, and only then reclaim the old
/// frame. The AP returns to the permanent kernel root before reclamation.
pub fn address_space_tlb_lifetime_self_test() -> Result<(), &'static str> {
    if cpu::current().logical_id() != Some(0)
        || cpu::online_count() != 2
        || cpu::lifecycle(0) != Some(cpu::CpuLifecycle::Online)
        || cpu::lifecycle(1) != Some(cpu::CpuLifecycle::Online)
        || cpu::interrupt_depth() != 0
    {
        return Err("D24-K requires BSP process context and exactly one online AP");
    }
    let apic_id = cpu::by_index(1)
        .and_then(|cpu| cpu.apic_id())
        .ok_or("D24-K APIC destination unavailable")?;
    const TEST_VA: u64 = 0x0040_0000;
    const VALUE_A: u64 = 0xd24c_aaaa_1111_0001;
    const VALUE_B: u64 = 0xd24c_bbbb_2222_0002;
    let mut space = crate::address_space::AddressSpace::create_kernel()?;
    let root = space.root_physical();
    let mut current_value = VALUE_A;
    let initial_frame = space.map_zeroed_user_page(
        TEST_VA,
        crate::address_space::UserPageFlags {
            writable: true,
            executable: false,
        },
    )?;
    let initial_ptr = crate::hhdm::phys_to_virt(initial_frame)
        .ok_or("D24-K initial frame has no HHDM mapping")?
        .cast::<u64>();
    unsafe {
        core::ptr::write_volatile(initial_ptr, current_value);
    }
    let ack_before = ADDRESS_SPACE_TLB_ACK.load(Ordering::Acquire);
    let failures_before = ADDRESS_SPACE_TLB_FAILURES.load(Ordering::Acquire);
    let unexpected_before = ADDRESS_SPACE_TLB_UNEXPECTED.load(Ordering::Acquire);

    for round in 1..=ADDRESS_SPACE_TLB_ROUNDS {
        if address_space_tlb_request(apic_id, root, TEST_VA, current_value, current_value, 1)?
            != current_value
        {
            return Err("D24-K AP failed to populate the real user translation before mutation");
        }
        let guard = crate::address_space::hold_for_contention_test()?;
        let (retired_frame, replacement_frame) =
            guard.replace_user_page_for_shootdown(&mut space, TEST_VA)?;
        let next_value = if current_value == VALUE_A {
            VALUE_B
        } else {
            VALUE_A
        };
        let replacement_ptr = crate::hhdm::phys_to_virt(replacement_frame)
            .ok_or("D24-K replacement frame has no HHDM mapping")?
            .cast::<u64>();
        unsafe {
            core::ptr::write_volatile(replacement_ptr, next_value);
        }

        // The AP is still executing on the target CR3 and retains the stale
        // translation. Handler does not acquire ADDRESS_SPACE_LOCK, so the
        // BSP can safely hold the production lock across the shootdown wait.
        let observed =
            address_space_tlb_request(apic_id, root, TEST_VA, next_value, current_value, 2)?;
        if observed != next_value {
            drop(guard);
            return Err("D24-K AP observed the retired frame after remote invalidation");
        }
        // Only after the AP has invalidated and restored the kernel CR3 may
        // the old frame return to the allocator.
        guard.reclaim_retired_user_frame(&mut space, TEST_VA, retired_frame, replacement_frame)?;
        let reused =
            crate::memory::allocate_frame().ok_or("D24-K could not probe retired-frame reuse")?;
        if reused != retired_frame {
            let _ = crate::memory::free_frame(reused);
            drop(guard);
            return Err("D24-K retired frame was not the next reusable PMM frame");
        }
        crate::memory::free_frame(reused)?;
        drop(guard);
        current_value = next_value;
        if ADDRESS_SPACE_TLB_ACK.load(Ordering::Acquire) != ack_before + round * 2 {
            return Err("D24-K AP residency/invalidation acknowledgements were not exact");
        }
    }

    if ADDRESS_SPACE_TLB_FAILURES.load(Ordering::Acquire) != failures_before
        || ADDRESS_SPACE_TLB_UNEXPECTED.load(Ordering::Acquire) != unexpected_before
    {
        return Err("D24-K unexpected AP identity, delivery, or TLB failure");
    }
    space.destroy()?;
    Ok(())
}

/// D24-F AP-side lock contention interrupt. The AP publishes that it is
/// about to acquire the shared test lock before entering the normal
/// IrqSpinLock path. The BSP holds the same lock until it observes this flag,
/// proving the AP actually contends rather than merely acquiring later.
pub fn handle_cross_core_lock_interrupt() {
    ap_interrupt_enter();
    let local = cpu::current();
    let executing_apic_id = core::arch::x86_64::__cpuid(1).ebx >> 24;
    let valid_ap = local.logical_id() == Some(1)
        && cpu::lifecycle(1) == Some(cpu::CpuLifecycle::Online)
        && local.apic_id() == Some(executing_apic_id);

    // EOI before a potentially contended lock acquisition. The AP handler
    // remains non-preemptible locally (interrupt gate + CLI), while the BSP
    // can release the lock on the other CPU.
    apic::eoi();
    if valid_ap {
        CROSS_CORE_LOCK_WAITING.store(true, Ordering::Release);
        match CROSS_CORE_TEST_LOCK.lock_irqsave() {
            Ok(mut guard) => {
                *guard = (*guard).wrapping_add(1);
            }
            Err(_) => {
                CROSS_CORE_LOCK_FAILURES.fetch_add(1, Ordering::AcqRel);
            }
        }
        CROSS_CORE_LOCK_ACKS.fetch_add(1, Ordering::Release);
    } else {
        CROSS_CORE_LOCK_UNEXPECTED.fetch_add(1, Ordering::AcqRel);
    }
    ap_interrupt_exit();
}

/// D24-F verifies that the existing IRQ-save spin lock is genuinely
/// cross-core: for each round the BSP owns it, sends an IPI, waits until the
/// AP handler announces its impending acquisition, then releases it. The AP
/// must acquire the same lock, increment the protected counter once, release
/// it, and publish an acknowledgement. The AP remains outside the scheduler.
pub fn cross_core_lock_self_test() -> Result<(), &'static str> {
    if cpu::current().logical_id() != Some(0) {
        return Err("D24-F lock test must run on the BSP");
    }
    if cpu::lifecycle(0) != Some(cpu::CpuLifecycle::Online)
        || cpu::lifecycle(1) != Some(cpu::CpuLifecycle::Online)
    {
        return Err("D24-F requires exactly the BSP and one AP to be Online");
    }
    if cpu::interrupt_depth() != 0 {
        return Err("D24-F lock test cannot run from interrupt context");
    }
    let ap_id = cpu::by_index(1)
        .and_then(|local| local.apic_id())
        .ok_or("D24-F APIC destination is unavailable")?;
    let ack_before = CROSS_CORE_LOCK_ACKS.load(Ordering::Acquire);
    let failure_before = CROSS_CORE_LOCK_FAILURES.load(Ordering::Acquire);
    let unexpected_before = CROSS_CORE_LOCK_UNEXPECTED.load(Ordering::Acquire);

    {
        let guard = CROSS_CORE_TEST_LOCK.lock_irqsave()?;
        if *guard != 0 {
            return Err("D24-F test lock was not in its initial state");
        }
    }

    for round in 1..=CROSS_CORE_LOCK_ROUNDS {
        CROSS_CORE_LOCK_WAITING.store(false, Ordering::Release);
        let guard = CROSS_CORE_TEST_LOCK.lock_irqsave()?;
        if *guard != round - 1 {
            return Err("D24-F protected counter changed outside the expected order");
        }

        apic::send_fixed_ipi(ap_id, apic::SMP_LOCK_IPI_VECTOR)?;

        let mut ap_waiting = false;
        for _ in 0..CROSS_CORE_LOCK_TIMEOUT_SPINS {
            if CROSS_CORE_LOCK_WAITING.load(Ordering::Acquire) {
                ap_waiting = true;
                break;
            }
            core::hint::spin_loop();
        }
        if !ap_waiting {
            return Err("D24-F timed out waiting for AP to enter lock contention");
        }

        // The AP can leave its contended acquisition only after this release.
        drop(guard);

        let expected_ack = ack_before.wrapping_add(round);
        let mut acknowledged = false;
        for _ in 0..CROSS_CORE_LOCK_TIMEOUT_SPINS {
            if CROSS_CORE_LOCK_ACKS.load(Ordering::Acquire) == expected_ack {
                acknowledged = true;
                break;
            }
            core::hint::spin_loop();
        }
        if !acknowledged {
            return Err("D24-F timed out waiting for AP lock acquisition acknowledgement");
        }

        let guard = CROSS_CORE_TEST_LOCK.lock_irqsave()?;
        if *guard != round {
            return Err("D24-F AP did not update the shared protected counter exactly once");
        }
    }

    if CROSS_CORE_LOCK_ACKS.load(Ordering::Acquire) != ack_before + CROSS_CORE_LOCK_ROUNDS {
        return Err("D24-F AP lock acknowledgements were not exact");
    }
    if CROSS_CORE_LOCK_FAILURES.load(Ordering::Acquire) != failure_before {
        return Err("D24-F AP lock handler reported an acquisition failure");
    }
    if CROSS_CORE_LOCK_UNEXPECTED.load(Ordering::Acquire) != unexpected_before {
        return Err("D24-F received an unexpected lock-test IPI");
    }
    Ok(())
}

/// D24-H AP-side ownership-pool contention interrupt. The AP publishes its
/// intent immediately before calling the normal ownership API; the BSP holds
/// the actual pool lock until this marker is visible, forcing real contention.
pub fn handle_ownership_pool_interrupt() {
    ap_interrupt_enter();
    let local = cpu::current();
    let executing_apic_id = core::arch::x86_64::__cpuid(1).ebx >> 24;
    let valid_ap = local.logical_id() == Some(1)
        && cpu::lifecycle(1) == Some(cpu::CpuLifecycle::Online)
        && local.apic_id() == Some(executing_apic_id);
    apic::eoi();
    if valid_ap {
        OWNERSHIP_TEST_WAITING.store(true, Ordering::Release);
        let sequence = OWNERSHIP_TEST_ACKS.load(Ordering::Relaxed);
        let frame = 0xF000_0000u64 + sequence.wrapping_mul(0x1000);
        let result = (|| -> Result<(), &'static str> {
            let record = crate::ownership::allocate(frame)?;
            if crate::ownership::frame(record)? != frame {
                return Err("D24-H AP observed the wrong ownership-record frame");
            }
            crate::ownership::release(record)?;
            Ok(())
        })();
        if result.is_err() {
            OWNERSHIP_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
        }
        OWNERSHIP_TEST_ACKS.fetch_add(1, Ordering::Release);
    } else {
        OWNERSHIP_TEST_UNEXPECTED.fetch_add(1, Ordering::AcqRel);
    }
    ap_interrupt_exit();
}

/// D24-H proves that the production physical-frame ownership pool's records
/// and free-list metadata are serialized across the BSP/AP boundary. This is
/// deliberately narrower than TheLevel resource-table or general SMP safety.
pub fn ownership_pool_self_test() -> Result<(), &'static str> {
    if cpu::current().logical_id() != Some(0) {
        return Err("D24-H ownership-pool test must run on the BSP");
    }
    if cpu::lifecycle(0) != Some(cpu::CpuLifecycle::Online)
        || cpu::lifecycle(1) != Some(cpu::CpuLifecycle::Online)
    {
        return Err("D24-H requires exactly the BSP and one AP to be Online");
    }
    if cpu::interrupt_depth() != 0 {
        return Err("D24-H ownership-pool test cannot run from interrupt context");
    }
    let ap_id = cpu::by_index(1)
        .and_then(|local| local.apic_id())
        .ok_or("D24-H APIC destination is unavailable")?;
    let available_before = crate::ownership::test_available()?;
    let ack_before = OWNERSHIP_TEST_ACKS.load(Ordering::Acquire);
    let failures_before = OWNERSHIP_TEST_FAILURES.load(Ordering::Acquire);
    let unexpected_before = OWNERSHIP_TEST_UNEXPECTED.load(Ordering::Acquire);

    for round in 1..=OWNERSHIP_TEST_ROUNDS {
        OWNERSHIP_TEST_WAITING.store(false, Ordering::Release);
        let guard = crate::ownership::hold_for_contention_test()?;
        apic::send_fixed_ipi(ap_id, apic::SMP_OWNERSHIP_IPI_VECTOR)?;
        let mut waiting = false;
        for _ in 0..CROSS_CORE_LOCK_TIMEOUT_SPINS {
            if OWNERSHIP_TEST_WAITING.load(Ordering::Acquire) {
                waiting = true;
                break;
            }
            core::hint::spin_loop();
        }
        if !waiting {
            return Err("D24-H timed out waiting for AP to contend on ownership pool");
        }
        drop(guard);

        let expected = ack_before.wrapping_add(round);
        let mut acknowledged = false;
        for _ in 0..CROSS_CORE_LOCK_TIMEOUT_SPINS {
            if OWNERSHIP_TEST_ACKS.load(Ordering::Acquire) == expected {
                acknowledged = true;
                break;
            }
            core::hint::spin_loop();
        }
        if !acknowledged {
            return Err("D24-H timed out waiting for AP ownership-pool operation");
        }
        if crate::ownership::test_available()? != available_before {
            return Err("D24-H ownership pool free count changed after AP allocate/release");
        }
    }

    if OWNERSHIP_TEST_ACKS.load(Ordering::Acquire) != ack_before + OWNERSHIP_TEST_ROUNDS {
        return Err("D24-H AP ownership-pool acknowledgements were not exact");
    }
    if OWNERSHIP_TEST_FAILURES.load(Ordering::Acquire) != failures_before {
        return Err("D24-H AP ownership-pool operation reported a failure");
    }
    if OWNERSHIP_TEST_UNEXPECTED.load(Ordering::Acquire) != unexpected_before {
        return Err("D24-H observed an unexpected CPU identity or IPI delivery");
    }
    Ok(())
}

/// D24-I AP-side physical-frame allocator contention interrupt.
/// The sequence exercises two-frame allocation, atomic batch release, exact
/// LIFO reuse, and final restoration of the same frames to the PMM.
pub fn handle_pmm_interrupt() {
    ap_interrupt_enter();
    let local = cpu::current();
    let executing_apic_id = core::arch::x86_64::__cpuid(1).ebx >> 24;
    let valid_ap = local.logical_id() == Some(1)
        && cpu::lifecycle(1) == Some(cpu::CpuLifecycle::Online)
        && local.apic_id() == Some(executing_apic_id);
    apic::eoi();
    if valid_ap {
        let result = (|| -> Result<(), &'static str> {
            if !crate::memory::test_observe_contention()? {
                return Err("D24-I AP did not observe the BSP-held PMM lock");
            }
            // Publish only after try_lock_irqsave has conclusively failed on
            // the BSP-owned lock; BSP may now release and let the real API run.
            PMM_TEST_WAITING.store(true, Ordering::Release);
            let first = crate::memory::allocate_frame()
                .ok_or("D24-I AP could not allocate first physical frame")?;
            let second = match crate::memory::allocate_frame() {
                Some(frame) => frame,
                None => {
                    let _ = crate::memory::free_frame(first);
                    return Err("D24-I AP could not allocate second physical frame");
                }
            };
            if first == second
                || first == 0
                || second == 0
                || first & 0xfff != 0
                || second & 0xfff != 0
            {
                let _ = crate::memory::free_frames(&[first, second]);
                return Err("D24-I PMM returned duplicate or misaligned frames");
            }
            crate::memory::free_frames(&[first, second])?;
            let reused_second = crate::memory::allocate_frame()
                .ok_or("D24-I AP could not reuse second released frame")?;
            let reused_first = match crate::memory::allocate_frame() {
                Some(frame) => frame,
                None => {
                    let _ = crate::memory::free_frame(reused_second);
                    return Err("D24-I AP could not reuse first released frame");
                }
            };
            if reused_second != second || reused_first != first {
                let _ = crate::memory::free_frames(&[reused_second, reused_first]);
                return Err("D24-I PMM free-stack reuse order was not exact");
            }
            crate::memory::free_frames(&[reused_second, reused_first])?;
            Ok(())
        })();
        if result.is_err() {
            PMM_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
        }
        PMM_TEST_ACKS.fetch_add(1, Ordering::Release);
    } else {
        PMM_TEST_UNEXPECTED.fetch_add(1, Ordering::AcqRel);
    }
    ap_interrupt_exit();
}

/// D24-I forces 64 BSP/AP contentions on the real physical-frame allocator.
/// The AP remains an interrupt-only participant; no AP scheduling is enabled.
pub fn pmm_allocator_self_test() -> Result<(), &'static str> {
    if cpu::current().logical_id() != Some(0) {
        return Err("D24-I PMM test must run on the BSP");
    }
    if cpu::lifecycle(0) != Some(cpu::CpuLifecycle::Online)
        || cpu::lifecycle(1) != Some(cpu::CpuLifecycle::Online)
    {
        return Err("D24-I requires exactly the BSP and one AP to be Online");
    }
    if cpu::interrupt_depth() != 0 {
        return Err("D24-I PMM test cannot run from interrupt context");
    }
    let ap_id = cpu::by_index(1)
        .and_then(|local| local.apic_id())
        .ok_or("D24-I APIC destination is unavailable")?;
    let available_before = crate::memory::test_available_frames()?;
    let ack_before = PMM_TEST_ACKS.load(Ordering::Acquire);
    let failures_before = PMM_TEST_FAILURES.load(Ordering::Acquire);
    let unexpected_before = PMM_TEST_UNEXPECTED.load(Ordering::Acquire);

    for round in 1..=PMM_TEST_ROUNDS {
        PMM_TEST_WAITING.store(false, Ordering::Release);
        let guard = crate::memory::hold_for_contention_test()?;
        apic::send_fixed_ipi(ap_id, apic::SMP_PMM_IPI_VECTOR)?;
        let mut waiting = false;
        for _ in 0..CROSS_CORE_LOCK_TIMEOUT_SPINS {
            if PMM_TEST_WAITING.load(Ordering::Acquire) {
                waiting = true;
                break;
            }
            core::hint::spin_loop();
        }
        if !waiting {
            return Err("D24-I timed out waiting for AP to contend on physical allocator");
        }
        drop(guard);
        let expected = ack_before.wrapping_add(round);
        let mut acknowledged = false;
        for _ in 0..CROSS_CORE_LOCK_TIMEOUT_SPINS {
            if PMM_TEST_ACKS.load(Ordering::Acquire) == expected {
                acknowledged = true;
                break;
            }
            core::hint::spin_loop();
        }
        if !acknowledged {
            return Err("D24-I timed out waiting for AP physical allocator operation");
        }
        if crate::memory::test_available_frames()? != available_before {
            return Err("D24-I PMM available-frame count changed after AP allocation/release");
        }
    }
    if PMM_TEST_ACKS.load(Ordering::Acquire) != ack_before + PMM_TEST_ROUNDS {
        return Err("D24-I AP PMM acknowledgements were not exact");
    }
    if PMM_TEST_FAILURES.load(Ordering::Acquire) != failures_before {
        return Err("D24-I AP physical allocator operation reported a failure");
    }
    if PMM_TEST_UNEXPECTED.load(Ordering::Acquire) != unexpected_before {
        return Err("D24-I observed an unexpected CPU identity or IPI delivery");
    }
    Ok(())
}

/// D24-J AP-side page-table ownership interrupt. The AP first proves that
/// the BSP owns the production address-space lock, then acquires it after the
/// BSP releases and inspects a real user mapping through its page-table tree.
pub fn handle_address_space_interrupt() {
    ap_interrupt_enter();
    let local = cpu::current();
    let executing_apic_id = core::arch::x86_64::__cpuid(1).ebx >> 24;
    let valid_ap = local.logical_id() == Some(1)
        && cpu::lifecycle(1) == Some(cpu::CpuLifecycle::Online)
        && local.apic_id() == Some(executing_apic_id);
    apic::eoi();
    if valid_ap {
        let result = (|| -> Result<(), &'static str> {
            if !crate::address_space::test_observe_contention()? {
                return Err("D24-J AP did not observe the BSP-held address-space lock");
            }
            ADDRESS_SPACE_TEST_WAITING.store(true, Ordering::Release);
            let root = ADDRESS_SPACE_TEST_ROOT.load(Ordering::Acquire);
            let virtual_address = ADDRESS_SPACE_TEST_VA.load(Ordering::Acquire);
            let frame = ADDRESS_SPACE_TEST_FRAME.load(Ordering::Acquire);
            if root == 0 || virtual_address == 0 || frame == 0 {
                return Err("D24-J page-table test descriptor is incomplete");
            }
            if !crate::address_space::test_verify_mapping(root, virtual_address, frame)? {
                return Err("D24-J AP observed an unexpected user page-table mapping");
            }
            Ok(())
        })();
        if result.is_err() {
            ADDRESS_SPACE_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
        }
        ADDRESS_SPACE_TEST_ACKS.fetch_add(1, Ordering::Release);
    } else {
        ADDRESS_SPACE_TEST_UNEXPECTED.fetch_add(1, Ordering::AcqRel);
    }
    ap_interrupt_exit();
}

/// D24-J: create a real private address space, map a user page, and force 64
/// BSP/AP contentions on the production address-space/page-table lock. The AP
/// can inspect the PTE only after the BSP releases the lock. The AP remains
/// interrupt-only; no shared scheduler, process execution or migration is
/// enabled by this test.
pub fn address_space_self_test() -> Result<(), &'static str> {
    if cpu::current().logical_id() != Some(0) {
        return Err("D24-J address-space test must run on the BSP");
    }
    if cpu::lifecycle(0) != Some(cpu::CpuLifecycle::Online)
        || cpu::lifecycle(1) != Some(cpu::CpuLifecycle::Online)
    {
        return Err("D24-J requires exactly the BSP and one AP to be Online");
    }
    if cpu::interrupt_depth() != 0 {
        return Err("D24-J address-space test cannot run from interrupt context");
    }

    let ap_id = cpu::by_index(1)
        .and_then(|local| local.apic_id())
        .ok_or("D24-J APIC destination is unavailable")?;
    let mut space = crate::address_space::AddressSpace::create_kernel()?;
    const TEST_VA: u64 = 0x0040_0000;
    let root = space.root_physical();
    let ack_before = ADDRESS_SPACE_TEST_ACKS.load(Ordering::Acquire);
    let failures_before = ADDRESS_SPACE_TEST_FAILURES.load(Ordering::Acquire);
    let unexpected_before = ADDRESS_SPACE_TEST_UNEXPECTED.load(Ordering::Acquire);

    for round in 1..=ADDRESS_SPACE_TEST_ROUNDS {
        ADDRESS_SPACE_TEST_WAITING.store(false, Ordering::Release);
        let guard = crate::address_space::hold_for_contention_test()?;
        // Perform a real PML4/PDPT/PD/PT/PTE mutation while the BSP owns the
        // lock. The AP is deliberately interrupted during this critical
        // section and must wait before inspecting the newly published PTE.
        let frame = guard.map_user_page(
            &mut space,
            TEST_VA,
            crate::address_space::UserPageFlags {
                writable: true,
                executable: false,
            },
        )?;
        ADDRESS_SPACE_TEST_ROOT.store(root, Ordering::Release);
        ADDRESS_SPACE_TEST_VA.store(TEST_VA, Ordering::Release);
        ADDRESS_SPACE_TEST_FRAME.store(frame, Ordering::Release);
        if let Err(error) = apic::send_fixed_ipi(ap_id, apic::SMP_ADDRESS_SPACE_IPI_VECTOR) {
            drop(guard);
            return Err(error);
        }
        let mut waiting = false;
        for _ in 0..CROSS_CORE_LOCK_TIMEOUT_SPINS {
            if ADDRESS_SPACE_TEST_WAITING.load(Ordering::Acquire) {
                waiting = true;
                break;
            }
            core::hint::spin_loop();
        }
        if !waiting {
            drop(guard);
            return Err("D24-J timed out waiting for AP address-space lock contention");
        }
        drop(guard);
        let expected = ack_before.wrapping_add(round);
        let mut acknowledged = false;
        for _ in 0..CROSS_CORE_LOCK_TIMEOUT_SPINS {
            if ADDRESS_SPACE_TEST_ACKS.load(Ordering::Acquire) == expected {
                acknowledged = true;
                break;
            }
            core::hint::spin_loop();
        }
        if !acknowledged {
            return Err("D24-J timed out waiting for AP page-table inspection");
        }
        // Retire the mapping through the production release path before the
        // next round. This is also protected by the same ownership lock.
        let cleanup_guard = crate::address_space::hold_for_contention_test()?;
        cleanup_guard.release_user_page(&mut space, TEST_VA)?;
        drop(cleanup_guard);
    }

    ADDRESS_SPACE_TEST_ROOT.store(0, Ordering::Release);
    ADDRESS_SPACE_TEST_VA.store(0, Ordering::Release);
    ADDRESS_SPACE_TEST_FRAME.store(0, Ordering::Release);
    if ADDRESS_SPACE_TEST_ACKS.load(Ordering::Acquire) != ack_before + ADDRESS_SPACE_TEST_ROUNDS {
        return Err("D24-J AP page-table acknowledgements were not exact");
    }
    if ADDRESS_SPACE_TEST_FAILURES.load(Ordering::Acquire) != failures_before {
        return Err("D24-J AP page-table ownership inspection failed");
    }
    if ADDRESS_SPACE_TEST_UNEXPECTED.load(Ordering::Acquire) != unexpected_before {
        return Err("D24-J observed an unexpected CPU identity or IPI delivery");
    }

    space.destroy()?;
    Ok(())
}

/// APIC spurious interrupts do not receive an EOI. They still pass through
/// the per-CPU accounting and FPU-restore protocol so the shared ISR epilogue
/// remains valid when the AP has IF enabled.
pub fn handle_ap_spurious_interrupt() {
    ap_interrupt_enter();
    ap_interrupt_exit();
}

/// D24-L: submit bounded arithmetic work through a single-slot AP mailbox.
/// The AP runs the batch on its private idle stack after the wakeup ISR exits;
/// the BSP independently checks the arithmetic-series result.
pub fn ap_work_self_test() -> Result<(), &'static str> {
    if cpu::current().logical_id() != Some(0)
        || cpu::online_count() != 2
        || cpu::lifecycle(0) != Some(cpu::CpuLifecycle::Online)
        || cpu::lifecycle(1) != Some(cpu::CpuLifecycle::Online)
        || cpu::interrupt_depth() != 0
    {
        return Err("D24-L requires BSP process context and exactly one online AP");
    }
    crate::fpu::ap_work_storage_ownership_self_test()
        .map_err(|_| "D24-M per-CPU XSTATE ownership overlaps or is misaligned")?;
    if AP_WORK_POISONED.load(Ordering::Acquire)
        || AP_WORK_STATE.load(Ordering::Acquire) != AP_WORK_IDLE
    {
        return Err("D24-L AP work mailbox is not clean");
    }
    if AP_WORK_REQUEST_LOCK
        .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
        .is_err()
    {
        return Err("D24-L AP work mailbox is already owned");
    }
    let result = (|| -> Result<(), &'static str> {
        let apic_id = cpu::by_index(1)
            .and_then(|entry| entry.apic_id())
            .ok_or("D24-L APIC destination is unavailable")?;
        let received_before = AP_WORK_IPI_RECEIVED.load(Ordering::Acquire);
        let executed_before = AP_WORK_EXECUTED.load(Ordering::Acquire);
        let failures_before = AP_WORK_FAILURES.load(Ordering::Acquire);
        let unexpected_before = AP_WORK_UNEXPECTED.load(Ordering::Acquire);
        let xstate_before = AP_WORK_XSTATE_PASSES.load(Ordering::Acquire);
        let stack_failures_before = AP_WORK_STACK_FAILURES.load(Ordering::Acquire);
        let stack_checks_before = AP_WORK_STACK_CHECKS.load(Ordering::Acquire);
        let xstate_ipi_before = AP_XSTATE_IPI_RECEIVED.load(Ordering::Acquire);
        let xstate_unexpected_before = AP_XSTATE_IPI_UNEXPECTED.load(Ordering::Acquire);
        let xstate_probe_passes_before = AP_XSTATE_PROBE_PASSES.load(Ordering::Acquire);
        let xstate_probe_failures_before = AP_XSTATE_PROBE_FAILURES.load(Ordering::Acquire);

        for round in 1..=AP_WORK_ROUNDS {
            let sequence = AP_WORK_SEQUENCE
                .load(Ordering::Relaxed)
                .checked_add(1)
                .ok_or("D24-L work sequence exhausted")?;
            let seed = 0xd24c_1000_0000_0000u64.wrapping_add(round.wrapping_mul(0x0101_0101_0101));
            let step = 0x9e37_79b9_7f4a_7c15u64 ^ round.wrapping_mul(0x1000_0001);
            AP_WORK_SEED.store(seed, Ordering::Relaxed);
            AP_WORK_STEP.store(step, Ordering::Relaxed);
            AP_WORK_RESULT.store(0, Ordering::Relaxed);
            AP_WORK_SEQUENCE.store(sequence, Ordering::Relaxed);
            AP_WORK_STATE.store(AP_WORK_QUEUED, Ordering::Release);

            if let Err(error) = apic::send_fixed_ipi(apic_id, apic::SMP_AP_WORK_IPI_VECTOR) {
                AP_WORK_POISONED.store(true, Ordering::Release);
                AP_WORK_STATE.store(AP_WORK_FAILED, Ordering::Release);
                return Err(error);
            }

            // Wait until the AP is inside its callback with IF enabled, then
            // inject one independent D24-N interrupt and require its exact ACK.
            let mut window_open = false;
            for _ in 0..AP_XSTATE_IPI_TIMEOUT_SPINS {
                if AP_XSTATE_WINDOW_SEQUENCE.load(Ordering::Acquire) == sequence {
                    window_open = true;
                    break;
                }
                if AP_WORK_STATE.load(Ordering::Acquire) == AP_WORK_FAILED {
                    return Err("D24-N AP work failed before opening its interrupt window");
                }
                core::hint::spin_loop();
            }
            if !window_open {
                AP_WORK_POISONED.store(true, Ordering::Release);
                return Err("D24-N timed out waiting for the AP callback interrupt window");
            }
            if let Err(error) = apic::send_fixed_ipi(apic_id, apic::SMP_AP_XSTATE_IPI_VECTOR) {
                AP_WORK_POISONED.store(true, Ordering::Release);
                return Err(error);
            }
            let mut irq_acked = false;
            for _ in 0..AP_XSTATE_IPI_TIMEOUT_SPINS {
                if AP_XSTATE_IPI_ACK_SEQUENCE.load(Ordering::Acquire) == sequence {
                    irq_acked = true;
                    break;
                }
                core::hint::spin_loop();
            }
            if !irq_acked {
                AP_WORK_POISONED.store(true, Ordering::Release);
                return Err("D24-N timed out waiting for the AP interrupt acknowledgement");
            }

            let mut completed = false;
            for _ in 0..AP_WORK_TIMEOUT_SPINS {
                match AP_WORK_STATE.load(Ordering::Acquire) {
                    AP_WORK_COMPLETE
                        if AP_WORK_ACK_SEQUENCE.load(Ordering::Acquire) == sequence =>
                    {
                        completed = true;
                        break;
                    }
                    AP_WORK_FAILED => {
                        return Err("D24-L AP worker rejected the job context or sequence")
                    }
                    AP_WORK_COMPLETE => {
                        return Err("D24-L AP worker completed an out-of-sequence job")
                    }
                    _ => core::hint::spin_loop(),
                }
            }
            if !completed {
                AP_WORK_POISONED.store(true, Ordering::Release);
                return Err("D24-L timed out waiting for AP work completion");
            }

            // Independent closed-form sum of seed + i*step for i in [0, N).
            let n = AP_WORK_TERMS;
            let expected = seed
                .wrapping_mul(n)
                .wrapping_add(step.wrapping_mul(n.wrapping_mul(n - 1) / 2));
            let observed = AP_WORK_RESULT.load(Ordering::Acquire);
            if observed != expected {
                AP_WORK_POISONED.store(true, Ordering::Release);
                return Err("D24-L AP arithmetic result differs from the independent BSP formula");
            }
            if AP_WORK_EXECUTOR_APIC.load(Ordering::Acquire) != apic_id as u64
                || AP_WORK_CONTEXT_DEPTH.load(Ordering::Acquire) != 0
                || AP_WORK_INTERRUPTS_ENABLED.load(Ordering::Acquire) != 0
            {
                AP_WORK_POISONED.store(true, Ordering::Release);
                return Err("D24-L work did not execute on the AP outside interrupt context");
            }
            AP_WORK_STATE.store(AP_WORK_IDLE, Ordering::Release);
        }

        if AP_WORK_IPI_RECEIVED.load(Ordering::Acquire) != received_before + AP_WORK_ROUNDS
            || AP_WORK_EXECUTED.load(Ordering::Acquire) != executed_before + AP_WORK_ROUNDS
            || AP_WORK_FAILURES.load(Ordering::Acquire) != failures_before
            || AP_WORK_UNEXPECTED.load(Ordering::Acquire) != unexpected_before
            || AP_WORK_ACK_SEQUENCE.load(Ordering::Acquire)
                != AP_WORK_SEQUENCE.load(Ordering::Acquire)
        {
            return Err("D24-L exact wakeup, execution, failure, or completion counters differ");
        }
        if AP_WORK_XSTATE_PASSES.load(Ordering::Acquire) != xstate_before + AP_WORK_ROUNDS
            || AP_WORK_STACK_FAILURES.load(Ordering::Acquire) != stack_failures_before
            || AP_WORK_STACK_CHECKS.load(Ordering::Acquire)
                != stack_checks_before + AP_WORK_ROUNDS * 3
        {
            return Err("D24-M exact XSTATE-boundary or stack-integrity accounting differs");
        }
        let (stack_start, stack_end) = cpu::idle_stack_bounds_for(1)
            .ok_or("D24-M AP private stack bounds disappeared after work dispatch")?;
        for rsp in [
            AP_WORK_STACK_RSP_BEFORE.load(Ordering::Acquire),
            AP_WORK_STACK_RSP_CALLBACK.load(Ordering::Acquire),
            AP_WORK_STACK_RSP_AFTER.load(Ordering::Acquire),
        ] {
            if rsp < stack_start || rsp >= stack_end {
                return Err("D24-M RSP sample escaped the AP private idle stack");
            }
        }
        if !cpu::idle_stack_guards_valid_for(1) {
            return Err("D24-M AP idle-stack guard changed during work dispatch");
        }
        if AP_XSTATE_IPI_RECEIVED.load(Ordering::Acquire) != xstate_ipi_before + AP_WORK_ROUNDS
            || AP_XSTATE_IPI_UNEXPECTED.load(Ordering::Acquire) != xstate_unexpected_before
            || AP_XSTATE_PROBE_PASSES.load(Ordering::Acquire)
                != xstate_probe_passes_before + AP_WORK_ROUNDS
            || AP_XSTATE_PROBE_FAILURES.load(Ordering::Acquire) != xstate_probe_failures_before
            || AP_XSTATE_IPI_ACK_SEQUENCE.load(Ordering::Acquire)
                != AP_WORK_SEQUENCE.load(Ordering::Acquire)
            || AP_XSTATE_WINDOW_SEQUENCE.load(Ordering::Acquire) != 0
        {
            return Err("D24-N interrupt delivery, state-preservation or exact acknowledgement accounting differs");
        }
        crate::kprintln!("[SMP-D24N] PASS: 64 asynchronous BSP->AP fixed IPIs arrived during callback execution with IF enabled; complete XSTATE matched byte-for-byte before/after interrupt; CPU-local scratch/restore selector, nesting depth, exact acknowledgements and BSP-only scheduling verified.");
        Ok(())
    })();
    AP_WORK_REQUEST_LOCK.store(false, Ordering::Release);
    result
}

/// D25: admit the additional APs that were moved out of Limine before the
/// HHDM NX commit, then rendezvous all APs and execute bounded independent work.
pub fn multi_ap_self_test() -> Result<(), &'static str> {
    if cpu::current().logical_id() != Some(0)
        || cpu::interrupt_depth() != 0
        || cpu::online_count() != 2
        || !HHDM_NX_COMMIT.load(Ordering::Acquire)
    {
        return Err("D25 requires BSP context after the D24 single-AP baseline and HHDM NX commit");
    }
    let response_ptr = unsafe { core::ptr::addr_of!(SMP_REQUEST.response).read() };
    if response_ptr.is_null() {
        return Err("D25 Limine SMP response is unavailable");
    }
    let response = unsafe { &*response_ptr };
    let count = response.cpu_count as usize;
    if count < 3
        || count > cpu::MAX_CPUS
        || response.cpus.is_null()
        || count != acpi::madt_cpu_count()
    {
        return Err("D25 requires a validated topology of 3..=MAX_CPUS processors");
    }
    let bsp_apic_id = cpu::current()
        .apic_id()
        .ok_or("D25 BSP APIC identity is unavailable")?;

    kprintln!(
        "[SMP-D25-TRACE] Admit pre-bootstrapped APs: topology={} BSP APIC ID={} online_count={}",
        count,
        bsp_apic_id,
        cpu::online_count()
    );
    let mut logical_id = 0usize;
    for array_index in 0..count {
        let info_ptr = unsafe { response.cpus.add(array_index).read() };
        if info_ptr.is_null() {
            return Err("D25 Limine inventory contains a null CPU record");
        }
        let info = unsafe { &*info_ptr };
        if info.lapic_id == bsp_apic_id {
            continue;
        }
        logical_id += 1;
        if logical_id >= count || info.lapic_id > 0xff {
            return Err("D25 AP logical identity exceeds the supported xAPIC topology");
        }
        if cpu::by_index(logical_id).and_then(|entry| entry.apic_id()) != Some(info.lapic_id) {
            return Err("D25 pre-bootstrapped AP identity differs from Limine inventory");
        }
        if logical_id == 1 {
            if cpu::lifecycle(1) != Some(cpu::CpuLifecycle::Online) {
                return Err("D25 accepted D24 AP is not Online");
            }
            continue;
        }
        if cpu::lifecycle(logical_id) != Some(cpu::CpuLifecycle::Initializing)
            || D25_START_STAGE[logical_id].load(Ordering::Acquire) != 11
            || !cpu::idle_stack_guards_valid_for(logical_id)
        {
            return Err(
                "D25 AP did not leave Limine and reach its private AERA stack before NX commit",
            );
        }
        kprintln!("[SMP-D25-TRACE] AP pre-bootstrapped: logical_id={} APIC ID={} stage={} lifecycle=Initializing", logical_id, info.lapic_id, D25_START_STAGE[logical_id].load(Ordering::Acquire));
    }
    if logical_id + 1 != count {
        return Err("D25 pre-bootstrapped AP count differs from topology");
    }
    D25_ONLINE_RELEASE.store(true, Ordering::Release);
    kprintln!(
        "[SMP-D25-TRACE] Online admission released for logical CPUs 2..{}",
        count - 1
    );
    let mut online_complete = false;
    for poll in 0..D25_START_TIMEOUT_SPINS {
        if cpu::online_count() == count
            && (1..count).all(|index| cpu::lifecycle(index) == Some(cpu::CpuLifecycle::Online))
        {
            online_complete = true;
            break;
        }
        if poll != 0 && poll % D25_PROGRESS_INTERVAL == 0 {
            let states: [u8; cpu::MAX_CPUS] =
                core::array::from_fn(|i| cpu::lifecycle(i).map(|v| v as u8).unwrap_or(0xff));
            kprintln!(
                "[SMP-D25-TRACE] Online admission wait poll={} states={:?} online_count={}",
                poll,
                states,
                cpu::online_count()
            );
        }
        core::hint::spin_loop();
    }
    if !online_complete {
        return Err("D25 timed out admitting pre-bootstrapped APs to the online set");
    }
    for index in 2..count {
        kprintln!(
            "[SMP-D25-TRACE] AP online: logical_id={} APIC ID={} stage={} online_count={}",
            index,
            cpu::by_index(index)
                .and_then(|entry| entry.apic_id())
                .unwrap_or(u32::MAX),
            D25_START_STAGE[index].load(Ordering::Acquire),
            cpu::online_count()
        );
    }

    for index in 1..count {
        if cpu::lifecycle(index) != Some(cpu::CpuLifecycle::Online)
            || !cpu::idle_stack_guards_valid_for(index)
        {
            return Err(
                "D25 found an AP without an online lifecycle or valid private stack guards",
            );
        }
        D25_READY[index].store(0, Ordering::Relaxed);
        D25_DONE[index].store(0, Ordering::Relaxed);
        D25_RESULT[index].store(0, Ordering::Relaxed);
        D25_APIC_ID[index].store(u64::MAX, Ordering::Relaxed);
        D25_RSP[index].store(0, Ordering::Relaxed);
    }
    D25_STACK_FAILURES.store(0, Ordering::Relaxed);
    D25_WAKE_UNEXPECTED.store(0, Ordering::Relaxed);
    for index in 1..count {
        D25_WAKE_ACKS[index].store(0, Ordering::Relaxed);
    }
    D25_RELEASE.store(false, Ordering::Relaxed);
    D25_ENABLED.store(true, Ordering::Release);
    kprintln!(
        "[SMP-D25-TRACE] All APs online; sending vector 0xFA to logical CPUs 1..{}",
        count - 1
    );

    for index in 1..count {
        let apic_id = cpu::by_index(index)
            .and_then(|entry| entry.apic_id())
            .ok_or("D25 AP wake destination is unavailable")?;
        apic::send_fixed_ipi(apic_id, apic::SMP_D25_WAKE_IPI_VECTOR)?;
        kprintln!(
            "[SMP-D25-TRACE] Wake IPI sent: logical_id={} APIC ID={} vector=0xFA",
            index,
            apic_id
        );
    }
    let mut wake_complete = false;
    for poll in 0..D25_START_TIMEOUT_SPINS {
        if (1..count).all(|index| D25_WAKE_ACKS[index].load(Ordering::Acquire) == 1) {
            wake_complete = true;
            break;
        }
        if D25_WAKE_UNEXPECTED.load(Ordering::Acquire) != 0 {
            return Err("D25 wakeup IPI reached an unexpected CPU identity");
        }
        if poll != 0 && poll % D25_PROGRESS_INTERVAL == 0 {
            let ack_snapshot: [u64; cpu::MAX_CPUS] =
                core::array::from_fn(|i| D25_WAKE_ACKS[i].load(Ordering::Acquire));
            kprintln!(
                "[SMP-D25-TRACE] Wake ACK wait poll={} counts={:?} unexpected={}",
                poll,
                ack_snapshot,
                D25_WAKE_UNEXPECTED.load(Ordering::Acquire)
            );
        }
        core::hint::spin_loop();
    }
    if !wake_complete
        || D25_WAKE_UNEXPECTED.load(Ordering::Acquire) != 0
        || !(1..count).all(|index| D25_WAKE_ACKS[index].load(Ordering::Acquire) == 1)
    {
        return Err("D25 targeted AP wakeup acknowledgements were not exact");
    }

    let mut ready_complete = false;
    for poll in 0..D25_START_TIMEOUT_SPINS {
        if (1..count).all(|index| D25_READY[index].load(Ordering::Acquire) == 1) {
            ready_complete = true;
            break;
        }
        if D25_STACK_FAILURES.load(Ordering::Acquire) != 0 {
            return Err("D25 AP failed CPU identity, interrupt-depth, stack or guard validation");
        }
        if poll != 0 && poll % D25_PROGRESS_INTERVAL == 0 {
            let ready_snapshot: [u64; cpu::MAX_CPUS] =
                core::array::from_fn(|i| D25_READY[i].load(Ordering::Acquire));
            let stage_snapshot: [u64; cpu::MAX_CPUS] =
                core::array::from_fn(|i| D25_START_STAGE[i].load(Ordering::Acquire));
            kprintln!(
                "[SMP-D25-TRACE] READY barrier wait poll={} ready={:?} stages={:?}",
                poll,
                ready_snapshot,
                stage_snapshot
            );
        }
        core::hint::spin_loop();
    }
    if !ready_complete {
        return Err("D25 timed out waiting for every AP at the simultaneous execution barrier");
    }
    kprintln!("[SMP-D25-TRACE] All APs READY; releasing simultaneous workload barrier");
    D25_RELEASE.store(true, Ordering::Release);

    let mut work_complete = false;
    for poll in 0..D25_START_TIMEOUT_SPINS {
        if (1..count).all(|index| D25_DONE[index].load(Ordering::Acquire) == 1) {
            work_complete = true;
            break;
        }
        if D25_STACK_FAILURES.load(Ordering::Acquire) != 0 {
            return Err("D25 AP execution failed its private-stack validation");
        }
        if poll != 0 && poll % D25_PROGRESS_INTERVAL == 0 {
            let done_snapshot: [u64; cpu::MAX_CPUS] =
                core::array::from_fn(|i| D25_DONE[i].load(Ordering::Acquire));
            kprintln!(
                "[SMP-D25-TRACE] Work completion wait poll={} done={:?}",
                poll,
                done_snapshot
            );
        }
        core::hint::spin_loop();
    }
    if D25_STACK_FAILURES.load(Ordering::Acquire) != 0 || !work_complete {
        return Err("D25 timed out or observed an AP execution failure");
    }

    for index in 1..count {
        let seed = 0xd250_0000_0000_0000u64 | index as u64;
        let step = 0x9e37_79b9_7f4a_7c15u64 ^ ((index as u64) << 32);
        let expected = D25_WORK_TERMS
            .wrapping_mul(seed)
            .wrapping_add((D25_WORK_TERMS * (D25_WORK_TERMS - 1) / 2).wrapping_mul(step));
        let apic_id = cpu::by_index(index)
            .and_then(|entry| entry.apic_id())
            .ok_or("D25 online AP has no registered APIC identity")?;
        let (stack_start, stack_end) = cpu::idle_stack_bounds_for(index)
            .ok_or("D25 online AP has no private idle-stack bounds")?;
        let rsp = D25_RSP[index].load(Ordering::Acquire);
        if D25_RESULT[index].load(Ordering::Acquire) != expected
            || D25_APIC_ID[index].load(Ordering::Acquire) != apic_id as u64
            || rsp < stack_start
            || rsp >= stack_end
            || !cpu::idle_stack_guards_valid_for(index)
        {
            return Err("D25 AP result, APIC identity, private stack or guard verification failed");
        }
    }
    D25_ENABLED.store(false, Ordering::Release);
    crate::kprintln!("[SMP-D25] PASS: {} APs received exactly one targeted wakeup IPI, reached private guarded idle stacks, rendezvoused before a shared release, and completed independent CPU-indexed arithmetic workloads with verified APIC identities, stack bounds, guard integrity and exact results; BSP-only scheduler retained.", count - 1);
    Ok(())
}

/// D24-D round-trip test. Each BSP request must be received once by the AP,
/// echoed once by the AP to the BSP, and acknowledged once by the BSP. The
/// loop is bounded and checks exact monotonic deltas after every transaction.
pub fn ipi_self_test() -> Result<(), &'static str> {
    const ROUNDS: u64 = 64;
    if cpu::lifecycle(0) != Some(cpu::CpuLifecycle::Online)
        || cpu::lifecycle(1) != Some(cpu::CpuLifecycle::Online)
    {
        return Err("D24-D requires exactly the BSP and one AP to be Online");
    }
    let bsp = cpu::by_index(0).ok_or("D24-D BSP CPU-local record is unavailable")?;
    let ap = cpu::by_index(1).ok_or("D24-D AP CPU-local record is unavailable")?;
    let _bsp_id = bsp.apic_id().ok_or("D24-D BSP APIC ID is unavailable")?;
    let ap_id = ap
        .apic_id()
        .ok_or("D24-D APIC destination is unavailable")?;
    let ap_before = IPI_ACKS[1].load(Ordering::Acquire);
    let bsp_before = IPI_ACKS[0].load(Ordering::Acquire);
    let unexpected_before = IPI_UNEXPECTED.load(Ordering::Acquire);

    // The BSP enters this test with IF clear during early boot. Unlike D24-C,
    // D24-D requires the BSP to receive the AP's reciprocal fixed IPI, so
    // briefly enable maskable interrupts for the bounded round-trip window.
    // Preserve the caller's exact IF state on every normal return path.
    let saved_rflags: u64;
    unsafe {
        core::arch::asm!("pushfq", "pop {}", out(reg) saved_rflags, options(nomem));
        core::arch::asm!("sti", options(nomem, nostack));
    }
    let restore_if_clear = saved_rflags & (1 << 9) == 0;

    let result = (|| -> Result<(), &'static str> {
        for sequence in 1..=ROUNDS {
            apic::send_fixed_ipi(ap_id, apic::SMP_IPI_VECTOR)?;
            let expected_ap = ap_before.wrapping_add(sequence);
            let expected_bsp = bsp_before.wrapping_add(sequence);
            let mut completed = false;
            for _ in 0..IPI_ACK_TIMEOUT_SPINS {
                let ap_seen = IPI_ACKS[1].load(Ordering::Acquire);
                let bsp_seen = IPI_ACKS[0].load(Ordering::Acquire);
                if ap_seen == expected_ap && bsp_seen == expected_bsp {
                    completed = true;
                    break;
                }
                if ap_seen > expected_ap || bsp_seen > expected_bsp {
                    return Err(
                        "D24-D detected a duplicate or out-of-sequence IPI acknowledgement",
                    );
                }
                core::hint::spin_loop();
            }
            if !completed {
                let ap_seen = IPI_ACKS[1].load(Ordering::Acquire);
                let bsp_seen = IPI_ACKS[0].load(Ordering::Acquire);
                if ap_seen != expected_ap {
                    return Err("D24-D timed out: AP did not acknowledge the BSP request");
                }
                if bsp_seen != expected_bsp {
                    return Err("D24-D timed out: BSP did not receive the AP echo IPI");
                }
                return Err(
                    "D24-D timed out waiting for bidirectional IPI round-trip acknowledgement",
                );
            }
            if IPI_UNEXPECTED.load(Ordering::Acquire) != unexpected_before {
                return Err("D24-D observed an unexpected CPU identity or IPI delivery failure");
            }
        }
        if IPI_SENT[1].load(Ordering::Acquire) != ROUNDS {
            return Err("D24-D AP outbound IPI count does not match the completed sequence");
        }
        if IPI_ACKS[1].load(Ordering::Acquire) != ap_before.wrapping_add(ROUNDS)
            || IPI_ACKS[0].load(Ordering::Acquire) != bsp_before.wrapping_add(ROUNDS)
        {
            return Err("D24-D final per-CPU IPI counters do not match the expected sequence");
        }
        Ok(())
    })();

    if restore_if_clear {
        unsafe {
            core::arch::asm!("cli", options(nomem, nostack));
        }
    }
    result
}

/// Fixed-capacity lifecycle audit performed after all AP startup attempts.
pub fn self_test() -> Result<(), &'static str> {
    if cpu::lifecycle(0) != Some(cpu::CpuLifecycle::Online) {
        return Err("BSP lifecycle is not Online");
    }
    if cpu::lifecycle(1) != Some(cpu::CpuLifecycle::Online) {
        return Err("The single D24-B AP is not Online");
    }
    let bsp = cpu::by_index(0).ok_or("BSP CPU-local record is unavailable")?;
    let ap = cpu::by_index(1).ok_or("AP CPU-local record is unavailable")?;
    if ap.logical_id() != Some(1) || ap.apic_id().is_none() {
        return Err("AP CPU-local identity is inconsistent");
    }
    if ap.apic_id() == bsp.apic_id() {
        return Err("AP and BSP have the same APIC identity");
    }
    if cpu::idle_entry_count_for(1).unwrap_or(0) == 0 {
        return Err("AP has not entered its private idle context");
    }
    if !AP_GDT_AUDIT.load(Ordering::Acquire) {
        return Err("AP did not complete its per-CPU GDT/TSS/stack audit");
    }
    if !AP_IDLE_STACK_AUDIT.load(Ordering::Acquire) {
        return Err("AP did not prove RSP was on its private idle stack");
    }
    if !cpu::idle_stack_guards_valid_for(1) {
        return Err("AP private idle-stack guard validation failed");
    }
    crate::gdt::descriptor_storage_self_test()?;
    // D25 pre-bootstraps additional APs before the global HHDM NX commit so
    // no parked Limine trampoline remains in the execution path afterward.
    // They must remain Initializing (not Online) throughout the D24 suite.
    let response_ptr = unsafe { core::ptr::addr_of!(SMP_REQUEST.response).read() };
    if response_ptr.is_null() {
        return Err("D24/D25 Limine SMP response disappeared during lifecycle audit");
    }
    let response = unsafe { &*response_ptr };
    let count = response.cpu_count as usize;
    for index in 2..count {
        if cpu::lifecycle(index) != Some(cpu::CpuLifecycle::Initializing)
            || cpu::by_index(index).is_none()
            || D25_START_STAGE[index].load(Ordering::Acquire) != 11
            || !cpu::idle_stack_guards_valid_for(index)
        {
            return Err("D25 AP was not safely parked on its AERA stack outside the Online set during D24 regression");
        }
    }
    for index in count..cpu::MAX_CPUS {
        if cpu::lifecycle(index) != Some(cpu::CpuLifecycle::Offline)
            || cpu::by_index(index).is_some()
        {
            return Err("Unpopulated CPU slot changed during D24/D25 bootstrap");
        }
    }
    if cpu::online_count() != 2 {
        return Err("CPU lifecycle online count is not exactly BSP + one AP");
    }
    Ok(())
}

/// D37-C-R7: inject a real xAPIC NMI into an online AP and then the BSP.
/// The per-CPU assembly counter proves vector-2 entry; a subsequent maskable
/// D25 wake IPI proves the AP resumed past IRETQ before acknowledging. The
/// NMI handler itself remains assembly-only and does not issue an EOI.
pub fn nmi_self_test() -> Result<(), &'static str> {
    if !apic::using_apic() || cpu::current().logical_id() != Some(0) {
        return Err("NMI acceptance requires the BSP with the xAPIC route active");
    }
    if cpu::online_count() < 2 || cpu::lifecycle(1) != Some(cpu::CpuLifecycle::Online) {
        return Err("NMI acceptance requires at least one fully online AP");
    }

    let ap = cpu::by_index(1).ok_or("NMI target AP CPU-local record is unavailable")?;
    let apic_id = ap
        .apic_id()
        .ok_or("NMI target APIC identity is unavailable")?;
    crate::gdt::validate_nmi_stack_for(1)?;
    let ap_before =
        cpu::nmi_entry_count_for(1).ok_or("NMI target AP entry counter is unavailable")?;
    let wake_before = D25_WAKE_ACKS[1].load(Ordering::Acquire);
    let unexpected_before = D25_WAKE_UNEXPECTED.load(Ordering::Acquire);

    apic::send_nmi(apic_id)?;
    let mut ap_entered = false;
    for _ in 0..NMI_ENTRY_TIMEOUT_SPINS {
        if cpu::nmi_entry_count_for(1) == Some(ap_before + 1) {
            ap_entered = true;
            break;
        }
        core::hint::spin_loop();
    }
    if !ap_entered {
        return Err("Target AP did not record exactly one NMI IST2 entry");
    }

    // This fixed interrupt cannot be serviced until the NMI handler executes
    // IRETQ. Its independent D25 acknowledgement therefore verifies resumption.
    apic::send_fixed_ipi(apic_id, apic::SMP_D25_WAKE_IPI_VECTOR)?;
    let mut ap_resumed = false;
    for _ in 0..NMI_ENTRY_TIMEOUT_SPINS {
        if D25_WAKE_ACKS[1].load(Ordering::Acquire) == wake_before + 1 {
            ap_resumed = true;
            break;
        }
        if D25_WAKE_UNEXPECTED.load(Ordering::Acquire) != unexpected_before {
            return Err("Post-NMI wake IPI reached an unexpected CPU");
        }
        core::hint::spin_loop();
    }
    if !ap_resumed {
        return Err("Target AP did not resume and acknowledge the post-NMI fixed IPI");
    }
    if cpu::nmi_entry_count_for(1) != Some(ap_before + 1) {
        return Err("Target AP NMI entry count changed unexpectedly during return test");
    }
    crate::gdt::validate_nmi_stack_for(1)?;

    // Exercise the BSP's own IST2/IRETQ path independently.
    let bsp = cpu::by_index(0).ok_or("BSP CPU-local record is unavailable")?;
    let bsp_apic_id = bsp.apic_id().ok_or("BSP APIC identity is unavailable")?;
    crate::gdt::validate_nmi_stack_for(0)?;
    let bsp_before = cpu::nmi_entry_count_for(0).ok_or("BSP NMI entry counter is unavailable")?;
    apic::send_nmi(bsp_apic_id)?;
    let mut bsp_entered = false;
    for _ in 0..NMI_ENTRY_TIMEOUT_SPINS {
        if cpu::nmi_entry_count_for(0) == Some(bsp_before + 1) {
            bsp_entered = true;
            break;
        }
        core::hint::spin_loop();
    }
    if !bsp_entered || cpu::nmi_entry_count_for(0) != Some(bsp_before + 1) {
        return Err("BSP did not record exactly one NMI IST2 entry and return");
    }
    crate::gdt::validate_nmi_stack_for(0)?;

    kprintln!("[SMP-NMI] PASS: targeted AP and BSP vector-2 NMIs entered on guarded IST2 stacks; AP resumed through IRETQ and acknowledged a subsequent fixed IPI; per-CPU entry counts and NMI stack canaries verified.");
    Ok(())
}
