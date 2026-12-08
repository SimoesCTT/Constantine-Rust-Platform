//! D23-A fixed-capacity CPU-local storage and bootstrap identity.
//!
//! This milestone creates the per-CPU data layout and moves synchronization
//! bookkeeping out of module-global counters. D23 publishes the BSP, and D23-B
//! installs IA32_GS_BASE for direct current-CPU selection. GS remains the
//! protected kernel CpuLocal base at CPL0 and CPL3; SWAPGS is deliberately
//! unused until a complete NMI-safe transition protocol exists. D24 adds
//! controlled AP publication after per-CPU architectural state is installed.
//! D24-C enables only a dedicated fixed-IPI receive path on the AP; shared
//! scheduler and kernel synchronization clients remain BSP-only until later
//! milestones establish their per-CPU ownership and synchronization rules.

use crate::fpu::FpuState;
use core::cell::UnsafeCell;
use core::sync::atomic::{
    AtomicBool, AtomicPtr, AtomicU16, AtomicU32, AtomicU64, AtomicU8, AtomicUsize, Ordering,
};

const IA32_GS_BASE: u32 = 0xC000_0101;
const IA32_KERNEL_GS_BASE: u32 = 0xC000_0102;
const CR4_FSGSBASE: u64 = 1 << 16;

pub const MAX_CPUS: usize = 8;
pub(crate) const MAX_LOCK_STACK_DEPTH: usize = 16;
pub const BOOTSTRAP_CPU_INDEX: usize = 0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum CpuLifecycle {
    Offline = 0,
    Starting = 1,
    Initializing = 2,
    Online = 3,
    Failed = 4,
}

static CPU_STATES: [AtomicU8; MAX_CPUS] =
    [const { AtomicU8::new(CpuLifecycle::Offline as u8) }; MAX_CPUS];
/// Assembly-visible offsets in the repr(C), 64-byte-aligned CpuLocal record.
pub const MAX_INTERRUPT_FPU_DEPTH: usize = 4;
pub const CPU_LOCAL_FPU_SCRATCH_OFFSET: usize = 64;
pub const CPU_LOCAL_KERNEL_STACK_TOP_OFFSET: usize =
    core::mem::offset_of!(CpuLocal, kernel_stack_top);
pub const CPU_LOCAL_FPU_RESTORE_OFFSET: usize = 64 + 4096 * MAX_INTERRUPT_FPU_DEPTH;
pub const CPU_LOCAL_FPU_SCRATCH_DEPTH_OFFSET: usize = CPU_LOCAL_FPU_RESTORE_OFFSET + 8;
const CPU_LOCAL_MAGIC: u64 = 0x4145_5241_4350_554c; // "AERACPUL"
const CPU_IDLE_STACK_SIZE: usize = 16 * 1024;
const IDLE_STACK_LOW_GUARD: u64 = 0xA3E4_1D1E_57AC_C0DE;
const IDLE_STACK_HIGH_GUARD: u64 = 0xD09C_CA75_E11D_4E3A;

#[allow(dead_code)]
#[repr(C, align(16))]
pub(crate) struct CpuIdleStack {
    // Stack grows down: the low guard catches downward overflow. The high
    // guard catches accidental writes beyond the initial stack top.
    low_guard: [AtomicU64; 2],
    bytes: UnsafeCell<[u8; CPU_IDLE_STACK_SIZE]>,
    high_guard: [AtomicU64; 2],
}

impl CpuIdleStack {
    const fn new() -> Self {
        Self {
            low_guard: [const { AtomicU64::new(IDLE_STACK_LOW_GUARD) }; 2],
            bytes: UnsafeCell::new([0; CPU_IDLE_STACK_SIZE]),
            high_guard: [const { AtomicU64::new(IDLE_STACK_HIGH_GUARD) }; 2],
        }
    }
}

#[allow(dead_code)] // Several hardware/accounting fields are reserved for later CPU-local migrations.
/// Cache-line-aligned state that must belong to one logical processor.
/// Fields are atomic so diagnostics can safely inspect them. D23-E migrates
/// the active execution owner and TSS.RSP0 mirror here; scheduler tables remain
/// fixed-capacity single-vCPU structures until later SMP milestones.
#[repr(C, align(64))]
pub struct CpuLocal {
    // Must remain at byte offset zero: current() loads this self pointer via GS:[0].
    self_pointer: AtomicU64,
    /// Four private XSAVE images for bounded nested common interrupt entries.
    pub(crate) interrupt_fpu_scratch: UnsafeCell<[FpuState; MAX_INTERRUPT_FPU_DEPTH]>,
    /// Assembly loads the selected resume image through GS-relative addressing.
    pub(crate) fpu_restore_ptr: AtomicU64,
    /// Assembly-maintained nesting depth for interrupt XSAVE scratch slots.
    pub(crate) fpu_scratch_depth: AtomicU32,
    magic: AtomicU64,
    logical_id: AtomicU32,
    apic_id: AtomicU32,
    initialized: AtomicBool,
    pub(crate) preempt_depth: AtomicU32,
    pub(crate) held_lock_rank: AtomicU16,
    pub(crate) lock_stack_depth: AtomicUsize,
    pub(crate) lock_stack_ranks: [AtomicU16; MAX_LOCK_STACK_DEPTH],
    pub(crate) lock_stack_ids: [AtomicU64; MAX_LOCK_STACK_DEPTH],
    pub(crate) interrupt_depth: AtomicU32,
    pub(crate) max_interrupt_depth: AtomicU32,
    pub(crate) current_kernel_thread: AtomicU64,
    pub(crate) current_process: AtomicU64,
    pub(crate) kernel_stack_top: AtomicU64,
    pub(crate) fpu_owner: AtomicU64,
    /// Per-CPU delivered scheduler clock interrupts (global clock is retained separately).
    pub(crate) scheduler_ticks: AtomicU64,
    /// PIT ticks elapsed while this CPU was in its interruptible idle state.
    pub(crate) scheduler_idle_ticks: AtomicU64,
    /// PIT ticks attributed to active execution rather than idle residency.
    pub(crate) scheduler_active_ticks: AtomicU64,
    /// Set before STI;HLT and cleared atomically at interrupt entry.
    pub(crate) idle_sleeping: AtomicBool,
    /// Per-CPU round-robin quantum progress, touched only by this CPU's IRQ0 path.
    pub(crate) scheduler_quantum_elapsed: AtomicU8,
    /// Per-CPU successful scheduler preemptions and failed switch attempts.
    pub(crate) scheduler_preemptions: AtomicU64,
    pub(crate) scheduler_preemption_failures: AtomicU64,
    /// Private permanent idle stack; never shared between logical CPUs.
    idle_stack: UnsafeCell<CpuIdleStack>,
    /// Idle-context transitions observed by this CPU.
    pub(crate) idle_entries: AtomicU64,
    pub(crate) idle_wakeups: AtomicU64,
    /// Assembly-only count of NMI entries on this CPU's private IST2 path.
    nmi_entry_count: AtomicU64,
    /// User RSP captured by the Linux SYSCALL entry before loading RSP0.
    pub(crate) linux_user_rsp: AtomicU64,
}

/// Assembly-visible offset for the NMI entry counter. Kept at the end of
/// CpuLocal so existing ISR scratch/restore offsets remain unchanged.
pub const CPU_LOCAL_NMI_ENTRY_COUNT_OFFSET: usize =
    core::mem::offset_of!(CpuLocal, nmi_entry_count);
/// Per-CPU scratch slot used by the SYSCALL entry before switching stacks.
pub const CPU_LOCAL_LINUX_USER_RSP_OFFSET: usize = core::mem::offset_of!(CpuLocal, linux_user_rsp);

const _: () = assert!(CPU_LOCAL_NMI_ENTRY_COUNT_OFFSET <= i32::MAX as usize);
const _: () = assert!(CPU_LOCAL_NMI_ENTRY_COUNT_OFFSET % core::mem::align_of::<AtomicU64>() == 0);

impl CpuLocal {
    pub const fn new() -> Self {
        Self {
            self_pointer: AtomicU64::new(0),
            interrupt_fpu_scratch: UnsafeCell::new(
                [const { FpuState::zeroed() }; MAX_INTERRUPT_FPU_DEPTH],
            ),
            fpu_restore_ptr: AtomicU64::new(0),
            fpu_scratch_depth: AtomicU32::new(0),
            magic: AtomicU64::new(0),
            logical_id: AtomicU32::new(u32::MAX),
            apic_id: AtomicU32::new(u32::MAX),
            initialized: AtomicBool::new(false),
            preempt_depth: AtomicU32::new(0),
            held_lock_rank: AtomicU16::new(0),
            lock_stack_depth: AtomicUsize::new(0),
            lock_stack_ranks: [const { AtomicU16::new(0) }; MAX_LOCK_STACK_DEPTH],
            lock_stack_ids: [const { AtomicU64::new(0) }; MAX_LOCK_STACK_DEPTH],
            interrupt_depth: AtomicU32::new(0),
            max_interrupt_depth: AtomicU32::new(0),
            current_kernel_thread: AtomicU64::new(0),
            current_process: AtomicU64::new(0),
            kernel_stack_top: AtomicU64::new(0),
            fpu_owner: AtomicU64::new(0),
            scheduler_ticks: AtomicU64::new(0),
            scheduler_idle_ticks: AtomicU64::new(0),
            scheduler_active_ticks: AtomicU64::new(0),
            idle_sleeping: AtomicBool::new(false),
            scheduler_quantum_elapsed: AtomicU8::new(0),
            scheduler_preemptions: AtomicU64::new(0),
            scheduler_preemption_failures: AtomicU64::new(0),
            idle_stack: UnsafeCell::new(CpuIdleStack::new()),
            idle_entries: AtomicU64::new(0),
            idle_wakeups: AtomicU64::new(0),
            nmi_entry_count: AtomicU64::new(0),
            linux_user_rsp: AtomicU64::new(0),
        }
    }

    #[inline]
    pub fn logical_id(&self) -> Option<u32> {
        self.initialized
            .load(Ordering::Acquire)
            .then(|| self.logical_id.load(Ordering::Relaxed))
    }

    #[inline]
    pub fn apic_id(&self) -> Option<u32> {
        self.initialized
            .load(Ordering::Acquire)
            .then(|| self.apic_id.load(Ordering::Relaxed))
    }

    #[inline]
    pub fn is_initialized(&self) -> bool {
        self.initialized.load(Ordering::Acquire)
            && self.magic.load(Ordering::Relaxed) == CPU_LOCAL_MAGIC
    }

    /// Current execution owner. Exactly one of process/thread is nonzero,
    /// except for the bootstrap/idle context where both are zero.
    pub fn execution_owner(&self) -> (u64, u64) {
        (
            self.current_process.load(Ordering::Acquire),
            self.current_kernel_thread.load(Ordering::Acquire),
        )
    }

    pub fn active_kernel_stack_top(&self) -> u64 {
        self.kernel_stack_top.load(Ordering::Acquire)
    }

    /// Bounds of the usable bytes in this CPU's dedicated idle stack.
    pub(crate) fn idle_stack_bounds(&self) -> (u64, u64) {
        let stack = self.idle_stack.get();
        let start = unsafe { core::ptr::addr_of!((*stack).bytes) as u64 };
        (start, start + CPU_IDLE_STACK_SIZE as u64)
    }

    /// Full storage bounds include both guard regions and are used for
    /// pairwise isolation checks across all reserved CPU-local slots.
    pub(crate) fn idle_stack_storage_bounds(&self) -> (u64, u64) {
        let start = self.idle_stack.get() as u64;
        (start, start + core::mem::size_of::<CpuIdleStack>() as u64)
    }

    pub(crate) fn idle_stack_guards_valid(&self) -> bool {
        let stack = self.idle_stack.get();
        let guards = unsafe { &*core::ptr::addr_of!((*stack).low_guard) };
        let high = unsafe { &*core::ptr::addr_of!((*stack).high_guard) };
        guards
            .iter()
            .all(|guard| guard.load(Ordering::Acquire) == IDLE_STACK_LOW_GUARD)
            && high
                .iter()
                .all(|guard| guard.load(Ordering::Acquire) == IDLE_STACK_HIGH_GUARD)
    }

    /// First guard word, exposed only for the boot-time corruption self-test.
    /// The returned atomic remains part of this CPU's static idle-stack record.
    pub(crate) fn idle_stack_guard_word(&self, high: bool) -> &AtomicU64 {
        let stack = self.idle_stack.get();
        unsafe {
            if high {
                &(*stack).high_guard[0]
            } else {
                &(*stack).low_guard[0]
            }
        }
    }

    pub(crate) fn idle_stack_top(&self) -> u64 {
        if !self.idle_stack_guards_valid() {
            return 0;
        }
        self.idle_stack_bounds().1
    }
}

pub(crate) fn idle_stack_top_for(index: usize) -> Option<u64> {
    let local = CPU_LOCALS.get(index)?;
    let top = local.idle_stack_top();
    if top == 0 {
        None
    } else {
        Some(top)
    }
}

pub(crate) fn idle_stack_bounds_for(index: usize) -> Option<(u64, u64)> {
    CPU_LOCALS.get(index).map(|local| local.idle_stack_bounds())
}

// SAFETY: mutable scratch access is restricted to the executing CPU's common
// ISR path through GS. Assembly reserves a distinct slot for each of four
// nested entries before saving state and releases it only after restore. The
// idle stack is written only while its owning CPU is executing that CPU's idle
// context; other CPUs only inspect its immutable address bounds. This does not
// by itself make the NMI dispatcher, stack policy, or kernel services generally
// NMI-safe. Other mutable CpuLocal fields are atomic; the NMI entry counter
// is modified only by a locked GS-relative assembly instruction.
unsafe impl Sync for CpuLocal {}

const _: [(); CPU_LOCAL_FPU_SCRATCH_OFFSET] =
    [(); core::mem::offset_of!(CpuLocal, interrupt_fpu_scratch)];
const _: [(); CPU_LOCAL_FPU_RESTORE_OFFSET] =
    [(); core::mem::offset_of!(CpuLocal, fpu_restore_ptr)];
const _: [(); CPU_LOCAL_FPU_SCRATCH_DEPTH_OFFSET] =
    [(); core::mem::offset_of!(CpuLocal, fpu_scratch_depth)];

static CPU_LOCALS: [CpuLocal; MAX_CPUS] = [const { CpuLocal::new() }; MAX_CPUS];
static CURRENT_CPU: AtomicPtr<CpuLocal> = AtomicPtr::new(core::ptr::null_mut());
static GS_BASE_READY: AtomicBool = AtomicBool::new(false);
static ONLINE_CPU_COUNT: AtomicUsize = AtomicUsize::new(0);

/// Return the current CPU-local record. Before GS installation this uses the
/// bootstrap fallback; afterwards GS:[0] is the current CPU's self pointer.
/// The GS base remains the kernel CpuLocal pointer at every privilege level.
/// User mode cannot change it because CR4.FSGSBASE is kept clear and WRMSR is
/// privileged. AERA therefore reserves user GS; user TLS must use FS instead.
#[inline]
pub fn current() -> &'static CpuLocal {
    if GS_BASE_READY.load(Ordering::Acquire) {
        // GS_BASE_READY is shared across processors: the BSP setting it does
        // not mean that an AP has installed its own GS base. Validate the
        // executing CPU's IA32_GS_BASE against the fixed CPU_LOCALS array
        // before reading GS:[0]. This avoids dereferencing Limine's inherited
        // AP GS base during the interval before install_gs_base_for().
        let gs_base = read_msr(IA32_GS_BASE);
        for local in CPU_LOCALS.iter() {
            if gs_base == local as *const CpuLocal as u64 && local.is_initialized() {
                return local;
            }
        }
    }

    // Before this processor installs its own GS base, retain the bootstrap
    // fallback. AP initialization paths that need a non-BSP record must use
    // their explicit logical index until GS installation has completed.
    let pointer = CURRENT_CPU.load(Ordering::Acquire);
    if pointer.is_null() {
        &CPU_LOCALS[BOOTSTRAP_CPU_INDEX]
    } else {
        unsafe { &*pointer }
    }
}

#[inline]
pub fn by_index(index: usize) -> Option<&'static CpuLocal> {
    if index >= MAX_CPUS || !CPU_LOCALS[index].is_initialized() {
        None
    } else {
        Some(&CPU_LOCALS[index])
    }
}

#[inline]
pub fn online_count() -> usize {
    ONLINE_CPU_COUNT.load(Ordering::Acquire)
}

/// Read-only AP idle evidence for the BSP lifecycle audit.
pub(crate) fn idle_entry_count_for(index: usize) -> Option<u64> {
    let local = by_index(index)?;
    Some(local.idle_entries.load(Ordering::Acquire))
}

/// Read-only guard validation for a selected CPU's private idle stack.
pub(crate) fn idle_stack_guards_valid_for(index: usize) -> bool {
    by_index(index)
        .map(|local| local.idle_stack_guards_valid())
        .unwrap_or(false)
}

/// Read the assembly-maintained NMI entry count for an initialized CPU.
#[inline]
pub fn nmi_entry_count_for(index: usize) -> Option<u64> {
    let local = by_index(index)?;
    Some(local.nmi_entry_count.load(Ordering::Acquire))
}

/// Initialize and publish the bootstrap processor's CPU-local record.
/// Must run with interrupts disabled, before synchronization self-tests.
pub fn init_bsp() -> Result<(), &'static str> {
    if online_count() != 0 {
        return Err("CPU-local bootstrap record was initialized more than once");
    }

    let features = core::arch::x86_64::__cpuid(1);
    let apic_id = (features.ebx >> 24) & 0xff;
    let local = &CPU_LOCALS[BOOTSTRAP_CPU_INDEX];
    local
        .self_pointer
        .store(local as *const CpuLocal as u64, Ordering::Relaxed);
    local.fpu_restore_ptr.store(0, Ordering::Relaxed);
    local.fpu_scratch_depth.store(0, Ordering::Relaxed);
    local.logical_id.store(0, Ordering::Relaxed);
    local.apic_id.store(apic_id, Ordering::Relaxed);
    local.preempt_depth.store(0, Ordering::Relaxed);
    local.held_lock_rank.store(0, Ordering::Relaxed);
    local.lock_stack_depth.store(0, Ordering::Relaxed);
    for slot in 0..MAX_LOCK_STACK_DEPTH {
        local.lock_stack_ranks[slot].store(0, Ordering::Relaxed);
        local.lock_stack_ids[slot].store(0, Ordering::Relaxed);
    }
    local.interrupt_depth.store(0, Ordering::Relaxed);
    local.max_interrupt_depth.store(0, Ordering::Relaxed);
    local.current_kernel_thread.store(0, Ordering::Relaxed);
    local.current_process.store(0, Ordering::Relaxed);
    local.kernel_stack_top.store(0, Ordering::Relaxed);
    local.fpu_owner.store(0, Ordering::Relaxed);
    local.scheduler_ticks.store(0, Ordering::Relaxed);
    local.scheduler_idle_ticks.store(0, Ordering::Relaxed);
    local.scheduler_active_ticks.store(0, Ordering::Relaxed);
    local.idle_sleeping.store(false, Ordering::Relaxed);
    local.scheduler_quantum_elapsed.store(0, Ordering::Relaxed);
    local.scheduler_preemptions.store(0, Ordering::Relaxed);
    local
        .scheduler_preemption_failures
        .store(0, Ordering::Relaxed);
    local.idle_entries.store(0, Ordering::Relaxed);
    local.idle_wakeups.store(0, Ordering::Relaxed);
    local.nmi_entry_count.store(0, Ordering::Relaxed);
    local.linux_user_rsp.store(0, Ordering::Relaxed);
    local.magic.store(CPU_LOCAL_MAGIC, Ordering::Relaxed);
    local.initialized.store(true, Ordering::Release);
    CPU_STATES[BOOTSTRAP_CPU_INDEX].store(CpuLifecycle::Online as u8, Ordering::Release);
    CURRENT_CPU.store(local as *const CpuLocal as *mut CpuLocal, Ordering::Release);
    ONLINE_CPU_COUNT.store(1, Ordering::Release);
    Ok(())
}

pub fn prepare_ap(index: usize) -> Result<(), &'static str> {
    if index == BOOTSTRAP_CPU_INDEX || index >= MAX_CPUS {
        return Err("AP logical ID is outside the supported CPU registry");
    }
    if CPU_LOCALS[index].is_initialized() {
        return Err("AP CPU-local slot is already initialized");
    }
    CPU_STATES[index]
        .compare_exchange(
            CpuLifecycle::Offline as u8,
            CpuLifecycle::Starting as u8,
            Ordering::AcqRel,
            Ordering::Acquire,
        )
        .map_err(|_| "AP CPU slot is not offline")?;
    Ok(())
}

/// AP-only initialization: no GS access and no BSP fallback pointer use.
pub fn init_ap(index: usize, expected_apic_id: u32) -> Result<(), &'static str> {
    if index == BOOTSTRAP_CPU_INDEX || index >= MAX_CPUS {
        return Err("AP logical ID is outside the supported CPU registry");
    }
    CPU_STATES[index]
        .compare_exchange(
            CpuLifecycle::Starting as u8,
            CpuLifecycle::Initializing as u8,
            Ordering::AcqRel,
            Ordering::Acquire,
        )
        .map_err(|_| "AP did not own a Starting CPU slot")?;
    let features = core::arch::x86_64::__cpuid(1);
    let observed_apic_id = (features.ebx >> 24) & 0xff;
    if observed_apic_id != expected_apic_id {
        return Err("AP CPUID identity differs from the bootloader APIC ID");
    }
    let local = &CPU_LOCALS[index];
    if local.is_initialized() {
        return Err("AP CpuLocal record was already initialized");
    }
    local
        .self_pointer
        .store(local as *const CpuLocal as u64, Ordering::Relaxed);
    local.fpu_restore_ptr.store(0, Ordering::Relaxed);
    local.fpu_scratch_depth.store(0, Ordering::Relaxed);
    local.logical_id.store(index as u32, Ordering::Relaxed);
    local.apic_id.store(expected_apic_id, Ordering::Relaxed);
    local.preempt_depth.store(0, Ordering::Relaxed);
    local.held_lock_rank.store(0, Ordering::Relaxed);
    local.lock_stack_depth.store(0, Ordering::Relaxed);
    for slot in 0..MAX_LOCK_STACK_DEPTH {
        local.lock_stack_ranks[slot].store(0, Ordering::Relaxed);
        local.lock_stack_ids[slot].store(0, Ordering::Relaxed);
    }
    local.interrupt_depth.store(0, Ordering::Relaxed);
    local.max_interrupt_depth.store(0, Ordering::Relaxed);
    local.current_kernel_thread.store(0, Ordering::Relaxed);
    local.current_process.store(0, Ordering::Relaxed);
    local.kernel_stack_top.store(0, Ordering::Relaxed);
    local.fpu_owner.store(0, Ordering::Relaxed);
    local.scheduler_ticks.store(0, Ordering::Relaxed);
    local.scheduler_idle_ticks.store(0, Ordering::Relaxed);
    local.scheduler_active_ticks.store(0, Ordering::Relaxed);
    local.idle_sleeping.store(false, Ordering::Relaxed);
    local.scheduler_quantum_elapsed.store(0, Ordering::Relaxed);
    local.scheduler_preemptions.store(0, Ordering::Relaxed);
    local
        .scheduler_preemption_failures
        .store(0, Ordering::Relaxed);
    local.idle_entries.store(0, Ordering::Relaxed);
    local.idle_wakeups.store(0, Ordering::Relaxed);
    local.nmi_entry_count.store(0, Ordering::Relaxed);
    local.linux_user_rsp.store(0, Ordering::Relaxed);
    local.magic.store(CPU_LOCAL_MAGIC, Ordering::Relaxed);
    local.initialized.store(true, Ordering::Release);
    Ok(())
}

pub fn mark_ap_online(index: usize) -> Result<(), &'static str> {
    if index == BOOTSTRAP_CPU_INDEX || index >= MAX_CPUS || !CPU_LOCALS[index].is_initialized() {
        return Err("Cannot publish an uninitialized AP");
    }
    // Increment first so observing Online with Acquire also guarantees the
    // aggregate count has already been updated. Roll back if a timeout raced
    // this publication and changed Initializing to Failed.
    ONLINE_CPU_COUNT.fetch_add(1, Ordering::AcqRel);
    if CPU_STATES[index]
        .compare_exchange(
            CpuLifecycle::Initializing as u8,
            CpuLifecycle::Online as u8,
            Ordering::AcqRel,
            Ordering::Acquire,
        )
        .is_err()
    {
        ONLINE_CPU_COUNT.fetch_sub(1, Ordering::AcqRel);
        return Err("AP lifecycle changed before online publication");
    }
    Ok(())
}

pub fn mark_ap_failed(index: usize) {
    if index == BOOTSTRAP_CPU_INDEX || index >= MAX_CPUS {
        return;
    }
    loop {
        let state = CPU_STATES[index].load(Ordering::Acquire);
        if state == CpuLifecycle::Online as u8 || state == CpuLifecycle::Failed as u8 {
            return;
        }
        if CPU_STATES[index]
            .compare_exchange_weak(
                state,
                CpuLifecycle::Failed as u8,
                Ordering::AcqRel,
                Ordering::Acquire,
            )
            .is_ok()
        {
            return;
        }
    }
}

pub fn lifecycle(index: usize) -> Option<CpuLifecycle> {
    if index >= MAX_CPUS {
        return None;
    }
    match CPU_STATES[index].load(Ordering::Acquire) {
        0 => Some(CpuLifecycle::Offline),
        1 => Some(CpuLifecycle::Starting),
        2 => Some(CpuLifecycle::Initializing),
        3 => Some(CpuLifecycle::Online),
        4 => Some(CpuLifecycle::Failed),
        _ => None,
    }
}

/// Install the kernel-only GS base for the bootstrap processor.
/// Call after GDT setup and while maskable interrupts are disabled. This
/// milestone deliberately does not use SWAPGS: the same protected kernel
/// CpuLocal base is active in CPL0 and CPL3, and FSGSBASE is disabled so user
/// code cannot replace it. Avoiding SWAPGS also avoids an NMI-sensitive
/// transition window until a fully paranoid entry/exit protocol is designed.
pub fn install_gs_base() -> Result<(), &'static str> {
    install_gs_base_for(BOOTSTRAP_CPU_INDEX)
}

/// Install GS for a selected CPU-local slot without consulting current().
pub fn install_gs_base_for(index: usize) -> Result<(), &'static str> {
    if crate::sync::interrupts_enabled() {
        return Err("GS base installation requires interrupts disabled");
    }
    if index >= MAX_CPUS || !CPU_LOCALS[index].is_initialized() {
        return Err("Cannot install GS base for an uninitialized CPU-local record");
    }
    let cr4: u64;
    unsafe {
        core::arch::asm!("mov {}, cr4", out(reg) cr4, options(nomem, nostack, preserves_flags));
    }
    unsafe {
        core::arch::asm!("mov cr4, {}", in(reg) (cr4 & !CR4_FSGSBASE), options(nomem, nostack, preserves_flags));
    }
    let local_pointer = &CPU_LOCALS[index] as *const CpuLocal as u64;
    write_msr(IA32_GS_BASE, local_pointer);
    write_msr(IA32_KERNEL_GS_BASE, 0);
    let observed_gs = read_msr(IA32_GS_BASE);
    let observed_kernel_gs = read_msr(IA32_KERNEL_GS_BASE);
    let observed_cr4: u64;
    unsafe {
        core::arch::asm!("mov {}, cr4", out(reg) observed_cr4, options(nomem, nostack, preserves_flags));
    }
    if observed_gs != local_pointer || observed_kernel_gs != 0 {
        return Err("GS-base MSR readback did not match the CPU-local pointer");
    }
    if observed_cr4 & CR4_FSGSBASE != 0 {
        return Err("CR4.FSGSBASE remained enabled; user GS isolation is not established");
    }
    GS_BASE_READY.store(true, Ordering::Release);
    if read_gs_self_pointer() as u64 != local_pointer {
        return Err("GS:[0] did not resolve to the selected CpuLocal record");
    }
    Ok(())
}

/// Return this CPU's dedicated interrupt-entry XSAVE scratch image.
#[inline]
pub(crate) fn interrupt_fpu_scratch_ptr() -> Result<*mut FpuState, &'static str> {
    let local = current();
    let depth = local.fpu_scratch_depth.load(Ordering::Acquire) as usize;
    if depth == 0 || depth > MAX_INTERRUPT_FPU_DEPTH {
        return Err("Interrupt XSAVE scratch depth is outside the CPU-local slot array");
    }
    let base = local.interrupt_fpu_scratch.get().cast::<FpuState>();
    Ok(unsafe { base.add(depth - 1) })
}

/// Return a slot address for the bounded CPU-local scratch layout self-test.
pub(crate) fn interrupt_fpu_scratch_slot(index: usize) -> Option<*mut FpuState> {
    let local = current();
    interrupt_fpu_scratch_slot_for(local.logical_id()? as usize, index)
}

pub(crate) fn interrupt_fpu_scratch_slot_for(
    cpu_index: usize,
    slot: usize,
) -> Option<*mut FpuState> {
    if cpu_index >= MAX_CPUS
        || slot >= MAX_INTERRUPT_FPU_DEPTH
        || !CPU_LOCALS[cpu_index].is_initialized()
    {
        return None;
    }
    let base = CPU_LOCALS[cpu_index]
        .interrupt_fpu_scratch
        .get()
        .cast::<FpuState>();
    Some(unsafe { base.add(slot) })
}

/// Publish the image that the common ISR/iret trampoline must restore.
#[inline]
pub(crate) fn set_fpu_restore_ptr(pointer: *const FpuState) -> Result<(), &'static str> {
    let index = current()
        .logical_id()
        .ok_or("Current CPU-local identity is unavailable")? as usize;
    set_fpu_restore_ptr_for(index, pointer)
}

pub(crate) fn set_fpu_restore_ptr_for(
    index: usize,
    pointer: *const FpuState,
) -> Result<(), &'static str> {
    let value = pointer as u64;
    if index >= MAX_CPUS || !CPU_LOCALS[index].is_initialized() {
        return Err("FPU restore owner is not an initialized CPU");
    }
    if value == 0 || value & 0x3f != 0 {
        return Err("CPU-local FPU restore image is null or misaligned");
    }
    CPU_LOCALS[index]
        .fpu_restore_ptr
        .store(value, Ordering::Release);
    Ok(())
}

/// Read the selected image for diagnostics and assembly-path validation.
#[inline]
pub(crate) fn fpu_restore_ptr() -> u64 {
    current().fpu_restore_ptr.load(Ordering::Acquire)
}

#[inline]
fn read_gs_self_pointer() -> *const CpuLocal {
    let pointer: *const CpuLocal;
    unsafe {
        core::arch::asm!(
            "mov {}, qword ptr gs:[0]",
            out(reg) pointer,
            options(nostack, readonly, preserves_flags)
        );
    }
    pointer
}

#[inline]
fn read_msr(msr: u32) -> u64 {
    let low: u32;
    let high: u32;
    unsafe {
        core::arch::asm!("rdmsr", in("ecx") msr, out("eax") low, out("edx") high, options(nostack));
    }
    ((high as u64) << 32) | low as u64
}

#[inline]
fn write_msr(msr: u32, value: u64) {
    unsafe {
        core::arch::asm!(
            "wrmsr",
            in("ecx") msr,
            in("eax") value as u32,
            in("edx") (value >> 32) as u32,
            options(nostack)
        );
    }
}

/// Record entry into the common exception/interrupt/syscall dispatcher.
/// The count belongs to the executing CPU, not the interrupted process.
pub fn interrupt_enter() -> Result<u32, &'static str> {
    let local = current();
    let depth = local
        .interrupt_depth
        .try_update(Ordering::AcqRel, Ordering::Acquire, |value| {
            value.checked_add(1)
        })
        .map_err(|_| "CPU interrupt nesting depth overflow")?
        + 1;
    let mut observed = local.max_interrupt_depth.load(Ordering::Acquire);
    while depth > observed {
        match local.max_interrupt_depth.compare_exchange_weak(
            observed,
            depth,
            Ordering::AcqRel,
            Ordering::Acquire,
        ) {
            Ok(_) => break,
            Err(actual) => observed = actual,
        }
    }
    Ok(depth)
}

/// Leave the common dispatcher. Underflow is a fatal entry/exit invariant bug.
pub fn interrupt_exit() -> Result<u32, &'static str> {
    let previous = current().interrupt_depth.fetch_sub(1, Ordering::AcqRel);
    if previous == 0 {
        current().interrupt_depth.store(0, Ordering::Release);
        return Err("CPU interrupt nesting depth underflow");
    }
    Ok(previous - 1)
}

pub fn interrupt_depth() -> u32 {
    current().interrupt_depth.load(Ordering::Acquire)
}

pub fn max_interrupt_depth() -> u32 {
    current().max_interrupt_depth.load(Ordering::Acquire)
}

pub fn interrupt_depth_self_test() -> Result<(), &'static str> {
    if interrupt_depth() != 0 {
        return Err("Interrupt nesting counter was not quiescent at test entry");
    }
    let outer = interrupt_enter()?;
    let inner = interrupt_enter()?;
    if outer != 1 || inner != 2 {
        let _ = interrupt_exit();
        let _ = interrupt_exit();
        return Err("Nested CPU interrupt depth did not increment monotonically");
    }
    if interrupt_exit()? != 1 || interrupt_exit()? != 0 {
        return Err("Nested CPU interrupt depth did not unwind correctly");
    }
    if max_interrupt_depth() < 2 {
        return Err("Maximum interrupt nesting diagnostic was not updated");
    }
    Ok(())
}

pub fn gs_base_ready() -> bool {
    GS_BASE_READY.load(Ordering::Acquire)
}

/// Publish a Ring-3 process as the active execution owner. Scheduler callers
/// must hold their scheduler lock with local interrupts disabled until the
/// corresponding address-space and RSP0 transition is complete.
pub(crate) fn set_current_process_id(pid: u64) -> Result<(), &'static str> {
    if pid == 0 {
        return Err("Process ID zero is reserved for the kernel context");
    }
    let local = current();
    if !local.is_initialized() {
        return Err("Cannot publish an owner on an uninitialized CPU");
    }
    local.current_kernel_thread.store(0, Ordering::Relaxed);
    local.current_process.store(pid, Ordering::Release);
    Ok(())
}

/// Publish a managed kernel worker (or bootstrap context) as the active
/// execution owner and clear any Ring-3 process identity.
pub(crate) fn set_current_kernel_thread_id(id: u64) -> Result<(), &'static str> {
    let local = current();
    if !local.is_initialized() {
        return Err("Cannot publish an owner on an uninitialized CPU");
    }
    local.current_process.store(0, Ordering::Relaxed);
    local.current_kernel_thread.store(id, Ordering::Release);
    Ok(())
}

pub fn current_process_id() -> u64 {
    current().current_process.load(Ordering::Acquire)
}

pub fn current_kernel_thread_id() -> u64 {
    current().current_kernel_thread.load(Ordering::Acquire)
}

/// Verify the CPU-local scheduler identity and TSS.RSP0 mirror as one tuple.
pub fn validate_execution_context(
    process_id: u64,
    kernel_thread_id: u64,
    stack_top: u64,
) -> Result<(), &'static str> {
    if process_id != 0 && kernel_thread_id != 0 {
        return Err("A CPU cannot own a process and kernel thread simultaneously");
    }
    let local = current();
    if !local.is_initialized() {
        return Err("Execution context uses an uninitialized CPU");
    }
    let owner = local.execution_owner();
    if owner != (process_id, kernel_thread_id) {
        return Err("CPU-local execution owner does not match scheduler selection");
    }
    if stack_top == 0 || local.active_kernel_stack_top() != stack_top {
        return Err("CPU-local active kernel stack does not match TSS.RSP0");
    }
    Ok(())
}

/// D23-E bootstrap check: the CPU-local execution owner starts empty and
/// the stack mirror agrees with the loaded BSP TSS.RSP0.
pub fn execution_context_self_test() -> Result<(), &'static str> {
    let stack_top = crate::gdt::ring0_stack_top();
    if current_process_id() != 0 || current_kernel_thread_id() != 0 {
        return Err("Bootstrap execution owner was not initialized empty");
    }
    validate_execution_context(0, 0, stack_top)
}

/// Per-CPU timer accounting snapshot used by diagnostics and milestone tests.
/// Return total, active-execution and idle-residency PIT tick deltas for this CPU.
pub fn scheduler_time_accounting() -> (u64, u64, u64) {
    let local = current();
    (
        local.scheduler_ticks.load(Ordering::Acquire),
        local.scheduler_active_ticks.load(Ordering::Acquire),
        local.scheduler_idle_ticks.load(Ordering::Acquire),
    )
}

pub fn scheduler_accounting() -> (u64, u8, u64, u64) {
    let local = current();
    (
        local.scheduler_ticks.load(Ordering::Acquire),
        local.scheduler_quantum_elapsed.load(Ordering::Acquire),
        local.scheduler_preemptions.load(Ordering::Acquire),
        local.scheduler_preemption_failures.load(Ordering::Acquire),
    )
}

/// Verify the CPU-local timer mirror against the boot-wide monotonic clock.
/// This is valid for the current single-CPU configuration; with APs, the
/// global clock and per-CPU tick counters must be aggregated rather than
/// compared for equality.
pub fn scheduler_accounting_self_test() -> Result<(), &'static str> {
    let (ticks, quantum, _, _) = scheduler_accounting();
    if ticks != crate::timer::ticks() {
        return Err("BSP scheduler tick mirror differs from the monotonic PIT clock");
    }
    if quantum >= crate::timer::quantum_ticks() {
        return Err("Per-CPU scheduler quantum progress exceeds its configured bound");
    }
    Ok(())
}

/// Compatibility hook for scheduler paths that select the idle interrupt frame.
/// It now participates in the same atomic state transition as AP idle entry.
pub(crate) fn record_idle_entry() {
    mark_idle_sleeping();
}

/// Publish that the current CPU is about to enter its interruptible idle state.
/// Must be called with local interrupts disabled, immediately before STI;HLT.
#[inline]
pub(crate) fn mark_idle_sleeping() {
    let local = current();
    if !local.idle_sleeping.swap(true, Ordering::AcqRel) {
        local.idle_entries.fetch_add(1, Ordering::AcqRel);
    }
}

/// Atomically consume the sleeping state at the very start of interrupt dispatch.
/// Returns true only for the interrupt that actually woke this CPU.
#[inline]
pub(crate) fn record_interrupt_wakeup() -> bool {
    let local = current();
    if local.idle_sleeping.swap(false, Ordering::AcqRel) {
        local.idle_wakeups.fetch_add(1, Ordering::AcqRel);
        true
    } else {
        false
    }
}

/// Attribute a delivered clock tick to idle residency or active execution.
/// `woke_from_idle` is captured before the interrupt handler processes the event.
#[inline]
pub(crate) fn record_scheduler_tick(woke_from_idle: bool) {
    let local = current();
    local.scheduler_ticks.fetch_add(1, Ordering::Relaxed);
    if woke_from_idle {
        local.scheduler_idle_ticks.fetch_add(1, Ordering::Relaxed);
    } else {
        local.scheduler_active_ticks.fetch_add(1, Ordering::Relaxed);
    }
}

/// Per-CPU idle transition counters.
pub(crate) fn idle_accounting() -> (u64, u64) {
    let local = current();
    (
        local.idle_entries.load(Ordering::Acquire),
        local.idle_wakeups.load(Ordering::Acquire),
    )
}

/// D23-G/H verify per-CPU idle-stack ownership, guard integrity and layout.
pub fn idle_stack_self_test() -> Result<(), &'static str> {
    for index in 0..MAX_CPUS {
        let local = &CPU_LOCALS[index];
        let (start, end) = local.idle_stack_bounds();
        let (storage_start, storage_end) = local.idle_stack_storage_bounds();
        if start == 0
            || end.checked_sub(start) != Some(CPU_IDLE_STACK_SIZE as u64)
            || start & 0xf != 0
            || end & 0xf != 0
            || storage_start >= start
            || end >= storage_end
            || storage_end - storage_start != core::mem::size_of::<CpuIdleStack>() as u64
        {
            return Err("CPU idle stack has invalid size, guard layout or alignment");
        }
        if !local.idle_stack_guards_valid() {
            return Err("CPU idle-stack guard canary is damaged");
        }
        for other in (index + 1)..MAX_CPUS {
            let (other_start, other_end) = CPU_LOCALS[other].idle_stack_storage_bounds();
            if storage_start < other_end && other_start < storage_end {
                return Err("Two CPU-local idle stack storage regions overlap");
            }
        }
    }

    let local = current();
    let (start, end) = local.idle_stack_bounds();
    if local.idle_stack_top() != end || end <= start || end & 0xf != 0 {
        return Err("BSP idle stack bounds or guard validation are inconsistent");
    }

    // Exercise both canary checks on the inactive bootstrap stack while boot
    // has interrupts disabled. Restore each word before testing the next one.
    let stack = local.idle_stack.get();
    unsafe {
        let low = &(*stack).low_guard[0];
        let low_value = low.load(Ordering::Relaxed);
        low.store(low_value ^ 1, Ordering::Release);
        let low_detected = !local.idle_stack_guards_valid();
        low.store(low_value, Ordering::Release);
        if !low_detected || !local.idle_stack_guards_valid() {
            return Err("Idle-stack low guard corruption was not detected or restored");
        }

        let high = &(*stack).high_guard[0];
        let high_value = high.load(Ordering::Relaxed);
        high.store(high_value ^ 1, Ordering::Release);
        let high_detected = !local.idle_stack_guards_valid();
        high.store(high_value, Ordering::Release);
        if !high_detected || !local.idle_stack_guards_valid() {
            return Err("Idle-stack high guard corruption was not detected or restored");
        }
    }
    Ok(())
}

/// D23-A structural self-test. It deliberately does not emulate AP startup.
pub fn self_test() -> Result<(), &'static str> {
    if online_count() != 1 {
        return Err("D23-A expects exactly one published bootstrap CPU");
    }
    let local = current();
    if !local.is_initialized() || local.logical_id() != Some(0) {
        return Err("Bootstrap CPU-local record is not valid");
    }
    if by_index(0).is_none() || by_index(1).is_some() {
        return Err("CPU-local fixed-capacity registry returned an invalid slot");
    }
    if local.self_pointer.load(Ordering::Acquire) != local as *const CpuLocal as u64 {
        return Err("CPU-local self pointer was not initialized correctly");
    }
    if local.preempt_depth.load(Ordering::Acquire) != 0
        || local.held_lock_rank.load(Ordering::Acquire) != 0
        || local.lock_stack_depth.load(Ordering::Acquire) != 0
    {
        return Err("CPU-local synchronization state was not initialized cleanly");
    }
    Ok(())
}

/// D23-B runtime check after install_gs_base().
pub fn gs_self_test() -> Result<(), &'static str> {
    if !gs_base_ready() {
        return Err("GS-based CPU selection has not been enabled");
    }
    let local = current();
    if read_gs_self_pointer() != local as *const CpuLocal {
        return Err("GS:[0] did not return the current CpuLocal self pointer");
    }
    if local as *const CpuLocal as u64 != local.self_pointer.load(Ordering::Acquire) {
        return Err("CpuLocal self-pointer field does not match its static record");
    }
    if local.logical_id() != Some(0) || local.apic_id().is_none() {
        return Err("GS-selected CPU-local identity is invalid");
    }
    Ok(())
}
