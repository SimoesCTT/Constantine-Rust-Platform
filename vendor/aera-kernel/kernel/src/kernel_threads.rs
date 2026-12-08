//! D22-C fixed-capacity kernel threads with guarded timer preemption.
//!
//! Kernel workers may be preempted from CPL0 IRQ0 only when no PreemptGuard or
//! ranked lock is held. The interrupt dispatcher switches its own suspended
//! Rust call stack, so each worker resumes at its exact interrupted/call site.
//! Each slot owns an XSAVE/FXSAVE image as well as a supervisor stack/context.
//!
//! Deliberately single-vCPU. The scheduler table, run-state selection, wait
//! queues, completion queue, and quantum/accounting remain global. D23-E mirrors
//! only the selected owner and active stack into CpuLocal; AP startup remains
//! disabled until the scheduler and synchronization model are SMP-safe.

use crate::fpu::FpuState;
use crate::sync::{current_lock_rank, preemption_deferred, IrqSpinLock};
use core::arch::{asm, global_asm};
use core::sync::atomic::{AtomicU64, AtomicUsize, Ordering};

pub const MAX_KERNEL_THREADS: usize = 8;
pub const KERNEL_THREAD_STACK_SIZE: usize = 16 * 1024;
const BOOT_THREAD_ID: u64 = 0;
const TEST_STEPS: usize = 3;
const KERNEL_QUANTUM_TICKS: u8 = 5;
static KERNEL_QUANTUM: core::sync::atomic::AtomicU8 = core::sync::atomic::AtomicU8::new(0);
static KERNEL_PREEMPT_PENDING: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);
static KERNEL_TIMER_SWITCHES: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
static KERNEL_TIMER_DEFERRED: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
static BOOTSTRAP_STACK_TOP: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum KernelThreadState {
    Empty,
    Ready,
    Running,
    Blocked,
    Exited,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct KernelContext {
    r15: u64,
    r14: u64,
    r13: u64,
    r12: u64,
    rbx: u64,
    rbp: u64,
    rflags: u64,
    rsp: u64,
}

const _: [(); 64] = [(); core::mem::size_of::<KernelContext>()];

impl KernelContext {
    const fn empty() -> Self {
        Self {
            r15: 0,
            r14: 0,
            r13: 0,
            r12: 0,
            rbx: 0,
            rbp: 0,
            rflags: 0x202,
            rsp: 0,
        }
    }
}

#[repr(C, align(16))]
struct KernelStack {
    bytes: [u8; KERNEL_THREAD_STACK_SIZE],
}

impl KernelStack {
    const fn new() -> Self {
        Self {
            bytes: [0; KERNEL_THREAD_STACK_SIZE],
        }
    }
    fn start(&self) -> usize {
        self.bytes.as_ptr() as usize
    }
    fn top(&self) -> usize {
        self.start() + KERNEL_THREAD_STACK_SIZE
    }
}

pub type KernelThreadEntry = fn(usize);

struct ThreadSlot {
    id: u64,
    state: KernelThreadState,
    context: KernelContext,
    stack: KernelStack,
    entry: Option<KernelThreadEntry>,
    argument: usize,
    dispatches: u64,
    wait_queue: usize,
    wake_deadline: u64,
    wake_timed_out: bool,
    held_mutexes: usize,
    joiner: u64,
    join_claimed: bool,
    joined: bool,
    fpu_state: FpuState,
}

impl ThreadSlot {
    const fn empty() -> Self {
        Self {
            id: 0,
            state: KernelThreadState::Empty,
            context: KernelContext::empty(),
            stack: KernelStack::new(),
            entry: None,
            argument: 0,
            dispatches: 0,
            wait_queue: 0,
            wake_deadline: 0,
            wake_timed_out: false,
            held_mutexes: 0,
            joiner: 0,
            join_claimed: false,
            joined: false,
            fpu_state: FpuState::zeroed(),
        }
    }
}

struct ThreadTable {
    slots: [ThreadSlot; MAX_KERNEL_THREADS],
    current: usize,
    next_id: u64,
    switches: u64,
}

impl ThreadTable {
    const fn new() -> Self {
        let mut slots = [const { ThreadSlot::empty() }; MAX_KERNEL_THREADS];
        slots[0].id = BOOT_THREAD_ID;
        slots[0].state = KernelThreadState::Running;
        slots[0].dispatches = 1;
        Self {
            slots,
            current: 0,
            next_id: 1,
            switches: 0,
        }
    }

    fn next_ready(&self, from: usize) -> Option<usize> {
        for step in 1..=MAX_KERNEL_THREADS {
            let index = (from + step) % MAX_KERNEL_THREADS;
            if self.slots[index].state == KernelThreadState::Ready {
                return Some(index);
            }
        }
        None
    }

    fn active_workers(&self) -> usize {
        self.slots
            .iter()
            .skip(1)
            .filter(|slot| {
                matches!(
                    slot.state,
                    KernelThreadState::Ready
                        | KernelThreadState::Running
                        | KernelThreadState::Blocked
                )
            })
            .count()
    }
}

static THREAD_TABLE: IrqSpinLock<ThreadTable> = IrqSpinLock::new(ThreadTable::new(), 30);

// SysV AMD64 callee-saved context switch. RFLAGS is preserved per thread so
// a caller that deliberately entered with IF clear does not inherit another
// thread's interrupt state. Caller-saved registers follow the C ABI.
global_asm!(
    r#"
    .text
    .global aera_kernel_context_switch
    .type aera_kernel_context_switch, @function
 aera_kernel_context_switch:
    mov qword ptr [rdi + 0], r15
    mov qword ptr [rdi + 8], r14
    mov qword ptr [rdi + 16], r13
    mov qword ptr [rdi + 24], r12
    mov qword ptr [rdi + 32], rbx
    mov qword ptr [rdi + 40], rbp
    mov qword ptr [rdi + 48], rdx
    mov qword ptr [rdi + 56], rsp

    mov r15, qword ptr [rsi + 0]
    mov r14, qword ptr [rsi + 8]
    mov r13, qword ptr [rsi + 16]
    mov r12, qword ptr [rsi + 24]
    mov rbx, qword ptr [rsi + 32]
    mov rbp, qword ptr [rsi + 40]
    mov rsp, qword ptr [rsi + 56]
    push qword ptr [rsi + 48]
    popfq
    ret
    .size aera_kernel_context_switch, .-aera_kernel_context_switch

    // These probes deliberately keep architectural state live across HLTs.
    // IRQ0 may switch to another kernel thread between any two HLT returns.
    .global aera_kernel_sse_hlt_probe
    .type aera_kernel_sse_hlt_probe, @function
 aera_kernel_sse_hlt_probe:
    fld qword ptr [rdi + 16]
    movdqu xmm0, xmmword ptr [rdi]
    mov ecx, esi
.Lsse_wait:
    hlt
    dec ecx
    jnz .Lsse_wait
    movdqu xmmword ptr [rdx], xmm0
    fstp qword ptr [rdx + 16]
    ret
    .size aera_kernel_sse_hlt_probe, .-aera_kernel_sse_hlt_probe

    .global aera_kernel_avx_hlt_probe
    .type aera_kernel_avx_hlt_probe, @function
 aera_kernel_avx_hlt_probe:
    vmovdqu ymm0, ymmword ptr [rdi]
    mov ecx, esi
.Lavx_wait:
    hlt
    dec ecx
    jnz .Lavx_wait
    vmovdqu ymmword ptr [rdx], ymm0
    vzeroupper
    ret
    .size aera_kernel_avx_hlt_probe, .-aera_kernel_avx_hlt_probe
"#
);

extern "C" {
    fn aera_kernel_context_switch(
        old: *mut KernelContext,
        new: *const KernelContext,
        saved_rflags: u64,
    );
    fn aera_kernel_sse_hlt_probe(input: *const u8, ticks: u32, output: *mut u8);
    fn aera_kernel_avx_hlt_probe(input: *const u8, ticks: u32, output: *mut u8);
}

#[inline]
fn read_rflags() -> u64 {
    let flags: u64;
    unsafe {
        asm!("pushfq", "pop {}", out(reg) flags, options(preserves_flags));
    }
    flags
}

#[inline]
fn restore_if(flags: u64) {
    if flags & (1 << 9) != 0 {
        unsafe {
            asm!("sti", options(nomem, nostack));
        }
    }
}

fn halt_forever() -> ! {
    loop {
        unsafe {
            asm!("cli; hlt", options(nomem, nostack));
        }
    }
}

fn lock_table() -> Result<crate::sync::IrqSpinLockGuard<'static, ThreadTable>, &'static str> {
    THREAD_TABLE.lock_irqsave()
}

fn context_stack_top(table: &ThreadTable, index: usize) -> Result<u64, &'static str> {
    if index == 0 {
        let top = BOOTSTRAP_STACK_TOP.load(Ordering::Acquire);
        if top == 0 {
            return Err("Bootstrap kernel stack top was not captured");
        }
        Ok(top)
    } else {
        let slot = table
            .slots
            .get(index)
            .ok_or("Kernel-thread slot index is invalid")?;
        if slot.state == KernelThreadState::Empty {
            return Err("Cannot select an empty kernel-thread stack");
        }
        Ok(slot.stack.top() as u64)
    }
}

/// Publish the selected owner and TSS.RSP0 before the single-vCPU stack switch.
fn publish_thread_context(id: u64, stack_top: u64) {
    let result = crate::cpu::set_current_kernel_thread_id(id)
        .and_then(|()| unsafe { crate::gdt::set_ring0_stack_top(stack_top) })
        .and_then(|()| crate::cpu::validate_execution_context(0, id, stack_top));
    if let Err(error) = result {
        crate::kprintln!(
            "[KTHREAD] FATAL: execution-context publication failed: {}",
            error
        );
        halt_forever();
    }
}

/// Fixed, allocation-free event sequence. A waiter snapshots `sequence()`,
/// checks its predicate, then calls `wait_event(snapshot)`. A producer changes
/// its predicate before `wake_all`; the sequence comparison closes the
/// check-to-block race on this single-vCPU kernel.
pub struct KernelWaitQueue {
    sequence: AtomicU64,
}

impl KernelWaitQueue {
    pub const fn new() -> Self {
        Self {
            sequence: AtomicU64::new(0),
        }
    }
    pub fn sequence(&self) -> u64 {
        self.sequence.load(Ordering::Acquire)
    }

    /// Wake one blocked worker. The sequence advances even if no waiter is
    /// present, preserving event-before-wait semantics for a later observer.
    pub fn wake_one(&self) -> Result<bool, &'static str> {
        let identity = self as *const Self as usize;
        let mut table = lock_table()?;
        self.sequence.fetch_add(1, Ordering::AcqRel);
        if let Some(slot) = table
            .slots
            .iter_mut()
            .find(|slot| slot.state == KernelThreadState::Blocked && slot.wait_queue == identity)
        {
            slot.state = KernelThreadState::Ready;
            slot.wait_queue = 0;
            slot.wake_deadline = 0;
            slot.wake_timed_out = false;
            Ok(true)
        } else {
            Ok(false)
        }
    }

    /// Number of workers currently parked on this queue.
    pub fn blocked_count(&self) -> Result<usize, &'static str> {
        let identity = self as *const Self as usize;
        let table = lock_table()?;
        Ok(table
            .slots
            .iter()
            .filter(|slot| slot.state == KernelThreadState::Blocked && slot.wait_queue == identity)
            .count())
    }

    /// Wake every thread currently blocked on this queue. The sequence is
    /// advanced even when no waiter exists, preventing a lost wakeup.
    pub fn wake_all(&self) -> Result<usize, &'static str> {
        let mut table = lock_table()?;
        // Publish only after acquiring the scheduler lock, so a lock/rank
        // error cannot advance the sequence without waking waiters.
        Ok(wake_all_locked(self, &mut table))
    }

    /// Block until this queue's sequence differs from `observed_sequence`.
    /// Returns `false` if an event already occurred, without switching away.
    pub fn wait_event(&'static self, observed_sequence: u64) -> Result<bool, &'static str> {
        block_current(Some(self), observed_sequence, None)
    }

    /// Wait for a queue event or an absolute PIT deadline. Returns `true`
    /// only when the scheduler's deadline scan actually caused the wake; a
    /// sequence notification takes precedence if it won the race.
    pub fn wait_event_until(
        &'static self,
        observed_sequence: u64,
        deadline: u64,
    ) -> Result<bool, &'static str> {
        block_current_timed(self, observed_sequence, deadline)
    }
}

static THREAD_COMPLETION_QUEUE: KernelWaitQueue = KernelWaitQueue::new();

/// Wake all threads parked on `queue` while the caller already owns the
/// scheduler table lock. This avoids recursive lock acquisition in exit.
fn wake_all_locked(queue: &KernelWaitQueue, table: &mut ThreadTable) -> usize {
    let identity = queue as *const _ as usize;
    queue.sequence.fetch_add(1, Ordering::AcqRel);
    let mut woken = 0usize;
    for slot in table.slots.iter_mut() {
        if slot.state == KernelThreadState::Blocked && slot.wait_queue == identity {
            slot.state = KernelThreadState::Ready;
            slot.wait_queue = 0;
            slot.wake_deadline = 0;
            slot.wake_timed_out = false;
            woken += 1;
        }
    }
    woken
}

/// Block the current worker until a queue event or absolute PIT deadline.
/// IF is held clear from the sequence/deadline test through publication of
/// Blocked state, so an IRQ producer cannot slip between those operations.
fn block_current(
    queue: Option<&'static KernelWaitQueue>,
    observed_sequence: u64,
    deadline: Option<u64>,
) -> Result<bool, &'static str> {
    block_current_inner(queue, observed_sequence, deadline).map(|(parked, _)| parked)
}

/// Variant used by timed condition waits: the boolean reports the actual
/// scheduler wake reason, not a later observation of the condition sequence.
fn block_current_timed(
    queue: &'static KernelWaitQueue,
    observed_sequence: u64,
    deadline: u64,
) -> Result<bool, &'static str> {
    block_current_inner(Some(queue), observed_sequence, Some(deadline))
        .map(|(_, timed_out)| timed_out)
}

fn block_current_inner(
    queue: Option<&'static KernelWaitQueue>,
    observed_sequence: u64,
    deadline: Option<u64>,
) -> Result<(bool, bool), &'static str> {
    if preemption_deferred() || current_lock_rank() != 0 {
        return Err("Kernel thread cannot block while a preemption guard or lock is held");
    }

    // A wait is allowed to complete without sleeping when its event already
    // happened (or its deadline has expired). This fast path is valid even in
    // the bootstrap context, where IF is intentionally clear. Do it before
    // requiring interrupts: only a real transition to Blocked needs IF=1.
    if let Some(wait_queue) = queue {
        if wait_queue.sequence() != observed_sequence {
            return Ok((false, false));
        }
    }
    if let Some(wake_at) = deadline {
        if crate::timer::ticks() >= wake_at {
            return Ok((false, true));
        }
    }

    let caller_flags = read_rflags();
    if caller_flags & (1 << 9) == 0 {
        return Err("Blocking requires maskable interrupts enabled outside interrupt context");
    }
    save_current_fpu_state()?;
    unsafe {
        asm!("cli", options(nomem, nostack));
    }

    let transition = {
        let mut table = match lock_table() {
            Ok(value) => value,
            Err(error) => {
                restore_if(caller_flags);
                return Err(error);
            }
        };
        let current = table.current;
        if current == 0 || table.slots[current].state != KernelThreadState::Running {
            drop(table);
            restore_if(caller_flags);
            return Err("Only a managed Running kernel worker may block");
        }
        if table.slots[current].held_mutexes != 0 {
            drop(table);
            restore_if(caller_flags);
            return Err("Kernel thread cannot block while owning a sleeping mutex");
        }
        let Some(next) = table.next_ready(current) else {
            drop(table);
            restore_if(caller_flags);
            return Err("Cannot block the last runnable kernel context");
        };
        // Recheck while IF is clear and the scheduler table is locked.
        if let Some(wait_queue) = queue {
            if wait_queue.sequence() != observed_sequence {
                drop(table);
                restore_if(caller_flags);
                return Ok((false, false));
            }
        }
        if let Some(wake_at) = deadline {
            if crate::timer::ticks() >= wake_at {
                drop(table);
                restore_if(caller_flags);
                return Ok((false, true));
            }
        }
        let next_id = table.slots[next].id;
        let next_stack_top = match context_stack_top(&table, next) {
            Ok(value) => value,
            Err(error) => {
                drop(table);
                restore_if(caller_flags);
                return Err(error);
            }
        };
        table.slots[current].state = KernelThreadState::Blocked;
        table.slots[current].wait_queue = queue.map_or(0, |q| q as *const _ as usize);
        table.slots[current].wake_deadline = deadline.unwrap_or(0);
        table.slots[current].wake_timed_out = false;
        table.slots[next].state = KernelThreadState::Running;
        table.slots[next].dispatches = table.slots[next].dispatches.saturating_add(1);
        table.current = next;
        table.switches = table.switches.saturating_add(1);
        let old = core::ptr::addr_of_mut!(table.slots[current].context);
        let new = core::ptr::addr_of!(table.slots[next].context);
        drop(table);
        (old, new, next_id, next_stack_top)
    };
    publish_thread_context(transition.2, transition.3);
    KERNEL_QUANTUM.store(0, Ordering::Release);
    KERNEL_PREEMPT_PENDING.store(false, Ordering::Release);
    unsafe {
        aera_kernel_context_switch(transition.0, transition.1, caller_flags);
    }
    restore_current_fpu_state()?;
    let timed_out = if deadline.is_some() {
        let mut table = lock_table()?;
        let current = table.current;
        let value = table.slots[current].wake_timed_out;
        table.slots[current].wake_timed_out = false;
        value
    } else {
        false
    };
    Ok((true, timed_out))
}

/// Sleep a managed kernel worker for a bounded number of PIT ticks.
/// Zero and excessively long delays are rejected.
pub fn sleep_ticks(duration: u64) -> Result<(), &'static str> {
    if duration == 0 || duration > 60_000 {
        return Err("Kernel-thread sleep duration must be between 1 and 60000 ticks");
    }
    let deadline = crate::timer::ticks()
        .checked_add(duration)
        .ok_or("Kernel-thread sleep deadline overflow")?;
    let _slept = block_current(None, 0, Some(deadline))?;
    Ok(())
}

/// IRQ0 bounded scan: turn expired timed waits into Ready threads. This path
/// never allocates, logs, or blocks on a lock held by interrupted code.
pub(crate) fn wake_deadlines(now: u64) -> Result<usize, &'static str> {
    let mut table = lock_table()?;
    let mut woken = 0usize;
    for slot in table.slots.iter_mut() {
        if slot.state == KernelThreadState::Blocked
            && slot.wake_deadline != 0
            && now >= slot.wake_deadline
        {
            slot.state = KernelThreadState::Ready;
            slot.wait_queue = 0;
            slot.wake_deadline = 0;
            slot.wake_timed_out = true;
            woken += 1;
        }
    }
    Ok(woken)
}

/// Seed every fixed slot with the architectural clean state after FPU init.
pub(crate) fn initialize_fpu_states(initial: &FpuState) -> Result<(), &'static str> {
    let bootstrap_stack_top = crate::gdt::ring0_stack_top();
    if bootstrap_stack_top == 0 || bootstrap_stack_top & 0xF != 0 {
        return Err("Cannot capture a valid bootstrap kernel stack top");
    }
    BOOTSTRAP_STACK_TOP.store(bootstrap_stack_top, Ordering::Release);
    crate::cpu::set_current_kernel_thread_id(BOOT_THREAD_ID)?;
    crate::cpu::validate_execution_context(0, BOOT_THREAD_ID, bootstrap_stack_top)?;
    let mut table = lock_table()?;
    for slot in &mut table.slots {
        slot.fpu_state = *initial;
    }
    Ok(())
}

/// Stable pointer into the static thread table for interrupt/FPU save paths.
pub(crate) fn current_fpu_state_ptr() -> Result<*mut FpuState, &'static str> {
    let mut table = lock_table()?;
    let current = table.current;
    // addr_of_mut avoids creating a reference to the interior state. The
    // backing table is static and the slot array never moves.
    let pointer = core::ptr::addr_of_mut!(table.slots[current].fpu_state);
    drop(table);
    Ok(pointer)
}

/// Save/restore the current worker's architectural state around cooperative
/// switches. Slot zero is the boot/kernel context and has the same treatment.
fn save_current_fpu_state() -> Result<(), &'static str> {
    let flags = read_rflags();
    unsafe {
        asm!("cli", options(nomem, nostack));
    }
    let result =
        current_fpu_state_ptr().and_then(|pointer| crate::fpu::save_kernel_thread_state(pointer));
    restore_if(flags);
    result
}

fn restore_current_fpu_state() -> Result<(), &'static str> {
    let flags = read_rflags();
    unsafe {
        asm!("cli", options(nomem, nostack));
    }
    let result = current_fpu_state_ptr()
        .and_then(|pointer| crate::fpu::restore_kernel_thread_state(pointer));
    restore_if(flags);
    result
}

/// Create a Ready kernel thread with its own 16 KiB supervisor stack.
pub fn spawn(entry: KernelThreadEntry, argument: usize) -> Result<u64, &'static str> {
    let mut table = lock_table()?;
    let Some(index) =
        (1..MAX_KERNEL_THREADS).find(|&i| table.slots[i].state == KernelThreadState::Empty)
    else {
        return Err("Kernel-thread table is full");
    };
    let id = table.next_id;
    table.next_id = table
        .next_id
        .checked_add(1)
        .ok_or("Kernel-thread ID space exhausted")?;

    let slot = &mut table.slots[index];
    slot.id = id;
    slot.state = KernelThreadState::Ready;
    slot.entry = Some(entry);
    slot.argument = argument;
    slot.dispatches = 0;
    slot.wait_queue = 0;
    slot.wake_deadline = 0;
    slot.wake_timed_out = false;
    slot.held_mutexes = 0;
    slot.joiner = 0;
    slot.join_claimed = false;
    slot.joined = false;
    slot.fpu_state = crate::fpu::initial_state();

    // A synthetic return frame makes the first `ret` from the context switch
    // enter the Rust bootstrap with the SysV-required RSP % 16 == 8. The word
    // above it is a defensive return target; bootstrap itself is non-returning.
    let top = slot.stack.top() & !0xf;
    let initial_rsp = top - 16;
    unsafe {
        (initial_rsp as *mut u64).write(kernel_thread_bootstrap as *const () as usize as u64);
        ((initial_rsp + 8) as *mut u64)
            .write(kernel_thread_return_trap as *const () as usize as u64);
    }
    slot.context = KernelContext {
        r15: 0,
        r14: 0,
        r13: 0,
        r12: 0,
        rbx: 0,
        rbp: 0,
        rflags: 0x202,
        rsp: initial_rsp as u64,
    };
    Ok(id)
}

/// Yield cooperatively to the next Ready kernel thread. Returns false when
/// there is no other runnable kernel thread.
pub fn yield_now() -> Result<bool, &'static str> {
    if preemption_deferred() || current_lock_rank() != 0 {
        return Err("Kernel-thread yield attempted inside a preemption-disabled or locked region");
    }
    save_current_fpu_state()?;
    // Keep maskable interrupts disabled from the scheduler-state update until
    // the new stack/context is active. The outgoing IF state is passed to the
    // assembly switch and restored only after the target context is loaded.
    let caller_flags = read_rflags();
    unsafe {
        asm!("cli", options(nomem, nostack));
    }
    let transition = match lock_table() {
        Ok(mut table) => {
            let current = table.current;
            let Some(next) = table.next_ready(current) else {
                drop(table);
                restore_if(caller_flags);
                return Ok(false);
            };
            if table.slots[current].state != KernelThreadState::Running {
                drop(table);
                restore_if(caller_flags);
                return Err("Current kernel thread is not Running");
            }
            let next_id = table.slots[next].id;
            let next_stack_top = match context_stack_top(&table, next) {
                Ok(value) => value,
                Err(error) => {
                    drop(table);
                    restore_if(caller_flags);
                    return Err(error);
                }
            };
            table.slots[current].state = KernelThreadState::Ready;
            table.slots[next].state = KernelThreadState::Running;
            table.slots[next].dispatches = table.slots[next].dispatches.saturating_add(1);
            table.current = next;
            table.switches = table.switches.saturating_add(1);
            let old = core::ptr::addr_of_mut!(table.slots[current].context);
            let new = core::ptr::addr_of!(table.slots[next].context);
            drop(table);
            (old, new, next_id, next_stack_top)
        }
        Err(error) => {
            restore_if(caller_flags);
            return Err(error);
        }
    };
    publish_thread_context(transition.2, transition.3);
    KERNEL_QUANTUM.store(0, Ordering::Release);
    KERNEL_PREEMPT_PENDING.store(false, Ordering::Release);
    unsafe {
        aera_kernel_context_switch(transition.0, transition.1, caller_flags);
    }
    restore_current_fpu_state()?;
    Ok(true)
}

fn exit_current() -> ! {
    if preemption_deferred() || current_lock_rank() != 0 {
        crate::kprintln!(
            "[KTHREAD] FATAL: thread exit attempted while preemption is disabled or a lock is held"
        );
        halt_forever();
    }
    unsafe {
        asm!("cli", options(nomem, nostack));
    }
    let (old_context, new_context, new_id, new_stack_top) = {
        let mut table = match lock_table() {
            Ok(value) => value,
            Err(error) => {
                crate::kprintln!("[KTHREAD] FATAL: {}", error);
                halt_forever();
            }
        };
        let current = table.current;
        if current == 0 || table.slots[current].state != KernelThreadState::Running {
            crate::kprintln!("[KTHREAD] FATAL: invalid kernel-thread exit state");
            halt_forever();
        }
        if table.slots[current].held_mutexes != 0 {
            crate::kprintln!(
                "[KTHREAD] FATAL: kernel thread exited while owning {} sleeping mutex(es)",
                table.slots[current].held_mutexes
            );
            halt_forever();
        }
        let exiting_id = table.slots[current].id;
        // A join claim is owned by the joining context, not permanently by
        // the target. If that joiner exits before reaping, release its claims
        // so another worker can collect the already-Exited target safely.
        for target in table.slots.iter_mut() {
            if target.join_claimed && target.joiner == exiting_id {
                target.joiner = 0;
                target.join_claimed = false;
                target.joined = false;
            }
        }
        table.slots[current].state = KernelThreadState::Exited;
        table.slots[current].wait_queue = 0;
        table.slots[current].wake_deadline = 0;
        table.slots[current].wake_timed_out = false;
        table.slots[current].entry = None;
        // Completion publication and waiter readiness happen under the same
        // scheduler lock, so joiners cannot miss the Exited transition.
        let _ = wake_all_locked(&THREAD_COMPLETION_QUEUE, &mut table);
        let Some(next) = table.next_ready(current) else {
            crate::kprintln!("[KTHREAD] FATAL: no runnable context after kernel-thread exit");
            halt_forever();
        };
        let next_id = table.slots[next].id;
        let next_stack_top = match context_stack_top(&table, next) {
            Ok(value) => value,
            Err(error) => {
                crate::kprintln!("[KTHREAD] FATAL: {}", error);
                halt_forever();
            }
        };
        table.slots[next].state = KernelThreadState::Running;
        table.slots[next].dispatches = table.slots[next].dispatches.saturating_add(1);
        table.current = next;
        table.switches = table.switches.saturating_add(1);
        let old = core::ptr::addr_of_mut!(table.slots[current].context);
        let new = core::ptr::addr_of!(table.slots[next].context);
        (old, new, next_id, next_stack_top)
    };
    publish_thread_context(new_id, new_stack_top);
    KERNEL_QUANTUM.store(0, Ordering::Release);
    KERNEL_PREEMPT_PENDING.store(false, Ordering::Release);
    unsafe {
        aera_kernel_context_switch(old_context, new_context, 0);
    }
    // An Exited thread must never resume.
    halt_forever()
}

extern "C" fn kernel_thread_bootstrap() -> ! {
    if let Err(error) = restore_current_fpu_state() {
        crate::kprintln!("[KTHREAD] FATAL: initial FPU restore failed: {}", error);
        halt_forever();
    }
    let (entry, argument) = {
        let table = match lock_table() {
            Ok(value) => value,
            Err(error) => {
                crate::kprintln!("[KTHREAD] FATAL: {}", error);
                halt_forever();
            }
        };
        let slot = &table.slots[table.current];
        if slot.state != KernelThreadState::Running || slot.entry.is_none() {
            crate::kprintln!("[KTHREAD] FATAL: bootstrap has no Running entry");
            halt_forever();
        }
        (slot.entry.unwrap(), slot.argument)
    };
    entry(argument);
    exit_current()
}

extern "C" fn kernel_thread_return_trap() -> ! {
    crate::kprintln!("[KTHREAD] FATAL: kernel-thread bootstrap returned unexpectedly");
    halt_forever()
}

/// IRQ0 hook for CPL0 kernel workers. It is intentionally non-blocking with
/// respect to preemption: a guard/lock defers the switch until a later tick.
/// The context switch occurs on the interrupted worker's own supervisor stack.
pub(crate) fn on_timer_interrupt(
    frame: *mut crate::idt::ExceptionFrame,
) -> Result<bool, &'static str> {
    if frame.is_null() {
        return Err("Kernel timer dispatch received a null interrupt frame");
    }
    let (current_index, stack_start, stack_end) = {
        let table = lock_table()?;
        let current = table.current;
        (
            current,
            table.slots[current].stack.start(),
            table.slots[current].stack.top(),
        )
    };
    if current_index == 0 {
        return Ok(false); // boot/kernel context is not timer-preempted
    }
    // A same-CPL x86-64 IRQ frame consists of 15 saved GPRs, vector/error,
    // and the CPU's RIP/CS/RFLAGS (20 qwords). Never switch from an alternate
    // stack or a frame that does not belong to this worker's private stack.
    let frame_start = frame as usize;
    let frame_end = match frame_start.checked_add(20 * core::mem::size_of::<u64>()) {
        Some(value) => value,
        None => return Err("Kernel interrupt-frame address overflow"),
    };
    if frame_start < stack_start || frame_end > stack_end {
        return Ok(false);
    }

    let elapsed = KERNEL_QUANTUM
        .fetch_add(1, Ordering::Relaxed)
        .saturating_add(1);
    let quantum_done = elapsed >= KERNEL_QUANTUM_TICKS;
    if quantum_done {
        KERNEL_QUANTUM.store(0, Ordering::Relaxed);
    }
    if quantum_done {
        KERNEL_PREEMPT_PENDING.store(true, Ordering::Release);
    }
    if !KERNEL_PREEMPT_PENDING.load(Ordering::Acquire) {
        return Ok(false);
    }

    if preemption_deferred() || current_lock_rank() != 0 {
        KERNEL_TIMER_DEFERRED.fetch_add(1, Ordering::Relaxed);
        return Ok(false);
    }

    let caller_flags = read_rflags(); // IF is already clear in the IRQ gate.
    let transition = {
        let mut table = lock_table()?;
        let current = table.current;
        if current == 0 || table.slots[current].state != KernelThreadState::Running {
            KERNEL_PREEMPT_PENDING.store(false, Ordering::Release);
            return Ok(false);
        }
        let Some(next) = table.next_ready(current) else {
            return Ok(false);
        };
        let next_id = table.slots[next].id;
        let next_stack_top = context_stack_top(&table, next)?;
        table.slots[current].state = KernelThreadState::Ready;
        table.slots[next].state = KernelThreadState::Running;
        table.slots[next].dispatches = table.slots[next].dispatches.saturating_add(1);
        table.current = next;
        table.switches = table.switches.saturating_add(1);
        KERNEL_PREEMPT_PENDING.store(false, Ordering::Release);
        let old = core::ptr::addr_of_mut!(table.slots[current].context);
        let new = core::ptr::addr_of!(table.slots[next].context);
        (old, new, next_id, next_stack_top)
    };
    publish_thread_context(transition.2, transition.3);

    // Count at the dispatch point, not when this suspended ISR continuation
    // eventually resumes. A target cooperative/bootstrap context restores its
    // own XSTATE in yield_now/bootstrap; an ISR continuation restores below.
    KERNEL_TIMER_SWITCHES.fetch_add(1, Ordering::Relaxed);
    unsafe {
        aera_kernel_context_switch(transition.0, transition.1, caller_flags);
    }
    restore_current_fpu_state()?;
    Ok(true)
}

/// Wait for one kernel thread to exit. Exactly one joiner may claim a target;
/// the joiner owns the completion result until it reaps the target or exits.
/// Bootstrap may join an already-Exited thread, but cannot block waiting.
pub fn join(id: u64) -> Result<(), &'static str> {
    if id == BOOT_THREAD_ID {
        return Err("The bootstrap context cannot be joined");
    }
    let caller = current_thread_id()?;
    if caller == id {
        return Err("A kernel thread cannot join itself");
    }
    loop {
        let observed = THREAD_COMPLETION_QUEUE.sequence();
        // lock_table() is an IRQ-save lock and therefore clears IF while its
        // guard is held. Snapshot the caller's state before taking that lock;
        // inspecting IF inside the critical section would always report false.
        let interrupts_were_enabled = crate::sync::interrupts_enabled();
        let exited = {
            let mut table = lock_table()?;
            let Some(index) = table
                .slots
                .iter()
                .position(|slot| slot.id == id && slot.state != KernelThreadState::Empty)
            else {
                return Err("Kernel-thread ID is stale or unknown");
            };
            let slot = &mut table.slots[index];
            if slot.joined {
                return Err("Kernel thread has already been joined");
            }
            if slot.join_claimed && slot.joiner != caller {
                return Err("Kernel thread already has a joiner");
            }
            if slot.state == KernelThreadState::Exited {
                slot.join_claimed = true;
                slot.joiner = caller;
                slot.joined = true;
                true
            } else {
                if caller == BOOT_THREAD_ID {
                    return Err("Bootstrap context cannot block waiting for a kernel thread");
                }
                if !interrupts_were_enabled {
                    return Err("Kernel-thread join requires interrupts enabled");
                }
                slot.join_claimed = true;
                slot.joiner = caller;
                false
            }
        };
        if exited {
            return Ok(());
        }
        if let Err(error) = THREAD_COMPLETION_QUEUE.wait_event(observed) {
            // Release the single-joiner claim if the wait could not be parked.
            if let Ok(mut table) = lock_table() {
                if let Some(slot) = table
                    .slots
                    .iter_mut()
                    .find(|slot| slot.id == id && slot.state != KernelThreadState::Empty)
                {
                    if slot.join_claimed && slot.joiner == caller && !slot.joined {
                        slot.join_claimed = false;
                        slot.joiner = 0;
                    }
                }
            }
            return Err(error);
        }
    }
}

/// Reap a completed thread's slot. Its stack is retained until this call,
/// which can only be made by a different currently-running context. A live
/// join claim prevents another context from reclaiming the target's stack.
pub fn reap(id: u64) -> Result<(), &'static str> {
    if id == BOOT_THREAD_ID {
        return Err("The bootstrap context cannot be reaped");
    }
    let mut table = lock_table()?;
    let Some(index) = table
        .slots
        .iter()
        .position(|slot| slot.id == id && slot.state != KernelThreadState::Empty)
    else {
        return Err("Kernel-thread ID not found");
    };
    if index == table.current || table.slots[index].state != KernelThreadState::Exited {
        return Err("Only a non-current Exited kernel thread can be reaped");
    }
    if table.slots[index].join_claimed && !table.slots[index].joined {
        return Err("Cannot reap a kernel thread while its join is still pending");
    }
    let caller_id = table.slots[table.current].id;
    if table.slots[index].joined && table.slots[index].joiner != caller_id {
        return Err("Only the successful joiner may reap this joined kernel thread");
    }
    table.slots[index] = ThreadSlot::empty();
    Ok(())
}

pub fn active_workers() -> Result<usize, &'static str> {
    Ok(lock_table()?.active_workers())
}

/// Current kernel-thread identity. ID zero denotes the bootstrap context.
pub fn current_thread_id() -> Result<u64, &'static str> {
    let table = lock_table()?;
    let scheduler_id = table.slots[table.current].id;
    let cpu_id = crate::cpu::current_kernel_thread_id();
    if scheduler_id != cpu_id || crate::cpu::current_process_id() != 0 {
        return Err("CPU-local kernel-thread identity disagrees with the kernel scheduler");
    }
    Ok(cpu_id)
}

/// Track sleeping-mutex ownership so a worker cannot block or exit while
/// retaining a mutex. This is a per-thread count, not a spin-lock rank.
pub(crate) fn note_mutex_acquired() -> Result<(), &'static str> {
    let mut table = lock_table()?;
    let current = table.current;
    if current == 0 || table.slots[current].state != KernelThreadState::Running {
        return Err("Sleeping mutex acquisition requires a managed Running worker");
    }
    table.slots[current].held_mutexes = table.slots[current]
        .held_mutexes
        .checked_add(1)
        .ok_or("Sleeping mutex ownership count overflow")?;
    Ok(())
}

pub(crate) fn note_mutex_released() -> Result<(), &'static str> {
    let mut table = lock_table()?;
    let current = table.current;
    if current == 0 || table.slots[current].held_mutexes == 0 {
        return Err("Sleeping mutex ownership accounting underflow");
    }
    table.slots[current].held_mutexes -= 1;
    Ok(())
}

pub fn current_stack_bounds() -> Result<(usize, usize), &'static str> {
    let table = lock_table()?;
    let slot = &table.slots[table.current];
    if table.current == 0 {
        return Err("Bootstrap context uses the boot stack");
    }
    Ok((slot.stack.start(), slot.stack.top()))
}

pub fn switch_count() -> Result<u64, &'static str> {
    Ok(lock_table()?.switches)
}

pub fn dispatch_count(id: u64) -> Result<u64, &'static str> {
    let table = lock_table()?;
    table
        .slots
        .iter()
        .find(|slot| slot.id == id && slot.state != KernelThreadState::Empty)
        .map(|slot| slot.dispatches)
        .ok_or("Kernel-thread ID not found")
}

static WORKER_STEPS: [AtomicUsize; 2] = [const { AtomicUsize::new(0) }; 2];
static WORKER_RESUMES: [AtomicUsize; 2] = [const { AtomicUsize::new(0) }; 2];
static WORKER_STACK_START: [AtomicUsize; 2] = [const { AtomicUsize::new(0) }; 2];
static WORKER_STACK_END: [AtomicUsize; 2] = [const { AtomicUsize::new(0) }; 2];
static WORKER_FAILURES: AtomicUsize = AtomicUsize::new(0);

fn self_test_worker(argument: usize) {
    if argument >= 2 {
        WORKER_FAILURES.fetch_add(1, Ordering::AcqRel);
        exit_current();
    }
    let marker = 0xaea0_0000usize.wrapping_add(argument);
    let marker_ptr = &marker as *const usize;
    let marker_address = marker_ptr as usize;
    let (start, end) = match current_stack_bounds() {
        Ok(bounds) => bounds,
        Err(_) => {
            WORKER_FAILURES.fetch_add(1, Ordering::AcqRel);
            exit_current();
        }
    };
    WORKER_STACK_START[argument].store(start, Ordering::Release);
    WORKER_STACK_END[argument].store(end, Ordering::Release);
    if marker_address < start || marker_address >= end {
        WORKER_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
    let thread_id = match current_thread_id() {
        Ok(value) => value,
        Err(_) => {
            WORKER_FAILURES.fetch_add(1, Ordering::AcqRel);
            0
        }
    };
    if thread_id == 0 || crate::cpu::validate_execution_context(0, thread_id, end as u64).is_err() {
        WORKER_FAILURES.fetch_add(1, Ordering::AcqRel);
    }

    for _ in 0..TEST_STEPS {
        let before = unsafe { marker_ptr.read_volatile() };
        WORKER_STEPS[argument].fetch_add(1, Ordering::AcqRel);
        match yield_now() {
            Ok(true) => {}
            _ => {
                WORKER_FAILURES.fetch_add(1, Ordering::AcqRel);
                exit_current();
            }
        }
        let after = unsafe { marker_ptr.read_volatile() };
        if before != after || after != marker {
            WORKER_FAILURES.fetch_add(1, Ordering::AcqRel);
        }
        WORKER_RESUMES[argument].fetch_add(1, Ordering::AcqRel);
    }
}

static TIMER_TEST_PROGRESS: [core::sync::atomic::AtomicU64; 2] = [
    const { core::sync::atomic::AtomicU64::new(0) },
    const { core::sync::atomic::AtomicU64::new(0) },
];
static TIMER_TEST_FAILURES: core::sync::atomic::AtomicUsize =
    core::sync::atomic::AtomicUsize::new(0);

fn current_worker_context_valid() -> bool {
    let Ok(thread_id) = current_thread_id() else {
        return false;
    };
    let Ok((_, stack_end)) = current_stack_bounds() else {
        return false;
    };
    thread_id != BOOT_THREAD_ID
        && crate::cpu::validate_execution_context(0, thread_id, stack_end as u64).is_ok()
}

fn timer_preemption_worker(argument: usize) {
    if argument >= 2 {
        TIMER_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
        exit_current();
    }
    if !current_worker_context_valid() {
        TIMER_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
    if argument == 0 {
        let before = KERNEL_TIMER_SWITCHES.load(Ordering::Acquire);
        let guard = match crate::sync::preempt_disable() {
            Ok(value) => value,
            Err(_) => {
                TIMER_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
                exit_current();
            }
        };
        let deadline = crate::timer::ticks().saturating_add(8);
        while crate::timer::ticks() < deadline {
            TIMER_TEST_PROGRESS[0].fetch_add(1, Ordering::Relaxed);
            core::hint::spin_loop();
        }
        if KERNEL_TIMER_SWITCHES.load(Ordering::Acquire) != before {
            TIMER_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
        }
        drop(guard);
    }

    let mut input = [0u8; 32];
    let mut output = [0u8; 32];
    for (i, byte) in input.iter_mut().enumerate() {
        *byte = (i as u8)
            .wrapping_mul(17)
            .wrapping_add((argument as u8) ^ 0x5a);
    }
    let x87_value = if argument == 0 {
        1.234_567_89f64
    } else {
        -9.876_543_21f64
    };
    input[16..24].copy_from_slice(&x87_value.to_ne_bytes());
    // The assembly keeps x87 and XMM0 live over 16 HLT wakeups. This tests
    // each kernel thread's independent state while IRQ0 rotates other workers.
    unsafe {
        aera_kernel_sse_hlt_probe(input.as_ptr(), 16, output.as_mut_ptr());
    }
    if !current_worker_context_valid() {
        TIMER_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
    if output[..24] != input[..24] {
        TIMER_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
    if crate::fpu::avx_enabled() {
        output.fill(0);
        unsafe {
            aera_kernel_avx_hlt_probe(input.as_ptr(), 16, output.as_mut_ptr());
        }
        if !current_worker_context_valid() {
            TIMER_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
        }
        if output != input {
            TIMER_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
        }
    }
    TIMER_TEST_PROGRESS[argument].fetch_add(1, Ordering::Release);
}

/// Boot-time D22-C acceptance: timer rotation, guard deferral and per-thread
/// SSE/AVX preservation across real IRQ-driven context switches.
fn run_timer_preemption_test() -> Result<(), &'static str> {
    TIMER_TEST_PROGRESS[0].store(0, Ordering::Release);
    TIMER_TEST_PROGRESS[1].store(0, Ordering::Release);
    TIMER_TEST_FAILURES.store(0, Ordering::Release);
    KERNEL_QUANTUM.store(0, Ordering::Release);
    KERNEL_PREEMPT_PENDING.store(false, Ordering::Release);
    let switches_before = KERNEL_TIMER_SWITCHES.load(Ordering::Acquire);
    let deferred_before = KERNEL_TIMER_DEFERRED.load(Ordering::Acquire);
    let first = spawn(timer_preemption_worker, 0)?;
    let second = spawn(timer_preemption_worker, 1)?;
    let mut yields = 0usize;
    while active_workers()? != 0 {
        if yields >= 128 {
            return Err("Timer-preemption test exceeded its bounded bootstrap yield budget");
        }
        if !yield_now()? {
            return Err("Timer-preemption workers had no Ready context");
        }
        yields += 1;
    }
    let switches = KERNEL_TIMER_SWITCHES
        .load(Ordering::Acquire)
        .saturating_sub(switches_before);
    let deferred = KERNEL_TIMER_DEFERRED
        .load(Ordering::Acquire)
        .saturating_sub(deferred_before);
    let first_dispatches = dispatch_count(first)?;
    let second_dispatches = dispatch_count(second)?;
    if TIMER_TEST_FAILURES.load(Ordering::Acquire) != 0
        || TIMER_TEST_PROGRESS[0].load(Ordering::Acquire) == 0
        || TIMER_TEST_PROGRESS[1].load(Ordering::Acquire) == 0
        || switches < 2
        || first_dispatches < 2
        || second_dispatches < 2
        || deferred == 0
    {
        return Err("Kernel timer preemption, guard deferral, or per-thread XSTATE test failed");
    }
    reap(first)?;
    reap(second)?;
    if active_workers()? != 0 {
        return Err("Timer-preemption test did not restore the empty thread-table baseline");
    }
    crate::kprintln!(
        "[KTHREAD] PASS: CPL0 timer preemption, deferred PreemptGuard handling, and per-thread x87/SSE{} preservation verified ({} timer switches, {} deferred ticks).",
        if crate::fpu::avx_enabled() { "/AVX" } else { "" }, switches, deferred
    );
    Ok(())
}

static EVENT_TEST_QUEUE: KernelWaitQueue = KernelWaitQueue::new();
static EVENT_TEST_DONE: AtomicUsize = AtomicUsize::new(0);
static EVENT_TEST_FAILURES: AtomicUsize = AtomicUsize::new(0);
static EVENT_TEST_SLEEP_DONE: AtomicUsize = AtomicUsize::new(0);

fn event_waiter_worker(_argument: usize) {
    let observed = EVENT_TEST_QUEUE.sequence();
    match EVENT_TEST_QUEUE.wait_event(observed) {
        Ok(true) => {
            EVENT_TEST_DONE.store(1, Ordering::Release);
        }
        _ => {
            EVENT_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
        }
    }
}

fn event_signaller_worker(waiter_id: usize) {
    let mut budget = 1_000_000usize;
    while EVENT_TEST_QUEUE.blocked_count().unwrap_or(0) == 0 && budget != 0 {
        core::hint::spin_loop();
        budget -= 1;
    }
    if budget == 0 || reap(waiter_id as u64).is_ok() {
        EVENT_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
    match EVENT_TEST_QUEUE.wake_all() {
        Ok(1) => {}
        _ => {
            EVENT_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
        }
    }
    // A duplicate wake must not enqueue or count the same waiter twice.
    match EVENT_TEST_QUEUE.wake_all() {
        Ok(0) => {}
        _ => {
            EVENT_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
        }
    }
}

fn timed_sleeper_worker(_argument: usize) {
    if sleep_ticks(3).is_err() {
        EVENT_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
    EVENT_TEST_SLEEP_DONE.store(1, Ordering::Release);
}

fn timed_sleep_observer_worker(_argument: usize) {
    let mut budget = 2_000_000usize;
    while EVENT_TEST_SLEEP_DONE.load(Ordering::Acquire) == 0 && budget != 0 {
        unsafe {
            asm!("hlt", options(nomem, nostack));
        }
        budget -= 1;
    }
    if budget == 0 || EVENT_TEST_SLEEP_DONE.load(Ordering::Acquire) == 0 {
        EVENT_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
}

fn run_blocking_tests() -> Result<(), &'static str> {
    EVENT_TEST_DONE.store(0, Ordering::Release);
    EVENT_TEST_FAILURES.store(0, Ordering::Release);
    EVENT_TEST_SLEEP_DONE.store(0, Ordering::Release);

    // Event-before-wait: the changed sequence must prevent sleeping.
    let stale = EVENT_TEST_QUEUE.sequence();
    if EVENT_TEST_QUEUE.wake_all()? != 0 || EVENT_TEST_QUEUE.wait_event(stale)? {
        return Err("Wait queue failed its event-before-wait lost-wakeup check");
    }

    let waiter = spawn(event_waiter_worker, 0)?;
    let signaller = spawn(event_signaller_worker, waiter as usize)?;
    let mut yields = 0usize;
    while active_workers()? != 0 {
        if yields >= 64 || !yield_now()? {
            return Err("Wait-queue test stalled before all workers completed");
        }
        yields += 1;
    }
    if EVENT_TEST_DONE.load(Ordering::Acquire) != 1
        || EVENT_TEST_FAILURES.load(Ordering::Acquire) != 0
    {
        return Err("Wait-queue wake, duplicate-wakeup, or blocked-reap test failed");
    }
    reap(waiter)?;
    reap(signaller)?;

    // A timer-driven sleeper and an independent observer prove that a blocked
    // worker is not spinning and is made Ready by the IRQ0 deadline scan.
    EVENT_TEST_SLEEP_DONE.store(0, Ordering::Release);
    let sleeper = spawn(timed_sleeper_worker, 0)?;
    let observer = spawn(timed_sleep_observer_worker, 0)?;
    yields = 0;
    while active_workers()? != 0 {
        if yields >= 64 || !yield_now()? {
            return Err("Timed kernel-thread sleep test stalled");
        }
        yields += 1;
    }
    if EVENT_TEST_SLEEP_DONE.load(Ordering::Acquire) != 1
        || EVENT_TEST_FAILURES.load(Ordering::Acquire) != 0
    {
        return Err("Timer-driven kernel-thread sleep/wakeup test failed");
    }
    reap(sleeper)?;
    reap(observer)?;
    if active_workers()? != 0 {
        return Err("Blocking tests did not restore the empty worker-table baseline");
    }
    crate::kprintln!("[KTHREAD] PASS: Sequence wait queues, lost/duplicate-wakeup protection, blocked-thread teardown rejection, and PIT deadline sleep/wakeup verified.");
    Ok(())
}

static JOIN_TEST_SUCCESS: AtomicUsize = AtomicUsize::new(0);
static JOIN_TEST_REJECTED: AtomicUsize = AtomicUsize::new(0);
static JOIN_TEST_FAILURES: AtomicUsize = AtomicUsize::new(0);
static JOIN_TARGET_GATE: KernelWaitQueue = KernelWaitQueue::new();

fn join_target_worker(_: usize) {
    // Hold the target in a known Blocked state until the bootstrap context has
    // observed that one joiner owns the claim and the competing joiner was
    // rejected. This makes the competing-join test independent of PIT timing.
    let observed = JOIN_TARGET_GATE.sequence();
    if JOIN_TARGET_GATE.wait_event(observed).is_err() {
        JOIN_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
}

fn joiner_worker(target_id: usize) {
    let self_id = match current_thread_id() {
        Ok(value) => value,
        Err(_) => {
            JOIN_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
            return;
        }
    };
    if join(self_id).is_err() {
        JOIN_TEST_REJECTED.fetch_add(1, Ordering::AcqRel);
    } else {
        JOIN_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
    match join(target_id as u64) {
        Ok(()) => {
            JOIN_TEST_SUCCESS.fetch_add(1, Ordering::AcqRel);
            if reap(target_id as u64).is_err() || join(target_id as u64).is_ok() {
                JOIN_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
            }
        }
        Err(error) => {
            crate::kprintln!(
                "[KTHREAD] JOIN DIAG: worker {} could not join target {}: {}",
                self_id,
                target_id,
                error,
            );
            JOIN_TEST_REJECTED.fetch_add(1, Ordering::AcqRel);
            if reap(target_id as u64).is_ok() {
                JOIN_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
            }
        }
    }
}

fn run_join_tests() -> Result<(), &'static str> {
    JOIN_TEST_SUCCESS.store(0, Ordering::Release);
    JOIN_TEST_REJECTED.store(0, Ordering::Release);
    JOIN_TEST_FAILURES.store(0, Ordering::Release);
    // spawn() publishes each slot as Ready immediately. The scheduler uses
    // a fixed-table run scan (ThreadTable::next_ready), not a separate queue.
    // Yield after each spawn so this test stages target -> first claimant ->
    // competing claimant explicitly, rather than relying on a batch of newly
    // Ready workers and timer-preemption order.
    let target = spawn(join_target_worker, 0)?;
    if !yield_now()? {
        return Err("New join target was not dispatched after spawn");
    }
    if JOIN_TARGET_GATE.blocked_count()? != 1 {
        crate::kprintln!(
            "[KTHREAD] JOIN DIAG: target failed to park after spawn/yield; target_waiters={}, active_workers={}",
            JOIN_TARGET_GATE.blocked_count()?, active_workers()?,
        );
        return Err("Join target did not enter its gate wait");
    }

    let first_joiner = spawn(joiner_worker, target as usize)?;
    if !yield_now()? {
        return Err("First joiner was not dispatched after spawn");
    }
    if THREAD_COMPLETION_QUEUE.blocked_count()? != 1 {
        crate::kprintln!(
            "[KTHREAD] JOIN DIAG: first joiner did not block on completion; target_waiters={}, completion_waiters={}, rejected={}, failures={}",
            JOIN_TARGET_GATE.blocked_count()?, THREAD_COMPLETION_QUEUE.blocked_count()?,
            JOIN_TEST_REJECTED.load(Ordering::Acquire), JOIN_TEST_FAILURES.load(Ordering::Acquire),
        );
        return Err("First joiner did not wait for target completion");
    }

    let second_joiner = spawn(joiner_worker, target as usize)?;
    if !yield_now()? {
        return Err("Competing joiner was not dispatched after spawn");
    }
    // The competing worker exits and publishes a completion event, waking
    // the first joiner spuriously. Give it one dispatch to recheck the target
    // predicate and park again before inspecting the final setup state.
    if !yield_now()? {
        return Err("First joiner was not rescheduled after competing claimant exit");
    }

    let mut setup_yields = 0usize;
    while !(JOIN_TARGET_GATE.blocked_count()? == 1
        && THREAD_COMPLETION_QUEUE.blocked_count()? == 1
        && JOIN_TEST_REJECTED.load(Ordering::Acquire) == 3)
    {
        if setup_yields >= 32 {
            crate::kprintln!(
                "[KTHREAD] JOIN DIAG: setup budget exhausted; target_waiters={}, completion_waiters={}, success={}, rejected={}, failures={}, active_workers={}, current={}",
                JOIN_TARGET_GATE.blocked_count()?,
                THREAD_COMPLETION_QUEUE.blocked_count()?,
                JOIN_TEST_SUCCESS.load(Ordering::Acquire),
                JOIN_TEST_REJECTED.load(Ordering::Acquire),
                JOIN_TEST_FAILURES.load(Ordering::Acquire),
                active_workers()?,
                current_thread_id()?,
            );
            return Err("Thread-join competing-claim setup stalled");
        }
        if !yield_now()? {
            crate::kprintln!(
                "[KTHREAD] JOIN DIAG: no Ready peer during setup; target_waiters={}, completion_waiters={}, success={}, rejected={}, failures={}, active_workers={}, current={}",
                JOIN_TARGET_GATE.blocked_count()?,
                THREAD_COMPLETION_QUEUE.blocked_count()?,
                JOIN_TEST_SUCCESS.load(Ordering::Acquire),
                JOIN_TEST_REJECTED.load(Ordering::Acquire),
                JOIN_TEST_FAILURES.load(Ordering::Acquire),
                active_workers()?,
                current_thread_id()?,
            );
            return Err("Thread-join competing-claim setup stalled");
        }
        setup_yields += 1;
    }
    if JOIN_TEST_SUCCESS.load(Ordering::Acquire) != 0
        || JOIN_TEST_FAILURES.load(Ordering::Acquire) != 0
    {
        crate::kprintln!(
            "[KTHREAD] JOIN DIAG: target_waiters={}, completion_waiters={}, success={}, rejected={}, failures={}",
            JOIN_TARGET_GATE.blocked_count()?,
            THREAD_COMPLETION_QUEUE.blocked_count()?,
            JOIN_TEST_SUCCESS.load(Ordering::Acquire),
            JOIN_TEST_REJECTED.load(Ordering::Acquire),
            JOIN_TEST_FAILURES.load(Ordering::Acquire),
        );
        return Err("Thread-join competing-claim setup failed");
    }

    if JOIN_TARGET_GATE.wake_all()? != 1 {
        return Err("Thread-join target gate did not release exactly one worker");
    }
    let mut yields = 0usize;
    while active_workers()? != 0 {
        if yields >= 128 || !yield_now()? {
            return Err("Thread-join test stalled waiting for completion");
        }
        yields += 1;
    }
    let success = JOIN_TEST_SUCCESS.load(Ordering::Acquire);
    let rejected = JOIN_TEST_REJECTED.load(Ordering::Acquire);
    let failures = JOIN_TEST_FAILURES.load(Ordering::Acquire);
    if success != 1
        || rejected != 3
        || failures != 0
        || join(target).is_ok()
        || reap(target).is_ok()
    {
        crate::kprintln!(
            "[KTHREAD] JOIN DIAG: target={}, success={}, rejected={}, failures={}, target_join_stale={}, target_reap_stale={}",
            target, success, rejected, failures,
            join(target).is_ok(), reap(target).is_ok(),
        );
        return Err("Thread join, single-joiner, self-join, stale-ID, or safe-reap checks failed");
    }
    reap(first_joiner)?;
    reap(second_joiner)?;
    if active_workers()? != 0 {
        return Err("Thread-join test did not restore the worker-table baseline");
    }
    crate::kprintln!("[KTHREAD] PASS: Completion wait, single-joiner ownership, self-join rejection, stale-ID rejection, and post-join safe reaping verified.");
    Ok(())
}

/// Boot-time D22-B/C acceptance: cooperative lifecycle followed by D22-C
/// timer rotation and per-thread extended-state validation.
/// context save/restore, return-to-bootstrap, and safe slot reclamation.
pub fn self_test() -> Result<(), &'static str> {
    for counter in &WORKER_STEPS {
        counter.store(0, Ordering::Release);
    }
    for counter in &WORKER_RESUMES {
        counter.store(0, Ordering::Release);
    }
    for counter in &WORKER_STACK_START {
        counter.store(0, Ordering::Release);
    }
    for counter in &WORKER_STACK_END {
        counter.store(0, Ordering::Release);
    }
    WORKER_FAILURES.store(0, Ordering::Release);

    // Report switches attributable to this invocation, not the lifetime
    // cumulative table counter. This keeps the acceptance output correct if
    // the self-test is deliberately rerun during future diagnostics.
    let switches_before = switch_count()?;
    let first = spawn(self_test_worker, 0)?;
    let second = match spawn(self_test_worker, 1) {
        Ok(id) => id,
        Err(error) => return Err(error),
    };

    let mut yields = 0usize;
    while active_workers()? != 0 {
        if yields >= 32 {
            return Err("Kernel-thread self-test exceeded its bounded yield budget");
        }
        if !yield_now()? {
            return Err("Active kernel workers had no Ready peer to yield to");
        }
        yields += 1;
    }

    let starts = [
        WORKER_STACK_START[0].load(Ordering::Acquire),
        WORKER_STACK_START[1].load(Ordering::Acquire),
    ];
    let ends = [
        WORKER_STACK_END[0].load(Ordering::Acquire),
        WORKER_STACK_END[1].load(Ordering::Acquire),
    ];
    if WORKER_FAILURES.load(Ordering::Acquire) != 0
        || WORKER_STEPS[0].load(Ordering::Acquire) != TEST_STEPS
        || WORKER_STEPS[1].load(Ordering::Acquire) != TEST_STEPS
        || WORKER_RESUMES[0].load(Ordering::Acquire) != TEST_STEPS
        || WORKER_RESUMES[1].load(Ordering::Acquire) != TEST_STEPS
        || starts[0] == 0
        || starts[1] == 0
        || ends[0].checked_sub(starts[0]) != Some(KERNEL_THREAD_STACK_SIZE)
        || ends[1].checked_sub(starts[1]) != Some(KERNEL_THREAD_STACK_SIZE)
        || (starts[0] < ends[1] && starts[1] < ends[0])
    {
        return Err("Kernel-thread stack/context/lifecycle acceptance checks failed");
    }

    let first_dispatches = dispatch_count(first)?;
    let second_dispatches = dispatch_count(second)?;
    let context_switches = switch_count()?.saturating_sub(switches_before);
    if first_dispatches < 4 || second_dispatches < 4 || context_switches < 8 {
        return Err("Kernel threads did not each resume across all cooperative yields");
    }
    reap(first)?;
    reap(second)?;
    if active_workers()? != 0 {
        return Err("Kernel-thread table did not return to its empty baseline");
    }
    let bootstrap_top = BOOTSTRAP_STACK_TOP.load(Ordering::Acquire);
    if current_thread_id()? != BOOT_THREAD_ID
        || crate::cpu::validate_execution_context(0, BOOT_THREAD_ID, bootstrap_top).is_err()
    {
        return Err("Bootstrap execution owner or RSP0 was not restored after worker completion");
    }

    crate::kprintln!(
        "[KTHREAD] PASS: Two independent 16 KiB stacks, saved callee context, cooperative yield/resume, thread return and safe reaping verified ({} bootstrap yields, {} total switches).",
        yields, context_switches
    );
    run_timer_preemption_test()?;
    run_blocking_tests()?;
    crate::kernel_sync::self_test()?;
    run_join_tests()?;
    Ok(())
}
