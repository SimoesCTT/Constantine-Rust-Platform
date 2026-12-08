//! D26 per-CPU cooperative kernel-work scheduler.
//!
//! Each participating AP owns an independent bounded FIFO run queue. Work items carry
//! an affinity mask and an owning CPU. Queued work may be migrated atomically
//! between eligible queues; running work is never migrated. AP idle contexts
//! drain only their local queue after returning from the scheduler IPI.
//!
//! This is deliberately a bounded run-to-completion kernel-work scheduler.
//! The legacy kernel-thread context table and Ring-3 process scheduler remain
//! BSP-only until their saved contexts, FPU ownership and blocking state are
//! converted to per-CPU ownership in a later milestone.

use crate::cpu;
use crate::sync::IrqSpinLock;
use core::arch::asm;
use core::sync::atomic::{AtomicBool, AtomicU64, Ordering};

pub const MAX_SCHEDULED_WORK: usize = 32;
pub const AP_CPU_MASK: u64 = ((1u64 << cpu::MAX_CPUS) - 1) & !1u64;
const FREE: u8 = 0;
const QUEUED: u8 = 1;
const RUNNING: u8 = 2;
const COMPLETE: u8 = 3;
const FAILED: u8 = 4;
const D26_TIMEOUT_SPINS: usize = 20_000_000;
const D26_PROGRESS_INTERVAL: usize = 2_000_000;

pub type WorkEntry = fn(usize);

#[derive(Clone, Copy)]
struct WorkItem {
    id: u64,
    state: u8,
    owner_cpu: u8,
    affinity: u64,
    entry: Option<WorkEntry>,
    argument: usize,
}

impl WorkItem {
    const fn empty() -> Self {
        Self {
            id: 0,
            state: FREE,
            owner_cpu: u8::MAX,
            affinity: 0,
            entry: None,
            argument: 0,
        }
    }
}

#[derive(Clone, Copy)]
struct RunQueue {
    items: [u8; MAX_SCHEDULED_WORK],
    len: usize,
    dispatches: u64,
    migrations_in: u64,
    migrations_out: u64,
}

impl RunQueue {
    const fn new() -> Self {
        Self {
            items: [u8::MAX; MAX_SCHEDULED_WORK],
            len: 0,
            dispatches: 0,
            migrations_in: 0,
            migrations_out: 0,
        }
    }
    fn push(&mut self, slot: u8) -> Result<(), &'static str> {
        if self.len == MAX_SCHEDULED_WORK {
            return Err("Per-CPU run queue is full");
        }
        self.items[self.len] = slot;
        self.len += 1;
        Ok(())
    }
    fn remove(&mut self, slot: u8) -> bool {
        let Some(position) = self.items[..self.len]
            .iter()
            .position(|value| *value == slot)
        else {
            return false;
        };
        for index in position..self.len - 1 {
            self.items[index] = self.items[index + 1];
        }
        self.len -= 1;
        self.items[self.len] = u8::MAX;
        true
    }
    fn pop(&mut self) -> Option<u8> {
        if self.len == 0 {
            return None;
        }
        let slot = self.items[0];
        for index in 0..self.len - 1 {
            self.items[index] = self.items[index + 1];
        }
        self.len -= 1;
        self.items[self.len] = u8::MAX;
        Some(slot)
    }
}

struct SchedulerState {
    items: [WorkItem; MAX_SCHEDULED_WORK],
    queues: [RunQueue; cpu::MAX_CPUS],
    next_id: u64,
}

impl SchedulerState {
    const fn new() -> Self {
        Self {
            items: [WorkItem::empty(); MAX_SCHEDULED_WORK],
            queues: [const { RunQueue::new() }; cpu::MAX_CPUS],
            next_id: 1,
        }
    }
}

// One short metadata lock serializes cross-queue migration and slot ownership.
// Work executes after releasing it; no callback runs while a scheduler lock is held.
static STATE: IrqSpinLock<SchedulerState> = IrqSpinLock::new(SchedulerState::new(), 25);
static EXECUTION_FAILURES: AtomicU64 = AtomicU64::new(0);
static COMPLETED_TOTAL: AtomicU64 = AtomicU64::new(0);
static WAKE_IPI_ACKS: [AtomicU64; cpu::MAX_CPUS] = [const { AtomicU64::new(0) }; cpu::MAX_CPUS];
static WAKE_IPI_UNEXPECTED: AtomicU64 = AtomicU64::new(0);
// Every AP-side dispatch rejection is surfaced to the BSP acceptance probe.
// Previously the idle loop discarded these errors, leaving the BSP to spin
// forever waiting for work that the AP had silently refused to execute.
static DISPATCH_ERRORS: [AtomicU64; cpu::MAX_CPUS] = [const { AtomicU64::new(0) }; cpu::MAX_CPUS];
static DISPATCH_ERROR_CODE: [AtomicU64; cpu::MAX_CPUS] =
    [const { AtomicU64::new(0) }; cpu::MAX_CPUS];
static SCHEDULER_ACTIVE: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);

#[inline]
fn read_rflags() -> u64 {
    let flags: u64;
    unsafe {
        asm!("pushfq", "pop {}", out(reg) flags, options(preserves_flags));
    }
    flags
}

#[inline]
fn restore_interrupts(flags: u64) {
    unsafe {
        if flags & (1 << 9) != 0 {
            asm!("sti", options(nomem, nostack));
        } else {
            asm!("cli", options(nomem, nostack));
        }
    }
}

fn validate_ap_cpu(index: usize) -> Result<(), &'static str> {
    if index == 0 || index >= cpu::MAX_CPUS {
        return Err("D26 target must be a supported AP logical CPU");
    }
    if cpu::lifecycle(index) != Some(cpu::CpuLifecycle::Online) {
        return Err("D26 target AP is not Online");
    }
    Ok(())
}

/// Enqueue one bounded kernel-work item on an eligible online CPU.
pub fn enqueue(
    target_cpu: usize,
    affinity: u64,
    entry: WorkEntry,
    argument: usize,
) -> Result<u64, &'static str> {
    validate_ap_cpu(target_cpu)?;
    if affinity == 0 || affinity & !AP_CPU_MASK != 0 || affinity & (1u64 << target_cpu) == 0 {
        return Err("Work affinity does not include its selected CPU or contains invalid bits");
    }
    let mut state = STATE.lock_irqsave()?;
    // Check the destination queue before the global item table. This keeps the
    // queue-full rejection observable even when its 32 entries also consume
    // every global slot; D27 exercises both capacity boundaries independently.
    if state.queues[target_cpu].len == MAX_SCHEDULED_WORK {
        return Err("Per-CPU run queue is full");
    }
    let slot = state
        .items
        .iter()
        .position(|item| item.state == FREE || item.state == COMPLETE || item.state == FAILED)
        .ok_or("Per-CPU scheduler work-item table is full")?;
    let id = state.next_id;
    let next_id = id
        .checked_add(1)
        .ok_or("Scheduler work ID space exhausted")?;
    state.queues[target_cpu].push(slot as u8)?;
    state.next_id = next_id;
    state.items[slot] = WorkItem {
        id,
        state: QUEUED,
        owner_cpu: target_cpu as u8,
        affinity,
        entry: Some(entry),
        argument,
    };
    Ok(id)
}

/// Wake an Online CPU after publishing one or more local queue entries.
/// The caller must be the BSP and must not be in interrupt context. Queue
/// publication must precede this IPI so the target observes the work on wake.
pub fn wake_cpu(target_cpu: usize) -> Result<(), &'static str> {
    if cpu::current().logical_id() != Some(0) || cpu::interrupt_depth() != 0 {
        return Err("Scheduler wake must be submitted by the BSP outside interrupt context");
    }
    validate_ap_cpu(target_cpu)?;
    let apic_id = cpu::by_index(target_cpu)
        .and_then(|entry| entry.apic_id())
        .ok_or("Scheduler wake target has no APIC identity")?;
    crate::apic::send_fixed_ipi(apic_id, crate::apic::SMP_D26_SCHEDULER_IPI_VECTOR)
}

/// Mark this CPU asleep after its local queue has been observed empty.
/// The caller keeps interrupts disabled until the following STI;HLT instruction,
/// closing the queue-check-to-sleep lost-wakeup window.
pub fn prepare_idle_sleep(logical_id: usize) -> bool {
    if cpu::current().logical_id() != Some(logical_id as u32) || cpu::interrupt_depth() != 0 {
        return false;
    }
    cpu::mark_idle_sleeping();
    true
}

/// Move a queued item to another online CPU if its affinity permits it.
/// Running, completed and failed work cannot be migrated.
pub fn migrate(id: u64, destination_cpu: usize) -> Result<(), &'static str> {
    validate_ap_cpu(destination_cpu)?;
    let mut state = STATE.lock_irqsave()?;
    let slot = state
        .items
        .iter()
        .position(|item| item.id == id && item.state != FREE)
        .ok_or("Scheduler migration target does not exist")?;
    let source = state.items[slot].owner_cpu as usize;
    if source == 0 || source >= cpu::MAX_CPUS {
        return Err("Queued item has an invalid AP owner");
    }
    if state.items[slot].state != QUEUED {
        return Err("Only queued work may be migrated");
    }
    if source == destination_cpu {
        return Err("Scheduler migration source equals destination");
    }
    if state.items[slot].affinity & (1u64 << destination_cpu) == 0 {
        return Err("Destination CPU is excluded by work affinity");
    }
    if state.queues[destination_cpu].len == MAX_SCHEDULED_WORK {
        return Err("Destination per-CPU run queue is full");
    }
    if !state.queues[source].remove(slot as u8) {
        return Err("Source run queue does not contain its queued work item");
    }
    state.queues[destination_cpu].push(slot as u8)?;
    state.queues[source].migrations_out = state.queues[source].migrations_out.saturating_add(1);
    state.queues[destination_cpu].migrations_in = state.queues[destination_cpu]
        .migrations_in
        .saturating_add(1);
    state.items[slot].owner_cpu = destination_cpu as u8;
    Ok(())
}

/// Execute at most one item from the calling CPU's own run queue.
/// The callback runs without the scheduler lock, with interrupts enabled, and
/// after the AP idle loop has closed the queue-check-to-HLT lost-wakeup window.
fn run_one_inner(logical_id: usize) -> Result<bool, &'static str> {
    if !SCHEDULER_ACTIVE.load(Ordering::Acquire) {
        return Ok(false);
    }
    let local = cpu::current();
    if local.logical_id() != Some(logical_id as u32) || cpu::interrupt_depth() != 0 {
        return Err(
            "Scheduler dispatch is not running on its owning CPU outside interrupt context",
        );
    }
    validate_ap_cpu(logical_id)?;
    let (stack_start, stack_end) =
        cpu::idle_stack_bounds_for(logical_id).ok_or("Scheduler CPU has no private idle stack")?;
    let flags = read_rflags();
    unsafe {
        asm!("cli", options(nomem, nostack));
    }
    let selected = {
        let mut state = match STATE.lock_irqsave() {
            Ok(guard) => guard,
            Err(error) => {
                restore_interrupts(flags);
                return Err(error);
            }
        };
        let Some(slot) = state.queues[logical_id].pop() else {
            drop(state);
            restore_interrupts(flags);
            return Ok(false);
        };
        let valid = {
            let item = &state.items[slot as usize];
            item.state == QUEUED
                && item.owner_cpu as usize == logical_id
                && item.affinity & (1u64 << logical_id) != 0
                && item.entry.is_some()
        };
        if !valid {
            state.items[slot as usize].state = FAILED;
            drop(state);
            restore_interrupts(flags);
            return Err("Per-CPU run queue contained an invalid or ineligible item");
        }
        let payload = {
            let item = &mut state.items[slot as usize];
            item.state = RUNNING;
            (item.id, item.entry.unwrap(), item.argument)
        };
        state.queues[logical_id].dispatches = state.queues[logical_id].dispatches.saturating_add(1);
        (slot as usize, payload.0, payload.1, payload.2)
    };
    // The scheduler lock has been dropped. Capture stack bounds at callback entry.
    restore_interrupts(flags);
    let rsp: u64;
    unsafe {
        asm!("mov {}, rsp", out(reg) rsp, options(nomem, nostack, preserves_flags));
    }
    if rsp < stack_start || rsp >= stack_end || !cpu::idle_stack_guards_valid_for(logical_id) {
        let mut state = match STATE.lock_irqsave() {
            Ok(guard) => guard,
            Err(error) => {
                restore_interrupts(flags);
                return Err(error);
            }
        };
        state.items[selected.0].state = FAILED;
        drop(state);
        restore_interrupts(flags);
        return Err("Scheduled work escaped its owner's private guarded idle stack");
    }
    // Work callbacks are bounded and non-blocking, but may receive the normal
    // per-CPU fixed IPIs while running. The caller's IF state is restored below.
    unsafe {
        asm!("sti", options(nomem, nostack));
    }
    (selected.2)(selected.3);
    unsafe {
        asm!("cli", options(nomem, nostack));
    }
    {
        let mut state = match STATE.lock_irqsave() {
            Ok(guard) => guard,
            Err(error) => {
                restore_interrupts(flags);
                return Err(error);
            }
        };
        let ownership_valid = {
            let item = &state.items[selected.0];
            item.id == selected.1 && item.state == RUNNING && item.owner_cpu as usize == logical_id
        };
        if !ownership_valid {
            state.items[selected.0].state = FAILED;
            drop(state);
            restore_interrupts(flags);
            return Err("Scheduled work ownership changed while callback was executing");
        }
        state.items[selected.0].state = COMPLETE;
        COMPLETED_TOTAL.fetch_add(1, Ordering::Release);
    }
    restore_interrupts(flags);
    Ok(true)
}

/// Execute one local item and publish every rejection to the BSP. In D26's
/// original implementation the AP idle loop ignored `Err`, while several
/// early validation paths did not increment `EXECUTION_FAILURES`; the BSP
/// consequently waited until its very large timeout without learning that an
/// AP had declined dispatch. Keep the fast path unchanged, but make failure
/// accounting complete and CPU-specific.
pub fn run_one(logical_id: usize) -> Result<bool, &'static str> {
    let result = run_one_inner(logical_id);
    if let Err(error) = result {
        if logical_id < cpu::MAX_CPUS {
            DISPATCH_ERRORS[logical_id].fetch_add(1, Ordering::AcqRel);
            let code = match error {
                "Scheduler dispatch is not running on its owning CPU outside interrupt context" => {
                    1
                }
                "D26 target must be a supported AP logical CPU" => 2,
                "D26 target AP is not Online" => 3,
                "Scheduler CPU has no private idle stack" => 4,
                "Per-CPU run queue contained an invalid or ineligible item" => 5,
                "Scheduled work escaped its owner's private guarded idle stack" => 6,
                "Scheduled work ownership changed while callback was executing" => 7,
                "Lock-order violation: nested lock rank must increase" => 8,
                _ => 255,
            };
            DISPATCH_ERROR_CODE[logical_id].store(code, Ordering::Release);
        }
        EXECUTION_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
    result
}

/// IPI-side receipt only. Queue operations and callbacks are deferred until ISR return.
pub fn handle_wakeup_interrupt() {
    let local = cpu::current();
    let id = local.logical_id().map(|value| value as usize);
    let apic_id = core::arch::x86_64::__cpuid(1).ebx >> 24;
    let valid = match id {
        Some(index) if index > 0 && index < cpu::MAX_CPUS => {
            cpu::lifecycle(index) == Some(cpu::CpuLifecycle::Online)
                && local.apic_id() == Some(apic_id)
        }
        _ => false,
    };
    crate::apic::eoi();
    if valid {
        WAKE_IPI_ACKS[id.unwrap()].fetch_add(1, Ordering::Release);
    } else {
        WAKE_IPI_UNEXPECTED.fetch_add(1, Ordering::AcqRel);
    }
}

#[derive(Clone, Copy, Debug)]
pub struct QueueSnapshot {
    pub queued: usize,
    pub dispatches: u64,
    pub migrations_in: u64,
    pub migrations_out: u64,
}

pub fn queue_snapshot(index: usize) -> Result<QueueSnapshot, &'static str> {
    if index >= cpu::MAX_CPUS {
        return Err("Scheduler snapshot CPU index is out of range");
    }
    let state = STATE.lock_irqsave()?;
    let queue = state.queues[index];
    Ok(QueueSnapshot {
        queued: queue.len,
        dispatches: queue.dispatches,
        migrations_in: queue.migrations_in,
        migrations_out: queue.migrations_out,
    })
}

pub fn item_complete(id: u64) -> Result<bool, &'static str> {
    let state = STATE.lock_irqsave()?;
    let item = state
        .items
        .iter()
        .find(|item| item.id == id)
        .ok_or("Scheduler work ID is unknown")?;
    Ok(item.state == COMPLETE)
}

pub fn wake_ack_count(index: usize) -> u64 {
    WAKE_IPI_ACKS
        .get(index)
        .map(|v| v.load(Ordering::Acquire))
        .unwrap_or(0)
}
pub fn unexpected_wake_count() -> u64 {
    WAKE_IPI_UNEXPECTED.load(Ordering::Acquire)
}
pub fn execution_failures() -> u64 {
    EXECUTION_FAILURES.load(Ordering::Acquire)
}
pub fn completed_total() -> u64 {
    COMPLETED_TOTAL.load(Ordering::Acquire)
}
pub fn dispatch_error_count(index: usize) -> u64 {
    DISPATCH_ERRORS
        .get(index)
        .map(|v| v.load(Ordering::Acquire))
        .unwrap_or(0)
}
pub fn dispatch_error_code(index: usize) -> u64 {
    DISPATCH_ERROR_CODE
        .get(index)
        .map(|v| v.load(Ordering::Acquire))
        .unwrap_or(0)
}

// D26 deterministic callback probes: expected CPU is indexed by probe ID.
static PROBE_EXPECTED_CPU: [AtomicU64; 8] = [const { AtomicU64::new(u64::MAX) }; 8];
static PROBE_ACTUAL_CPU: [AtomicU64; 8] = [const { AtomicU64::new(u64::MAX) }; 8];
static PROBE_RSP: [AtomicU64; 8] = [const { AtomicU64::new(0) }; 8];
static PROBE_RESULT: [AtomicU64; 8] = [const { AtomicU64::new(0) }; 8];

fn d26_probe(argument: usize) {
    if argument >= PROBE_RESULT.len() {
        EXECUTION_FAILURES.fetch_add(1, Ordering::AcqRel);
        return;
    }
    let local = cpu::current();
    let logical = local.logical_id().unwrap_or(u32::MAX) as u64;
    let rsp: u64;
    unsafe {
        asm!("mov {}, rsp", out(reg) rsp, options(nomem, nostack, preserves_flags));
    }
    let expected = PROBE_EXPECTED_CPU[argument].load(Ordering::Acquire);
    let good = logical == expected
        && cpu::interrupt_depth() == 0
        && cpu::idle_stack_guards_valid_for(logical as usize);
    PROBE_ACTUAL_CPU[argument].store(logical, Ordering::Relaxed);
    PROBE_RSP[argument].store(rsp, Ordering::Relaxed);
    if !good {
        EXECUTION_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
    PROBE_RESULT[argument].store(if good { 1 } else { 2 }, Ordering::Release);
}

/// D26 runtime acceptance: independent AP queues, affinity enforcement,
/// queued-task migration, local wakeups, and execution on each private idle stack.
pub fn self_test() -> Result<(), &'static str> {
    crate::kprintln!("[SCHED-D26] BEGIN: entering per-CPU scheduler acceptance probe");
    if cpu::current().logical_id() != Some(0)
        || cpu::online_count() < 4
        || !(1..=3).all(|index| cpu::lifecycle(index) == Some(cpu::CpuLifecycle::Online))
    {
        return Err("D26 acceptance requires BSP plus three Online APs");
    }
    crate::kprintln!("[SCHED-D26] PREFLIGHT-PASS: BSP and AP1-AP3 are Online");
    const ROUNDS: usize = 4;
    const EXPECTED_CPUS: [u64; ROUNDS] = [1, 2, 3, 3];
    let before_completed = completed_total();
    let before_failures = execution_failures();
    let before_unexpected = unexpected_wake_count();
    for i in 0..ROUNDS {
        PROBE_EXPECTED_CPU[i].store(EXPECTED_CPUS[i], Ordering::Relaxed);
        PROBE_ACTUAL_CPU[i].store(u64::MAX, Ordering::Relaxed);
        PROBE_RSP[i].store(0, Ordering::Relaxed);
        PROBE_RESULT[i].store(0, Ordering::Relaxed);
    }
    for i in 1..cpu::MAX_CPUS {
        WAKE_IPI_ACKS[i].store(0, Ordering::Relaxed);
    }

    let affinity_1 = 1u64 << 1;
    let affinity_2 = 1u64 << 2;
    let affinity_3 = 1u64 << 3;
    let affinity_23 = affinity_2 | affinity_3;
    let task_1 = enqueue(1, affinity_1, d26_probe, 0)?;
    crate::kprintln!("[SCHED-D26] QUEUED: task {} on CPU1", task_1);
    let task_2 = enqueue(2, affinity_2, d26_probe, 1)?;
    crate::kprintln!("[SCHED-D26] QUEUED: task {} on CPU2", task_2);
    let task_3_migrated = enqueue(2, affinity_23, d26_probe, 2)?;
    crate::kprintln!(
        "[SCHED-D26] QUEUED: migratable task {} initially on CPU2",
        task_3_migrated
    );
    PROBE_EXPECTED_CPU[2].store(3, Ordering::Release);
    migrate(task_3_migrated, 3)?;
    crate::kprintln!(
        "[SCHED-D26] MIGRATED: task {} CPU2 -> CPU3",
        task_3_migrated
    );
    let task_3 = enqueue(3, affinity_3, d26_probe, 3)?;
    crate::kprintln!("[SCHED-D26] QUEUED: task {} on CPU3", task_3);

    match migrate(task_2, 3) {
        Err("Destination CPU is excluded by work affinity") => {}
        _ => return Err("Pinned work did not reject migration for its affinity reason"),
    }
    match migrate(task_3_migrated, 1) {
        Err("Destination CPU is excluded by work affinity") => {}
        _ => return Err("Affinity-excluded migration was not rejected for its affinity reason"),
    }

    // Keep AP dispatch gated until all four items and the migration decision
    // are committed. This makes the pre-dispatch migration test deterministic.
    SCHEDULER_ACTIVE.store(true, Ordering::Release);
    crate::kprintln!("[SCHED-D26] ACTIVE: queues published; issuing one scheduler IPI per AP");

    // Each AP receives one scheduler wake IPI after its local queue is published.
    for index in 1..=3 {
        wake_cpu(index)?;
        crate::kprintln!("[SCHED-D26] IPI-SENT: CPU{} ack pending", index);
    }
    let mut wakes_done = false;
    for poll in 0..D26_TIMEOUT_SPINS {
        if (1..=3).all(|index| wake_ack_count(index) == 1) {
            wakes_done = true;
            break;
        }
        if unexpected_wake_count() != before_unexpected {
            return Err("D26 scheduler wake IPI reached an unexpected CPU");
        }
        if (1..=3).any(|index| DISPATCH_ERRORS[index].load(Ordering::Acquire) != 0) {
            crate::kprintln!("[SCHED-D26] DISPATCH-ERROR-BEFORE-ACK: counts=[{},{},{}] codes=[{},{},{}] ack=[{},{},{}]",
                DISPATCH_ERRORS[1].load(Ordering::Acquire), DISPATCH_ERRORS[2].load(Ordering::Acquire), DISPATCH_ERRORS[3].load(Ordering::Acquire),
                DISPATCH_ERROR_CODE[1].load(Ordering::Acquire), DISPATCH_ERROR_CODE[2].load(Ordering::Acquire), DISPATCH_ERROR_CODE[3].load(Ordering::Acquire),
                wake_ack_count(1), wake_ack_count(2), wake_ack_count(3));
            return Err(
                "D26 AP dispatch rejected execution before wake acknowledgements completed",
            );
        }
        if poll != 0 && poll % D26_PROGRESS_INTERVAL == 0 {
            crate::kprintln!("[SCHED-D26] WAIT-ACK: poll={} ack=[{},{},{}] dispatch-errors=[{},{},{}] codes=[{},{},{}]",
                poll, wake_ack_count(1), wake_ack_count(2), wake_ack_count(3),
                DISPATCH_ERRORS[1].load(Ordering::Acquire), DISPATCH_ERRORS[2].load(Ordering::Acquire), DISPATCH_ERRORS[3].load(Ordering::Acquire),
                DISPATCH_ERROR_CODE[1].load(Ordering::Acquire), DISPATCH_ERROR_CODE[2].load(Ordering::Acquire), DISPATCH_ERROR_CODE[3].load(Ordering::Acquire));
        }
        core::hint::spin_loop();
    }
    if !wakes_done {
        return Err("D26 scheduler wake IPI acknowledgements timed out");
    }
    crate::kprintln!("[SCHED-D26] ACKED: all three AP scheduler IPIs acknowledged exactly once");

    let mut tasks_done = false;
    for poll in 0..D26_TIMEOUT_SPINS {
        if execution_failures() != before_failures {
            crate::kprintln!(
                "[SCHED-D26] DISPATCH-ERROR: counts=[{},{},{}] codes=[{},{},{}] ack=[{},{},{}]",
                DISPATCH_ERRORS[1].load(Ordering::Acquire),
                DISPATCH_ERRORS[2].load(Ordering::Acquire),
                DISPATCH_ERRORS[3].load(Ordering::Acquire),
                DISPATCH_ERROR_CODE[1].load(Ordering::Acquire),
                DISPATCH_ERROR_CODE[2].load(Ordering::Acquire),
                DISPATCH_ERROR_CODE[3].load(Ordering::Acquire),
                wake_ack_count(1),
                wake_ack_count(2),
                wake_ack_count(3)
            );
            return Err(
                "D26 AP dispatch or callback failed; per-CPU error details precede this marker",
            );
        }
        if item_complete(task_1)?
            && item_complete(task_2)?
            && item_complete(task_3_migrated)?
            && item_complete(task_3)?
        {
            tasks_done = true;
            break;
        }
        if poll != 0 && poll % D26_PROGRESS_INTERVAL == 0 {
            let snapshots = [queue_snapshot(1)?, queue_snapshot(2)?, queue_snapshot(3)?];
            crate::kprintln!("[SCHED-D26] WAIT-WORK: poll={} queued=[{},{},{}] dispatch=[{},{},{}] complete={} ack=[{},{},{}]",
                poll, snapshots[0].queued, snapshots[1].queued, snapshots[2].queued,
                snapshots[0].dispatches, snapshots[1].dispatches, snapshots[2].dispatches, completed_total().saturating_sub(before_completed),
                wake_ack_count(1), wake_ack_count(2), wake_ack_count(3));
        }
        core::hint::spin_loop();
    }
    if !tasks_done {
        return Err("D26 per-CPU run queues did not drain before timeout");
    }

    for index in 1..=3 {
        let snapshot = queue_snapshot(index)?;
        if snapshot.queued != 0 || snapshot.dispatches == 0 {
            return Err("D26 per-CPU queue did not dispatch independently");
        }
        if index == 1
            && (snapshot.dispatches != 1
                || snapshot.migrations_in != 0
                || snapshot.migrations_out != 0)
        {
            return Err("D26 CPU1 run-queue accounting differs");
        }
        if index == 2
            && (snapshot.dispatches != 1
                || snapshot.migrations_out != 1
                || snapshot.migrations_in != 0)
        {
            return Err("D26 CPU2 run-queue migration/accounting differs");
        }
        if index == 3
            && (snapshot.dispatches != 2
                || snapshot.migrations_in != 1
                || snapshot.migrations_out != 0)
        {
            return Err("D26 CPU3 run-queue migration/accounting differs");
        }
    }
    for i in 0..ROUNDS {
        let expected = EXPECTED_CPUS[i];
        if PROBE_RESULT[i].load(Ordering::Acquire) != 1
            || PROBE_ACTUAL_CPU[i].load(Ordering::Acquire) != expected
        {
            return Err("D26 callback ran on the wrong CPU or failed its private-stack audit");
        }
        let rsp = PROBE_RSP[i].load(Ordering::Acquire);
        let (start, end) = cpu::idle_stack_bounds_for(expected as usize)
            .ok_or("D26 CPU idle stack is unavailable")?;
        if rsp < start || rsp >= end || !cpu::idle_stack_guards_valid_for(expected as usize) {
            return Err("D26 callback escaped its CPU-owned idle stack or damaged a guard");
        }
    }
    if completed_total().saturating_sub(before_completed) != ROUNDS as u64
        || execution_failures() != before_failures
        || unexpected_wake_count() != before_unexpected
    {
        return Err("D26 scheduler completion, failure or unexpected-IPI accounting differs");
    }
    crate::kprintln!("[SCHED-D26] PASS: three independent AP run queues drained; four callbacks executed on their CPU-owned guarded idle stacks; CPU affinity enforced; one queued task migrated from CPU2 to CPU3; pinned migration rejected; scheduler IPI acknowledgements exact; Ring-3 and legacy kernel-thread schedulers remain BSP-only.");
    Ok(())
}

// D27 multi-AP stress probes. One argument slot is used by at most one
// outstanding callback; each wave is fully reaped before those slots are reset.
const D27_WAVE_TASKS: usize = 24;
const D27_CAPACITY_TASKS: usize = MAX_SCHEDULED_WORK;
const D27_ROUNDS: usize = 16;
static D27_EXPECTED_CPU: [AtomicU64; D27_CAPACITY_TASKS] =
    [const { AtomicU64::new(u64::MAX) }; D27_CAPACITY_TASKS];
static D27_ACTUAL_CPU: [AtomicU64; D27_CAPACITY_TASKS] =
    [const { AtomicU64::new(u64::MAX) }; D27_CAPACITY_TASKS];
static D27_RSP: [AtomicU64; D27_CAPACITY_TASKS] = [const { AtomicU64::new(0) }; D27_CAPACITY_TASKS];
static D27_CHECKSUM: [AtomicU64; D27_CAPACITY_TASKS] =
    [const { AtomicU64::new(0) }; D27_CAPACITY_TASKS];
static D27_RESULT: [AtomicU64; D27_CAPACITY_TASKS] =
    [const { AtomicU64::new(0) }; D27_CAPACITY_TASKS];

static D27_BARRIER_ENABLED: AtomicBool = AtomicBool::new(false);
static D27_BARRIER_ARRIVED: AtomicU64 = AtomicU64::new(0);

fn d27_workload_checksum(argument: usize, logical: u64) -> u64 {
    let mut checksum = 0x9E37_79B9_7F4A_7C15u64 ^ argument as u64;
    for step in 0..512u64 {
        checksum = checksum.rotate_left(9)
            ^ step.wrapping_mul(0xD6E8_FEB8_6659_FD93)
            ^ logical.wrapping_mul(0xA076_1D64_78BD_642F);
        core::hint::spin_loop();
    }
    checksum
}

fn d27_stress_callback(argument: usize) {
    if argument >= D27_CAPACITY_TASKS {
        EXECUTION_FAILURES.fetch_add(1, Ordering::AcqRel);
        return;
    }

    let local = cpu::current();
    let logical = local.logical_id().unwrap_or(u32::MAX) as u64;
    let rsp: u64;
    unsafe {
        asm!("mov {}, rsp", out(reg) rsp, options(nomem, nostack, preserves_flags));
    }

    // The three affinity-migrated first tasks form a per-wave rendezvous.
    // Each AP holds one callback on its own idle stack until all three APs have
    // entered, proving concurrent multi-AP dispatch rather than merely serial
    // completion after three sequential wakeups.
    if D27_BARRIER_ENABLED.load(Ordering::Acquire) && argument < D27_WAVE_TASKS && argument % 8 == 0
    {
        D27_BARRIER_ARRIVED.fetch_add(1, Ordering::AcqRel);
        let mut released = false;
        for _ in 0..D26_TIMEOUT_SPINS {
            if D27_BARRIER_ARRIVED.load(Ordering::Acquire) == 3 {
                released = true;
                break;
            }
            core::hint::spin_loop();
        }
        if !released {
            EXECUTION_FAILURES.fetch_add(1, Ordering::AcqRel);
        }
    }

    // A bounded deterministic workload gives the APs enough simultaneous
    // execution to exercise queue draining and interruptible callbacks without
    // allocating or taking unrelated kernel locks.
    let checksum = d27_workload_checksum(argument, logical);
    let expected = D27_EXPECTED_CPU[argument].load(Ordering::Acquire);
    let stack_ok = cpu::idle_stack_guards_valid_for(logical as usize)
        && cpu::idle_stack_bounds_for(logical as usize)
            .map(|(start, end)| rsp >= start && rsp < end)
            .unwrap_or(false);
    let interrupts_enabled = read_rflags() & (1 << 9) != 0;
    let good = logical == expected && cpu::interrupt_depth() == 0 && stack_ok && interrupts_enabled;

    D27_ACTUAL_CPU[argument].store(logical, Ordering::Relaxed);
    D27_RSP[argument].store(rsp, Ordering::Relaxed);
    D27_CHECKSUM[argument].store(checksum, Ordering::Relaxed);
    D27_RESULT[argument].store(if good { 1 } else { 2 }, Ordering::Release);
    if !good {
        EXECUTION_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
}

/// D27 repeatedly drives all three AP-owned queues at once, cycles queued
/// migrations across all APs, checks exact per-CPU accounting and wakeups,
/// saturates both bounded capacity limits, and proves slot reuse afterwards.
/// This remains cooperative kernel work; no process or kernel-thread context
/// is migrated or scheduled on an AP.
pub fn stress_test() -> Result<(), &'static str> {
    crate::kprintln!("[SCHED-D27] BEGIN: multi-AP queue, migration and capacity stress");
    if cpu::current().logical_id() != Some(0)
        || cpu::online_count() < 4
        || !(1..=3).all(|index| cpu::lifecycle(index) == Some(cpu::CpuLifecycle::Online))
        || !SCHEDULER_ACTIVE.load(Ordering::Acquire)
    {
        return Err("D27 requires the active D26 scheduler and BSP plus three Online APs");
    }

    let before_completed = completed_total();
    let before_failures = execution_failures();
    let before_unexpected = unexpected_wake_count();
    let before_acks = [wake_ack_count(1), wake_ack_count(2), wake_ack_count(3)];
    let before_snapshots = [queue_snapshot(1)?, queue_snapshot(2)?, queue_snapshot(3)?];
    let before_dispatch_errors = [
        dispatch_error_count(1),
        dispatch_error_count(2),
        dispatch_error_count(3),
    ];

    const CPU_MASKS: [u64; 3] = [
        (1u64 << 1) | (1u64 << 2),
        (1u64 << 2) | (1u64 << 3),
        (1u64 << 3) | (1u64 << 1),
    ];

    for round in 0..D27_ROUNDS {
        let mut ids = [0u64; D27_WAVE_TASKS];

        for cpu_index in 1..=3 {
            for local_index in 0..8 {
                let slot = (cpu_index - 1) * 8 + local_index;
                let expected_cpu = cpu_index;
                D27_EXPECTED_CPU[slot].store(expected_cpu as u64, Ordering::Relaxed);
                D27_ACTUAL_CPU[slot].store(u64::MAX, Ordering::Relaxed);
                D27_RSP[slot].store(0, Ordering::Relaxed);
                D27_CHECKSUM[slot].store(0, Ordering::Relaxed);
                D27_RESULT[slot].store(0, Ordering::Relaxed);

                let affinity = if local_index == 0 {
                    CPU_MASKS[cpu_index - 1]
                } else {
                    1u64 << cpu_index
                };
                ids[slot] = enqueue(cpu_index, affinity, d27_stress_callback, slot)?;
            }
        }

        // Rotate one queued task around the three AP queues. Every destination
        // is explicitly allowed by that task's affinity mask; queue depths
        // remain balanced at eight per AP. The migrated first item on each
        // queue becomes that AP's rendezvous callback for this wave.
        migrate(ids[0], 2)?;
        D27_EXPECTED_CPU[0].store(2, Ordering::Release);
        migrate(ids[8], 3)?;
        D27_EXPECTED_CPU[8].store(3, Ordering::Release);
        migrate(ids[16], 1)?;
        D27_EXPECTED_CPU[16].store(1, Ordering::Release);

        for cpu_index in 1..=3 {
            let snapshot = queue_snapshot(cpu_index)?;
            if snapshot.queued != 8 {
                return Err("D27 migration wave did not preserve balanced eight-item AP queues");
            }
        }
        D27_BARRIER_ARRIVED.store(0, Ordering::Release);
        D27_BARRIER_ENABLED.store(true, Ordering::Release);
        for cpu_index in 1..=3 {
            wake_cpu(cpu_index)?;
        }

        let mut complete = false;
        for poll in 0..D26_TIMEOUT_SPINS {
            let mut all_done = true;
            for id in ids {
                if !item_complete(id)? {
                    all_done = false;
                    break;
                }
            }
            if all_done {
                complete = true;
                break;
            }
            if execution_failures() != before_failures {
                crate::kprintln!(
                    "[SCHED-D27] DISPATCH-ERROR: round={} failures={} unexpected_ipi={}",
                    round,
                    execution_failures().saturating_sub(before_failures),
                    unexpected_wake_count().saturating_sub(before_unexpected)
                );
                return Err("D27 AP callback or scheduler dispatch failed");
            }
            if poll != 0 && poll % D26_PROGRESS_INTERVAL == 0 {
                let snapshots = [queue_snapshot(1)?, queue_snapshot(2)?, queue_snapshot(3)?];
                crate::kprintln!(
                    "[SCHED-D27] WAIT: round={} poll={} queued=[{},{},{}] complete={}",
                    round,
                    poll,
                    snapshots[0].queued,
                    snapshots[1].queued,
                    snapshots[2].queued,
                    completed_total().saturating_sub(before_completed)
                );
            }
            core::hint::spin_loop();
        }
        D27_BARRIER_ENABLED.store(false, Ordering::Release);
        if !complete {
            crate::kprintln!(
                "[SCHED-D27] TIMEOUT: round={} complete={} queued=[{},{},{}] ack=[{},{},{}]",
                round,
                completed_total().saturating_sub(before_completed),
                queue_snapshot(1)?.queued,
                queue_snapshot(2)?.queued,
                queue_snapshot(3)?.queued,
                wake_ack_count(1).saturating_sub(before_acks[0]),
                wake_ack_count(2).saturating_sub(before_acks[1]),
                wake_ack_count(3).saturating_sub(before_acks[2])
            );
            return Err("D27 multi-AP work wave did not drain before timeout");
        }

        if D27_BARRIER_ARRIVED.load(Ordering::Acquire) != 3 {
            return Err("D27 AP rendezvous did not observe all three CPUs in the same wave");
        }
        for slot in 0..D27_WAVE_TASKS {
            let expected = D27_EXPECTED_CPU[slot].load(Ordering::Acquire);
            if D27_RESULT[slot].load(Ordering::Acquire) != 1
                || D27_ACTUAL_CPU[slot].load(Ordering::Acquire) != expected
                || D27_RSP[slot].load(Ordering::Acquire) == 0
                || D27_CHECKSUM[slot].load(Ordering::Acquire)
                    != d27_workload_checksum(slot, expected)
            {
                return Err("D27 callback CPU, stack, interrupt or workload audit failed");
            }
        }
        for cpu_index in 1..=3 {
            if wake_ack_count(cpu_index).saturating_sub(before_acks[cpu_index - 1])
                != (round + 1) as u64
            {
                return Err("D27 scheduler wake IPI acknowledgement count is not exact");
            }
        }
    }

    // With all prior work reaped, occupy every global item slot and every
    // CPU1 queue position. The two rejected enqueues distinguish queue-full
    // from global-table-full, then the 32-item queue is drained normally.
    let mut capacity_ids = [0u64; D27_CAPACITY_TASKS];
    for slot in 0..D27_CAPACITY_TASKS {
        D27_EXPECTED_CPU[slot].store(1, Ordering::Relaxed);
        D27_ACTUAL_CPU[slot].store(u64::MAX, Ordering::Relaxed);
        D27_RSP[slot].store(0, Ordering::Relaxed);
        D27_CHECKSUM[slot].store(0, Ordering::Relaxed);
        D27_RESULT[slot].store(0, Ordering::Relaxed);
        capacity_ids[slot] = enqueue(1, 1u64 << 1, d27_stress_callback, slot)?;
    }
    if enqueue(1, 1u64 << 1, d27_stress_callback, 0) != Err("Per-CPU run queue is full") {
        return Err("D27 full AP queue did not reject its 33rd item as queue-full");
    }
    if enqueue(2, 1u64 << 2, d27_stress_callback, 0)
        != Err("Per-CPU scheduler work-item table is full")
    {
        return Err("D27 exhausted global work-item table did not reject an additional item");
    }
    wake_cpu(1)?;

    let mut capacity_done = false;
    for _ in 0..D26_TIMEOUT_SPINS {
        let mut all_done = true;
        for id in capacity_ids {
            if !item_complete(id)? {
                all_done = false;
                break;
            }
        }
        if all_done {
            capacity_done = true;
            break;
        }
        if execution_failures() != before_failures {
            return Err("D27 capacity-drain callback failed");
        }
        core::hint::spin_loop();
    }
    if !capacity_done || queue_snapshot(1)?.queued != 0 {
        return Err("D27 full-capacity queue failed to drain");
    }
    for slot in 0..D27_CAPACITY_TASKS {
        if D27_RESULT[slot].load(Ordering::Acquire) != 1
            || D27_ACTUAL_CPU[slot].load(Ordering::Acquire) != 1
            || D27_RSP[slot].load(Ordering::Acquire) == 0
            || D27_CHECKSUM[slot].load(Ordering::Acquire) != d27_workload_checksum(slot, 1)
        {
            return Err("D27 capacity callback did not preserve CPU1 stack ownership");
        }
    }

    // Prove completed slots can be reused after saturation and complete drain.
    D27_EXPECTED_CPU[31].store(1, Ordering::Relaxed);
    D27_RESULT[31].store(0, Ordering::Relaxed);
    D27_ACTUAL_CPU[31].store(u64::MAX, Ordering::Relaxed);
    D27_RSP[31].store(0, Ordering::Relaxed);
    D27_CHECKSUM[31].store(0, Ordering::Relaxed);
    let recovery_id = enqueue(1, 1u64 << 1, d27_stress_callback, 31)?;
    wake_cpu(1)?;
    let mut recovered = false;
    for _ in 0..D26_TIMEOUT_SPINS {
        if item_complete(recovery_id)? {
            recovered = true;
            break;
        }
        core::hint::spin_loop();
    }
    if !recovered
        || D27_RESULT[31].load(Ordering::Acquire) != 1
        || D27_ACTUAL_CPU[31].load(Ordering::Acquire) != 1
        || D27_RSP[31].load(Ordering::Acquire) == 0
        || D27_CHECKSUM[31].load(Ordering::Acquire) != d27_workload_checksum(31, 1)
    {
        return Err("D27 scheduler did not recover after full-capacity drain");
    }

    for cpu_index in 1..=3 {
        let after = queue_snapshot(cpu_index)?;
        let before = before_snapshots[cpu_index - 1];
        let expected_dispatches = if cpu_index == 1 {
            (D27_ROUNDS * 8 + D27_CAPACITY_TASKS + 1) as u64
        } else {
            (D27_ROUNDS * 8) as u64
        };
        if after.dispatches.saturating_sub(before.dispatches) != expected_dispatches {
            return Err("D27 per-CPU dispatch accounting does not match submitted work");
        }
        if after.migrations_in.saturating_sub(before.migrations_in) != D27_ROUNDS as u64
            || after.migrations_out.saturating_sub(before.migrations_out) != D27_ROUNDS as u64
        {
            return Err("D27 per-CPU migration accounting does not match cyclic migration waves");
        }
        if dispatch_error_count(cpu_index) != before_dispatch_errors[cpu_index - 1] {
            return Err("D27 per-CPU dispatch error counter changed during stress");
        }
    }

    let expected_total = (D27_ROUNDS * D27_WAVE_TASKS + D27_CAPACITY_TASKS + 1) as u64;
    if completed_total().saturating_sub(before_completed) != expected_total
        || execution_failures() != before_failures
        || unexpected_wake_count() != before_unexpected
        || wake_ack_count(1).saturating_sub(before_acks[0]) != (D27_ROUNDS + 2) as u64
        || wake_ack_count(2).saturating_sub(before_acks[1]) != D27_ROUNDS as u64
        || wake_ack_count(3).saturating_sub(before_acks[2]) != D27_ROUNDS as u64
        || (1..=3).any(|index| !cpu::idle_stack_guards_valid_for(index))
    {
        return Err("D27 aggregate completion, failure, IPI or stack-guard accounting differs");
    }

    crate::kprintln!(
        "[SCHED-D27] PASS: {} balanced multi-AP waves; {} callbacks completed; {} cyclic queued migrations; three-AP concurrent rendezvous passed; exact per-AP wakeups and dispatch accounting; 32-entry AP queue and global table saturation rejected; queue drained and slot reuse recovered; CPU affinity, interrupt state, private idle stacks and guards verified.",
        D27_ROUNDS, expected_total, D27_ROUNDS * 3
    );
    Ok(())
}
