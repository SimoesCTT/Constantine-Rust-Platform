//! D22-A synchronization primitives, now backed by D23-A CPU-local bookkeeping.
//!
//! Preemption depth and strict lock-stack state live in the current CpuLocal record.
//! D24-F validates BSP/AP contention; D24-G enforces strict LIFO guard release.
//! This proves the primitive's mutual-exclusion path for the tested two-CPU
//! case; it does not make wait queues, scheduler/process tables, or device
//! registries generally SMP-safe, and it does not enable AP scheduling.
//!
//! `PreemptGuard` defers scheduler preemption without masking interrupts.
//! `IrqSpinLock` masks local maskable interrupts for the entire critical
//! section, tracks a bounded per-CPU lock-identity/rank stack, and restores the caller's
//! original IF state on every normal/error path.

use core::cell::UnsafeCell;
use core::marker::PhantomData;
use core::ops::{Deref, DerefMut};
use core::sync::atomic::{AtomicBool, Ordering};

const RFLAGS_IF: u64 = 1 << 9;

#[inline]
fn save_flags_and_disable_interrupts() -> u64 {
    let flags: u64;
    unsafe {
        core::arch::asm!(
            "pushfq",
            "pop {}",
            "cli",
            out(reg) flags,
            options(nomem)
        );
    }
    flags
}

#[inline]
fn restore_interrupt_state(flags: u64) {
    if flags & RFLAGS_IF != 0 {
        unsafe {
            core::arch::asm!("sti", options(nomem, nostack));
        }
    }
}

#[inline]
pub fn interrupts_enabled() -> bool {
    let flags: u64;
    unsafe {
        core::arch::asm!(
            "pushfq",
            "pop {}",
            out(reg) flags,
            options(nomem, preserves_flags)
        );
    }
    flags & RFLAGS_IF != 0
}

#[inline]
fn increment_preempt_depth() -> Result<(), &'static str> {
    crate::cpu::current()
        .preempt_depth
        .try_update(Ordering::AcqRel, Ordering::Acquire, |depth| {
            depth.checked_add(1)
        })
        .map(|_| ())
        .map_err(|_| "Preemption-disable nesting overflow")
}

#[inline]
fn decrement_preempt_depth() {
    let depth = &crate::cpu::current().preempt_depth;
    let previous = depth.fetch_sub(1, Ordering::AcqRel);
    if previous == 0 {
        // A broken guard lifetime is a kernel invariant violation. Keep the
        // counter in a safe state; the self-test and later diagnostics expose it.
        depth.store(0, Ordering::Release);
    }
}

/// Prevent scheduler preemption for the lifetime of the returned guard.
/// Maskable interrupts remain enabled when they were enabled on entry.
/// Nested guards are supported. The counter is stored in the current CPU-local
/// record; D24-F exercises the selector and lock path on both online CPUs.
#[must_use = "dropping the guard immediately re-enables preemption"]
pub fn preempt_disable() -> Result<PreemptGuard, &'static str> {
    let flags = save_flags_and_disable_interrupts();
    if let Err(error) = increment_preempt_depth() {
        restore_interrupt_state(flags);
        return Err(error);
    }
    restore_interrupt_state(flags);
    Ok(PreemptGuard {
        _not_send: PhantomData,
    })
}

#[must_use]
pub struct PreemptGuard {
    _not_send: PhantomData<*mut ()>,
}

impl Drop for PreemptGuard {
    fn drop(&mut self) {
        let current_flags = save_flags_and_disable_interrupts();
        decrement_preempt_depth();
        // A preemption guard does not own IF for its whole lifetime. Preserve
        // the IF state that exists at drop time (e.g. an enclosing IRQ lock
        // may still require interrupts to remain disabled).
        restore_interrupt_state(current_flags);
    }
}

#[inline]
pub fn preemption_depth() -> u32 {
    crate::cpu::current().preempt_depth.load(Ordering::Acquire)
}

#[inline]
pub fn preemption_deferred() -> bool {
    preemption_depth() != 0
}

#[inline]
pub fn current_lock_rank() -> u16 {
    crate::cpu::current().held_lock_rank.load(Ordering::Acquire)
}

/// An IRQ-save spin lock with strictly increasing lock ranks and a strict
/// per-CPU LIFO ownership stack. Each entry records both rank and lock address;
/// releasing a non-top guard is rejected rather than corrupting rank state.
pub struct IrqSpinLock<T> {
    held: AtomicBool,
    rank: u16,
    value: UnsafeCell<T>,
}

unsafe impl<T: Send> Send for IrqSpinLock<T> {}
unsafe impl<T: Send> Sync for IrqSpinLock<T> {}

impl<T> IrqSpinLock<T> {
    pub const fn new(value: T, rank: u16) -> Self {
        Self {
            held: AtomicBool::new(false),
            rank,
            value: UnsafeCell::new(value),
        }
    }

    #[inline]
    fn validate_nesting(&self) -> Result<(u16, usize), &'static str> {
        let local = crate::cpu::current();
        let depth = local.lock_stack_depth.load(Ordering::Acquire);
        if depth > crate::cpu::MAX_LOCK_STACK_DEPTH {
            return Err("Lock stack depth is corrupt");
        }
        let tracked_rank = if depth == 0 {
            0
        } else {
            let top_rank = local.lock_stack_ranks[depth - 1].load(Ordering::Acquire);
            let top_id = local.lock_stack_ids[depth - 1].load(Ordering::Acquire);
            if top_rank == 0 || top_id == 0 {
                return Err("Per-CPU lock stack top entry is corrupt");
            }
            top_rank
        };
        let current_rank = local.held_lock_rank.load(Ordering::Acquire);
        if tracked_rank != current_rank {
            return Err("Lock rank tracker differs from the per-CPU lock stack");
        }
        if self.rank == 0 {
            return Err("Lock rank zero is reserved");
        }
        if self.rank <= tracked_rank {
            return Err("Lock-order violation: nested lock rank must increase");
        }
        if depth == crate::cpu::MAX_LOCK_STACK_DEPTH {
            return Err("Per-CPU lock stack capacity exceeded");
        }
        Ok((current_rank, depth))
    }

    #[inline]
    fn publish_acquisition(&self, depth: usize) {
        let local = crate::cpu::current();
        local.lock_stack_ranks[depth].store(self.rank, Ordering::Relaxed);
        local.lock_stack_ids[depth].store(self as *const Self as u64, Ordering::Relaxed);
        local.held_lock_rank.store(self.rank, Ordering::Relaxed);
        local.lock_stack_depth.store(depth + 1, Ordering::Release);
    }

    /// Acquire the lock, disabling local maskable interrupts until release.
    pub fn lock_irqsave(&self) -> Result<IrqSpinLockGuard<'_, T>, &'static str> {
        let flags = save_flags_and_disable_interrupts();
        if let Err(error) = increment_preempt_depth() {
            restore_interrupt_state(flags);
            return Err(error);
        }
        let (previous_rank, depth) = match self.validate_nesting() {
            Ok(state) => state,
            Err(error) => {
                decrement_preempt_depth();
                restore_interrupt_state(flags);
                return Err(error);
            }
        };
        while self
            .held
            .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
            .is_err()
        {
            core::hint::spin_loop();
        }
        self.publish_acquisition(depth);
        Ok(IrqSpinLockGuard {
            lock: self,
            interrupt_flags: flags,
            previous_rank,
            armed: true,
            _not_send: PhantomData,
        })
    }

    /// Non-blocking acquisition; returns an error if the lock is already held.
    pub fn try_lock_irqsave(&self) -> Result<IrqSpinLockGuard<'_, T>, &'static str> {
        let flags = save_flags_and_disable_interrupts();
        if let Err(error) = increment_preempt_depth() {
            restore_interrupt_state(flags);
            return Err(error);
        }
        let (previous_rank, depth) = match self.validate_nesting() {
            Ok(state) => state,
            Err(error) => {
                decrement_preempt_depth();
                restore_interrupt_state(flags);
                return Err(error);
            }
        };
        if self
            .held
            .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
            .is_err()
        {
            decrement_preempt_depth();
            restore_interrupt_state(flags);
            return Err("Lock is already held");
        }
        self.publish_acquisition(depth);
        Ok(IrqSpinLockGuard {
            lock: self,
            interrupt_flags: flags,
            previous_rank,
            armed: true,
            _not_send: PhantomData,
        })
    }
}

#[must_use = "dropping the guard releases the lock and restores interrupt state"]
pub struct IrqSpinLockGuard<'a, T> {
    lock: &'a IrqSpinLock<T>,
    interrupt_flags: u64,
    previous_rank: u16,
    armed: bool,
    _not_send: PhantomData<*mut ()>,
}

impl<T> IrqSpinLockGuard<'_, T> {
    /// Explicitly release only when this guard is the top entry on this CPU's
    /// lock stack. On an ordering error the guard remains live and can be
    /// released after inner guards have been dropped.
    pub fn try_release(&mut self) -> Result<(), &'static str> {
        if !self.armed {
            return Err("Lock guard has already been released");
        }
        let flags_now = save_flags_and_disable_interrupts();
        let local = crate::cpu::current();
        let depth = local.lock_stack_depth.load(Ordering::Acquire);
        if depth == 0 || depth > crate::cpu::MAX_LOCK_STACK_DEPTH {
            restore_interrupt_state(flags_now);
            return Err("Per-CPU lock stack depth is invalid during release");
        }
        let top = depth - 1;
        let top_id = local.lock_stack_ids[top].load(Ordering::Acquire);
        let top_rank = local.lock_stack_ranks[top].load(Ordering::Acquire);
        let expected_previous_rank = if top == 0 {
            0
        } else {
            local.lock_stack_ranks[top - 1].load(Ordering::Acquire)
        };
        if top_id != self.lock as *const IrqSpinLock<T> as u64
            || top_rank != self.lock.rank
            || local.held_lock_rank.load(Ordering::Acquire) != self.lock.rank
            || expected_previous_rank != self.previous_rank
        {
            restore_interrupt_state(flags_now);
            return Err("Out-of-order or inconsistent lock release rejected: guard is not the valid per-CPU stack top");
        }
        local.lock_stack_ids[top].store(0, Ordering::Relaxed);
        local.lock_stack_ranks[top].store(0, Ordering::Relaxed);
        local.lock_stack_depth.store(top, Ordering::Release);
        local
            .held_lock_rank
            .store(self.previous_rank, Ordering::Release);
        self.lock.held.store(false, Ordering::Release);
        decrement_preempt_depth();
        self.armed = false;
        restore_interrupt_state(self.interrupt_flags);
        Ok(())
    }
}

impl<T> Deref for IrqSpinLockGuard<'_, T> {
    type Target = T;
    fn deref(&self) -> &Self::Target {
        if !self.armed {
            crate::kprintln!("[SYNC] FATAL: dereference through a released IRQ-save lock guard");
            loop {
                unsafe {
                    core::arch::asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }
        unsafe { &*self.lock.value.get() }
    }
}
impl<T> DerefMut for IrqSpinLockGuard<'_, T> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        if !self.armed {
            crate::kprintln!(
                "[SYNC] FATAL: mutable dereference through a released IRQ-save lock guard"
            );
            loop {
                unsafe {
                    core::arch::asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }
        unsafe { &mut *self.lock.value.get() }
    }
}
impl<T> Drop for IrqSpinLockGuard<'_, T> {
    fn drop(&mut self) {
        if !self.armed {
            return;
        }
        if let Err(error) = self.try_release() {
            crate::kprintln!(
                "[SYNC] FATAL: IRQ-save lock guard release invariant failed: {}",
                error
            );
            loop {
                unsafe {
                    core::arch::asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }
    }
}

/// Boot-time invariant tests for nested preemption guards, IRQ-state restore,
/// lock acquisition/release, recursion rejection and lock-order enforcement.
pub fn self_test() -> Result<(), &'static str> {
    let initial_if = interrupts_enabled();
    let initial_depth = preemption_depth();
    let initial_rank = current_lock_rank();

    {
        let _outer = preempt_disable()?;
        if preemption_depth() != initial_depth + 1 || !preemption_deferred() {
            return Err("Outer preemption guard did not defer preemption");
        }
        {
            let _inner = preempt_disable()?;
            if preemption_depth() != initial_depth + 2 {
                return Err("Nested preemption guard did not increment nesting depth");
            }
        }
        if preemption_depth() != initial_depth + 1 || !preemption_deferred() {
            return Err("Nested preemption guard did not restore nesting depth");
        }
    }

    if preemption_depth() != initial_depth || preemption_deferred() {
        return Err("Preemption guard leaked nesting depth");
    }
    if interrupts_enabled() != initial_if {
        return Err("Preemption guard did not preserve the caller IF state");
    }

    let low = IrqSpinLock::new(0u64, 10);
    let high = IrqSpinLock::new(0u64, 20);
    {
        let mut low_guard = low.lock_irqsave()?;
        *low_guard = 0xAEDA_0022;
        {
            let mut high_guard = high.lock_irqsave()?;
            *high_guard = 0xD22A;
            if current_lock_rank() != 20 {
                return Err("Nested lock rank was not recorded");
            }
        }
        if current_lock_rank() != 10 {
            return Err("Unlock did not restore the previous lock rank");
        }
        if low.try_lock_irqsave().is_ok() {
            return Err("Recursive lock acquisition was not rejected");
        }
    }

    {
        let mut low_guard = low.lock_irqsave()?;
        let high_guard = high.lock_irqsave()?;
        if low_guard.try_release().is_ok() {
            return Err("Out-of-order outer lock release was not rejected");
        }
        drop(high_guard);
        low_guard.try_release()?;
        if current_lock_rank() != initial_rank {
            return Err("Explicit LIFO release did not restore the initial lock rank");
        }
    }

    {
        let _high_guard = high.lock_irqsave()?;
        if low.try_lock_irqsave().is_ok() {
            return Err("Descending lock rank was not rejected");
        }
    }

    if *low.lock_irqsave()? != 0xAEDA_0022 {
        return Err("Lock-protected value did not persist");
    }
    if *high.lock_irqsave()? != 0xD22A {
        return Err("Nested lock-protected value did not persist");
    }
    if current_lock_rank() != initial_rank {
        return Err("Lock rank leaked after all guards were dropped");
    }
    if crate::cpu::current()
        .lock_stack_depth
        .load(Ordering::Acquire)
        != 0
    {
        return Err("Per-CPU lock stack leaked entries after all guards were dropped");
    }
    if preemption_depth() != initial_depth {
        return Err("Lock guards leaked preemption-disable depth");
    }
    if interrupts_enabled() != initial_if {
        return Err("IRQ-save lock did not restore the caller IF state");
    }

    Ok(())
}
