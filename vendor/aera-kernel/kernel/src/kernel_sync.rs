//! D22-E blocking kernel synchronization primitives.
//!
//! These are single-vCPU supervisor-thread primitives built on the D22-D
//! sequence wait queue. They are deliberately distinct from IrqSpinLock:
//! callers may sleep while waiting, and must not hold an IRQ spin lock while
//! acquiring or releasing these objects.

use crate::kernel_threads::{self, KernelWaitQueue};
use crate::sync::{current_lock_rank, interrupts_enabled, preemption_deferred};
use core::cell::UnsafeCell;
use core::marker::PhantomData;
use core::ops::{Deref, DerefMut};
use core::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};

/// Sleeping, ownership-tracked mutex for managed kernel worker threads.
/// Bootstrap context (thread ID zero) may not acquire this mutex.
pub struct KernelMutex<T> {
    locked: AtomicBool,
    owner: AtomicU64,
    waiters: KernelWaitQueue,
    value: UnsafeCell<T>,
}

unsafe impl<T: Send> Send for KernelMutex<T> {}
unsafe impl<T: Send> Sync for KernelMutex<T> {}

impl<T> KernelMutex<T> {
    pub const fn new(value: T) -> Self {
        Self {
            locked: AtomicBool::new(false),
            owner: AtomicU64::new(0),
            waiters: KernelWaitQueue::new(),
            value: UnsafeCell::new(value),
        }
    }

    pub fn lock(&'static self) -> Result<KernelMutexGuard<'static, T>, &'static str> {
        if !interrupts_enabled() {
            return Err("Sleeping mutex acquisition is forbidden with interrupts disabled or in IRQ context");
        }
        if preemption_deferred() || current_lock_rank() != 0 {
            return Err("Sleeping mutex acquisition is forbidden inside a preemption-disabled or spin-locked region");
        }
        let thread_id = kernel_threads::current_thread_id()?;
        if thread_id == 0 {
            return Err("Bootstrap context cannot block on a kernel mutex");
        }
        loop {
            if self.owner.load(Ordering::Acquire) == thread_id {
                return Err("Recursive kernel mutex acquisition rejected");
            }
            let observed = self.waiters.sequence();
            if self
                .locked
                .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
                .is_ok()
            {
                self.owner.store(thread_id, Ordering::Release);
                if let Err(error) = kernel_threads::note_mutex_acquired() {
                    self.owner.store(0, Ordering::Release);
                    self.locked.store(false, Ordering::Release);
                    return Err(error);
                }
                return Ok(KernelMutexGuard {
                    mutex: self,
                    owner: thread_id,
                    _not_send: PhantomData,
                });
            }
            // Sequence snapshot precedes the failed acquisition. If unlock
            // happens before wait_event publishes Blocked, the changed
            // sequence makes wait_event return immediately.
            let _ = self.waiters.wait_event(observed)?;
        }
    }

    pub fn try_lock(&self) -> Result<Option<KernelMutexGuard<'_, T>>, &'static str> {
        if !interrupts_enabled() {
            return Err("Sleeping mutex acquisition is forbidden with interrupts disabled or in IRQ context");
        }
        if preemption_deferred() || current_lock_rank() != 0 {
            return Err("Sleeping mutex acquisition is forbidden inside a preemption-disabled or spin-locked region");
        }
        let thread_id = kernel_threads::current_thread_id()?;
        if thread_id == 0 {
            return Err("Bootstrap context cannot acquire a kernel mutex");
        }
        if self.owner.load(Ordering::Acquire) == thread_id {
            return Err("Recursive kernel mutex acquisition rejected");
        }
        if self
            .locked
            .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
            .is_err()
        {
            return Ok(None);
        }
        self.owner.store(thread_id, Ordering::Release);
        if let Err(error) = kernel_threads::note_mutex_acquired() {
            self.owner.store(0, Ordering::Release);
            self.locked.store(false, Ordering::Release);
            return Err(error);
        }
        Ok(Some(KernelMutexGuard {
            mutex: self,
            owner: thread_id,
            _not_send: PhantomData,
        }))
    }

    pub fn owner(&self) -> u64 {
        self.owner.load(Ordering::Acquire)
    }

    pub fn waiter_count(&self) -> Result<usize, &'static str> {
        self.waiters.blocked_count()
    }
}

#[must_use = "dropping the guard releases the sleeping mutex"]
pub struct KernelMutexGuard<'a, T> {
    mutex: &'a KernelMutex<T>,
    owner: u64,
    _not_send: PhantomData<*mut ()>,
}

impl<T> Deref for KernelMutexGuard<'_, T> {
    type Target = T;
    fn deref(&self) -> &Self::Target {
        unsafe { &*self.mutex.value.get() }
    }
}

impl<T> DerefMut for KernelMutexGuard<'_, T> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        unsafe { &mut *self.mutex.value.get() }
    }
}

impl<T> Drop for KernelMutexGuard<'_, T> {
    fn drop(&mut self) {
        let current = match kernel_threads::current_thread_id() {
            Ok(id) => id,
            Err(error) => {
                crate::kprintln!("[KSYNC] FATAL: cannot identify mutex unlocker: {}", error);
                loop {
                    unsafe {
                        core::arch::asm!("cli; hlt", options(nomem, nostack));
                    }
                }
            }
        };
        if current != self.owner || self.mutex.owner.load(Ordering::Acquire) != self.owner {
            crate::kprintln!("[KSYNC] FATAL: kernel mutex released by a non-owner");
            loop {
                unsafe {
                    core::arch::asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }
        if let Err(error) = kernel_threads::note_mutex_released() {
            crate::kprintln!(
                "[KSYNC] FATAL: mutex ownership accounting failed: {}",
                error
            );
            loop {
                unsafe {
                    core::arch::asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }
        self.mutex.owner.store(0, Ordering::Release);
        self.mutex.locked.store(false, Ordering::Release);
        if let Err(error) = self.mutex.waiters.wake_one() {
            crate::kprintln!("[KSYNC] FATAL: mutex waiter wake failed: {}", error);
            loop {
                unsafe {
                    core::arch::asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }
    }
}

/// Error from a condition wait. When a wait cannot be parked after the
/// mutex was released, `Wait` returns the reacquired guard so callers retain
/// the usual condition-variable lock invariant. `Reacquire` indicates a more
/// fundamental scheduler/mutex failure and therefore has no guard to return.
pub enum KernelCondvarWaitError<T: 'static> {
    Invalid(&'static str, KernelMutexGuard<'static, T>),
    Wait(&'static str, KernelMutexGuard<'static, T>),
    Reacquire(&'static str),
}

/// Sequence-based condition variable. The waiter snapshots the sequence
/// while holding the associated mutex, releases that mutex, then parks on the
/// sequence. A notifier that runs in the release-to-park interval advances
/// the sequence, so the wait fast path returns without sleeping. The mutex is
/// always reacquired before a successful return.
pub struct KernelCondvar {
    waiters: KernelWaitQueue,
}

impl KernelCondvar {
    pub const fn new() -> Self {
        Self {
            waiters: KernelWaitQueue::new(),
        }
    }

    pub fn wait<T: 'static>(
        &'static self,
        guard: KernelMutexGuard<'static, T>,
    ) -> Result<KernelMutexGuard<'static, T>, KernelCondvarWaitError<T>> {
        let mutex = guard.mutex;
        let observed = self.waiters.sequence();
        drop(guard);
        let waited = self.waiters.wait_event(observed);
        let reacquired = mutex.lock().map_err(KernelCondvarWaitError::Reacquire)?;
        match waited {
            Ok(_) => Ok(reacquired),
            Err(error) => Err(KernelCondvarWaitError::Wait(error, reacquired)),
        }
    }

    /// Wait for notification or `timeout_ticks` (1..=60000). The returned
    /// boolean is true only when the absolute PIT deadline won; a notification
    /// whose sequence changed at the deadline boundary takes precedence.
    pub fn wait_timeout<T: 'static>(
        &'static self,
        guard: KernelMutexGuard<'static, T>,
        timeout_ticks: u64,
    ) -> Result<(KernelMutexGuard<'static, T>, bool), KernelCondvarWaitError<T>> {
        if timeout_ticks == 0 || timeout_ticks > 60_000 {
            return Err(KernelCondvarWaitError::Invalid(
                "Condition-variable timeout must be between 1 and 60000 ticks",
                guard,
            ));
        }
        let deadline = match crate::timer::ticks().checked_add(timeout_ticks) {
            Some(value) => value,
            None => {
                return Err(KernelCondvarWaitError::Invalid(
                    "Condition-variable deadline overflow",
                    guard,
                ))
            }
        };
        let mutex = guard.mutex;
        let observed = self.waiters.sequence();
        drop(guard);
        let timed_out = self.waiters.wait_event_until(observed, deadline);
        let reacquired = mutex.lock().map_err(KernelCondvarWaitError::Reacquire)?;
        match timed_out {
            Ok(timed_out) => Ok((reacquired, timed_out)),
            Err(error) => Err(KernelCondvarWaitError::Wait(error, reacquired)),
        }
    }

    pub fn notify_one(&self) -> Result<bool, &'static str> {
        self.waiters.wake_one()
    }

    pub fn notify_all(&self) -> Result<usize, &'static str> {
        self.waiters.wake_all()
    }

    pub fn waiter_count(&self) -> Result<usize, &'static str> {
        self.waiters.blocked_count()
    }
}

/// Bounded counting semaphore. `initial <= maximum` is validated on every
/// operation; invalid construction is reported instead of silently clamped.
pub struct KernelSemaphore {
    count: AtomicUsize,
    maximum: usize,
    waiters: KernelWaitQueue,
}

impl KernelSemaphore {
    pub const fn new(initial: usize, maximum: usize) -> Self {
        Self {
            count: AtomicUsize::new(initial),
            maximum,
            waiters: KernelWaitQueue::new(),
        }
    }

    pub fn down(&'static self) -> Result<(), &'static str> {
        if !interrupts_enabled() {
            return Err("Semaphore down is forbidden with interrupts disabled or in IRQ context");
        }
        if preemption_deferred() || current_lock_rank() != 0 {
            return Err(
                "Semaphore down is forbidden inside a preemption-disabled or spin-locked region",
            );
        }
        if self.maximum == 0 || self.count.load(Ordering::Acquire) > self.maximum {
            return Err("Kernel semaphore has invalid initial/max count");
        }
        if kernel_threads::current_thread_id()? == 0 {
            return Err("Bootstrap context cannot block on a kernel semaphore");
        }
        loop {
            let observed = self.waiters.sequence();
            let mut count = self.count.load(Ordering::Acquire);
            while count != 0 {
                match self.count.compare_exchange_weak(
                    count,
                    count - 1,
                    Ordering::AcqRel,
                    Ordering::Acquire,
                ) {
                    Ok(_) => return Ok(()),
                    Err(actual) => count = actual,
                }
            }
            let _ = self.waiters.wait_event(observed)?;
        }
    }

    pub fn try_down(&self) -> Result<bool, &'static str> {
        if !interrupts_enabled() {
            return Err(
                "Semaphore try_down is restricted to thread context with interrupts enabled",
            );
        }
        if preemption_deferred() || current_lock_rank() != 0 {
            return Err("Semaphore try_down is forbidden inside a preemption-disabled or spin-locked region");
        }
        if self.maximum == 0 || self.count.load(Ordering::Acquire) > self.maximum {
            return Err("Kernel semaphore has invalid initial/max count");
        }
        let mut count = self.count.load(Ordering::Acquire);
        while count != 0 {
            match self.count.compare_exchange_weak(
                count,
                count - 1,
                Ordering::AcqRel,
                Ordering::Acquire,
            ) {
                Ok(_) => return Ok(true),
                Err(actual) => count = actual,
            }
        }
        Ok(false)
    }

    pub fn up(&self) -> Result<usize, &'static str> {
        // `up` never sleeps and is therefore usable from IRQ context even if
        // the interrupted worker currently holds a PreemptGuard. A spin lock
        // is different: its rank must be zero before taking the scheduler lock.
        if current_lock_rank() != 0 {
            return Err("Semaphore up is forbidden while an IRQ spin lock is held");
        }
        if self.maximum == 0 || self.count.load(Ordering::Acquire) > self.maximum {
            return Err("Kernel semaphore has invalid initial/max count");
        }
        let previous = self
            .count
            .try_update(Ordering::AcqRel, Ordering::Acquire, |count| {
                if count < self.maximum {
                    Some(count + 1)
                } else {
                    None
                }
            })
            .map_err(|_| "Kernel semaphore maximum count exceeded")?;
        // Wake one waiter for every posted permit. A wake with no waiter still
        // advances the sequence and is harmless to future down() operations.
        let _ = self.waiters.wake_one()?;
        Ok(previous + 1)
    }

    pub fn count(&self) -> usize {
        self.count.load(Ordering::Acquire)
    }

    pub fn waiter_count(&self) -> Result<usize, &'static str> {
        self.waiters.blocked_count()
    }
}

static TEST_MUTEX: KernelMutex<u64> = KernelMutex::new(0);
static MUTEX_TEST_STAGE: AtomicUsize = AtomicUsize::new(0);
static MUTEX_TEST_FAILURES: AtomicUsize = AtomicUsize::new(0);

fn mutex_owner_worker(_: usize) {
    let mut guard = match TEST_MUTEX.lock() {
        Ok(value) => value,
        Err(_) => {
            MUTEX_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
            let _ = kernel_threads::yield_now();
            return;
        }
    };
    *guard = 1;
    MUTEX_TEST_STAGE.store(1, Ordering::Release);
    if TEST_MUTEX.lock().is_ok() {
        MUTEX_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
    if crate::kernel_threads::sleep_ticks(1).is_ok() {
        MUTEX_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
    if !kernel_threads::yield_now().unwrap_or(false) {
        MUTEX_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
    if TEST_MUTEX.waiter_count().unwrap_or(0) != 1 {
        MUTEX_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
    *guard = 2;
    drop(guard);
}

fn mutex_waiter_worker(_: usize) {
    match TEST_MUTEX.try_lock() {
        Ok(None) => {}
        _ => {
            MUTEX_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
        }
    }
    let guard = match TEST_MUTEX.lock() {
        Ok(value) => value,
        Err(_) => {
            MUTEX_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
            return;
        }
    };
    if *guard != 2 || TEST_MUTEX.owner() != kernel_threads::current_thread_id().unwrap_or(0) {
        MUTEX_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
    MUTEX_TEST_STAGE.store(2, Ordering::Release);
}

static TEST_SEMAPHORE: KernelSemaphore = KernelSemaphore::new(0, 3);
static SEMAPHORE_TEST_DONE: [AtomicUsize; 2] = [const { AtomicUsize::new(0) }; 2];
static SEMAPHORE_TEST_FAILURES: AtomicUsize = AtomicUsize::new(0);

fn semaphore_waiter_worker(argument: usize) {
    if argument >= 2 || TEST_SEMAPHORE.down().is_err() {
        SEMAPHORE_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
    } else {
        if argument == 0 {
            // Let the second blocked waiter consume its permit before probing
            // the remaining count with the non-blocking path.
            if !kernel_threads::yield_now().unwrap_or(false) {
                SEMAPHORE_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
            }
            if !TEST_SEMAPHORE.try_down().unwrap_or(false)
                || TEST_SEMAPHORE.try_down().unwrap_or(true)
            {
                SEMAPHORE_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
            }
        }
        SEMAPHORE_TEST_DONE[argument].store(1, Ordering::Release);
    }
}

fn semaphore_signaller_worker(_: usize) {
    if TEST_SEMAPHORE.waiter_count().unwrap_or(0) != 2 {
        SEMAPHORE_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
    if TEST_SEMAPHORE.up().ok() != Some(1) {
        SEMAPHORE_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
    if TEST_SEMAPHORE.up().ok() != Some(2) {
        SEMAPHORE_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
    if TEST_SEMAPHORE.up().ok() != Some(3) {
        SEMAPHORE_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
    if TEST_SEMAPHORE.up().is_ok() {
        SEMAPHORE_TEST_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
}

static TEST_CONDVAR_MUTEX: KernelMutex<usize> = KernelMutex::new(0);
static TEST_CONDVAR: KernelCondvar = KernelCondvar::new();
static CONDVAR_DONE: [AtomicUsize; 2] = [const { AtomicUsize::new(0) }; 2];
static CONDVAR_FAILURES: AtomicUsize = AtomicUsize::new(0);

fn condvar_waiter_worker(argument: usize) {
    if argument >= 2 {
        CONDVAR_FAILURES.fetch_add(1, Ordering::AcqRel);
        return;
    }
    let mut guard = match TEST_CONDVAR_MUTEX.lock() {
        Ok(value) => value,
        Err(_) => {
            CONDVAR_FAILURES.fetch_add(1, Ordering::AcqRel);
            return;
        }
    };
    while *guard < 2 {
        guard = match TEST_CONDVAR.wait(guard) {
            Ok(value) => value,
            Err(KernelCondvarWaitError::Wait(reason, value)) => {
                let _diagnostic = reason;
                CONDVAR_FAILURES.fetch_add(1, Ordering::AcqRel);
                drop(value);
                return;
            }
            Err(KernelCondvarWaitError::Reacquire(reason)) => {
                let _diagnostic = reason;
                CONDVAR_FAILURES.fetch_add(1, Ordering::AcqRel);
                return;
            }
            Err(KernelCondvarWaitError::Invalid(reason, value)) => {
                let _diagnostic = reason;
                CONDVAR_FAILURES.fetch_add(1, Ordering::AcqRel);
                drop(value);
                return;
            }
        };
    }
    CONDVAR_DONE[argument].store(1, Ordering::Release);
}

fn condvar_signaller_worker(_: usize) {
    if TEST_CONDVAR.waiter_count().unwrap_or(0) != 2 {
        CONDVAR_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
    let mut guard = match TEST_CONDVAR_MUTEX.lock() {
        Ok(value) => value,
        Err(_) => {
            CONDVAR_FAILURES.fetch_add(1, Ordering::AcqRel);
            return;
        }
    };
    *guard = 1;
    if TEST_CONDVAR.notify_one().ok() != Some(true) {
        CONDVAR_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
    drop(guard);
    if !kernel_threads::yield_now().unwrap_or(false) {
        CONDVAR_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
    let mut guard = match TEST_CONDVAR_MUTEX.lock() {
        Ok(value) => value,
        Err(_) => {
            CONDVAR_FAILURES.fetch_add(1, Ordering::AcqRel);
            return;
        }
    };
    if TEST_CONDVAR.waiter_count().unwrap_or(0) != 2 {
        CONDVAR_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
    *guard = 2;
    if TEST_CONDVAR.notify_all().ok() != Some(2) {
        CONDVAR_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
}

static TEST_TIMEOUT_MUTEX: KernelMutex<usize> = KernelMutex::new(0);
static TEST_TIMEOUT_CONDVAR: KernelCondvar = KernelCondvar::new();
static CONDVAR_TIMEOUT_DONE: AtomicUsize = AtomicUsize::new(0);
static CONDVAR_TIMEOUT_FAILURES: AtomicUsize = AtomicUsize::new(0);

fn condvar_timeout_worker(_: usize) {
    let guard = match TEST_TIMEOUT_MUTEX.lock() {
        Ok(value) => value,
        Err(_) => {
            CONDVAR_TIMEOUT_FAILURES.fetch_add(1, Ordering::AcqRel);
            return;
        }
    };
    let guard = match TEST_TIMEOUT_CONDVAR.wait_timeout(guard, 0) {
        Err(KernelCondvarWaitError::Invalid(_, value)) => value,
        Ok((value, _)) => {
            CONDVAR_TIMEOUT_FAILURES.fetch_add(1, Ordering::AcqRel);
            value
        }
        Err(KernelCondvarWaitError::Wait(_, value)) => value,
        Err(KernelCondvarWaitError::Reacquire(_)) => {
            CONDVAR_TIMEOUT_FAILURES.fetch_add(1, Ordering::AcqRel);
            return;
        }
    };
    match TEST_TIMEOUT_CONDVAR.wait_timeout(guard, 4) {
        Ok((guard, timed_out)) => {
            if !timed_out
                || TEST_TIMEOUT_MUTEX.owner() != kernel_threads::current_thread_id().unwrap_or(0)
            {
                CONDVAR_TIMEOUT_FAILURES.fetch_add(1, Ordering::AcqRel);
            }
            drop(guard);
        }
        Err(KernelCondvarWaitError::Wait(_, guard))
        | Err(KernelCondvarWaitError::Invalid(_, guard)) => {
            CONDVAR_TIMEOUT_FAILURES.fetch_add(1, Ordering::AcqRel);
            drop(guard);
        }
        Err(KernelCondvarWaitError::Reacquire(_)) => {
            CONDVAR_TIMEOUT_FAILURES.fetch_add(1, Ordering::AcqRel);
        }
    }
    CONDVAR_TIMEOUT_DONE.store(1, Ordering::Release);
}

fn condvar_timeout_observer_worker(_: usize) {
    let mut budget = 2_000_000usize;
    while CONDVAR_TIMEOUT_DONE.load(Ordering::Acquire) == 0 && budget != 0 {
        unsafe {
            core::arch::asm!("hlt", options(nomem, nostack));
        }
        budget -= 1;
    }
    if budget == 0 || CONDVAR_TIMEOUT_DONE.load(Ordering::Acquire) == 0 {
        CONDVAR_TIMEOUT_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
}

static TEST_SIGNAL_MUTEX: KernelMutex<usize> = KernelMutex::new(0);
static TEST_SIGNAL_CONDVAR: KernelCondvar = KernelCondvar::new();
static CONDVAR_SIGNAL_DONE: AtomicUsize = AtomicUsize::new(0);
static CONDVAR_SIGNAL_FAILURES: AtomicUsize = AtomicUsize::new(0);

fn condvar_signal_timeout_worker(_: usize) {
    let guard = match TEST_SIGNAL_MUTEX.lock() {
        Ok(value) => value,
        Err(_) => {
            CONDVAR_SIGNAL_FAILURES.fetch_add(1, Ordering::AcqRel);
            return;
        }
    };
    match TEST_SIGNAL_CONDVAR.wait_timeout(guard, 100) {
        Ok((guard, timed_out)) => {
            if timed_out || *guard != 1 {
                CONDVAR_SIGNAL_FAILURES.fetch_add(1, Ordering::AcqRel);
            }
            drop(guard);
        }
        Err(KernelCondvarWaitError::Wait(_, guard))
        | Err(KernelCondvarWaitError::Invalid(_, guard)) => {
            CONDVAR_SIGNAL_FAILURES.fetch_add(1, Ordering::AcqRel);
            drop(guard);
        }
        Err(KernelCondvarWaitError::Reacquire(_)) => {
            CONDVAR_SIGNAL_FAILURES.fetch_add(1, Ordering::AcqRel);
        }
    }
    CONDVAR_SIGNAL_DONE.store(1, Ordering::Release);
}

fn condvar_signal_worker(_: usize) {
    let mut budget = 1_000_000usize;
    while TEST_SIGNAL_CONDVAR.waiter_count().unwrap_or(0) == 0 && budget != 0 {
        core::hint::spin_loop();
        budget -= 1;
    }
    if budget == 0 {
        CONDVAR_SIGNAL_FAILURES.fetch_add(1, Ordering::AcqRel);
        return;
    }
    let mut guard = match TEST_SIGNAL_MUTEX.lock() {
        Ok(value) => value,
        Err(_) => {
            CONDVAR_SIGNAL_FAILURES.fetch_add(1, Ordering::AcqRel);
            return;
        }
    };
    *guard = 1;
    if TEST_SIGNAL_CONDVAR.notify_one().ok() != Some(true) {
        CONDVAR_SIGNAL_FAILURES.fetch_add(1, Ordering::AcqRel);
    }
}

fn run_condition_variable_tests() -> Result<(), &'static str> {
    CONDVAR_DONE[0].store(0, Ordering::Release);
    CONDVAR_DONE[1].store(0, Ordering::Release);
    CONDVAR_FAILURES.store(0, Ordering::Release);
    // No test worker is active yet; the mutex is unlocked and its test value
    // can be reset before publishing the worker set.
    unsafe {
        *TEST_CONDVAR_MUTEX.value.get() = 0;
    }
    let first = kernel_threads::spawn(condvar_waiter_worker, 0)?;
    let second = kernel_threads::spawn(condvar_waiter_worker, 1)?;
    let signaller = kernel_threads::spawn(condvar_signaller_worker, 0)?;
    drive_workers()?;
    if CONDVAR_DONE[0].load(Ordering::Acquire) != 1
        || CONDVAR_DONE[1].load(Ordering::Acquire) != 1
        || CONDVAR_FAILURES.load(Ordering::Acquire) != 0
    {
        return Err("Condition-variable multiple-waiter, notify-one/all, or mutex-reacquisition test failed");
    }
    kernel_threads::reap(first)?;
    kernel_threads::reap(second)?;
    kernel_threads::reap(signaller)?;

    CONDVAR_TIMEOUT_DONE.store(0, Ordering::Release);
    CONDVAR_TIMEOUT_FAILURES.store(0, Ordering::Release);
    let sleeper = kernel_threads::spawn(condvar_timeout_worker, 0)?;
    let observer = kernel_threads::spawn(condvar_timeout_observer_worker, 0)?;
    drive_workers()?;
    if CONDVAR_TIMEOUT_DONE.load(Ordering::Acquire) != 1
        || CONDVAR_TIMEOUT_FAILURES.load(Ordering::Acquire) != 0
    {
        return Err("Condition-variable PIT timeout or mutex reacquisition test failed");
    }
    kernel_threads::reap(sleeper)?;
    kernel_threads::reap(observer)?;

    CONDVAR_SIGNAL_DONE.store(0, Ordering::Release);
    CONDVAR_SIGNAL_FAILURES.store(0, Ordering::Release);
    // No signal-test worker is active yet and the mutex is unlocked.
    unsafe {
        *TEST_SIGNAL_MUTEX.value.get() = 0;
    }
    let waiter = kernel_threads::spawn(condvar_signal_timeout_worker, 0)?;
    let notifier = kernel_threads::spawn(condvar_signal_worker, 0)?;
    drive_workers()?;
    if CONDVAR_SIGNAL_DONE.load(Ordering::Acquire) != 1
        || CONDVAR_SIGNAL_FAILURES.load(Ordering::Acquire) != 0
    {
        return Err("Condition-variable notification-versus-timeout race test failed");
    }
    kernel_threads::reap(waiter)?;
    kernel_threads::reap(notifier)?;
    crate::kprintln!("[KSYNC] PASS: Condition-variable sequence handoff, multiple waiters, notify-one/all, PIT timeout, notification-before-deadline, and mutex reacquisition verified.");
    Ok(())
}

fn drive_workers() -> Result<(), &'static str> {
    let mut yields = 0usize;
    while kernel_threads::active_workers()? != 0 {
        if yields >= 64 || !kernel_threads::yield_now()? {
            return Err("Kernel synchronization self-test stalled");
        }
        yields += 1;
    }
    Ok(())
}

/// Boot-time tests for sleeping mutex ownership, contention handoff,
/// recursive-lock rejection, semaphore wakeup, and bounded permit accounting.
pub fn self_test() -> Result<(), &'static str> {
    MUTEX_TEST_STAGE.store(0, Ordering::Release);
    MUTEX_TEST_FAILURES.store(0, Ordering::Release);
    let owner = kernel_threads::spawn(mutex_owner_worker, 0)?;
    let waiter = kernel_threads::spawn(mutex_waiter_worker, 0)?;
    let mut yields = 0usize;
    while kernel_threads::active_workers()? != 0 {
        if yields >= 64 || !kernel_threads::yield_now()? {
            return Err("Sleeping mutex contention test stalled");
        }
        yields += 1;
    }
    if MUTEX_TEST_STAGE.load(Ordering::Acquire) != 2
        || MUTEX_TEST_FAILURES.load(Ordering::Acquire) != 0
        || TEST_MUTEX.owner() != 0
    {
        return Err("Sleeping mutex ownership, contention handoff, or recursion test failed");
    }
    kernel_threads::reap(owner)?;
    kernel_threads::reap(waiter)?;

    for done in &SEMAPHORE_TEST_DONE {
        done.store(0, Ordering::Release);
    }
    SEMAPHORE_TEST_FAILURES.store(0, Ordering::Release);
    let sem_waiter_a = kernel_threads::spawn(semaphore_waiter_worker, 0)?;
    let sem_waiter_b = kernel_threads::spawn(semaphore_waiter_worker, 1)?;
    let sem_signaller = kernel_threads::spawn(semaphore_signaller_worker, 0)?;
    drive_workers()?;
    if SEMAPHORE_TEST_DONE[0].load(Ordering::Acquire) != 1
        || SEMAPHORE_TEST_DONE[1].load(Ordering::Acquire) != 1
        || SEMAPHORE_TEST_FAILURES.load(Ordering::Acquire) != 0
        || TEST_SEMAPHORE.count() != 0
    {
        return Err("Semaphore blocking, one-at-a-time wakeup, or permit accounting test failed");
    }
    kernel_threads::reap(sem_waiter_a)?;
    kernel_threads::reap(sem_waiter_b)?;
    kernel_threads::reap(sem_signaller)?;
    if kernel_threads::active_workers()? != 0 {
        return Err("Synchronization tests did not restore the worker-table baseline");
    }
    crate::kprintln!("[KSYNC] PASS: Sleeping mutex ownership, recursive-acquire rejection, contention handoff, semaphore blocking/wakeup, and bounded permit accounting verified.");
    run_condition_variable_tests()?;
    Ok(())
}
