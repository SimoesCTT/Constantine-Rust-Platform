//! D21 PIT clock source (delivered through IOAPIC when available, PIC otherwise).
//!
//! IRQ0 runs at approximately 100 Hz. The hard interrupt path performs atomic
//! accounting and, at the end of a five-tick quantum, a non-blocking Ring-3
//! context switch. It never allocates, logs, or waits on a lock.

use core::arch::asm;
use core::sync::atomic::{AtomicU64, Ordering};

const PIT_INPUT_HZ: u32 = 1_193_182;
const TICK_HZ: u32 = 100;
static TICKS: AtomicU64 = AtomicU64::new(0);
const QUANTUM_TICKS: u8 = 5;

unsafe fn outb(port: u16, value: u8) {
    asm!("out dx, al", in("dx") port, in("al") value, options(nomem, nostack, preserves_flags));
}

/// Configure PIT channel 0 in rate-generator mode. The caller must have IF=0
/// and the IDT IRQ0 gate installed; the APIC or PIC route must already be ready.
pub unsafe fn init() {
    let divisor = (PIT_INPUT_HZ / TICK_HZ) as u16;
    outb(0x43, 0x34); // channel 0, lobyte/hibyte, mode 2, binary
    outb(0x40, (divisor & 0xff) as u8);
    outb(0x40, (divisor >> 8) as u8);
    if !crate::apic::using_apic() {
        crate::pic::remap();
    }
    TICKS.store(0, Ordering::SeqCst);
    let local = crate::cpu::current();
    local.scheduler_ticks.store(0, Ordering::SeqCst);
    local.scheduler_active_ticks.store(0, Ordering::SeqCst);
    local.scheduler_idle_ticks.store(0, Ordering::SeqCst);
    local.idle_sleeping.store(false, Ordering::SeqCst);
    local.scheduler_quantum_elapsed.store(0, Ordering::SeqCst);
    local.scheduler_preemptions.store(0, Ordering::SeqCst);
    local
        .scheduler_preemption_failures
        .store(0, Ordering::SeqCst);
}

/// Called only from the IRQ0 interrupt-gate path.
#[inline]
pub fn on_timer_interrupt(woke_from_idle: bool) {
    TICKS.fetch_add(1, Ordering::Relaxed);
    crate::cpu::record_scheduler_tick(woke_from_idle);
}

/// Monotonic number of delivered PIT ticks since initialization.
#[inline]
pub fn ticks() -> u64 {
    TICKS.load(Ordering::Relaxed)
}

/// Clock frequency used by the current PIT configuration.
pub const fn frequency_hz() -> u32 {
    TICK_HZ
}

/// Number of local timer ticks in one scheduling quantum.
pub const fn quantum_ticks() -> u8 {
    QUANTUM_TICKS
}

/// Return true once per five delivered PIT ticks. Called only from IRQ0.
#[inline]
pub fn quantum_expired() -> bool {
    let elapsed = crate::cpu::current()
        .scheduler_quantum_elapsed
        .fetch_add(1, Ordering::Relaxed)
        + 1;
    if elapsed >= QUANTUM_TICKS {
        crate::cpu::current()
            .scheduler_quantum_elapsed
            .store(0, Ordering::Relaxed);
        true
    } else {
        false
    }
}

/// Reset the running process's accounting after a voluntary yield/switch.
#[inline]
pub fn reset_quantum() {
    crate::cpu::current()
        .scheduler_quantum_elapsed
        .store(0, Ordering::Relaxed);
}

#[inline]
pub fn record_preemption() {
    crate::cpu::current()
        .scheduler_preemptions
        .fetch_add(1, Ordering::Relaxed);
}

#[inline]
pub fn record_preemption_failure() {
    crate::cpu::current()
        .scheduler_preemption_failures
        .fetch_add(1, Ordering::Relaxed);
}

#[inline]
pub fn preemptions() -> u64 {
    crate::cpu::current()
        .scheduler_preemptions
        .load(Ordering::Relaxed)
}

#[inline]
pub fn preemption_failures() -> u64 {
    crate::cpu::current()
        .scheduler_preemption_failures
        .load(Ordering::Relaxed)
}

/// Verify that the configured interrupt route actually delivers PIT IRQ0.
///
/// This runs on the boot CPU in Ring 0 after IDT, APIC/PIC and PIT setup.
/// Kernel-mode timer interrupts only update the monotonic clock and scan the
/// bounded sleeper table; they do not trigger process preemption. A finite
/// spin budget prevents a broken route from hanging boot forever.
pub fn verify_irq_delivery() -> Result<u64, &'static str> {
    const REQUIRED_TICKS: u64 = 3;
    const SPIN_BUDGET: u64 = 100_000_000;

    let start = ticks();
    unsafe {
        asm!("sti", options(nostack));
    }

    let mut remaining = SPIN_BUDGET;
    while ticks().wrapping_sub(start) < REQUIRED_TICKS && remaining != 0 {
        core::hint::spin_loop();
        remaining -= 1;
    }

    unsafe {
        asm!("cli", options(nostack));
    }

    let delivered = ticks().wrapping_sub(start);
    if delivered >= REQUIRED_TICKS {
        Ok(delivered)
    } else {
        Err("PIT IRQ0 did not deliver three ticks within the bounded probe")
    }
}
