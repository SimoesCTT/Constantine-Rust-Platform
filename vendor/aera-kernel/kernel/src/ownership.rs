//! AERA physical-frame ownership record pool.
//!
//! D24-H moves the complete fixed-capacity pool (records and free-list metadata)
//! behind one ranked IRQ-save spin lock. The pool is now serialized across CPUs;
//! this does not by itself make the higher-level TheLevel resource table SMP-safe.
//! Callers retain the existing interrupt-disabled context contract.

use crate::sync::{IrqSpinLock, IrqSpinLockGuard};

const CAPACITY: usize = 16_384;
const NONE: u32 = u32::MAX;
const PAGE_SIZE: u64 = 4096;
const OWNERSHIP_LOCK_RANK: u16 = 20;

#[derive(Clone, Copy)]
struct Record {
    frame: u64,
    next: u32,
    in_use: bool,
}

impl Record {
    const EMPTY: Self = Self {
        frame: 0,
        next: NONE,
        in_use: false,
    };
}

const fn make_records() -> [Record; CAPACITY] {
    let mut records = [Record::EMPTY; CAPACITY];
    let mut index = 0;
    while index < CAPACITY {
        records[index].next = if index + 1 < CAPACITY {
            (index + 1) as u32
        } else {
            NONE
        };
        index += 1;
    }
    records
}

struct Pool {
    records: [Record; CAPACITY],
    free_head: u32,
    free_count: usize,
}

impl Pool {
    const fn new() -> Self {
        Self {
            records: make_records(),
            free_head: 0,
            free_count: CAPACITY,
        }
    }
}

static POOL: IrqSpinLock<Pool> = IrqSpinLock::new(Pool::new(), OWNERSHIP_LOCK_RANK);

fn interrupts_disabled() -> bool {
    let flags: u64;
    unsafe {
        core::arch::asm!("pushfq", "pop {}", out(reg) flags, options(nomem, preserves_flags));
    }
    flags & (1 << 9) == 0
}

fn check_context() -> Result<(), &'static str> {
    if !interrupts_disabled() {
        return Err("Ownership operations require interrupts disabled");
    }
    Ok(())
}

/// Allocate a record for a physical frame. The pool lock serializes both the
/// record and free-list mutation across the BSP and any online AP.
pub(crate) fn allocate(frame: u64) -> Result<u32, &'static str> {
    check_context()?;
    if frame == 0 || frame & (PAGE_SIZE - 1) != 0 {
        return Err("Invalid owned physical frame");
    }
    let mut pool = POOL.lock_irqsave()?;
    let index = pool.free_head;
    if index == NONE {
        return Err("Ownership record pool exhausted");
    }
    if index as usize >= CAPACITY {
        return Err("Corrupt ownership free-list index");
    }
    let old = pool.records[index as usize];
    if old.in_use {
        return Err("Ownership free-list contains an active record");
    }
    if pool.free_count == 0 {
        return Err("Ownership free-count underflow");
    }
    pool.free_head = old.next;
    pool.records[index as usize] = Record {
        frame,
        next: NONE,
        in_use: true,
    };
    pool.free_count -= 1;
    Ok(index)
}

/// Return the physical frame stored in an active record.
pub(crate) fn frame(index: u32) -> Result<u64, &'static str> {
    check_context()?;
    if index as usize >= CAPACITY {
        return Err("Invalid ownership record index");
    }
    let pool = POOL.lock_irqsave()?;
    let record = pool.records[index as usize];
    if !record.in_use || record.frame == 0 {
        return Err("Ownership record is not active");
    }
    Ok(record.frame)
}

/// Return the next record index.
pub(crate) fn next(index: u32) -> Result<u32, &'static str> {
    check_context()?;
    if index as usize >= CAPACITY {
        return Err("Invalid ownership record index");
    }
    let pool = POOL.lock_irqsave()?;
    let record = pool.records[index as usize];
    if !record.in_use {
        return Err("Ownership record is not active");
    }
    Ok(record.next)
}

/// Link an active record to another active record, or NONE.
pub(crate) fn set_next(index: u32, next_index: u32) -> Result<(), &'static str> {
    check_context()?;
    if index as usize >= CAPACITY {
        return Err("Invalid ownership record index");
    }
    if next_index != NONE && next_index as usize >= CAPACITY {
        return Err("Invalid next ownership record index");
    }
    let mut pool = POOL.lock_irqsave()?;
    if !pool.records[index as usize].in_use {
        return Err("Ownership record is not active");
    }
    if next_index != NONE && !pool.records[next_index as usize].in_use {
        return Err("Ownership record is not active");
    }
    pool.records[index as usize].next = next_index;
    Ok(())
}

/// Return an active record to the global free list.
pub(crate) fn release(index: u32) -> Result<(), &'static str> {
    check_context()?;
    if index as usize >= CAPACITY {
        return Err("Invalid ownership record index");
    }
    let mut pool = POOL.lock_irqsave()?;
    let mut value = pool.records[index as usize];
    if !value.in_use {
        return Err("Ownership record was already released");
    }
    if pool.free_count >= CAPACITY {
        return Err("Ownership free-count overflow");
    }
    value.frame = 0;
    value.next = pool.free_head;
    value.in_use = false;
    pool.records[index as usize] = value;
    pool.free_head = index;
    pool.free_count += 1;
    Ok(())
}

/// D24-H test-only lock hold. The wrapper intentionally exposes no pool data;
/// it exists solely to force an AP ownership operation to contend on the real
/// production pool lock during the boot-time cross-core test.
pub(crate) struct ContentionGuard {
    _guard: IrqSpinLockGuard<'static, Pool>,
}

pub(crate) fn hold_for_contention_test() -> Result<ContentionGuard, &'static str> {
    Ok(ContentionGuard {
        _guard: POOL.lock_irqsave()?,
    })
}

/// Test-only snapshot that uses the same production lock but does not require
/// the caller to enter the ownership API's interrupt-disabled context.
pub(crate) fn test_available() -> Result<usize, &'static str> {
    let pool = POOL.lock_irqsave()?;
    Ok(pool.free_count)
}
