//! Bounded PS/2 auxiliary-device input path (standard three-byte packets).
//! IRQ12 only samples controller status/data and publishes decoded packets.
//! No allocation, formatting, locks, or IPC occurs in interrupt context.
use core::arch::asm;
use core::cell::UnsafeCell;
use core::mem::MaybeUninit;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};

const STATUS: u16 = 0x64;
const DATA: u16 = 0x60;
const WAIT_SPINS: usize = 1_000_000;
pub const EVENT_CAPACITY: usize = 32;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct MouseEvent {
    pub dx: i16,
    /// Positive values represent upward movement (PS/2 Y is inverted).
    pub dy: i16,
    pub buttons: u8,
}

#[derive(Clone, Copy)]
pub struct PacketDecoder {
    bytes: [u8; 3],
    index: u8,
}
impl PacketDecoder {
    pub const fn new() -> Self {
        Self {
            bytes: [0; 3],
            index: 0,
        }
    }
    pub fn feed(&mut self, byte: u8) -> Option<MouseEvent> {
        if self.index == 0 {
            // Bit 3 is always set in a valid first byte; use it to regain sync.
            if byte & 0x08 == 0 {
                return None;
            }
            self.bytes[0] = byte;
            self.index = 1;
            return None;
        }
        self.bytes[self.index as usize] = byte;
        self.index += 1;
        if self.index != 3 {
            return None;
        }
        self.index = 0;
        let flags = self.bytes[0];
        // Overflow means the signed movement saturated; discard rather than
        // publishing a misleading displacement.
        if flags & 0xc0 != 0 {
            return None;
        }
        let x = self.bytes[1] as i16 - if flags & 0x10 != 0 { 256 } else { 0 };
        let raw_y = self.bytes[2] as i16 - if flags & 0x20 != 0 { 256 } else { 0 };
        Some(MouseEvent {
            dx: x,
            dy: -raw_y,
            buttons: flags & 0x07,
        })
    }
}

pub struct EventQueue {
    slots: [UnsafeCell<MaybeUninit<MouseEvent>>; EVENT_CAPACITY],
    head: AtomicU32,
    tail: AtomicU32,
    dropped: AtomicU64,
}
unsafe impl Sync for EventQueue {}
impl EventQueue {
    pub const fn new() -> Self {
        Self {
            slots: [const { UnsafeCell::new(MaybeUninit::uninit()) }; EVENT_CAPACITY],
            head: AtomicU32::new(0),
            tail: AtomicU32::new(0),
            dropped: AtomicU64::new(0),
        }
    }
    fn push(&self, event: MouseEvent) -> bool {
        let h = self.head.load(Ordering::Relaxed);
        let t = self.tail.load(Ordering::Acquire);
        if h.wrapping_sub(t) as usize >= EVENT_CAPACITY {
            self.dropped.fetch_add(1, Ordering::Relaxed);
            return false;
        }
        unsafe {
            (*self.slots[h as usize % EVENT_CAPACITY].get()).write(event);
        }
        self.head.store(h.wrapping_add(1), Ordering::Release);
        true
    }
    pub fn pop(&self) -> Option<MouseEvent> {
        let t = self.tail.load(Ordering::Relaxed);
        let h = self.head.load(Ordering::Acquire);
        if t == h {
            return None;
        }
        let event = unsafe { (*self.slots[t as usize % EVENT_CAPACITY].get()).assume_init_read() };
        self.tail.store(t.wrapping_add(1), Ordering::Release);
        Some(event)
    }
    pub fn len(&self) -> usize {
        self.head
            .load(Ordering::Acquire)
            .wrapping_sub(self.tail.load(Ordering::Acquire)) as usize
    }
    pub fn dropped(&self) -> u64 {
        self.dropped.load(Ordering::Acquire)
    }
}
static EVENTS: EventQueue = EventQueue::new();
static mut DECODER: PacketDecoder = PacketDecoder::new();
static READY: AtomicBool = AtomicBool::new(false);
static IRQ_COUNT: AtomicU64 = AtomicU64::new(0);
static PACKETS: AtomicU64 = AtomicU64::new(0);
static EMPTY: AtomicU64 = AtomicU64::new(0);
static DATA_BYTES: AtomicU64 = AtomicU64::new(0);
static AUXILIARY_BYTES: AtomicU64 = AtomicU64::new(0);
static NON_AUX_BYTES: AtomicU64 = AtomicU64::new(0);
static QUEUED: AtomicU64 = AtomicU64::new(0);
static TRACE_IRQS: AtomicU32 = AtomicU32::new(0);
const TRACE_IRQ_LIMIT: u32 = 512;

#[inline]
unsafe fn inb(port: u16) -> u8 {
    let v: u8;
    asm!("in al, dx", in("dx") port, out("al") v, options(nomem, nostack, preserves_flags));
    v
}
#[inline]
unsafe fn outb(port: u16, value: u8) {
    asm!("out dx, al", in("dx") port, in("al") value, options(nomem, nostack, preserves_flags));
}
fn wait_input_clear() -> Result<(), &'static str> {
    for _ in 0..WAIT_SPINS {
        if unsafe { inb(STATUS) } & 2 == 0 {
            return Ok(());
        }
        core::hint::spin_loop();
    }
    Err("8042 input buffer timeout")
}
fn wait_output() -> Result<u8, &'static str> {
    for _ in 0..WAIT_SPINS {
        let s = unsafe { inb(STATUS) };
        if s & 1 != 0 {
            return Ok(s);
        }
        core::hint::spin_loop();
    }
    Err("8042 auxiliary response timeout")
}
fn command(cmd: u8) -> Result<(), &'static str> {
    wait_input_clear()?;
    unsafe {
        outb(STATUS, cmd);
    }
    Ok(())
}
fn config_write(value: u8) -> Result<(), &'static str> {
    command(0x60)?;
    wait_input_clear()?;
    unsafe {
        outb(DATA, value);
    }
    Ok(())
}
fn mouse_command(value: u8) -> Result<u8, &'static str> {
    wait_input_clear()?;
    unsafe {
        outb(STATUS, 0xd4);
    }
    wait_input_clear()?;
    unsafe {
        outb(DATA, value);
    }
    let status = wait_output()?;
    if status & 0x20 == 0 {
        let _ = unsafe { inb(DATA) };
        return Err("8042 response was not from auxiliary device");
    }
    if status & 0xc0 != 0 {
        let _ = unsafe { inb(DATA) };
        return Err("8042 auxiliary response parity/timeout error");
    }
    Ok(unsafe { inb(DATA) })
}

/// Configure the auxiliary PS/2 port and route MADT IRQ12 to vector 0x2c.
/// Called on the BSP with CPU interrupts disabled after IDT/xAPIC setup.
pub unsafe fn init_hardware() -> Result<(), &'static str> {
    if READY.load(Ordering::Acquire) {
        return Err("PS/2 mouse is already initialized");
    }
    command(0xa7)?; // Disable auxiliary port while configuring.
    command(0x20)?;
    let _ = wait_output()?;
    let mut cfg = inb(DATA);
    cfg &= !0x02;
    cfg |= 0x20; // IRQ12 disabled; auxiliary clock disabled.
    config_write(cfg)?;
    command(0xa8)?; // Enable auxiliary clock.
    cfg &= !0x20;
    if mouse_command(0xf5)? != 0xfa {
        return Err("mouse did not ACK disable-reporting");
    }
    if mouse_command(0xf6)? != 0xfa {
        return Err("mouse did not ACK defaults");
    }
    if mouse_command(0xf4)? != 0xfa {
        return Err("mouse did not ACK enable-reporting");
    }
    crate::apic::route_isa_irq(crate::acpi::irq12_gsi(), crate::acpi::irq12_flags(), 0x2c)?;
    cfg |= 0x02;
    cfg &= !0x20;
    config_write(cfg)?;
    READY.store(true, Ordering::Release);
    Ok(())
}

#[inline(always)]
fn trace_byte(byte: u8) {
    unsafe {
        crate::serial::debugcon_byte(byte);
    }
}
#[inline(always)]
fn trace_hex(value: u8) {
    const HEX: &[u8; 16] = b"0123456789ABCDEF";
    trace_byte(HEX[(value >> 4) as usize]);
    trace_byte(HEX[(value & 0x0f) as usize]);
}
#[inline(always)]
fn trace_hex16(value: i16) {
    trace_hex((value as u16 >> 8) as u8);
    trace_hex(value as u8);
}
#[inline(always)]
fn trace_irq_prefix() -> bool {
    let sequence = TRACE_IRQS.fetch_add(1, Ordering::Relaxed);
    if sequence >= TRACE_IRQ_LIMIT {
        return false;
    }
    for byte in b"|IRQ12|" {
        trace_byte(*byte);
    }
    true
}

/// IRQ12 top half. It reads at most one auxiliary byte and publishes only a
/// complete packet. A capped debugcon trace makes actual hardware delivery
/// distinguishable from controller initialisation and decoder self-tests.
pub fn on_irq() {
    IRQ_COUNT.fetch_add(1, Ordering::Relaxed);
    let traced = trace_irq_prefix();
    let status = unsafe { inb(STATUS) };
    if status & 1 == 0 {
        EMPTY.fetch_add(1, Ordering::Relaxed);
        if traced {
            for byte in b"|EMPTY|" {
                trace_byte(*byte);
            }
        }
        return;
    }
    let byte = unsafe { inb(DATA) };
    DATA_BYTES.fetch_add(1, Ordering::Relaxed);
    if status & 0x20 == 0 {
        NON_AUX_BYTES.fetch_add(1, Ordering::Relaxed);
        if traced {
            for b in b"|NONAUX:" {
                trace_byte(*b);
            }
            trace_hex(byte);
            trace_byte(b'|');
        }
        return;
    }
    AUXILIARY_BYTES.fetch_add(1, Ordering::Relaxed);
    if traced {
        for b in b"|MB:" {
            trace_byte(*b);
        }
        trace_hex(byte);
        trace_byte(b'|');
    }
    if let Some(event) = unsafe { (*core::ptr::addr_of_mut!(DECODER)).feed(byte) } {
        PACKETS.fetch_add(1, Ordering::Relaxed);
        let queued = EVENTS.push(event);
        if queued {
            QUEUED.fetch_add(1, Ordering::Relaxed);
        }
        if traced {
            for b in b"|MP:" {
                trace_byte(*b);
            }
            trace_hex16(event.dx);
            trace_byte(b',');
            trace_hex16(event.dy);
            trace_byte(b',');
            trace_hex(event.buttons);
            trace_byte(if queued { b'Q' } else { b'D' });
            trace_byte(b'|');
        }
    }
}
pub fn hardware_ready() -> bool {
    READY.load(Ordering::Acquire)
}
pub fn next_event() -> Option<MouseEvent> {
    EVENTS.pop()
}
/// IRQ12, complete packets, empty IRQs, queue drops, queued events, bytes,
/// auxiliary bytes, non-auxiliary bytes, and current queue depth.
pub fn diagnostics() -> (u64, u64, u64, u64, u64, u64, u64, usize) {
    (
        IRQ_COUNT.load(Ordering::Acquire),
        PACKETS.load(Ordering::Acquire),
        EMPTY.load(Ordering::Acquire),
        EVENTS.dropped(),
        QUEUED.load(Ordering::Acquire),
        DATA_BYTES.load(Ordering::Acquire),
        AUXILIARY_BYTES.load(Ordering::Acquire),
        EVENTS.len(),
    )
}

pub fn self_test() -> Result<(), &'static str> {
    let mut d = PacketDecoder::new();
    if d.feed(0x00).is_some() {
        return Err("mouse packet synchronisation accepted invalid header");
    }
    if d.feed(0x09).is_some() || d.feed(5).is_some() {
        return Err("partial mouse packet emitted early");
    }
    let e = d.feed(3).ok_or("complete mouse packet was not emitted")?;
    if e.dx != 5 || e.dy != -3 || e.buttons != 1 {
        return Err("mouse packet movement/button decode failed");
    }
    if d.feed(0x48).is_some() || d.feed(0xfb).is_some() {
        return Err("overflow packet emitted before completion");
    }
    if d.feed(0xff).is_some() {
        return Err("overflow packet was not discarded");
    }
    if d.feed(0x38).is_some() || d.feed(0xfe).is_some() {
        return Err("negative packet emitted early");
    }
    let e = d.feed(0xfd).ok_or("negative packet was not emitted")?;
    if e.dx != -2 || e.dy != 3 || e.buttons != 0 {
        return Err("signed mouse movement decode failed");
    }
    Ok(())
}
