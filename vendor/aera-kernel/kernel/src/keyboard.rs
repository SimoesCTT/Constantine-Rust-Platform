//! Bounded PS/2 Set-1 keyboard event core.
//!
//! This module separates scan-code decoding from controller protocol.
//! The IRQ1 top half reads port 0x60 and calls `decode_scancode`; a future
//! Ring-3 input broker will drain `EVENTS` through capability-mediated IPC.
//! No allocation, formatting, locks, or IPC is performed by the decoder.

use core::arch::asm;
use core::cell::UnsafeCell;
use core::mem::MaybeUninit;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};

pub const EVENT_CAPACITY: usize = 64;
pub const MOD_SHIFT: u8 = 1 << 0;
pub const MOD_CTRL: u8 = 1 << 1;
pub const MOD_ALT: u8 = 1 << 2;
pub const MOD_CAPS_LOCK: u8 = 1 << 3;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct KeyEvent {
    /// Set-1 make code; bit 8 is set for an E0-prefixed key.
    pub keycode: u16,
    /// ASCII translation for printable make events; zero otherwise.
    pub ascii: u8,
    /// True for make, false for break.
    pub pressed: bool,
    /// Modifier state after applying this event.
    pub modifiers: u8,
}

#[derive(Clone, Copy)]
pub struct Decoder {
    extended: bool,
    pause_remaining: u8,
    left_shift: bool,
    right_shift: bool,
    ctrl: bool,
    alt: bool,
    caps_lock: bool,
    caps_down: bool,
}

impl Decoder {
    pub const fn new() -> Self {
        Self {
            extended: false,
            pause_remaining: 0,
            left_shift: false,
            right_shift: false,
            ctrl: false,
            alt: false,
            caps_lock: false,
            caps_down: false,
        }
    }

    fn modifiers(&self) -> u8 {
        (if self.left_shift || self.right_shift {
            MOD_SHIFT
        } else {
            0
        }) | (if self.ctrl { MOD_CTRL } else { 0 })
            | (if self.alt { MOD_ALT } else { 0 })
            | (if self.caps_lock { MOD_CAPS_LOCK } else { 0 })
    }

    /// Decode one byte from PS/2 Set-1. Prefix bytes do not produce events.
    pub fn decode(&mut self, byte: u8) -> Option<KeyEvent> {
        if self.pause_remaining != 0 {
            self.pause_remaining -= 1;
            return None;
        }
        if byte == 0xe0 {
            self.extended = true;
            return None;
        }
        // Set-1 Pause is the six-byte E1 sequence. Consume its five trailing
        // bytes so they cannot be misreported as ordinary modifier/key events.
        if byte == 0xe1 {
            self.extended = false;
            self.pause_remaining = 5;
            return None;
        }
        let extended = core::mem::replace(&mut self.extended, false);
        let pressed = byte & 0x80 == 0;
        let code = byte & 0x7f;

        if !extended {
            match code {
                0x2a => self.left_shift = pressed,
                0x36 => self.right_shift = pressed,
                0x1d => self.ctrl = pressed,
                0x38 => self.alt = pressed,
                0x3a => {
                    if pressed && !self.caps_down {
                        self.caps_lock = !self.caps_lock;
                    }
                    self.caps_down = pressed;
                }
                _ => {}
            }
        } else if code == 0x1d {
            self.ctrl = pressed;
        } else if code == 0x38 {
            self.alt = pressed;
        }

        let modifiers = self.modifiers();
        let ascii = if pressed && !extended {
            translate_ascii(code, modifiers)
        } else {
            0
        };
        Some(KeyEvent {
            keycode: code as u16 | if extended { 0x100 } else { 0 },
            ascii,
            pressed,
            modifiers,
        })
    }
}

fn translate_ascii(code: u8, modifiers: u8) -> u8 {
    let shift = modifiers & MOD_SHIFT != 0;
    let caps = modifiers & MOD_CAPS_LOCK != 0;
    let letter = match code {
        0x10 => b'q',
        0x11 => b'w',
        0x12 => b'e',
        0x13 => b'r',
        0x14 => b't',
        0x15 => b'y',
        0x16 => b'u',
        0x17 => b'i',
        0x18 => b'o',
        0x19 => b'p',
        0x1e => b'a',
        0x1f => b's',
        0x20 => b'd',
        0x21 => b'f',
        0x22 => b'g',
        0x23 => b'h',
        0x24 => b'j',
        0x25 => b'k',
        0x26 => b'l',
        0x2c => b'z',
        0x2d => b'x',
        0x2e => b'c',
        0x2f => b'v',
        0x30 => b'b',
        0x31 => b'n',
        0x32 => b'm',
        _ => 0,
    };
    if letter != 0 {
        return if shift ^ caps {
            letter.to_ascii_uppercase()
        } else {
            letter
        };
    }
    match code {
        0x02..=0x0b => {
            const NORMAL: &[u8; 10] = b"1234567890";
            const SHIFTED: &[u8; 10] = b"!@#$%^&*()";
            let index = (code - 0x02) as usize;
            if shift {
                SHIFTED[index]
            } else {
                NORMAL[index]
            }
        }
        0x0c => {
            if shift {
                b'_'
            } else {
                b'-'
            }
        }
        0x0d => {
            if shift {
                b'+'
            } else {
                b'='
            }
        }
        0x1a => {
            if shift {
                b'{'
            } else {
                b'['
            }
        }
        0x1b => {
            if shift {
                b'}'
            } else {
                b']'
            }
        }
        0x27 => {
            if shift {
                b':'
            } else {
                b';'
            }
        }
        0x28 => {
            if shift {
                b'"'
            } else {
                b'\''
            }
        }
        0x29 => {
            if shift {
                b'~'
            } else {
                b'`'
            }
        }
        0x2b => {
            if shift {
                b'|'
            } else {
                b'\\'
            }
        }
        0x33 => {
            if shift {
                b'<'
            } else {
                b','
            }
        }
        0x34 => {
            if shift {
                b'>'
            } else {
                b'.'
            }
        }
        0x35 => {
            if shift {
                b'?'
            } else {
                b'/'
            }
        }
        0x39 => b' ',
        0x1c => b'\n',
        0x0e => 0x08,
        0x0f => b'\t',
        _ => 0,
    }
}

/// Single-producer/single-consumer queue. IRQ1 is the only producer and one
/// broker is the only consumer. Overflow drops the newest event and increments
/// a counter; it never overwrites unread input or blocks the interrupt path.
pub struct EventQueue {
    slots: [UnsafeCell<MaybeUninit<KeyEvent>>; EVENT_CAPACITY],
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

    pub fn push_from_irq(&self, event: KeyEvent) -> bool {
        let head = self.head.load(Ordering::Relaxed);
        let tail = self.tail.load(Ordering::Acquire);
        if head.wrapping_sub(tail) as usize >= EVENT_CAPACITY {
            self.dropped.fetch_add(1, Ordering::Relaxed);
            return false;
        }
        let slot = (head as usize) % EVENT_CAPACITY;
        unsafe {
            (*self.slots[slot].get()).write(event);
        }
        self.head.store(head.wrapping_add(1), Ordering::Release);
        true
    }

    pub fn pop(&self) -> Option<KeyEvent> {
        let tail = self.tail.load(Ordering::Relaxed);
        let head = self.head.load(Ordering::Acquire);
        if tail == head {
            return None;
        }
        let slot = (tail as usize) % EVENT_CAPACITY;
        let event = unsafe { (*self.slots[slot].get()).assume_init_read() };
        self.tail.store(tail.wrapping_add(1), Ordering::Release);
        Some(event)
    }

    pub fn dropped(&self) -> u64 {
        self.dropped.load(Ordering::Acquire)
    }

    pub fn len(&self) -> usize {
        self.head
            .load(Ordering::Acquire)
            .wrapping_sub(self.tail.load(Ordering::Acquire)) as usize
    }
}

static EVENTS: EventQueue = EventQueue::new();
static mut DECODER: Decoder = Decoder::new();
static HARDWARE_READY: AtomicBool = AtomicBool::new(false);
static IRQ_ENTRIES: AtomicU64 = AtomicU64::new(0);
static EMPTY_IRQS: AtomicU64 = AtomicU64::new(0);
static DATA_BYTES: AtomicU64 = AtomicU64::new(0);
static AUXILIARY_BYTES: AtomicU64 = AtomicU64::new(0);
static SCANCODE_BYTES: AtomicU64 = AtomicU64::new(0);
static DECODED_EVENTS: AtomicU64 = AtomicU64::new(0);
static QUEUED_EVENTS: AtomicU64 = AtomicU64::new(0);
static TRACE_IRQS: AtomicU32 = AtomicU32::new(0);
const TRACE_IRQ_LIMIT: u32 = 512;

/// Monotonic counters sampled outside interrupt context by diagnostics or the
/// future Ring-3 input broker. Counts are BSP IRQ1-only until SMP input routing.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct InputDiagnostics {
    pub irq_entries: u64,
    pub empty_irqs: u64,
    pub data_bytes: u64,
    pub auxiliary_bytes: u64,
    pub scancode_bytes: u64,
    pub decoded_events: u64,
    pub queued_events: u64,
    pub dropped_events: u64,
    pub queued_now: usize,
}
const STATUS_PORT: u16 = 0x64;
const DATA_PORT: u16 = 0x60;
const WAIT_SPINS: usize = 1_000_000;

#[inline]
unsafe fn inb(port: u16) -> u8 {
    let value: u8;
    asm!("in al, dx", in("dx") port, out("al") value, options(nomem, nostack, preserves_flags));
    value
}

#[inline]
unsafe fn outb(port: u16, value: u8) {
    asm!("out dx, al", in("dx") port, in("al") value, options(nomem, nostack, preserves_flags));
}

fn wait_input_clear() -> Result<(), &'static str> {
    for _ in 0..WAIT_SPINS {
        if unsafe { inb(STATUS_PORT) } & 0x02 == 0 {
            return Ok(());
        }
        core::hint::spin_loop();
    }
    Err("8042 input buffer did not clear")
}

fn wait_output_full() -> Result<u8, &'static str> {
    for _ in 0..WAIT_SPINS {
        let status = unsafe { inb(STATUS_PORT) };
        if status & 0x01 != 0 {
            return Ok(status);
        }
        core::hint::spin_loop();
    }
    Err("8042 output buffer timed out")
}

fn controller_command(command: u8) -> Result<(), &'static str> {
    wait_input_clear()?;
    unsafe {
        outb(STATUS_PORT, command);
    }
    Ok(())
}

fn controller_write_config(config: u8) -> Result<(), &'static str> {
    controller_command(0x60)?;
    wait_input_clear()?;
    unsafe {
        outb(DATA_PORT, config);
    }
    Ok(())
}

fn keyboard_command(command: u8) -> Result<u8, &'static str> {
    wait_input_clear()?;
    unsafe {
        outb(DATA_PORT, command);
    }
    let status = wait_output_full()?;
    if status & 0xc0 != 0 {
        let _ = unsafe { inb(DATA_PORT) };
        return Err("8042 reported a timeout or parity error");
    }
    if status & 0x20 != 0 {
        let _ = unsafe { inb(DATA_PORT) };
        return Err("8042 returned auxiliary data during keyboard command");
    }
    Ok(unsafe { inb(DATA_PORT) })
}

/// Initialize the legacy 8042 controller and enable the keyboard IRQ1 path.
/// Call on the BSP with CPU interrupts disabled, after IDT and IOAPIC setup.
pub unsafe fn init_hardware() -> Result<(), &'static str> {
    if HARDWARE_READY.load(Ordering::Acquire) {
        return Err("PS/2 keyboard is already initialized");
    }
    controller_command(0xad)?; // Disable first PS/2 port.
    controller_command(0xa7)?; // Disable auxiliary port until mouse support lands.
    for _ in 0..32 {
        if inb(STATUS_PORT) & 0x01 == 0 {
            break;
        }
        let _ = inb(DATA_PORT);
    }
    controller_command(0x20)?; // Read controller configuration byte.
    let _ = wait_output_full()?;
    let mut config = inb(DATA_PORT);
    config &= !0x03; // Keep both controller IRQ enables clear during setup.
    config |= 0x40; // Enable controller Set-1 translation.
    controller_write_config(config)?;
    controller_command(0xae)?; // Enable keyboard port.
    config &= !(1 << 4); // Mirror the controller's keyboard-clock-enable state.
    let ack = keyboard_command(0xf5)?; // Disable scanning while route is installed.
    if ack != 0xfa {
        return Err("PS/2 keyboard did not ACK disable-scanning command");
    }
    // Clear any bytes emitted while the device was being configured.
    for _ in 0..16 {
        if inb(STATUS_PORT) & 0x01 == 0 {
            break;
        }
        let _ = inb(DATA_PORT);
    }
    // Start scanning and consume its ACK while controller IRQ1 is still
    // disabled. Enabling IRQ1 before this command lets the ACK assert the
    // interrupt line while keyboard_command() simultaneously polls and
    // consumes the byte; the latched edge then arrives later as an empty IRQ.
    // That exact IRQ1/EMPTY-only signature was observed in the 2026-11-27
    // QEMU trace. Keep the route and controller IRQ masked until the ACK is
    // consumed, then enable delivery as the final hardware step.
    let ack = keyboard_command(0xf4)?; // Enable scanning with IRQ1 still disabled.
    if ack != 0xfa {
        return Err("PS/2 keyboard did not ACK enable-scanning command");
    }

    crate::apic::route_isa_irq(crate::acpi::irq1_gsi(), crate::acpi::irq1_flags(), 0x21)?;
    config |= 0x01; // Enable only the keyboard IRQ after command polling is complete.
    config &= !0x02; // Auxiliary IRQ remains disabled.
    controller_write_config(config)?;
    HARDWARE_READY.store(true, Ordering::Release);
    Ok(())
}

#[inline(always)]
fn trace_byte(byte: u8) {
    // QEMU's independent debugcon is a lock-free diagnostic sink. Only the
    // first TRACE_IRQ_LIMIT IRQs are traced; normal operation remains bounded.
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
fn trace_irq_prefix() -> bool {
    let sequence = TRACE_IRQS.fetch_add(1, Ordering::Relaxed);
    if sequence >= TRACE_IRQ_LIMIT {
        return false;
    }
    for byte in b"|IRQ1|" {
        trace_byte(*byte);
    }
    true
}

/// IRQ1 top half: read at most one controller byte, decode it, and publish to
/// the fixed SPSC queue. No allocation, locks, formatting, serial logging or
/// IPC is performed. A capped ASCII trace goes only to QEMU debugcon.
pub fn on_irq() {
    IRQ_ENTRIES.fetch_add(1, Ordering::Relaxed);
    let traced = trace_irq_prefix();
    let status = unsafe { inb(STATUS_PORT) };
    if status & 0x01 == 0 {
        EMPTY_IRQS.fetch_add(1, Ordering::Relaxed);
        if traced {
            for byte in b"|EMPTY|" {
                trace_byte(*byte);
            }
        }
        return;
    }

    let byte = unsafe { inb(DATA_PORT) };
    DATA_BYTES.fetch_add(1, Ordering::Relaxed);
    if status & 0x20 != 0 {
        AUXILIARY_BYTES.fetch_add(1, Ordering::Relaxed);
        if traced {
            for b in b"|AUX:" {
                trace_byte(*b);
            }
            trace_hex(byte);
            trace_byte(b'|');
        }
        return;
    }

    SCANCODE_BYTES.fetch_add(1, Ordering::Relaxed);
    if traced {
        for b in b"|SC:" {
            trace_byte(*b);
        }
        trace_hex(byte);
        trace_byte(b'|');
    }
    if let Some((event, queued)) = unsafe { decode_and_publish(byte) } {
        DECODED_EVENTS.fetch_add(1, Ordering::Relaxed);
        if queued {
            QUEUED_EVENTS.fetch_add(1, Ordering::Relaxed);
        }
        if traced {
            for b in b"|EV:" {
                trace_byte(*b);
            }
            let code = event.keycode;
            trace_byte(b"0123456789ABCDEF"[((code >> 8) & 0x0f) as usize]);
            trace_hex(code as u8);
            trace_byte(if event.pressed { b'+' } else { b'-' });
            trace_hex(event.ascii);
            trace_byte(if queued { b'Q' } else { b'D' });
            trace_byte(b'|');
        }
    }
}

pub fn hardware_ready() -> bool {
    HARDWARE_READY.load(Ordering::Acquire)
}
/// Compatibility accessor: counts IRQ1 entries, including empty/spurious ones.
pub fn irq_count() -> u64 {
    IRQ_ENTRIES.load(Ordering::Acquire)
}

pub fn diagnostics() -> InputDiagnostics {
    InputDiagnostics {
        irq_entries: IRQ_ENTRIES.load(Ordering::Acquire),
        empty_irqs: EMPTY_IRQS.load(Ordering::Acquire),
        data_bytes: DATA_BYTES.load(Ordering::Acquire),
        auxiliary_bytes: AUXILIARY_BYTES.load(Ordering::Acquire),
        scancode_bytes: SCANCODE_BYTES.load(Ordering::Acquire),
        decoded_events: DECODED_EVENTS.load(Ordering::Acquire),
        queued_events: QUEUED_EVENTS.load(Ordering::Acquire),
        dropped_events: EVENTS.dropped(),
        queued_now: EVENTS.len(),
    }
}

/// IRQ-side entry point retained for deterministic tests and future callers.
pub unsafe fn decode_scancode(byte: u8) -> bool {
    decode_and_publish(byte)
        .map(|(_, queued)| queued)
        .unwrap_or(true)
}

unsafe fn decode_and_publish(byte: u8) -> Option<(KeyEvent, bool)> {
    let event = (*core::ptr::addr_of_mut!(DECODER)).decode(byte)?;
    let queued = EVENTS.push_from_irq(event);
    Some((event, queued))
}

/// Drain one event from the bounded input queue. Intended for the future
/// capability-checked input broker, never for direct untrusted device access.
pub fn next_event() -> Option<KeyEvent> {
    EVENTS.pop()
}

pub fn dropped_events() -> u64 {
    EVENTS.dropped()
}

pub fn self_test() -> Result<(), &'static str> {
    let mut decoder = Decoder::new();
    let queue = EventQueue::new();

    if decoder.decode(0x1e).map(|e| e.ascii) != Some(b'a') {
        return Err("Set-1 home-row translation failed");
    }
    decoder.decode(0x2a);
    if decoder.decode(0x1e).map(|e| e.ascii) != Some(b'A') {
        return Err("Shifted letter translation failed");
    }
    decoder.decode(0xaa);
    decoder.decode(0x3a);
    if decoder.decode(0x1e).map(|e| e.ascii) != Some(b'A') {
        return Err("Caps Lock translation failed");
    }
    decoder.decode(0x3a); // Typematic make must not toggle Caps Lock again.
    if decoder.decode(0x1e).map(|e| e.ascii) != Some(b'A') {
        return Err("Caps Lock typematic handling failed");
    }
    decoder.decode(0xba); // Releasing Caps Lock must not change the latched state.
    if decoder.decode(0x1e).map(|e| e.ascii) != Some(b'A') {
        return Err("Caps Lock release incorrectly changed the latched state");
    }
    decoder.decode(0x9e); // Release the test letter before the next lock transition.
    decoder.decode(0x3a); // A fresh make after the break toggles Caps Lock off.
    if decoder.decode(0x1e).map(|e| e.ascii) != Some(b'a') {
        return Err("Caps Lock second press did not toggle the lock off");
    }
    decoder.decode(0xba);
    decoder.decode(0xe0);
    let extended = decoder.decode(0x48).ok_or("Extended key was not emitted")?;
    if extended.keycode != 0x148 || extended.ascii != 0 {
        return Err("Extended navigation key encoding failed");
    }
    if decoder.decode(0xe1).is_some()
        || [0x1d, 0x45, 0xe1, 0x9d, 0xc5]
            .iter()
            .any(|byte| decoder.decode(*byte).is_some())
    {
        return Err("Pause sequence bytes leaked into the event stream");
    }
    let release = decoder.decode(0x9e).ok_or("Break code was not emitted")?;
    if release.pressed || release.ascii != 0 {
        return Err("Key release semantics failed");
    }

    let event = KeyEvent {
        keycode: 0x1e,
        ascii: b'a',
        pressed: true,
        modifiers: 0,
    };
    for _ in 0..EVENT_CAPACITY {
        if !queue.push_from_irq(event) {
            return Err("Input queue rejected an event before capacity");
        }
    }
    if queue.push_from_irq(event) || queue.dropped() != 1 || queue.len() != EVENT_CAPACITY {
        return Err("Input queue overflow policy failed");
    }
    for _ in 0..EVENT_CAPACITY {
        if queue.pop() != Some(event) {
            return Err("Input queue FIFO drain failed");
        }
    }
    if queue.pop().is_some() || queue.len() != 0 {
        return Err("Input queue did not return to empty state");
    }
    if !queue.push_from_irq(event) || queue.pop() != Some(event) {
        return Err("Input queue did not recover after overflow and drain");
    }
    queue.head.store(u32::MAX - 1, Ordering::Relaxed);
    queue.tail.store(u32::MAX - 1, Ordering::Relaxed);
    if !queue.push_from_irq(event)
        || !queue.push_from_irq(event)
        || queue.pop() != Some(event)
        || queue.pop() != Some(event)
    {
        return Err("Input queue monotonic counter wrap failed");
    }
    let mut modifiers = Decoder::new();
    modifiers.decode(0x1d);
    if modifiers.decode(0x1e).map(|e| e.modifiers & MOD_CTRL) != Some(MOD_CTRL) {
        return Err("Control modifier state failed");
    }
    modifiers.decode(0x9d);
    modifiers.decode(0x38);
    if modifiers.decode(0x1e).map(|e| e.modifiers & MOD_ALT) != Some(MOD_ALT) {
        return Err("Alt modifier state failed");
    }
    Ok(())
}
