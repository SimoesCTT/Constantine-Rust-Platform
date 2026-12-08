use core::fmt::{self, Write};

const COM1: u16 = 0x3F8;
const DEBUGCON: u16 = 0x00E9;

/// Emit one raw byte to QEMU's ISA debug console (I/O port 0xE9).
/// This path is deliberately independent of COM1 and the formatter.
#[inline(always)]
pub unsafe fn debugcon_byte(byte: u8) {
    core::arch::asm!(
        "out dx, al",
        in("dx") DEBUGCON,
        in("al") byte,
        options(nomem, nostack, preserves_flags)
    );
}

pub struct SerialPort;

impl SerialPort {
    pub unsafe fn init() {
        Self::outb(COM1 + 1, 0x00);
        Self::outb(COM1 + 3, 0x80);
        Self::outb(COM1 + 0, 0x03);
        Self::outb(COM1 + 1, 0x00);
        Self::outb(COM1 + 3, 0x03);
        Self::outb(COM1 + 2, 0xC7);
        Self::outb(COM1 + 4, 0x0B);
    }

    #[inline(always)]
    unsafe fn outb(port: u16, val: u8) {
        core::arch::asm!("out dx, al", in("dx") port, in("al") val, options(nomem, nostack, preserves_flags));
    }

    #[inline(always)]
    unsafe fn inb(port: u16) -> u8 {
        let val: u8;
        core::arch::asm!("in al, dx", in("dx") port, out("al") val, options(nomem, nostack, preserves_flags));
        val
    }

    pub fn write_byte(&self, byte: u8) {
        unsafe {
            while (Self::inb(COM1 + 5) & 0x20) == 0 {
                core::hint::spin_loop();
            }
            Self::outb(COM1, byte);
        }
    }
}

impl Write for SerialPort {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        for b in s.bytes() {
            if b == b'\n' {
                self.write_byte(b'\r');
            }
            self.write_byte(b);
        }
        Ok(())
    }
}

#[macro_export]
macro_rules! kprintln {
    () => ($crate::kprint!("\n"));
    ($($arg:tt)*) => ($crate::kprint!("{}\n", format_args!($($arg)*)));
}

#[macro_export]
macro_rules! kprint {
    ($($arg:tt)*) => {{
        use core::fmt::Write;
        let _ = write!($crate::serial::SerialPort, $($arg)*);
    }};
}
