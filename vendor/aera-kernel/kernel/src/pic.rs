use core::arch::asm;

unsafe fn outb(port: u16, val: u8) {
    asm!("out dx, al", in("dx") port, in("al") val, options(nomem, nostack, preserves_flags));
}
unsafe fn inb(port: u16) -> u8 {
    let val: u8;
    asm!("in al, dx", in("dx") port, out("al") val, options(nomem, nostack, preserves_flags));
    val
}

pub unsafe fn remap() {
    let a1 = inb(0x21);
    let a2 = inb(0xA1);
    outb(0x20, 0x11);
    outb(0xA0, 0x11);
    outb(0x21, 0x20);
    outb(0xA1, 0x28);
    outb(0x21, 0x04);
    outb(0xA1, 0x02);
    outb(0x21, 0x01);
    outb(0xA1, 0x01);
    outb(0x21, a1);
    outb(0xA1, a2);
    outb(0x21, 0xFE); // Unmask only IRQ0 on the master PIC.
    outb(0xA1, 0xFF); // Keep all slave IRQs masked until individually configured.
}

pub unsafe fn acknowledge(irq: u8) {
    if irq >= 8 {
        outb(0xA0, 0x20);
    }
    outb(0x20, 0x20);
}

/// Mask every legacy PIC input after the IOAPIC route is confirmed active.
pub unsafe fn mask_all() {
    outb(0x21, 0xff);
    outb(0xa1, 0xff);
}
