use crate::kprintln;
use core::arch::asm;
use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicU64, Ordering};

const RING0_STACK_SIZE: usize = 16 * 1024;
const PRIV_STACK_LOW_GUARD: u64 = 0x5249_4E47_304C_4F57;
const PRIV_STACK_HIGH_GUARD: u64 = 0x5249_4E47_3048_4947;
const DF_STACK_LOW_GUARD: u64 = 0x4446_5354_4143_4B4C;
const DF_STACK_HIGH_GUARD: u64 = 0x4446_5354_4143_4B48;
const NMI_STACK_LOW_GUARD: u64 = 0x4E4D_4953_5441_434B;
const NMI_STACK_HIGH_GUARD: u64 = 0x4E4D_4953_5441_4348;
// x86 sets the descriptor Accessed bit (bit 40 in the packed GDT entry)
// when a segment selector is loaded. It is hardware-maintained state, not
// part of the descriptor contract established by Gdt::new().
const GDT_ACCESSED_BIT: u64 = 1 << 40;

#[repr(C, align(16))]
struct GuardedStack {
    low_guard: [AtomicU64; 2],
    bytes: UnsafeCell<[u8; RING0_STACK_SIZE]>,
    high_guard: [AtomicU64; 2],
}

impl GuardedStack {
    const fn new(low: u64, high: u64) -> Self {
        Self {
            low_guard: [AtomicU64::new(low), AtomicU64::new(low)],
            bytes: UnsafeCell::new([0; RING0_STACK_SIZE]),
            high_guard: [AtomicU64::new(high), AtomicU64::new(high)],
        }
    }
    fn bounds(&self) -> (u64, u64) {
        let start = self.bytes.get() as u64;
        (start, start + RING0_STACK_SIZE as u64)
    }
    fn storage_bounds(&self) -> (u64, u64) {
        let start = self as *const Self as u64;
        (start, start + core::mem::size_of::<Self>() as u64)
    }
    fn guards_valid(&self, low: u64, high: u64) -> bool {
        self.low_guard
            .iter()
            .all(|g| g.load(Ordering::Acquire) == low)
            && self
                .high_guard
                .iter()
                .all(|g| g.load(Ordering::Acquire) == high)
    }
    fn top(&self, low: u64, high: u64) -> u64 {
        if self.guards_valid(low, high) {
            self.bounds().1
        } else {
            0
        }
    }
}

#[repr(C, packed)]
pub struct Tss {
    reserved0: u32,
    rsp0: u64,
    rsp1: u64,
    rsp2: u64,
    reserved1: u64,
    ist: [u64; 7],
    reserved2: u64,
    reserved3: u16,
    iomap_base: u16,
}

impl Tss {
    pub const fn new() -> Self {
        Self {
            reserved0: 0,
            rsp0: 0,
            rsp1: 0,
            rsp2: 0,
            reserved1: 0,
            ist: [0; 7],
            reserved2: 0,
            reserved3: 0,
            iomap_base: core::mem::size_of::<Self>() as u16,
        }
    }
}

#[repr(C, align(16))]
pub struct Gdt {
    entries: [u64; 7],
    tss: Tss,
}

impl Gdt {
    const fn new() -> Self {
        Self {
            entries: [
                0,
                0x00AF9A000000FFFF,
                0x00CF92000000FFFF,
                0x00CFF2000000FFFF,
                0x00AFFA000000FFFF,
                0,
                0,
            ],
            tss: Tss::new(),
        }
    }
}

#[repr(C, packed)]
struct GdtPtr {
    limit: u16,
    base: u64,
}

static mut GDTS: [Gdt; crate::cpu::MAX_CPUS] = [const { Gdt::new() }; crate::cpu::MAX_CPUS];
static mut RING0_STACKS: [GuardedStack; crate::cpu::MAX_CPUS] =
    [const { GuardedStack::new(PRIV_STACK_LOW_GUARD, PRIV_STACK_HIGH_GUARD) };
        crate::cpu::MAX_CPUS];
static mut DOUBLE_FAULT_STACKS: [GuardedStack; crate::cpu::MAX_CPUS] =
    [const { GuardedStack::new(DF_STACK_LOW_GUARD, DF_STACK_HIGH_GUARD) }; crate::cpu::MAX_CPUS];
static mut NMI_STACKS: [GuardedStack; crate::cpu::MAX_CPUS] =
    [const { GuardedStack::new(NMI_STACK_LOW_GUARD, NMI_STACK_HIGH_GUARD) }; crate::cpu::MAX_CPUS];
static RING0_STACK_START: [AtomicU64; crate::cpu::MAX_CPUS] =
    [const { AtomicU64::new(0) }; crate::cpu::MAX_CPUS];
static RING0_STACK_END: [AtomicU64; crate::cpu::MAX_CPUS] =
    [const { AtomicU64::new(0) }; crate::cpu::MAX_CPUS];

/// Decode and validate the 16-byte 64-bit TSS descriptor installed in GDT
/// slots 5 and 6. `LTR` changes the descriptor type from available (0x9) to
/// busy (0xB); a live descriptor must therefore have access byte 0x8B.
fn validate_tss_descriptor_words(
    low: u64,
    high: u64,
    expected_base: u64,
    expected_limit: u32,
) -> Result<(), &'static str> {
    let base =
        ((low >> 16) & 0x00ff_ffff) | (((low >> 56) & 0xff) << 24) | ((high & 0xffff_ffff) << 32);
    let limit = (low & 0xffff) | ((low >> 48) & 0x0f) << 16;
    let access = ((low >> 40) & 0xff) as u8;
    let flags = ((low >> 52) & 0x0f) as u8;

    if base != expected_base {
        return Err("GDT TSS descriptor base does not point to this CPU's TSS");
    }
    if limit != expected_limit as u64 {
        return Err("GDT TSS descriptor limit is invalid");
    }
    if access != 0x8b {
        return Err("GDT TSS descriptor is not present, DPL0, and busy");
    }
    if flags != 0 {
        return Err("GDT TSS descriptor contains unsupported flags or granularity");
    }
    if high >> 32 != 0 {
        return Err("GDT TSS descriptor reserved high bits are nonzero");
    }
    Ok(())
}

/// Compare a code/data descriptor while ignoring only the processor-managed
/// Accessed bit. The processor may set this bit when a selector is loaded.
#[inline]
fn segment_descriptor_matches(actual: u64, expected: u64) -> bool {
    (actual & !GDT_ACCESSED_BIT) == expected
}

/// Validate the fixed code/data portion of one CPU's GDT image. The TSS
/// descriptor is checked separately because LTR changes its type to busy.
fn validate_gdt_image(entries: &[u64; 7]) -> Result<(), &'static str> {
    const NULL: u64 = 0;
    const KERNEL_CODE: u64 = 0x00AF_9A00_0000_FFFF;
    const KERNEL_DATA: u64 = 0x00CF_9200_0000_FFFF;
    const USER_DATA: u64 = 0x00CF_F200_0000_FFFF;
    const USER_CODE: u64 = 0x00AF_FA00_0000_FFFF;

    if entries[0] != NULL {
        return Err("GDT null descriptor is not zero");
    }
    if !segment_descriptor_matches(entries[1], KERNEL_CODE) {
        return Err("GDT kernel code descriptor does not match selector 0x08 contract");
    }
    if !segment_descriptor_matches(entries[2], KERNEL_DATA) {
        return Err("GDT kernel data descriptor does not match selector 0x10 contract");
    }
    if !segment_descriptor_matches(entries[3], USER_DATA) {
        return Err("GDT user data descriptor does not match selector 0x18 contract");
    }
    if !segment_descriptor_matches(entries[4], USER_CODE) {
        return Err("GDT user code descriptor does not match selector 0x20 contract");
    }
    Ok(())
}

/// Verify that GDTR and the active segment/task selectors refer to this CPU's
/// expected GDT layout. This checks the hardware-loaded table, not only memory.
fn validate_loaded_gdt() -> Result<(), &'static str> {
    validate_loaded_gdt_for(current_index()?)
}

fn validate_loaded_gdt_for(index: usize) -> Result<(), &'static str> {
    let gdt_ptr = unsafe { core::ptr::addr_of!(GDTS).cast::<Gdt>().add(index) };
    let entries_ptr = unsafe { core::ptr::addr_of!((*gdt_ptr).entries).cast::<u64>() };
    let mut entries = [0u64; 7];
    for (slot, value) in entries.iter_mut().enumerate() {
        *value = unsafe { entries_ptr.add(slot).read_volatile() };
    }
    validate_gdt_image(&entries)?;

    let mut observed = GdtPtr { limit: 0, base: 0 };
    unsafe {
        asm!("sgdt [{ptr}]", ptr = in(reg) &mut observed,
            options(nostack, preserves_flags));
    }
    let observed_limit = unsafe { core::ptr::addr_of!(observed.limit).read_unaligned() };
    let observed_base = unsafe { core::ptr::addr_of!(observed.base).read_unaligned() };
    let expected_limit = (core::mem::size_of::<[u64; 7]>() - 1) as u16;
    if observed_base != gdt_ptr as u64 || observed_limit != expected_limit {
        return Err("GDTR base or limit does not match the current CPU GDT");
    }

    let cs: u16;
    let ds: u16;
    let es: u16;
    let fs: u16;
    let gs: u16;
    let ss: u16;
    let tr: u16;
    unsafe {
        asm!(
            "mov {cs:x}, cs",
            "mov {ds:x}, ds",
            "mov {es:x}, es",
            "mov {fs:x}, fs",
            "mov {gs:x}, gs",
            "mov {ss:x}, ss",
            "str {tr:x}",
            cs = out(reg) cs,
            ds = out(reg) ds,
            es = out(reg) es,
            fs = out(reg) fs,
            gs = out(reg) gs,
            ss = out(reg) ss,
            tr = out(reg) tr,
            options(nomem, nostack, preserves_flags),
        );
    }
    if cs != 0x08 {
        return Err("Active CS does not select the kernel code descriptor");
    }
    if ds != 0x10 || es != 0x10 || fs != 0x10 || gs != 0x10 || ss != 0x10 {
        return Err("Active data segment selector does not match the kernel data descriptor");
    }
    if tr != 0x28 {
        return Err("Task register does not select this CPU's TSS descriptor");
    }
    Ok(())
}

fn validate_current_tss_descriptor() -> Result<(), &'static str> {
    validate_current_tss_descriptor_for(current_index()?)
}

fn validate_current_tss_descriptor_for(index: usize) -> Result<(), &'static str> {
    let gdt_ptr = unsafe { core::ptr::addr_of!(GDTS).cast::<Gdt>().add(index) };
    let entries = unsafe { core::ptr::addr_of!((*gdt_ptr).entries).cast::<u64>() };
    let low = unsafe { entries.add(5).read_volatile() };
    let high = unsafe { entries.add(6).read_volatile() };
    let expected_base = unsafe { core::ptr::addr_of!((*gdt_ptr).tss) as u64 };
    let expected_limit = (core::mem::size_of::<Tss>() - 1) as u32;
    validate_tss_descriptor_words(low, high, expected_base, expected_limit)
}

#[inline]
fn current_index() -> Result<usize, &'static str> {
    let index = crate::cpu::current()
        .logical_id()
        .ok_or("Current CPU-local record is not initialized")? as usize;
    if index >= crate::cpu::MAX_CPUS {
        return Err("Logical CPU ID exceeds GDT/TSS capacity");
    }
    Ok(index)
}

/// Initialize this CPU's private GDT, TSS, and bootstrap privilege stack.
/// Must execute on the target CPU with maskable interrupts disabled.
pub unsafe fn init() {
    let index = current_index().expect("GDT init without a valid CPU-local identity");
    init_for(index);
}

/// Initialize a selected CPU's GDT/TSS without relying on GS. This is used by
/// AP bootstrap before that processor installs its own IA32_GS_BASE.
pub unsafe fn init_for(index: usize) {
    if index >= crate::cpu::MAX_CPUS || crate::cpu::by_index(index).is_none() {
        panic!("GDT/TSS initialization requested for an unpublished CPU-local slot");
    }
    if crate::sync::interrupts_enabled() {
        panic!("GDT/TSS initialization requires IF=0");
    }
    let stack_ptr = core::ptr::addr_of_mut!(RING0_STACKS)
        .cast::<GuardedStack>()
        .add(index);
    let (stack_start, stack_top) = (*stack_ptr).bounds();
    if (*stack_ptr).top(PRIV_STACK_LOW_GUARD, PRIV_STACK_HIGH_GUARD) != stack_top {
        panic!("RSP0 stack canary invalid before GDT initialization");
    }
    let gdt_ptr = core::ptr::addr_of_mut!(GDTS).cast::<Gdt>().add(index);
    let tss = core::ptr::addr_of_mut!((*gdt_ptr).tss);
    core::ptr::addr_of_mut!((*tss).rsp0).write_unaligned(stack_top);

    RING0_STACK_START[index].store(stack_start, Ordering::Release);
    RING0_STACK_END[index].store(stack_top, Ordering::Release);
    crate::cpu::by_index(index)
        .expect("CPU-local record disappeared during GDT init")
        .kernel_stack_top
        .store(stack_top, Ordering::Release);

    let tss_base = tss as u64;
    let tss_limit = (core::mem::size_of::<Tss>() - 1) as u64;
    let tss_low = (tss_limit & 0xFFFF)
        | ((tss_base & 0xFFFFFF) << 16)
        | (0x89u64 << 40)
        | (((tss_limit >> 16) & 0x0F) << 48)
        | (((tss_base >> 24) & 0xFF) << 56);
    let tss_high = (tss_base >> 32) & 0xFFFFFFFF;
    let entries = core::ptr::addr_of_mut!((*gdt_ptr).entries);
    (*entries)[5] = tss_low;
    (*entries)[6] = tss_high;

    let descriptor = GdtPtr {
        limit: (core::mem::size_of::<[u64; 7]>() - 1) as u16,
        base: gdt_ptr as u64,
    };
    let transition_idt = crate::idt::transition_ap_idt_ptr();
    asm!(
        "lgdt [{ptr}]",
        "lidt [{idt_ptr}]",
        "mov ax, 0x10", "mov ds, ax", "mov es, ax", "mov fs, ax", "mov gs, ax", "mov ss, ax",
        "push 0x08", "lea rax, [rip + 2f]", "push rax", "retfq", "2:",
        "mov ax, 0x28", "ltr ax",
        ptr = in(reg) &descriptor,
        idt_ptr = in(reg) transition_idt,
        out("rax") _,
    );
    match validate_loaded_gdt_for(index) {
        Ok(()) => {}
        Err(error) => {
            if index == crate::cpu::BOOTSTRAP_CPU_INDEX {
                kprintln!("[GDT] FATAL: loaded-table validator: {}", error);
            } else {
                unsafe {
                    crate::serial::debugcon_byte(b'!');
                }
            }
            loop {
                asm!("cli; hlt", options(nomem, nostack));
            }
        }
    }
    match validate_current_tss_descriptor_for(index) {
        Ok(()) => {}
        Err(error) => {
            if index == crate::cpu::BOOTSTRAP_CPU_INDEX {
                kprintln!("[GDT] FATAL: live TSS descriptor validator: {}", error);
            } else {
                unsafe {
                    crate::serial::debugcon_byte(b'!');
                }
            }
            loop {
                asm!("cli; hlt", options(nomem, nostack));
            }
        }
    }
    if index == crate::cpu::BOOTSTRAP_CPU_INDEX {
        kprintln!("[GDT] descriptor and selector validation PASS");
    }
}

/// Current CPU's TSS.RSP0 value (the stack for the next CPL3 -> CPL0 entry).
pub fn ring0_stack_top() -> u64 {
    crate::cpu::current()
        .kernel_stack_top
        .load(Ordering::Acquire)
}

/// Transactionally update this CPU's TSS.RSP0 and CPU-local active-stack
/// mirror. Local maskable interrupts remain disabled across validation,
/// publication, readback and rollback. The supplied stack must be mapped and
/// 16-byte aligned; its owner is published by the scheduler under its lock.
pub unsafe fn set_ring0_stack_top(stack_top: u64) -> Result<(), &'static str> {
    if stack_top == 0 || stack_top & 0xF != 0 {
        return Err("Invalid ring-0 stack top");
    }
    let index = current_index()?;
    let flags: u64;
    asm!("pushfq", "pop {}", "cli", out(reg) flags, options(nomem));

    let result = (|| {
        // Validate the old tuple only after IF is clear. This prevents a local
        // IRQ from changing scheduler state between validation and commit.
        validate_runtime_stack_guards()?;
        let gdt_ptr = core::ptr::addr_of_mut!(GDTS).cast::<Gdt>().add(index);
        let tss = core::ptr::addr_of_mut!((*gdt_ptr).tss);
        let rsp0_ptr = core::ptr::addr_of_mut!((*tss).rsp0);
        let previous_tss = rsp0_ptr.read_unaligned();
        let local = crate::cpu::current();
        let previous_mirror = local.kernel_stack_top.load(Ordering::Acquire);
        if previous_tss != previous_mirror {
            return Err("TSS.RSP0 and CPU-local stack mirror disagree before stack switch");
        }

        // Publish both halves while interrupts are disabled, then read back
        // the packed TSS field and atomic mirror before accepting the switch.
        rsp0_ptr.write_unaligned(stack_top);
        local.kernel_stack_top.store(stack_top, Ordering::Release);
        let observed_tss = rsp0_ptr.read_unaligned();
        let observed_mirror = local.kernel_stack_top.load(Ordering::Acquire);
        if observed_tss != stack_top || observed_mirror != stack_top {
            rsp0_ptr.write_unaligned(previous_tss);
            local
                .kernel_stack_top
                .store(previous_mirror, Ordering::Release);
            return Err("TSS.RSP0 stack-switch readback failed; previous tuple restored");
        }

        if let Err(error) = validate_runtime_stack_guards() {
            rsp0_ptr.write_unaligned(previous_tss);
            local
                .kernel_stack_top
                .store(previous_mirror, Ordering::Release);
            return Err(error);
        }
        Ok(())
    })();

    if flags & (1 << 9) != 0 {
        asm!("sti", options(nomem, nostack));
    }
    result
}

/// Configure this CPU's private IST1 stack for double-fault handling before
/// loading its TSS. The stack is never shared with another CPU.
pub unsafe fn set_double_fault_stack() {
    let index = current_index().expect("double-fault IST setup without CPU identity");
    set_double_fault_stack_for(index);
}

/// Configure a selected CPU's private IST1 stack before loading its GDT.
pub unsafe fn set_double_fault_stack_for(index: usize) {
    if index >= crate::cpu::MAX_CPUS || crate::cpu::by_index(index).is_none() {
        panic!("double-fault IST setup requested for an unpublished CPU-local slot");
    }
    // This runs before `gdt::init()` loads the descriptor. Validate the
    // reserved stack storage directly here; live TSS descriptor validation
    // is only meaningful after LTR has installed the current GDT/TSS.
    validate_reserved_stack_guards(index).expect("reserved stack canary invalid before IST setup");
    let stack = core::ptr::addr_of_mut!(DOUBLE_FAULT_STACKS)
        .cast::<GuardedStack>()
        .add(index);
    let stack_top = (*stack).top(DF_STACK_LOW_GUARD, DF_STACK_HIGH_GUARD);
    if stack_top == 0 {
        panic!("double-fault IST stack canary invalid");
    }
    let gdt_ptr = core::ptr::addr_of_mut!(GDTS).cast::<Gdt>().add(index);
    let tss = core::ptr::addr_of_mut!((*gdt_ptr).tss);
    core::ptr::addr_of_mut!((*tss).ist[0]).write_unaligned(stack_top);
}

/// Configure this CPU's private IST2 stack for NMI handling before loading
/// its TSS. The NMI entry is assembly-only and never uses the shared ISR path.
pub unsafe fn set_nmi_stack() {
    let index = current_index().expect("NMI IST setup without CPU identity");
    set_nmi_stack_for(index);
}

/// Configure a selected CPU's private IST2 stack before loading its GDT.
pub unsafe fn set_nmi_stack_for(index: usize) {
    if index >= crate::cpu::MAX_CPUS || crate::cpu::by_index(index).is_none() {
        panic!("NMI IST setup requested for an unpublished CPU-local slot");
    }
    validate_reserved_stack_guards(index)
        .expect("reserved stack canary invalid before NMI IST setup");
    let stack = core::ptr::addr_of_mut!(NMI_STACKS)
        .cast::<GuardedStack>()
        .add(index);
    let stack_top = (*stack).top(NMI_STACK_LOW_GUARD, NMI_STACK_HIGH_GUARD);
    if stack_top == 0 {
        panic!("NMI IST2 stack canary invalid");
    }
    let gdt_ptr = core::ptr::addr_of_mut!(GDTS).cast::<Gdt>().add(index);
    let tss = core::ptr::addr_of_mut!((*gdt_ptr).tss);
    core::ptr::addr_of_mut!((*tss).ist[1]).write_unaligned(stack_top);
}

/// Validate all guard canaries protecting this CPU's reserved privilege,
/// double-fault, NMI and idle stacks. Called on every common exception/IRQ entry
/// and before changing TSS.RSP0, so canary damage is not only a boot-time test.
fn validate_reserved_stack_guards(index: usize) -> Result<(), &'static str> {
    let rsp = unsafe {
        &*core::ptr::addr_of!(RING0_STACKS)
            .cast::<GuardedStack>()
            .add(index)
    };
    let df = unsafe {
        &*core::ptr::addr_of!(DOUBLE_FAULT_STACKS)
            .cast::<GuardedStack>()
            .add(index)
    };
    let nmi = unsafe {
        &*core::ptr::addr_of!(NMI_STACKS)
            .cast::<GuardedStack>()
            .add(index)
    };
    if !rsp.guards_valid(PRIV_STACK_LOW_GUARD, PRIV_STACK_HIGH_GUARD) {
        return Err("Current CPU RSP0 stack canary corruption detected");
    }
    if !df.guards_valid(DF_STACK_LOW_GUARD, DF_STACK_HIGH_GUARD) {
        return Err("Current CPU double-fault IST1 stack canary corruption detected");
    }
    if !nmi.guards_valid(NMI_STACK_LOW_GUARD, NMI_STACK_HIGH_GUARD) {
        return Err("Current CPU NMI IST2 stack canary corruption detected");
    }
    let local = crate::cpu::by_index(index)
        .ok_or("Selected CPU-local record is unavailable during stack-guard validation")?;
    if !local.idle_stack_guards_valid() {
        return Err("Selected CPU idle stack canary corruption detected");
    }
    Ok(())
}

/// Validate a selected CPU's NMI IST2 pointer and canaries from another CPU.
/// This is used by the BSP after a remote NMI injection; descriptor ownership
/// and the complete per-CPU IDT/TSS load are separately checked at AP startup.
pub fn validate_nmi_stack_for(index: usize) -> Result<(), &'static str> {
    if index >= crate::cpu::MAX_CPUS {
        return Err("NMI stack validation index is outside the CPU registry");
    }
    if crate::cpu::by_index(index).is_none() {
        return Err("NMI stack validation selected an unpublished CPU");
    }
    let nmi = unsafe {
        &*core::ptr::addr_of!(NMI_STACKS)
            .cast::<GuardedStack>()
            .add(index)
    };
    if !nmi.guards_valid(NMI_STACK_LOW_GUARD, NMI_STACK_HIGH_GUARD) {
        return Err("Selected CPU NMI IST2 stack canary corruption detected");
    }
    let (_, expected_top) = nmi.bounds();
    let gdt_ptr = unsafe { core::ptr::addr_of!(GDTS).cast::<Gdt>().add(index) };
    let tss = unsafe { core::ptr::addr_of!((*gdt_ptr).tss) };
    let observed_top = unsafe { core::ptr::addr_of!((*tss).ist[1]).read_unaligned() };
    if expected_top == 0 || expected_top & 0xf != 0 || observed_top != expected_top {
        return Err("Selected CPU TSS.IST2 does not match its aligned guarded NMI stack");
    }
    Ok(())
}

pub fn validate_runtime_stack_guards() -> Result<(), &'static str> {
    let index = current_index()?;
    // Runtime entry validation is post-LTR: the descriptor must be live and
    // match this CPU's TSS before stack fields are trusted.
    validate_current_tss_descriptor()?;
    validate_reserved_stack_guards(index)?;

    let gdt_ptr = unsafe { core::ptr::addr_of!(GDTS).cast::<Gdt>().add(index) };
    let tss = unsafe { core::ptr::addr_of!((*gdt_ptr).tss) };
    let rsp0 = unsafe { core::ptr::addr_of!((*tss).rsp0).read_unaligned() };
    let ist1 = unsafe { core::ptr::addr_of!((*tss).ist[0]).read_unaligned() };
    let ist2 = unsafe { core::ptr::addr_of!((*tss).ist[1]).read_unaligned() };
    let df = unsafe {
        &*core::ptr::addr_of!(DOUBLE_FAULT_STACKS)
            .cast::<GuardedStack>()
            .add(index)
    };
    let (_, df_top) = df.bounds();
    let nmi = unsafe {
        &*core::ptr::addr_of!(NMI_STACKS)
            .cast::<GuardedStack>()
            .add(index)
    };
    let (_, nmi_top) = nmi.bounds();
    // A zero TSS field is permitted only before this CPU's GDT/TSS setup.
    if RING0_STACK_START[index].load(Ordering::Acquire) != 0 && rsp0 == 0 {
        return Err("TSS.RSP0 unexpectedly became zero");
    }
    if ist1 != 0 && (ist1 != df_top || ist1 & 0xf != 0) {
        return Err("TSS.IST1 no longer points to the aligned guarded double-fault stack");
    }
    if ist2 != 0 && (ist2 != nmi_top || ist2 & 0xf != 0) {
        return Err("TSS.IST2 no longer points to the aligned guarded NMI stack");
    }
    if rsp0 != 0 && rsp0 & 0xf != 0 {
        return Err("TSS.RSP0 is not 16-byte aligned");
    }
    let active_stack_top = crate::cpu::current().active_kernel_stack_top();
    if rsp0 != 0 && rsp0 != active_stack_top {
        return Err("TSS.RSP0 disagrees with the CPU-local active kernel stack");
    }
    Ok(())
}

/// Exercise the transactional RSP0 publication path without changing stacks.
/// Invalid candidates must leave both TSS and CpuLocal untouched; publishing
/// the current valid top exercises the successful write/readback path.
pub fn stack_switch_transaction_self_test() -> Result<(), &'static str> {
    let index = current_index()?;
    let expected = crate::cpu::current().active_kernel_stack_top();
    if expected == 0 || expected & 0xF != 0 {
        return Err("Current active stack top is invalid before transaction self-test");
    }
    let gdt_ptr = unsafe { core::ptr::addr_of!(GDTS).cast::<Gdt>().add(index) };
    let tss = unsafe { core::ptr::addr_of!((*gdt_ptr).tss) };
    let observed = unsafe { core::ptr::addr_of!((*tss).rsp0).read_unaligned() };
    if observed != expected || ring0_stack_top() != expected {
        return Err("TSS and CPU-local stack tuple disagree before transaction self-test");
    }

    for invalid in [0, 1, expected | 1] {
        if unsafe { set_ring0_stack_top(invalid) }.is_ok() {
            return Err("Invalid RSP0 candidate was accepted");
        }
        let observed = unsafe { core::ptr::addr_of!((*tss).rsp0).read_unaligned() };
        if observed != expected || ring0_stack_top() != expected {
            return Err("Rejected RSP0 candidate modified the active stack tuple");
        }
    }

    unsafe {
        set_ring0_stack_top(expected)?;
    }
    let observed = unsafe { core::ptr::addr_of!((*tss).rsp0).read_unaligned() };
    if observed != expected || ring0_stack_top() != expected {
        return Err("Successful RSP0 transaction failed readback");
    }
    validate_runtime_stack_guards()?;
    Ok(())
}

/// D23-N acceptance check: validate the loaded GDT image, GDTR, active
/// segment selectors and task register; then reject corrupted local copies.
pub fn descriptor_table_self_test() -> Result<(), &'static str> {
    validate_loaded_gdt()?;
    let index = current_index()?;
    let gdt_ptr = unsafe { core::ptr::addr_of!(GDTS).cast::<Gdt>().add(index) };
    let entries_ptr = unsafe { core::ptr::addr_of!((*gdt_ptr).entries).cast::<u64>() };
    let mut baseline = [0u64; 7];
    for (slot, value) in baseline.iter_mut().enumerate() {
        *value = unsafe { entries_ptr.add(slot).read_volatile() };
    }
    // The hardware Accessed bit is allowed to differ from the initializer
    // for every code/data descriptor. Exercise both states independently of
    // whatever state the processor left in the live table.
    for slot in 1..5 {
        for accessed in [false, true] {
            let mut state = baseline;
            if accessed {
                state[slot] |= GDT_ACCESSED_BIT;
            } else {
                state[slot] &= !GDT_ACCESSED_BIT;
            }
            if validate_gdt_image(&state).is_err() {
                return Err("GDT validator rejected a legal hardware Accessed-bit state");
            }
        }
    }

    // Flip a descriptor limit bit (not the hardware Accessed bit) and prove
    // that genuine descriptor corruption is still rejected in every slot.
    for slot in 0..5 {
        let mut damaged = baseline;
        damaged[slot] ^= 1;
        if validate_gdt_image(&damaged).is_ok() {
            return Err("GDT descriptor corruption probe was not rejected");
        }
    }
    validate_loaded_gdt()
}

/// D23-O: verify ownership and isolation of every reserved per-CPU GDT/TSS
/// object. Only the current CPU may have a live TSS descriptor; inactive slots
/// must remain pristine until their owning AP is explicitly brought online.
pub fn descriptor_storage_self_test() -> Result<(), &'static str> {
    let current = current_index()?;
    let current_local = crate::cpu::current();
    let registered_local = crate::cpu::by_index(current)
        .ok_or("Current logical CPU has no registered CPU-local record")?;
    if !core::ptr::eq(current_local, registered_local) {
        return Err("Current CPU-local record does not own its logical GDT slot");
    }
    if current_local.logical_id() != Some(current as u32) {
        return Err("Current GDT slot is not bound to its logical CPU identity");
    }
    let cpuid = core::arch::x86_64::__cpuid(1);
    let hardware_apic_id = (cpuid.ebx >> 24) & 0xff;
    if current_local.apic_id() != Some(hardware_apic_id) {
        return Err("Current GDT slot APIC identity does not match the executing processor");
    }

    // Validate every published CPU-local identity against its fixed slot and
    // reject duplicate APIC ownership before descriptor slots are considered.
    for slot in 0..crate::cpu::MAX_CPUS {
        if let Some(local) = crate::cpu::by_index(slot) {
            if local.logical_id() != Some(slot as u32) {
                return Err("Published CPU-local logical ID does not match its registry slot");
            }
            let apic = local
                .apic_id()
                .ok_or("Published CPU-local record has no APIC identity")?;
            for other in (slot + 1)..crate::cpu::MAX_CPUS {
                if let Some(other_local) = crate::cpu::by_index(other) {
                    if other_local.apic_id() == Some(apic) {
                        return Err("Two logical CPU slots claim the same APIC identity");
                    }
                }
            }
        }
    }

    let base = core::ptr::addr_of!(GDTS).cast::<Gdt>();
    for slot in 0..crate::cpu::MAX_CPUS {
        let gdt = unsafe { base.add(slot) };
        let start = gdt as u64;
        let end = start + core::mem::size_of::<Gdt>() as u64;
        if start & (core::mem::align_of::<Gdt>() as u64 - 1) != 0 || end <= start {
            return Err("Per-CPU GDT object alignment or extent is invalid");
        }
        let entries = unsafe { core::ptr::addr_of!((*gdt).entries).cast::<u64>() };
        let mut image = [0u64; 7];
        for (entry, value) in image.iter_mut().enumerate() {
            *value = unsafe { entries.add(entry).read_volatile() };
        }
        validate_gdt_image(&image)?;

        let tss_start = unsafe { core::ptr::addr_of!((*gdt).tss) as u64 };
        let tss_end = tss_start + core::mem::size_of::<Tss>() as u64;
        if tss_start < start || tss_end > end || tss_end <= tss_start {
            return Err("Per-CPU TSS storage is outside its owning GDT object");
        }

        if let Some(owner) = crate::cpu::by_index(slot) {
            // Every published CPU owns a live TSS descriptor, not only the
            // CPU currently executing this audit. This makes the storage
            // audit valid both before and after the first AP is brought online.
            validate_tss_descriptor_words(
                image[5],
                image[6],
                tss_start,
                (core::mem::size_of::<Tss>() - 1) as u32,
            )?;
            let tss = unsafe { &*core::ptr::addr_of!((*gdt).tss) };
            let rsp0 = unsafe { core::ptr::addr_of!(tss.rsp0).read_unaligned() };
            let rsp1 = unsafe { core::ptr::addr_of!(tss.rsp1).read_unaligned() };
            let rsp2 = unsafe { core::ptr::addr_of!(tss.rsp2).read_unaligned() };
            let ist = unsafe { core::ptr::addr_of!(tss.ist).read_unaligned() };
            let iomap = unsafe { core::ptr::addr_of!(tss.iomap_base).read_unaligned() };
            let df_stack_top = unsafe {
                (&*core::ptr::addr_of!(DOUBLE_FAULT_STACKS)
                    .cast::<GuardedStack>()
                    .add(slot))
                    .bounds()
                    .1
            };
            let nmi_stack_top = unsafe {
                (&*core::ptr::addr_of!(NMI_STACKS)
                    .cast::<GuardedStack>()
                    .add(slot))
                    .bounds()
                    .1
            };
            if rsp0 == 0
                || rsp0 & 0xf != 0
                || rsp0 != owner.active_kernel_stack_top()
                || rsp1 != 0
                || rsp2 != 0
                || ist[0] != df_stack_top
                || ist[1] != nmi_stack_top
                || iomap != core::mem::size_of::<Tss>() as u16
            {
                return Err("Published CPU TSS does not match its private RSP0/IST/I/O-map state");
            }
        } else {
            if image[5] != 0 || image[6] != 0 {
                return Err("Inactive CPU slot contains a live TSS descriptor");
            }
            let tss = unsafe { &*core::ptr::addr_of!((*gdt).tss) };
            let rsp0 = unsafe { core::ptr::addr_of!(tss.rsp0).read_unaligned() };
            let rsp1 = unsafe { core::ptr::addr_of!(tss.rsp1).read_unaligned() };
            let rsp2 = unsafe { core::ptr::addr_of!(tss.rsp2).read_unaligned() };
            let ist = unsafe { core::ptr::addr_of!(tss.ist).read_unaligned() };
            let iomap = unsafe { core::ptr::addr_of!(tss.iomap_base).read_unaligned() };
            if rsp0 != 0
                || rsp1 != 0
                || rsp2 != 0
                || ist != [0; 7]
                || iomap != core::mem::size_of::<Tss>() as u16
            {
                return Err("Inactive CPU TSS contains non-pristine stack or I/O-map state");
            }
        }

        for other in (slot + 1)..crate::cpu::MAX_CPUS {
            let other_gdt = unsafe { base.add(other) };
            let other_start = other_gdt as u64;
            let other_end = other_start + core::mem::size_of::<Gdt>() as u64;
            if start < other_end && other_start < end {
                return Err("Per-CPU GDT/TSS storage objects overlap");
            }
        }
    }

    // Confirm that the array's address-to-logical-slot mapping is stable and
    // that the active GDTR still selects exactly the current slot.
    let expected = unsafe { base.add(current) } as u64;
    let mut gdtr = GdtPtr { limit: 0, base: 0 };
    unsafe {
        asm!("sgdt [{ptr}]", ptr = in(reg) &mut gdtr, options(nostack, preserves_flags));
    }
    let observed_base = unsafe { core::ptr::addr_of!(gdtr.base).read_unaligned() };
    if observed_base != expected {
        return Err("Loaded GDTR does not select the current CPU's owned GDT slot");
    }
    Ok(())
}

/// D23-M acceptance check: validate the live TSS descriptor and prove that
/// local decoder tests reject damaged base, limit, access, flags and high bits.
pub fn tss_descriptor_self_test() -> Result<(), &'static str> {
    validate_current_tss_descriptor()?;
    let index = current_index()?;
    let gdt_ptr = unsafe { core::ptr::addr_of!(GDTS).cast::<Gdt>().add(index) };
    let entries = unsafe { core::ptr::addr_of!((*gdt_ptr).entries).cast::<u64>() };
    let low = unsafe { entries.add(5).read_volatile() };
    let high = unsafe { entries.add(6).read_volatile() };
    let base = unsafe { core::ptr::addr_of!((*gdt_ptr).tss) as u64 };
    let limit = (core::mem::size_of::<Tss>() - 1) as u32;
    for (bad_low, bad_high) in [
        (low ^ (1 << 16), high),
        (low ^ 1, high),
        (low ^ (1 << 40), high),
        (low ^ (1 << 52), high),
        (low, high ^ 1),
    ] {
        if validate_tss_descriptor_words(bad_low, bad_high, base, limit).is_ok() {
            return Err("TSS descriptor corruption probe was not rejected");
        }
    }
    validate_current_tss_descriptor()
}

pub fn is_ring0_stack_address(address: u64) -> bool {
    let Ok(index) = current_index() else {
        return false;
    };
    let start = RING0_STACK_START[index].load(Ordering::Acquire);
    let end = RING0_STACK_END[index].load(Ordering::Acquire);
    start != 0 && address >= start && address < end
}

pub fn self_test() -> Result<(), &'static str> {
    let index = current_index()?;
    tss_descriptor_self_test()?;

    let start = RING0_STACK_START[index].load(Ordering::Acquire);
    let end = RING0_STACK_END[index].load(Ordering::Acquire);
    if start == 0 || end <= start || end - start != RING0_STACK_SIZE as u64 {
        return Err("Per-CPU privilege stack bounds are invalid");
    }
    if ring0_stack_top() != end || end & 0xF != 0 {
        return Err("Per-CPU TSS.RSP0 mirror is invalid or unaligned");
    }
    let gdt_ptr = unsafe { core::ptr::addr_of!(GDTS).cast::<Gdt>().add(index) };
    let tss = unsafe { core::ptr::addr_of!((*gdt_ptr).tss) };
    let rsp0 = unsafe { core::ptr::addr_of!((*tss).rsp0).read_unaligned() };
    if rsp0 != end {
        return Err("Hardware TSS.RSP0 does not match the CPU-local stack mirror");
    }
    let ist1 = unsafe { core::ptr::addr_of!((*tss).ist[0]).read_unaligned() };
    let df_stack = unsafe {
        &*core::ptr::addr_of!(DOUBLE_FAULT_STACKS)
            .cast::<GuardedStack>()
            .add(index)
    };
    let (_, df_top) = df_stack.bounds();
    if ist1 != df_top
        || ist1 & 0xF != 0
        || !df_stack.guards_valid(DF_STACK_LOW_GUARD, DF_STACK_HIGH_GUARD)
    {
        return Err("Per-CPU double-fault IST1 stack is invalid or unaligned");
    }
    let ist2 = unsafe { core::ptr::addr_of!((*tss).ist[1]).read_unaligned() };
    let nmi_stack = unsafe {
        &*core::ptr::addr_of!(NMI_STACKS)
            .cast::<GuardedStack>()
            .add(index)
    };
    let (_, nmi_top) = nmi_stack.bounds();
    if ist2 != nmi_top
        || ist2 & 0xF != 0
        || !nmi_stack.guards_valid(NMI_STACK_LOW_GUARD, NMI_STACK_HIGH_GUARD)
    {
        return Err("Per-CPU NMI IST2 stack is invalid or unaligned");
    }
    if !is_ring0_stack_address(start) || is_ring0_stack_address(end) {
        return Err("Per-CPU privilege stack range validation failed");
    }

    // Validate all reserved CPU slots, including guard storage, even though
    // only the BSP has loaded its GDT/TSS in this single-CPU milestone.
    for slot in 0..crate::cpu::MAX_CPUS {
        let rsp = unsafe {
            &*core::ptr::addr_of!(RING0_STACKS)
                .cast::<GuardedStack>()
                .add(slot)
        };
        let df = unsafe {
            &*core::ptr::addr_of!(DOUBLE_FAULT_STACKS)
                .cast::<GuardedStack>()
                .add(slot)
        };
        let (rs, re) = rsp.bounds();
        let (ds, de) = df.bounds();
        let (rss, rse) = rsp.storage_bounds();
        let (dss, dse) = df.storage_bounds();
        let nmi = unsafe {
            &*core::ptr::addr_of!(NMI_STACKS)
                .cast::<GuardedStack>()
                .add(slot)
        };
        let (ns, ne) = nmi.bounds();
        let (nss, nse) = nmi.storage_bounds();
        if re - rs != RING0_STACK_SIZE as u64
            || de - ds != RING0_STACK_SIZE as u64
            || ne - ns != RING0_STACK_SIZE as u64
            || rs & 0xf != 0
            || re & 0xf != 0
            || ds & 0xf != 0
            || de & 0xf != 0
            || ns & 0xf != 0
            || ne & 0xf != 0
            || rss >= rs
            || re >= rse
            || dss >= ds
            || de >= dse
            || nss >= ns
            || ne >= nse
            || !rsp.guards_valid(PRIV_STACK_LOW_GUARD, PRIV_STACK_HIGH_GUARD)
            || !df.guards_valid(DF_STACK_LOW_GUARD, DF_STACK_HIGH_GUARD)
            || !nmi.guards_valid(NMI_STACK_LOW_GUARD, NMI_STACK_HIGH_GUARD)
        {
            return Err("Per-CPU RSP0, double-fault IST1 or NMI IST2 stack guard/layout invalid");
        }
        if (rss < dse && dss < rse) || (rss < nse && nss < rse) || (dss < nse && nss < dse) {
            return Err("RSP0, IST1 and IST2 stack storage overlap");
        }
        for other in (slot + 1)..crate::cpu::MAX_CPUS {
            let other_rsp = unsafe {
                &*core::ptr::addr_of!(RING0_STACKS)
                    .cast::<GuardedStack>()
                    .add(other)
            };
            let other_df = unsafe {
                &*core::ptr::addr_of!(DOUBLE_FAULT_STACKS)
                    .cast::<GuardedStack>()
                    .add(other)
            };
            let (ors, ore) = other_rsp.storage_bounds();
            let (ods, ode) = other_df.storage_bounds();
            let other_nmi = unsafe {
                &*core::ptr::addr_of!(NMI_STACKS)
                    .cast::<GuardedStack>()
                    .add(other)
            };
            let (ons, one) = other_nmi.storage_bounds();
            if (rss < ore && ors < rse)
                || (dss < ode && ods < dse)
                || (nss < one && ons < nse)
                || (rss < ode && ods < rse)
                || (rss < one && ons < rse)
                || (dss < ore && ors < dse)
                || (dss < one && ons < dse)
                || (nss < ore && ors < nse)
                || (nss < ode && ods < nse)
            {
                return Err("Per-CPU privilege/IST stack storage regions overlap");
            }
        }
    }

    // Corrupt and restore both guard boundaries on the reserved BSP stacks
    // while IF is clear during early boot.
    let rsp = unsafe {
        &*core::ptr::addr_of!(RING0_STACKS)
            .cast::<GuardedStack>()
            .add(index)
    };
    let df = unsafe {
        &*core::ptr::addr_of!(DOUBLE_FAULT_STACKS)
            .cast::<GuardedStack>()
            .add(index)
    };
    let nmi = unsafe {
        &*core::ptr::addr_of!(NMI_STACKS)
            .cast::<GuardedStack>()
            .add(index)
    };
    for (stack, low_magic, high_magic) in [
        (rsp, PRIV_STACK_LOW_GUARD, PRIV_STACK_HIGH_GUARD),
        (df, DF_STACK_LOW_GUARD, DF_STACK_HIGH_GUARD),
        (nmi, NMI_STACK_LOW_GUARD, NMI_STACK_HIGH_GUARD),
    ] {
        let low = &stack.low_guard[0];
        let value = low.load(Ordering::Relaxed);
        low.store(value ^ 1, Ordering::Release);
        let detected = !stack.guards_valid(low_magic, high_magic);
        low.store(value, Ordering::Release);
        if !detected || !stack.guards_valid(low_magic, high_magic) {
            return Err("Stack low-canary corruption was not detected/restored");
        }
        let high = &stack.high_guard[0];
        let value = high.load(Ordering::Relaxed);
        high.store(value ^ 1, Ordering::Release);
        let detected = !stack.guards_valid(low_magic, high_magic);
        high.store(value, Ordering::Release);
        if !detected || !stack.guards_valid(low_magic, high_magic) {
            return Err("Stack high-canary corruption was not detected/restored");
        }
    }

    // Exercise the runtime policy function itself, not merely the raw
    // canary comparator: corrupted RSP0/IST/idle guards must be rejected.
    for (stack, low_magic, high_magic) in [
        (rsp, PRIV_STACK_LOW_GUARD, PRIV_STACK_HIGH_GUARD),
        (df, DF_STACK_LOW_GUARD, DF_STACK_HIGH_GUARD),
        (nmi, NMI_STACK_LOW_GUARD, NMI_STACK_HIGH_GUARD),
    ] {
        let low = &stack.low_guard[0];
        let original = low.load(Ordering::Relaxed);
        low.store(original ^ 1, Ordering::Release);
        let rejected = validate_runtime_stack_guards().is_err();
        low.store(original, Ordering::Release);
        if !rejected || !stack.guards_valid(low_magic, high_magic) {
            return Err("Runtime stack policy failed to reject low-canary corruption");
        }
        let high = &stack.high_guard[0];
        let original = high.load(Ordering::Relaxed);
        high.store(original ^ 1, Ordering::Release);
        let rejected = validate_runtime_stack_guards().is_err();
        high.store(original, Ordering::Release);
        if !rejected || !stack.guards_valid(low_magic, high_magic) {
            return Err("Runtime stack policy failed to reject high-canary corruption");
        }
    }

    // Also drive the exact runtime policy through both idle-stack boundaries;
    // D23-H previously tested these canaries only through their local checker.
    let idle = crate::cpu::current();
    for high in [false, true] {
        let guard = idle.idle_stack_guard_word(high);
        let original = guard.load(Ordering::Relaxed);
        guard.store(original ^ 1, Ordering::Release);
        let rejected = validate_runtime_stack_guards().is_err();
        guard.store(original, Ordering::Release);
        if !rejected || !idle.idle_stack_guards_valid() {
            return Err("Runtime stack policy failed to reject idle-stack guard corruption");
        }
    }
    if validate_runtime_stack_guards().is_err() {
        return Err("Runtime stack policy did not recover after guard self-tests");
    }
    Ok(())
}
