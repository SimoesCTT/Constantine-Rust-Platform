use crate::kprintln;
use core::arch::global_asm;

#[repr(C)]
#[derive(Clone, Copy)]
pub struct IdtEntry {
    offset_low: u16,
    selector: u16,
    ist: u8,
    type_attr: u8,
    offset_mid: u16,
    offset_high: u32,
    reserved: u32,
}

impl IdtEntry {
    pub const fn new() -> Self {
        Self {
            offset_low: 0,
            selector: 0,
            ist: 0,
            type_attr: 0,
            offset_mid: 0,
            offset_high: 0,
            reserved: 0,
        }
    }

    fn set_handler(&mut self, handler: u64, ist: u8, dpl: u8) {
        self.set_handler_with_selector(handler, 0x08, ist, dpl);
    }

    fn set_handler_with_selector(&mut self, handler: u64, selector: u16, ist: u8, dpl: u8) {
        self.offset_low = handler as u16;
        self.selector = selector;
        self.ist = ist & 0x07;
        self.type_attr = 0x8E | ((dpl & 0x03) << 5);
        self.offset_mid = (handler >> 16) as u16;
        self.offset_high = (handler >> 32) as u32;
        self.reserved = 0;
    }
}

#[repr(C, align(16))]
pub struct Idt {
    entries: [IdtEntry; 256],
}

#[repr(C, packed)]
pub struct IdtPtr {
    limit: u16,
    base: u64,
}

static mut IDT: Idt = Idt {
    entries: [IdtEntry::new(); 256],
};
// Fatal-only AP transition tables. Limine enters APs with an undefined IDTR
// and its boot GDT (CS=0x28); the second table targets AERA's kernel CS (0x08)
// and is loaded immediately after LGDT, before segment reload/LTR.
static mut EARLY_AP_IDT: Idt = Idt {
    entries: [IdtEntry::new(); 256],
};
static mut TRANSITION_AP_IDT: Idt = Idt {
    entries: [IdtEntry::new(); 256],
};
#[no_mangle]
#[used]
pub static mut AERA_EARLY_AP_IDT_PTR: IdtPtr = IdtPtr { limit: 0, base: 0 };
static mut TRANSITION_AP_IDT_PTR: IdtPtr = IdtPtr { limit: 0, base: 0 };

#[repr(C)]
pub struct ExceptionFrame {
    pub r15: u64,
    pub r14: u64,
    pub r13: u64,
    pub r12: u64,
    pub r11: u64,
    pub r10: u64,
    pub r9: u64,
    pub r8: u64,
    pub rdi: u64,
    pub rsi: u64,
    pub rbp: u64,
    pub rdx: u64,
    pub rcx: u64,
    pub rbx: u64,
    pub rax: u64,
    pub vector: u64,
    pub error_code: u64,
    pub rip: u64,
    pub cs: u64,
    pub rflags: u64,
    pub rsp: u64,
    pub ss: u64,
}

#[derive(Clone, Copy)]
pub struct PageFaultTestResult {
    pub recovered: bool,
    pub address: u64,
    pub error_code: u64,
}

static mut PAGE_FAULT_TEST_ARMED: bool = false;
static mut PAGE_FAULT_TEST_ADDRESS: u64 = 0;
static mut PAGE_FAULT_TEST_RESUME: u64 = 0;
static mut PAGE_FAULT_TEST_EXPECTED_ERROR: u64 = 0;
static mut PAGE_FAULT_TEST_RESULT: PageFaultTestResult = PageFaultTestResult {
    recovered: false,
    address: 0,
    error_code: 0,
};

/// Arm recovery for exactly one supervisor write-protection fault.
///
/// The caller must have interrupts disabled and must supply the exact CR2
/// address and instruction address to resume at after the expected fault.
pub unsafe fn arm_page_fault_recovery(address: u64, resume_rip: u64, expected_error_code: u64) {
    core::ptr::write_volatile(
        core::ptr::addr_of_mut!(PAGE_FAULT_TEST_RESULT),
        PageFaultTestResult {
            recovered: false,
            address: 0,
            error_code: 0,
        },
    );
    core::ptr::write_volatile(core::ptr::addr_of_mut!(PAGE_FAULT_TEST_ADDRESS), address);
    core::ptr::write_volatile(core::ptr::addr_of_mut!(PAGE_FAULT_TEST_RESUME), resume_rip);
    core::ptr::write_volatile(
        core::ptr::addr_of_mut!(PAGE_FAULT_TEST_EXPECTED_ERROR),
        expected_error_code,
    );
    core::ptr::write_volatile(core::ptr::addr_of_mut!(PAGE_FAULT_TEST_ARMED), true);
}

pub fn page_fault_test_result() -> PageFaultTestResult {
    unsafe { core::ptr::read_volatile(core::ptr::addr_of!(PAGE_FAULT_TEST_RESULT)) }
}

extern "C" {
    static isr_stub_table: [u64; 32];
    fn isr_nmi();
    fn isr_nmi_early();
    fn isr128();
    fn isr32();
    fn isr33();
    fn isr44();
    fn isr255();
    fn isr241();
    fn isr242();
    fn isr243();
    fn isr244();
    fn isr245();
    fn isr246();
    fn isr247();
    fn isr248();
    fn isr249();
    fn isr250();
    fn isr251();
    fn aera_ap_early_fatal();
}

global_asm!(
    r#"
    .section .text
    .code64

    .global aera_ap_early_fatal
    aera_ap_early_fatal:
        cli
        /* Mark an exception during AP pre-IDT/transition setup without using COM1. */
        mov dx, 0x00E9
        mov al, 0x21
        out dx, al
    9:
        hlt
        jmp 9b

    /*
     * NMI uses TSS.IST2 and must not enter isr_common: an NMI may arrive
     * while that path is mutating its per-CPU FPU scratch state. The CPU
     * constructs the complete IST interrupt frame; IRETQ restores it.
     */
    .global isr_nmi_early
    .type isr_nmi_early, @function
isr_nmi_early:
        /* GS/IST are not guaranteed during the AP transition tables. */
        iretq

    .global isr_nmi
    .type isr_nmi, @function
isr_nmi:
        /*
         * Full-IDT NMI entry: GS is the current CPU's CpuLocal base and
         * TSS.IST2 is its guarded NMI stack. LOCK INC is the only operation:
         * no GPRs, FPU state, Rust, locks, logging, or shared ISR state.
         * The hardware-saved RFLAGS are restored by IRETQ.
         */
        lock inc qword ptr gs:[{nmi_entry_count_offset}]
        iretq

    .macro ISR_NOERR vec
        .global isr\vec
    isr\vec:
        push 0
        push \vec
        jmp isr_common
    .endm

    .macro ISR_ERR vec
        .global isr\vec
    isr\vec:
        push \vec
        jmp isr_common
    .endm

    ISR_NOERR 0
    ISR_NOERR 1
    ISR_NOERR 2
    ISR_NOERR 3
    ISR_NOERR 4
    ISR_NOERR 5
    ISR_NOERR 6
    ISR_NOERR 7
    ISR_ERR   8
    ISR_NOERR 9
    ISR_ERR   10
    ISR_ERR   11
    ISR_ERR   12
    ISR_ERR   13
    ISR_ERR   14
    ISR_NOERR 15
    ISR_NOERR 16
    ISR_ERR   17
    ISR_NOERR 18
    ISR_NOERR 19
    ISR_NOERR 20
    ISR_ERR   21
    ISR_NOERR 22
    ISR_NOERR 23
    ISR_NOERR 24
    ISR_NOERR 25
    ISR_NOERR 26
    ISR_NOERR 27
    ISR_NOERR 28
    ISR_ERR   29
    ISR_ERR   30
    ISR_NOERR 31
    ISR_NOERR 32
    ISR_NOERR 33
    ISR_NOERR 44
    ISR_NOERR 128
    ISR_NOERR 241
    ISR_NOERR 242
    ISR_NOERR 243
    ISR_NOERR 244
    ISR_NOERR 245
    ISR_NOERR 246
    ISR_NOERR 247
    ISR_NOERR 248
    ISR_NOERR 249
    ISR_NOERR 250
    ISR_NOERR 251
    ISR_NOERR 255

    .global isr_common
isr_common:
    cld

    push rax
    push rbx
    push rcx
    push rdx
    push rbp
    push rsi
    push rdi
    push r8
    push r9
    push r10
    push r11
    push r12
    push r13
    push r14
    push r15

    // Reserve a per-CPU scratch slot before saving. Four nested entries are
    // supported; overflow is fatal rather than corrupting an outer frame.
    inc dword ptr gs:[{scratch_depth_offset}]
    mov eax, dword ptr gs:[{scratch_depth_offset}]
    cmp eax, {scratch_depth_limit}
    ja .Lfpu_scratch_overflow
    dec eax
    shl eax, 12
    mov r9, qword ptr gs:[0]
    add r9, {scratch_offset}
    add r9, rax

    // The slot offset is zero at nesting level one, so do not use RAX here
    // to select XSAVE versus FXSAVE. Read the boot-wide feature flag after
    // address calculation; otherwise the first interrupt incorrectly takes
    // the FXSAVE path while the restore side takes XRSTOR.
    mov rax, qword ptr [rip + AERA_XSAVE_ENABLED]
    // Save extended state only after GPRs are preserved: XSAVE consumes EAX/EDX.
    test rax, rax
    jz .Lsave_fxstate
    mov eax, dword ptr [rip + AERA_XSAVE_MASK]
    mov edx, dword ptr [rip + AERA_XSAVE_MASK + 4]
    xsave64 [r9]
    jmp .Lstate_saved
.Lsave_fxstate:
    fxsave64 [r9]
.Lstate_saved:

    // Preserve the original frame pointer in callee-saved r12.
    // Rust returns the frame selected for resumption in RAX.
    mov r12, rsp
    mov rdi, rsp
    and rsp, -16
    call exception_dispatch
    mov rsp, rax

    // Restore the selected task's complete architectural state after Rust.
    mov r8, qword ptr gs:[{restore_offset}]
    mov rax, qword ptr [rip + AERA_XSAVE_ENABLED]
    test rax, rax
    jz .Lrestore_fxstate
    mov eax, dword ptr [rip + AERA_XSAVE_MASK]
    mov edx, dword ptr [rip + AERA_XSAVE_MASK + 4]
    xrstor64 [r8]
    jmp .Lstate_restored
.Lrestore_fxstate:
    fxrstor64 [r8]
.Lstate_restored:

    // The scratch image is no longer needed after XRSTOR/FXRSTOR.
    dec dword ptr gs:[{scratch_depth_offset}]

    // Restore the interrupted register state.
    pop r15
    pop r14
    pop r13
    pop r12
    pop r11
    pop r10
    pop r9
    pop r8
    pop rdi
    pop rsi
    pop rbp
    pop rdx
    pop rcx
    pop rbx
    pop rax

    // Remove the ISR vector and CPU error code, then resume.
    add rsp, 16
    iretq

.Lfpu_scratch_overflow:
    cli
.Lfpu_scratch_halt:
    hlt
    jmp .Lfpu_scratch_halt

    .global isr_stub_table
    .section .rodata
    .align 8
isr_stub_table:
    .quad isr0,  isr1,  isr2,  isr3
    .quad isr4,  isr5,  isr6,  isr7
    .quad isr8,  isr9,  isr10, isr11
    .quad isr12, isr13, isr14, isr15
    .quad isr16, isr17, isr18, isr19
    .quad isr20, isr21, isr22, isr23
    .quad isr24, isr25, isr26, isr27
    .quad isr28, isr29, isr30, isr31
"#,
    scratch_offset = const crate::cpu::CPU_LOCAL_FPU_SCRATCH_OFFSET,
    restore_offset = const crate::cpu::CPU_LOCAL_FPU_RESTORE_OFFSET,
    scratch_depth_offset = const crate::cpu::CPU_LOCAL_FPU_SCRATCH_DEPTH_OFFSET,
    scratch_depth_limit = const crate::cpu::MAX_INTERRUPT_FPU_DEPTH,
    nmi_entry_count_offset = const crate::cpu::CPU_LOCAL_NMI_ENTRY_COUNT_OFFSET,
);

/// Build immutable fatal-only IDTs for the interval before an AP has loaded
/// its own GDT/IDT. The first table targets Limine's entry CS (0x28); the
/// transition table targets AERA's kernel CS (0x08).
pub fn prepare_early_ap_idts() {
    let handler = aera_ap_early_fatal as usize as u64;
    unsafe {
        let early = core::ptr::addr_of_mut!(EARLY_AP_IDT);
        let transition = core::ptr::addr_of_mut!(TRANSITION_AP_IDT);
        for vector in 0..256 {
            (*early).entries[vector].set_handler_with_selector(handler, 0x28, 0, 0);
            // LTR has not executed yet during the GDT transition; keep
            // this fatal-only table independent of TSS/IST until it is loaded.
            (*transition).entries[vector].set_handler_with_selector(handler, 0x08, 0, 0);
        }

        // NMI can arrive before an AP has loaded its private TSS. Give both
        // transition tables an assembly-only NMI return path without IST;
        // after LTR, the full IDT switches vector 2 to the private IST2 stack.
        let early_nmi_handler = isr_nmi_early as usize as u64;
        (*early).entries[2].set_handler_with_selector(early_nmi_handler, 0x28, 0, 0);
        (*transition).entries[2].set_handler_with_selector(early_nmi_handler, 0x08, 0, 0);

        core::ptr::addr_of_mut!(AERA_EARLY_AP_IDT_PTR).write(IdtPtr {
            limit: (core::mem::size_of::<Idt>() - 1) as u16,
            base: early as u64,
        });
        core::ptr::addr_of_mut!(TRANSITION_AP_IDT_PTR).write(IdtPtr {
            limit: (core::mem::size_of::<Idt>() - 1) as u16,
            base: transition as u64,
        });
    }
}

/// Load the fatal-only IDT while the CPU still uses Limine's boot GDT.
pub unsafe fn load_early_pre_gdt() {
    let pointer = core::ptr::addr_of!(AERA_EARLY_AP_IDT_PTR);
    core::arch::asm!("lidt [{}]", in(reg) pointer, options(readonly, nostack));
}

/// Pointer to the post-LGDT fatal IDT descriptor. GDT initialization loads
/// this descriptor immediately after LGDT and before changing segment selectors.
pub(crate) fn transition_ap_idt_ptr() -> *const u8 {
    core::ptr::addr_of!(TRANSITION_AP_IDT_PTR).cast::<u8>()
}

pub unsafe fn init() {
    let idt = core::ptr::addr_of_mut!(IDT);

    for vector in 0..32 {
        let handler = core::ptr::read(
            core::ptr::addr_of!(isr_stub_table)
                .cast::<u64>()
                .add(vector),
        );

        // Vector 8 (double fault) uses TSS IST1.
        let ist = if vector == 8 { 1 } else { 0 };
        (*idt).entries[vector].set_handler(handler, ist, 0);
    }

    // NMI uses a dedicated IST2 entry and deliberately bypasses isr_common:
    // it must remain safe if it interrupts FPU scratch bookkeeping.
    (*idt).entries[2].set_handler(isr_nmi as usize as u64, 2, 0);

    // Vector 0x20 is used by either the legacy PIC or the IOAPIC route.
    let timer_handler = isr32 as usize as u64;
    (*idt).entries[0x20].set_handler(timer_handler, 0, 0);
    let keyboard_handler = isr33 as usize as u64;
    (*idt).entries[0x21].set_handler(keyboard_handler, 0, 0);
    let mouse_handler = isr44 as usize as u64;
    (*idt).entries[0x2c].set_handler(mouse_handler, 0, 0);
    // Dedicated D24-C fixed IPI vector.
    let ipi_handler = isr241 as usize as u64;
    (*idt).entries[crate::apic::SMP_IPI_VECTOR as usize].set_handler(ipi_handler, 0, 0);
    // D24-E targeted remote TLB invalidation IPI.
    let tlb_ipi_handler = isr242 as usize as u64;
    (*idt).entries[crate::apic::SMP_TLB_IPI_VECTOR as usize].set_handler(tlb_ipi_handler, 0, 0);
    // D24-F cross-core lock contention test IPI.
    let lock_ipi_handler = isr243 as usize as u64;
    (*idt).entries[crate::apic::SMP_LOCK_IPI_VECTOR as usize].set_handler(lock_ipi_handler, 0, 0);
    // D24-H cross-core ownership-pool contention test IPI.
    let ownership_ipi_handler = isr244 as usize as u64;
    (*idt).entries[crate::apic::SMP_OWNERSHIP_IPI_VECTOR as usize].set_handler(
        ownership_ipi_handler,
        0,
        0,
    );
    // D24-I physical-frame allocator contention IPI (vector 0xF5).
    let pmm_ipi_handler = isr245 as usize as u64;
    (*idt).entries[crate::apic::SMP_PMM_IPI_VECTOR as usize].set_handler(pmm_ipi_handler, 0, 0);
    // D24-J address-space/page-table ownership contention IPI (vector 0xF6).
    let address_space_ipi_handler = isr246 as usize as u64;
    (*idt).entries[crate::apic::SMP_ADDRESS_SPACE_IPI_VECTOR as usize].set_handler(
        address_space_ipi_handler,
        0,
        0,
    );
    // D24-K remote user-address-space invalidation/lifetime barrier.
    let address_space_tlb_handler = isr247 as usize as u64;
    (*idt).entries[crate::apic::SMP_ADDRESS_SPACE_TLB_IPI_VECTOR as usize].set_handler(
        address_space_tlb_handler,
        0,
        0,
    );
    // D24-L AP worker wakeup; the handler only records the wakeup.
    let ap_work_ipi_handler = isr248 as usize as u64;
    (*idt).entries[crate::apic::SMP_AP_WORK_IPI_VECTOR as usize].set_handler(
        ap_work_ipi_handler,
        0,
        0,
    );
    // D24-N interrupt-state preservation probe, delivered while AP work runs.
    let ap_xstate_ipi_handler = isr249 as usize as u64;
    (*idt).entries[crate::apic::SMP_AP_XSTATE_IPI_VECTOR as usize].set_handler(
        ap_xstate_ipi_handler,
        0,
        0,
    );
    // D25 targeted wakeup for each AP's interruptible idle loop.
    let d25_wake_handler = isr250 as usize as u64;
    (*idt).entries[crate::apic::SMP_D25_WAKE_IPI_VECTOR as usize].set_handler(
        d25_wake_handler,
        0,
        0,
    );
    // D26 per-CPU scheduler wakeup; queue work is executed after ISR return.
    let d26_scheduler_handler = isr251 as usize as u64;
    (*idt).entries[crate::apic::SMP_D26_SCHEDULER_IPI_VECTOR as usize].set_handler(
        d26_scheduler_handler,
        0,
        0,
    );
    // Local APIC spurious vector: return without sending an EOI.
    let spurious_handler = isr255 as usize as u64;
    (*idt).entries[0xff].set_handler(spurious_handler, 0, 0);

    let syscall_handler = isr128 as usize as u64;
    (*idt).entries[0x80].set_handler(syscall_handler, 0, 3);

    load_current();
}

/// Load the already-built shared exception/interrupt table on this CPU.
/// Gate contents are immutable after BSP initialization; each CPU has its own
/// IDTR register and its own GDT/TSS/IST storage.
pub unsafe fn load_current() {
    let idt = core::ptr::addr_of!(IDT);
    let idt_ptr = IdtPtr {
        limit: (core::mem::size_of::<Idt>() - 1) as u16,
        base: idt as u64,
    };
    core::arch::asm!("lidt [{}]", in(reg) &idt_ptr, options(readonly, nostack));
}

/// Verify the currently loaded IDTR against AERA's immutable shared IDT.
pub fn validate_current() -> Result<(), &'static str> {
    let mut observed = IdtPtr { limit: 0, base: 0 };
    unsafe {
        core::arch::asm!("sidt [{}]", in(reg) &mut observed, options(nostack, preserves_flags));
    }
    let limit = unsafe { core::ptr::addr_of!(observed.limit).read_unaligned() };
    let base = unsafe { core::ptr::addr_of!(observed.base).read_unaligned() };
    let expected_base = core::ptr::addr_of!(IDT) as u64;
    let expected_limit = (core::mem::size_of::<Idt>() - 1) as u16;
    if base != expected_base || limit != expected_limit {
        return Err("Loaded IDTR does not select AERA's shared exception/interrupt table");
    }

    // NMI must use the dedicated assembly-only entry and TSS.IST2. It must
    // never point at isr_common, which mutates the interrupt FPU scratch stack.
    let nmi = unsafe { core::ptr::addr_of!(IDT.entries[2]).read() };
    let nmi_handler = (nmi.offset_low as u64)
        | ((nmi.offset_mid as u64) << 16)
        | ((nmi.offset_high as u64) << 32);
    if nmi_handler != isr_nmi as usize as u64
        || nmi.ist & 0x07 != 2
        || nmi.selector != 0x08
        || nmi.type_attr != 0x8E
        || nmi.reserved != 0
    {
        return Err("IDT vector 2 is not the dedicated ring-0 NMI handler on IST2");
    }

    let double_fault = unsafe { core::ptr::addr_of!(IDT.entries[8]).read() };
    if double_fault.ist & 0x07 != 1 {
        return Err("IDT vector 8 no longer uses the dedicated double-fault IST1 stack");
    }
    Ok(())
}

struct InterruptDepthGuard;

impl Drop for InterruptDepthGuard {
    fn drop(&mut self) {
        if let Err(error) = crate::cpu::interrupt_exit() {
            crate::kprintln!("[CPU] FATAL: interrupt-depth exit failed: {}", error);
            loop {
                unsafe {
                    core::arch::asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }
    }
}

#[no_mangle]
pub extern "C" fn exception_dispatch(frame: *mut ExceptionFrame) -> *mut ExceptionFrame {
    let vector = unsafe { core::ptr::read_volatile(core::ptr::addr_of!((*frame).vector)) };
    // D24-D's fixed IPI takes a deliberately minimal path on either online CPU.
    // The AP echoes BSP requests; the BSP records the corresponding response.
    if vector == crate::apic::SMP_IPI_VECTOR as u64 {
        crate::smp::handle_ipi_interrupt();
        return frame;
    }
    if vector == crate::apic::SMP_TLB_IPI_VECTOR as u64 {
        crate::smp::handle_tlb_shootdown_interrupt();
        return frame;
    }
    if vector == crate::apic::SMP_LOCK_IPI_VECTOR as u64 {
        crate::smp::handle_cross_core_lock_interrupt();
        return frame;
    }
    if vector == crate::apic::SMP_OWNERSHIP_IPI_VECTOR as u64 {
        crate::smp::handle_ownership_pool_interrupt();
        return frame;
    }
    if vector == crate::apic::SMP_PMM_IPI_VECTOR as u64 {
        crate::smp::handle_pmm_interrupt();
        return frame;
    }
    if vector == crate::apic::SMP_ADDRESS_SPACE_IPI_VECTOR as u64 {
        crate::smp::handle_address_space_interrupt();
        return frame;
    }
    // D24-K remote user-address-space TLB/lifetime barrier. The IDT gate
    // alone is insufficient: dispatch vector 0xF7 before the parked-AP
    // fallback, otherwise the AP halts and the BSP waits forever for an ACK.
    if vector == crate::apic::SMP_ADDRESS_SPACE_TLB_IPI_VECTOR as u64 {
        crate::smp::handle_address_space_tlb_interrupt();
        return frame;
    }

    if vector == crate::apic::SMP_AP_WORK_IPI_VECTOR as u64 {
        crate::smp::handle_ap_work_interrupt();
        return frame;
    }
    if vector == crate::apic::SMP_AP_XSTATE_IPI_VECTOR as u64 {
        crate::smp::handle_ap_xstate_interrupt();
        return frame;
    }
    if vector == crate::apic::SMP_D25_WAKE_IPI_VECTOR as u64 {
        crate::smp::handle_d25_wake_interrupt();
        return frame;
    }
    if vector == crate::apic::SMP_D26_SCHEDULER_IPI_VECTOR as u64 {
        crate::smp::handle_d26_scheduler_interrupt();
        return frame;
    }

    let executing_apic_id = core::arch::x86_64::__cpuid(1).ebx >> 24;
    let bsp_apic_id = crate::cpu::by_index(0)
        .and_then(|local| local.apic_id())
        .unwrap_or(u32::MAX);
    if executing_apic_id != bsp_apic_id {
        // A local-APIC spurious vector is architecturally not EOI'd. Once the
        // AP is interruptible, handle it locally rather than treating it as an
        // unsupported AP interrupt. All other AP vectors remain fatal.
        if vector == 0xff {
            crate::smp::handle_ap_spurious_interrupt();
            return frame;
        }
        crate::kprintln!(
            "[SMP-D24] FATAL: exception/interrupt entered on a parked AP; halting that CPU."
        );
        loop {
            unsafe {
                core::arch::asm!("cli; hlt", options(nomem, nostack));
            }
        }
    }
    if let Err(error) = crate::gdt::validate_runtime_stack_guards() {
        crate::kprintln!(
            "[STACK] FATAL: runtime stack guard validation failed: {}",
            error
        );
        loop {
            unsafe {
                core::arch::asm!("cli; hlt", options(nomem, nostack));
            }
        }
    }
    if let Err(error) = crate::cpu::interrupt_enter() {
        crate::kprintln!("[CPU] FATAL: interrupt-depth entry failed: {}", error);
        loop {
            unsafe {
                core::arch::asm!("cli; hlt", options(nomem, nostack));
            }
        }
    }
    let _interrupt_depth = InterruptDepthGuard;
    // Consume the per-CPU sleeping flag before any vector-specific work (IPI,
    // timer, keyboard, mouse, etc.). AcqRel pairs with the Release publication
    // immediately before STI;HLT and counts only the interrupt that woke idle.
    let woke_from_idle = crate::cpu::record_interrupt_wakeup();
    let saved_cs = unsafe { core::ptr::read_volatile(core::ptr::addr_of!((*frame).cs)) };
    if let Err(error) = crate::fpu::save_interrupted_state(saved_cs) {
        crate::kprintln!("[FPU] FATAL: cannot save interrupted state: {}", error);
        loop {
            unsafe {
                core::arch::asm!("cli; hlt", options(nomem, nostack));
            }
        }
    }

    let selected = exception_dispatch_inner(frame, woke_from_idle);
    // A non-timer device interrupt can wake the BSP's permanent idle loop
    // without passing through schedule_from_idle(). If the same idle frame is
    // resumed, re-publish sleeping before IRET; APs instead re-enter their
    // queue-drain loop and publish immediately before their next STI;HLT.
    if woke_from_idle && crate::cpu::current().logical_id() == Some(0) && selected == frame {
        crate::cpu::mark_idle_sleeping();
    }
    if let Err(error) = crate::fpu::select_restore_for_frame(selected) {
        crate::kprintln!("[FPU] FATAL: cannot select resume state: {}", error);
        loop {
            unsafe {
                core::arch::asm!("cli; hlt", options(nomem, nostack));
            }
        }
    }
    selected
}

fn exception_dispatch_inner(
    frame: *mut ExceptionFrame,
    woke_from_idle: bool,
) -> *mut ExceptionFrame {
    let frame_ptr = frame;
    let frame = unsafe { &mut *frame };

    if frame.vector == 0x80 {
        return crate::syscall::dispatch(frame);
    }
    if frame.vector == 0x21 {
        crate::keyboard::on_irq();
        if crate::apic::using_apic() {
            crate::apic::eoi();
        }
        return frame_ptr;
    }
    if frame.vector == 0x2c {
        crate::mouse::on_irq();
        if crate::apic::using_apic() {
            crate::apic::eoi();
        }
        return frame_ptr;
    }
    if frame.vector == 0xff {
        // APIC spurious interrupts are not acknowledged with EOI.
        return frame_ptr;
    }

    // Acknowledge IRQ0 before any context transition. Ring-3 frames use the
    // process quantum; CPL0 frames first check the dedicated idle context, then
    // may preempt a managed kernel worker when its guard/lock state is safe.
    // Arbitrary boot/kernel code is not timer-preempted.
    if frame.vector == 0x20 {
        crate::timer::on_timer_interrupt(woke_from_idle);
        if crate::apic::using_apic() {
            crate::apic::eoi();
        } else {
            unsafe {
                crate::pic::acknowledge(0);
            }
        }
        if let Err(error) = crate::ipc::timer_test_hook() {
            crate::kprintln!(
                "[IPC-WAIT] FATAL: deterministic wakeup probe failed: {:?}",
                error
            );
            loop {
                unsafe {
                    core::arch::asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }
        if let Err(error) = crate::kernel_threads::wake_deadlines(crate::timer::ticks()) {
            crate::kprintln!("[KTHREAD] FATAL: timed wait wakeup scan failed: {}", error);
            loop {
                unsafe {
                    core::arch::asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }
        if let Err(error) = crate::process::wake_sleepers(crate::timer::ticks()) {
            crate::timer::record_preemption_failure();
            crate::kprintln!("[SCHED] FATAL: sleep wakeup scan failed: {}", error);
            loop {
                unsafe {
                    core::arch::asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }

        if frame.cs & 0x03 == 0 {
            match crate::process::schedule_from_idle(frame) {
                Ok(next_frame) => {
                    if next_frame != frame_ptr {
                        return next_frame;
                    }
                }
                Err(error) => {
                    crate::timer::record_preemption_failure();
                    crate::kprintln!("[SCHED] FATAL: idle wake dispatch failed: {}", error);
                    loop {
                        unsafe {
                            core::arch::asm!("cli; hlt", options(nomem, nostack));
                        }
                    }
                }
            }
            match crate::kernel_threads::on_timer_interrupt(frame_ptr) {
                Ok(_) => {}
                Err(error) => {
                    crate::kprintln!("[KTHREAD] FATAL: kernel timer dispatch failed: {}", error);
                    loop {
                        unsafe {
                            core::arch::asm!("cli; hlt", options(nomem, nostack));
                        }
                    }
                }
            }
            return frame_ptr;
        }

        if frame.cs & 0x03 == 3 {
            if let Err(error) = crate::process::account_timer_tick() {
                crate::timer::record_preemption_failure();
                crate::kprintln!("[SCHED] FATAL: timer accounting failed: {}", error);
                loop {
                    unsafe {
                        core::arch::asm!("cli; hlt", options(nomem, nostack));
                    }
                }
            }
        }

        if frame.cs & 0x03 == 3 && crate::timer::quantum_expired() {
            match crate::process::schedule_preempt(frame) {
                Ok(next_frame) => {
                    if next_frame != frame_ptr {
                        crate::timer::record_preemption();
                    }
                    return next_frame;
                }
                Err(error) => {
                    crate::timer::record_preemption_failure();
                    // This is an exceptional invariant-failure path, not
                    // ordinary IRQ work. Emit the first failure before halt.
                    crate::kprintln!("[SCHED] FATAL: timer preemption failed: {}", error);
                    // A failed context transition is a kernel invariant
                    // violation. Halt rather than return through a possibly
                    // partially transitioned address-space state.
                    loop {
                        unsafe {
                            core::arch::asm!("cli; hlt", options(nomem, nostack));
                        }
                    }
                }
            }
        }
        return frame_ptr;
    }

    let name = match frame.vector {
        0 => "Divide Error",
        1 => "Debug",
        2 => "Non-Maskable Interrupt",
        3 => "Breakpoint",
        4 => "Overflow",
        5 => "Bound Range",
        6 => "Invalid Opcode",
        7 => "Device Not Available",
        8 => "Double Fault",
        9 => "Coprocessor Segment Overrun",
        10 => "Invalid TSS",
        11 => "Segment Not Present",
        12 => "Stack-Segment Fault",
        13 => "General Protection Fault",
        14 => "Page Fault",
        16 => "x87 Floating-Point Exception",
        17 => "Alignment Check",
        18 => "Machine Check",
        19 => "SIMD Floating-Point Exception",
        20 => "Virtualization Exception",
        21 => "Control Protection Exception",
        29 => "VMM Communication Exception",
        30 => "Security Exception",
        _ => "Reserved or Unclassified Exception",
    };

    // Recover only the one explicitly armed supervisor write-protection test.
    if frame.vector == 14 {
        let fault_address: u64;
        unsafe {
            core::arch::asm!(
                "mov {}, cr2",
                out(reg) fault_address,
                options(nomem, nostack, preserves_flags)
            );
        }

        let armed = unsafe { core::ptr::read_volatile(core::ptr::addr_of!(PAGE_FAULT_TEST_ARMED)) };
        let expected_address =
            unsafe { core::ptr::read_volatile(core::ptr::addr_of!(PAGE_FAULT_TEST_ADDRESS)) };
        let expected_error_code = unsafe {
            core::ptr::read_volatile(core::ptr::addr_of!(PAGE_FAULT_TEST_EXPECTED_ERROR))
        };

        // Match the complete low five page-fault error-code bits.
        // This distinguishes write-protection faults (0x03) from
        // NX instruction-fetch faults (0x11).
        let expected_error = (frame.error_code & 0x1f) == expected_error_code;
        let supervisor = (frame.cs & 0x03) == 0;

        if armed && fault_address == expected_address && expected_error && supervisor {
            let resume =
                unsafe { core::ptr::read_volatile(core::ptr::addr_of!(PAGE_FAULT_TEST_RESUME)) };

            unsafe {
                core::ptr::write_volatile(core::ptr::addr_of_mut!(PAGE_FAULT_TEST_ARMED), false);
                core::ptr::write_volatile(
                    core::ptr::addr_of_mut!(PAGE_FAULT_TEST_RESULT),
                    PageFaultTestResult {
                        recovered: true,
                        address: fault_address,
                        error_code: frame.error_code,
                    },
                );
            }

            frame.rip = resume;

            kprintln!("[PF TEST] Expected write-protection fault captured.");
            kprintln!("[PF TEST] CR2: {:#018x}", fault_address);
            kprintln!("[PF TEST] Error code: {:#018x}", frame.error_code);
            kprintln!("[PF TEST] Resuming after faulting instruction.");
            return frame_ptr;
        }
    }

    // A user-mode exception must arrive through the TSS.RSP0 stack.
    // The extended frame fields are present for privilege transitions.
    if frame.cs & 0x03 == 3 {
        let frame_address = frame as *mut ExceptionFrame as u64;
        let on_ring0_stack = crate::gdt::is_ring0_stack_address(frame_address);

        let expected_user_state = frame.vector == 6
            && frame.cs == 0x23
            && frame.ss == 0x1B
            && frame.rip == 0x0040_0049
            && frame.rsp == 0x0080_2000
            && frame.rax == (-14i64) as u64
            && crate::syscall::test_summary() == (4, 1, 1, 1, 1, 0, 0, 0);

        kprintln!("");
        kprintln!("========== AERA RING-3 TEST ==========");
        kprintln!("[RING3] Exception vector: {}", frame.vector);
        kprintln!("[RING3] Saved CS: {:#x}", frame.cs);
        kprintln!("[RING3] Saved SS: {:#x}", frame.ss);
        kprintln!("[RING3] Saved user RIP: {:#018x}", frame.rip);
        kprintln!("[RING3] Saved user RSP: {:#018x}", frame.rsp);
        kprintln!("[RING3] Saved RAX: {:#018x}", frame.rax);
        kprintln!("[TIMER] PIT ticks observed: {}", crate::timer::ticks());
        kprintln!(
            "[RING3] Exception frame on TSS.RSP0 stack: {}",
            on_ring0_stack
        );

        if on_ring0_stack && expected_user_state {
            kprintln!("[RING3] PASS: User instruction executed at CPL3.");
            kprintln!("[RING3] PASS: CPU switched to the dedicated ring-0 stack.");
            kprintln!("[RING3] PASS: User-to-kernel privilege transition verified.");
            kprintln!("[SYSCALL] PASS: Four user calls returned through IRETQ.");
        } else {
            kprintln!("[RING3] FAIL: Privilege-transition verification failed.");
        }

        loop {
            unsafe {
                core::arch::asm!("cli; hlt", options(nomem, nostack));
            }
        }
    }

    kprintln!("");
    kprintln!("========== AERA CPU EXCEPTION ==========");
    kprintln!("[EXCEPTION] Vector: {}", frame.vector);
    kprintln!("[EXCEPTION] Name: {}", name);
    kprintln!("[EXCEPTION] Error code: {:#018x}", frame.error_code);
    kprintln!("[EXCEPTION] RIP: {:#018x}", frame.rip);
    kprintln!("[EXCEPTION] CS: {:#x}", frame.cs);
    kprintln!("[EXCEPTION] RFLAGS: {:#018x}", frame.rflags);

    if frame.vector == 14 {
        let fault_address: u64;
        unsafe {
            core::arch::asm!(
                "mov {}, cr2",
                out(reg) fault_address,
                options(nomem, nostack, preserves_flags)
            );
        }
        kprintln!("[PAGE FAULT] CR2: {:#018x}", fault_address);
    }

    kprintln!("[EXCEPTION] System halted.");
    loop {
        unsafe {
            core::arch::asm!("cli; hlt", options(nomem, nostack));
        }
    }
}
