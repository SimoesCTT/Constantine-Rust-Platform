#![cfg_attr(not(test), no_std)]
#![cfg_attr(not(test), no_main)]

#[cfg(test)]
extern crate std;

mod acpi;
mod address_space;
mod ahci;
mod apic;
mod block;
mod capability;
mod copperlist;
mod cpu;
mod elf;
mod fat32;
mod fat32_lfn;
mod fpu;
mod gdt;
mod gpt;
mod hhdm;
mod idt;
mod ipc;
#[allow(dead_code)]
// Optional read-only ISO9660 backend; FAT32/UDF are the active boot-tested paths.
mod iso9660;
mod kernel_sync;
mod kernel_threads;
mod keyboard;
mod memory;
mod mouse;
mod ownership;
mod paging;
mod pci;
mod percpu_scheduler;
mod pic;
mod process;
mod serial;
mod smp;
mod sync;
mod syscall;
mod thelevel;
mod thelevel_resources;
mod timer;
mod udf;
mod usermode;
mod vfs;
mod virtio_gpu;
mod vm;

#[cfg(not(test))]
use core::panic::PanicInfo;

#[repr(align(16))]
struct BootStack {
    _bytes: [u8; 64 * 1024],
}

#[no_mangle]
#[used]
static mut BOOT_STACK: BootStack = BootStack {
    _bytes: [0; 64 * 1024],
};

core::arch::global_asm!(
    r#"
    .section .text
    .code64
    .global kmain_trampoline

    kmain_trampoline:
        cli
        lea rsp, [rip + BOOT_STACK + 65536]
        and rsp, -16
        xor rbp, rbp
        call kmain

    1:
        cli
        hlt
        jmp 1b
    "#
);

#[used]
#[link_section = ".limine_requests_start"]
static LIMINE_REQUESTS_START: [u64; 4] = [
    0xf6b8_f4b3_9de7_d1ae,
    0xfab9_1a69_40fc_b9cf,
    0x785c_6ed0_15d3_e316,
    0x181e_920a_7852_b9d9,
];

#[used]
#[link_section = ".limine_requests_base_revision"]
static mut LIMINE_BASE_REVISION: [u64; 3] = [0xf956_2b2d_5c95_a6c8, 0x6a7b_3849_4453_6bdc, 2];

#[used]
#[link_section = ".limine_requests_end"]
static LIMINE_REQUESTS_END: [u64; 2] = [0xadc0_e053_1bb1_0d03, 0x9572_709f_3176_4c62];

#[no_mangle]
pub extern "C" fn kmain() -> ! {
    unsafe {
        core::arch::asm!("cli");
        // First BSP marker: proves the independent debugcon path before COM1
        // initialization or PCI/GPU probing begins.
        serial::debugcon_byte(b'K');
        // Limine's x86-64 handoff leaves IDTR undefined. Install a fatal-only
        // table immediately, while the bootloader GDT selector 0x28 is valid.
        idt::prepare_early_ap_idts();
        // The early table is loaded by the AP entry stub only. Keep the BSP's
        // bootloader IDT until AERA installs its normal IDT later in startup.
        serial::SerialPort::init();

        if let Err(error) = cpu::init_bsp() {
            kprintln!("[CPU] FATAL: {}", error);
            loop {
                core::arch::asm!("cli; hlt", options(nomem, nostack));
            }
        }
        let bootstrap_apic_id = cpu::current().apic_id().unwrap_or(u32::MAX);
        kprintln!(
            "[CPU] BSP local record online: logical_id=0, APIC ID={}, online CPUs={}",
            bootstrap_apic_id,
            cpu::online_count()
        );
        match cpu::self_test() {
            Ok(()) => kprintln!("[CPU] PASS: Fixed-capacity CPU-local registry and bootstrap identity verified; APs remain parked until the D24 startup phase."),
            Err(error) => {
                kprintln!("[CPU] FATAL: {}", error);
                loop { core::arch::asm!("cli; hlt", options(nomem, nostack)); }
            }
        }

        kprintln!("========================================");
        kprintln!(" AERA — REDUCED PRIVILEGE FOUNDATION");
        kprintln!("========================================");

        match capability::self_test() {
            Ok(()) => kprintln!(
                "[CAPABILITY] PASS: Object-bound handles, holder/object/rights checks, attenuated delegation, descendant revocation and stale-slot rejection verified."
            ),
            Err(error) => {
                kprintln!("[CAPABILITY] FATAL: {}", error);
                loop {
                    core::arch::asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }

        match ipc::self_test() {
            Ok(()) => kprintln!(
                "[IPC-ENDPOINT] PASS: Capability-bound endpoints, attenuated READ/WRITE delegation, kernel sender identity, FIFO, bounded saturation, queue wrap, waiter FIFO/capacity/recovery, multi-waiter close wakeups, process-exit waiter removal and endpoint cleanup verified."
            ),
            Err(error) => {
                kprintln!("[IPC-ENDPOINT] FATAL: {}", error);
                loop {
                    core::arch::asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }

        match keyboard::self_test() {
            Ok(()) => kprintln!("[INPUT] PASS: Set-1 make/break decoding, modifiers, Caps Lock press/repeat/release/re-press transitions, E0 navigation keys, bounded FIFO, overflow accounting and recovery verified; hardware IRQ routing remains a separate acceptance gate."),
            Err(error) => {
                kprintln!("[INPUT] FATAL: {}", error);
                loop { core::arch::asm!("cli; hlt", options(nomem, nostack)); }
            }
        }

        match mouse::self_test() {
            Ok(()) => kprintln!("[INPUT-MOUSE] PASS: PS/2 packet synchronisation, signed X/Y movement, button bits, overflow rejection and recovery verified."),
            Err(error) => {
                kprintln!("[INPUT-MOUSE] FATAL: {}", error);
                loop { core::arch::asm!("cli; hlt", options(nomem, nostack)); }
            }
        }

        kprintln!("[GDT] Configuring double-fault and NMI stacks...");

        gdt::set_double_fault_stack();
        gdt::set_nmi_stack();

        kprintln!("[GDT] Loading GDT and TSS...");
        gdt::init();
        kprintln!("[GDT] Initialized.");

        if let Err(error) = cpu::install_gs_base() {
            kprintln!("[CPU] FATAL: GS-base installation failed: {}", error);
            loop {
                core::arch::asm!("cli; hlt", options(nomem, nostack));
            }
        }
        if let Err(error) = syscall::init_linux_syscall_cpu() {
            kprintln!("[LINUX-ABI] FATAL: SYSCALL MSR setup failed: {}", error);
            loop {
                core::arch::asm!("cli; hlt", options(nomem, nostack));
            }
        }
        kprintln!("[LINUX-ABI] PASS: x86-64 SYSCALL MSRs installed on BSP; native int 0x80 ABI remains separate.");
        match cpu::gs_self_test() {
            Ok(()) => kprintln!("[CPU] PASS: GS-based CPU-local selection verified; user GS override disabled and SWAPGS intentionally unused."),
            Err(error) => {
                kprintln!("[CPU] FATAL: GS self-test failed: {}", error);
                loop { core::arch::asm!("cli; hlt", options(nomem, nostack)); }
            }
        }
        match gdt::self_test() {
            Ok(()) => kprintln!("[CPU] PASS: Runtime stack policy rejects RSP0, IST1 and idle-stack guard corruption; TSS.RSP0 alignment and CPU-local active-stack agreement verified."),
            Err(error) => {
                kprintln!("[CPU] FATAL: per-CPU GDT/TSS self-test failed: {}", error);
                loop { core::arch::asm!("cli; hlt", options(nomem, nostack)); }
            }
        }
        match gdt::stack_switch_transaction_self_test() {
            Ok(()) => kprintln!("[CPU] PASS: TSS.RSP0 stack switches commit with interrupts masked, read back both TSS and CPU-local state, and reject invalid candidates without changing the active tuple."),
            Err(error) => {
                kprintln!("[CPU] FATAL: RSP0 stack-switch transaction self-test failed: {}", error);
                loop { core::arch::asm!("cli; hlt", options(nomem, nostack)); }
            }
        }
        match gdt::descriptor_table_self_test() {
            Ok(()) => kprintln!("[GDT] PASS: Loaded GDT base/limit, null and code/data descriptors, active segment selectors and task register validated; corrupted descriptor images rejected."),
            Err(error) => {
                kprintln!("[GDT] FATAL: descriptor-table integrity self-test failed: {}", error);
                loop { core::arch::asm!("cli; hlt", options(nomem, nostack)); }
            }
        }
        match gdt::tss_descriptor_self_test() {
            Ok(()) => kprintln!("[CPU] PASS: Live per-CPU TSS descriptor base, limit, busy/present access byte and reserved flags validated; corrupted descriptor images rejected."),
            Err(error) => {
                kprintln!("[CPU] FATAL: TSS descriptor integrity self-test failed: {}", error);
                loop { core::arch::asm!("cli; hlt", options(nomem, nostack)); }
            }
        }
        match gdt::descriptor_storage_self_test() {
            Ok(()) => kprintln!("[GDT-D23O] PASS: Per-CPU GDT/TSS ownership, object isolation, active descriptor binding and pristine inactive slots verified."),
            Err(error) => {
                kprintln!("[GDT-D23O] FATAL: per-CPU descriptor storage validation failed: {}", error);
                loop { core::arch::asm!("cli; hlt", options(nomem, nostack)); }
            }
        }
        match cpu::interrupt_depth_self_test() {
            Ok(()) => kprintln!("[CPU] PASS: Per-CPU interrupt-entry nesting and balanced exit accounting verified."),
            Err(error) => {
                kprintln!("[CPU] FATAL: interrupt-depth self-test failed: {}", error);
                loop { core::arch::asm!("cli; hlt", options(nomem, nostack)); }
            }
        }

        match sync::self_test() {
            Ok(()) => {
                kprintln!("[SYNC] PASS: Nested preemption guards, IRQ-state restoration, lock ownership and lock-order checks verified.");
                kprintln!("[SYNC-D24G] PASS: bounded per-CPU lock stack, lock identity/rank tracking, strict LIFO release, out-of-order rejection and recovery verified.");
            }
            Err(error) => {
                kprintln!("[SYNC] FATAL: {}", error);
                loop {
                    core::arch::asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }

        match fpu::init() {
            Ok(()) => kprintln!(
                "[FPU] PASS: Per-process architectural extended-state management initialized."
            ),
            Err(error) => {
                kprintln!("[FPU] FATAL: {}", error);
                loop {
                    core::arch::asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }
        match fpu::cpu_local_storage_self_test() {
            Ok(()) => kprintln!("[FPU] PASS: Per-CPU nested interrupt XSAVE slots and GS-relative restore selector verified ({} levels).", cpu::MAX_INTERRUPT_FPU_DEPTH),
            Err(error) => {
                kprintln!("[FPU] FATAL: CPU-local extended-state self-test failed: {}", error);
                loop { core::arch::asm!("cli; hlt", options(nomem, nostack)); }
            }
        }

        if let Err(error) = kernel_threads::initialize_fpu_states(&fpu::initial_state()) {
            kprintln!(
                "[KTHREAD] FATAL: cannot initialize per-thread XSTATE: {}",
                error
            );
            loop {
                core::arch::asm!("cli; hlt", options(nomem, nostack));
            }
        }
        kprintln!("[KTHREAD] Per-context x87/SSE/AVX state images initialized.");
        match cpu::execution_context_self_test() {
            Ok(()) => kprintln!("[CPU] PASS: CPU-local bootstrap owner and TSS.RSP0 execution-context tuple verified."),
            Err(error) => {
                kprintln!("[CPU] FATAL: execution-context bootstrap check failed: {}", error);
                loop { core::arch::asm!("cli; hlt", options(nomem, nostack)); }
            }
        }
        match cpu::idle_stack_self_test() {
            Ok(()) => kprintln!("[CPU] PASS: Per-CPU 16 KiB idle stacks are distinct, aligned and guard-protected; low/high canary detection verified."),
            Err(error) => {
                kprintln!("[CPU] FATAL: CPU-local idle-stack self-test failed: {}", error);
                loop { core::arch::asm!("cli; hlt", options(nomem, nostack)); }
            }
        }

        kprintln!(
            "[GDT] Ring-0 privilege stack configured: {:#018x}",
            gdt::ring0_stack_top()
        );

        kprintln!("[IDT] Installing CPU exception handlers...");
        idt::init();
        kprintln!(
            "[IDT] Initialized: CPU exceptions, PIC/IOAPIC IRQ0 (0x20), PS/2 IRQ1 (0x21), and syscall vector 0x80."
        );

        kprintln!("[HHDM] Requesting direct memory map...");
        hhdm::init();

        kprintln!("[MEMORY] Requesting physical memory map...");
        memory::init();

        // Limine 8.7.0 supports base revision 2. The bootloader clears the
        // requested revision field to zero when it accepts the handshake.
        let loaded_base_revision = core::ptr::addr_of!(LIMINE_BASE_REVISION).read();
        if loaded_base_revision[2] == 0 {
            kprintln!("[LIMINE] PASS: Base revision 2 accepted; request delimiters are authoritative and RSDP pointers use HHDM semantics.");
        } else {
            kprintln!(
                "[LIMINE] ERROR: Base revision 2 was not accepted (tag value={}).",
                loaded_base_revision[2]
            );
        }

        match acpi::init() {
            Ok(()) => {
                kprintln!("[ACPI] PASS: RSDP, root table and MADT topology validated; CPUs={}, MADT flags={:#x}, APIC routing not yet enabled.", acpi::enabled_cpu_count(), acpi::madt_flags());
                match smp::validate_topology() {
                    Ok(()) => {}
                    Err(error) => {
                        kprintln!("[SMP-D24A] FATAL: {}; D24-B AP startup is withheld.", error);
                        loop {
                            core::arch::asm!("cli; hlt", options(nomem, nostack));
                        }
                    }
                }
            }
            Err(error) => kprintln!(
                "[ACPI] INFO: MADT discovery unavailable: {}; legacy PIC/PIT remains active.",
                error
            ),
        }

        paging::init();

        match process::with_process_manager(|manager| manager.count()) {
            Ok(count) => kprintln!(
                "[PROCESS] Permanent process table accessible: {}/{} slots occupied.",
                count,
                process::MAX_PROCESSES
            ),
            Err(error) => {
                kprintln!("[PROCESS] ERROR: {}", error);
            }
        }

        match memory::allocate_frame() {
            Some(frame) => {
                kprintln!("[PMM] Allocated frame: {:#018x}", frame);

                match hhdm::phys_to_virt(frame) {
                    Some(address) => {
                        let ptr = address.cast::<u64>();
                        let original = core::ptr::read_volatile(ptr);
                        let test_value = 0xA3EA_2026_CAFE_BEEF;

                        core::ptr::write_volatile(ptr, test_value);
                        let observed = core::ptr::read_volatile(ptr);
                        core::ptr::write_volatile(ptr, original);

                        if observed == test_value {
                            kprintln!("[HHDM] Physical memory read/write verified.");
                            kprintln!("[HHDM] Virtual address: {:#018x}", address as u64);
                        } else {
                            kprintln!("[HHDM] ERROR: Read/write verification failed.");
                        }
                    }
                    None => {
                        kprintln!("[HHDM] ERROR: Address translation failed.");
                    }
                }
            }
            None => {
                kprintln!("[PMM] Smoke test failed: no frame available.");
            }
        }
    }

    vm::init();

    match thelevel::test() {
        Ok(()) => kprintln!(
            "[THELEVEL] PASS: Buffer ownership transitions and failure recovery verified."
        ),
        Err(error) => {
            kprintln!("[THELEVEL] FAIL: {}", error);
            loop {
                unsafe {
                    core::arch::asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }
    }

    match copperlist::test() {
        Ok(()) => kprintln!(
            "[COPPERLIST] PASS: Command validation, capacity, batching and completion verified."
        ),
        Err(error) => {
            kprintln!("[COPPERLIST] FAIL: {}", error);
            loop {
                unsafe {
                    core::arch::asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }
    }

    match thelevel_resources::test() {
        Ok(()) => kprintln!(
            "[THELEVEL] PASS: Page-backed resource lifecycle, ownership, bounds and stale-handle checks verified."
        ),
        Err(error) => {
            kprintln!("[THELEVEL] FAIL: Page-backed resource test: {}", error);
            loop {
                unsafe {
                    core::arch::asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }
    }

    match elf::test_validation() {
        Ok(()) => kprintln!("[ELF] PASS: Header, truncation and W^X validation tests passed."),
        Err(error) => {
            kprintln!("[ELF] FAIL: {}", error);
            loop {
                unsafe {
                    core::arch::asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }
    }

    match gpt::test() {
        Ok(partition) => kprintln!(
            "[GPT] PASS: EFI partition found: LBA {}..{} ({} sectors).",
            partition.first_lba,
            partition.last_lba,
            partition.sector_count()
        ),
        Err(error) => {
            kprintln!("[GPT] FAIL: {}", error);
            loop {
                unsafe {
                    core::arch::asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }
    }

    // Temporary read-only PCI configuration diagnostic.
    unsafe {
        let address: u32 = 0x8000_0000 | (0u32 << 16) | (2u32 << 11) | (0u32 << 8);

        core::arch::asm!(
            "out dx, eax",
            in("dx") 0xCF8u16,
            in("eax") address,
            options(nostack, preserves_flags)
        );

        let value: u32;

        core::arch::asm!(
            "in eax, dx",
            in("dx") 0xCFCu16,
            out("eax") value,
            options(nostack, preserves_flags)
        );

        kprintln!("[PCI-DEBUG] 00:02.0 vendor/device dword={:#010x}", value);
    }

    // Discover VirtIO-GPU without starting its DMA engine yet.
    match pci::find_virtio_gpu() {
        Some(gpu) => {
            kprintln!(
                "[PCI] VirtIO-GPU {:04x}:{:04x} at {:02x}:{:02x}.{}",
                gpu.vendor_id,
                gpu.device_id,
                gpu.bus,
                gpu.device,
                gpu.function
            );

            match pci::read_virtio_gpu_capabilities(gpu) {
                Ok(caps) => {
                    kprintln!("[VIRTIO] PCI capabilities discovered.");

                    match pci::enable_memory_decode(gpu) {
                        Ok(()) => {
                            kprintln!("[VIRTIO] PCI memory decoding enabled.");

                            match virtio_gpu::map_and_probe(gpu, caps) {
                                Ok(()) => {
                                    kprintln!(
                                        "[VIRTIO] PASS: Control queue, GPU resource presentation, and CopperList Present completed."
                                    );
                                }
                                Err(error) => {
                                    kprintln!(
                                        "[VIRTIO] transport/command initialization failed: {}",
                                        error
                                    );
                                }
                            }
                        }
                        Err(error) => {
                            kprintln!("[VIRTIO] PCI memory decoding failed: {}", error);
                        }
                    }

                    if let Some(region) = caps.common {
                        kprintln!(
                            "[VIRTIO] Common: BAR{} base={:#x} offset={:#x} length={:#x}",
                            region.bar_index,
                            region.bar_base,
                            region.offset,
                            region.length
                        );
                    }

                    if let Some(region) = caps.notify {
                        kprintln!(
                            "[VIRTIO] Notify: BAR{} base={:#x} offset={:#x} length={:#x} multiplier={:#x}",
                            region.bar_index, region.bar_base,
                            region.offset, region.length,
                            region.notify_multiplier
                        );
                    }

                    if let Some(region) = caps.isr {
                        kprintln!(
                            "[VIRTIO] ISR: BAR{} base={:#x} offset={:#x} length={:#x}",
                            region.bar_index,
                            region.bar_base,
                            region.offset,
                            region.length
                        );
                    }

                    if let Some(region) = caps.device {
                        kprintln!(
                            "[VIRTIO] Device: BAR{} base={:#x} offset={:#x} length={:#x}",
                            region.bar_index,
                            region.bar_base,
                            region.offset,
                            region.length
                        );
                    }

                    if let Some(region) = caps.pci_config {
                        kprintln!(
                            "[VIRTIO] PCI config: BAR{} base={:#x} offset={:#x} length={:#x}",
                            region.bar_index,
                            region.bar_base,
                            region.offset,
                            region.length
                        );
                    }

                    kprintln!("[VIRTIO] PASS: VirtIO-GPU capability discovery verified.");
                }
                Err(error) => {
                    kprintln!("[VIRTIO] ERROR: Capability discovery failed: {}", error);
                }
            }
        }
        None => {
            kprintln!("[PCI] VirtIO-GPU 1af4:1050 not found.");
        }
    }

    // Probe a real PCI AHCI controller and read the GPT from its SATA disk.
    match pci::find_ahci_controller() {
        Some(controller) => {
            kprintln!(
                "[PCI] AHCI controller {:04x}:{:04x} at {:02x}:{:02x}.{} BAR5={:#x}",
                controller.vendor_id,
                controller.device_id,
                controller.bus,
                controller.device,
                controller.function,
                controller.bar5
            );

            match ahci::AhciDisk::probe(controller) {
                Ok(mut disk) => {
                    kprintln!("[AHCI] PASS: Native SATA disk initialized.");

                    match gpt::find_efi_system_partition(&mut disk) {
                        Ok(partition) => {
                            kprintln!(
                                "[GPT] PASS: Real disk EFI partition LBA {}..{} ({} sectors).",
                                partition.first_lba,
                                partition.last_lba,
                                partition.sector_count()
                            );

                            // Test the separate native UDF data partition before
                            // transferring disk ownership to the FAT32 driver.
                            match gpt::find_aera_data_partition(&mut disk) {
                                Ok(udf_partition) => {
                                    kprintln!(
                                        "[GPT] UDF data partition LBA {}..{} ({} sectors).",
                                        udf_partition.first_lba,
                                        udf_partition.last_lba,
                                        udf_partition.sector_count()
                                    );

                                    match udf::Udf::mount(&mut disk, udf_partition) {
                                        Ok(mut udf_fs) => {
                                            kprintln!("[UDF] PASS: Native UDF 1.02 volume mounted.");

                                            let expected = b"Aera native UDF reader test\n";
                                            let mut contents = [0u8; 64];

                                            match vfs::FileSystem::read(
                                                &mut udf_fs,
                                                "/hello.txt",
                                                0,
                                                &mut contents
                                            ) {
                                                Ok(count)
                                                    if count == expected.len()
                                                        && contents[..count] == expected[..] =>
                                                {
                                                    kprintln!(
                                                        "[UDF] PASS: hello.txt contents verified."
                                                    );
                                                }
                                                Ok(count) => kprintln!(
                                                    "[UDF] FAIL: hello.txt mismatch; read {} bytes.",
                                                    count
                                                ),
                                                Err(_) => kprintln!(
                                                    "[UDF] FAIL: Could not read hello.txt."
                                                ),
                                            }

                                            let mut metadata = vfs::Metadata {
                                                kind: vfs::NodeKind::File,
                                                size: 0,
                                                read_only: false,
                                            };

                                            match vfs::FileSystem::stat(
                                                &mut udf_fs,
                                                "/nested",
                                                &mut metadata
                                            ) {
                                                Ok(())
                                                    if metadata.kind == vfs::NodeKind::Directory =>
                                                {
                                                    kprintln!(
                                                        "[UDF] PASS: Nested directory metadata verified."
                                                    );
                                                }
                                                _ => kprintln!(
                                                    "[UDF] FAIL: Nested directory metadata check failed."
                                                ),
                                            }

                                            let mut found_hello = false;
                                            let mut found_nested = false;
                                            let mut directory_error = false;

                                            for index in 0..16u32 {
                                                let mut entry = vfs::DirectoryEntry::empty();

                                                match vfs::FileSystem::read_dir(
                                                    &mut udf_fs,
                                                    "/",
                                                    index,
                                                    &mut entry
                                                ) {
                                                    Ok(true) => {
                                                        if entry.name() == b"hello.txt" {
                                                            found_hello = true;
                                                        }
                                                        if entry.name() == b"nested" {
                                                            found_nested = true;
                                                        }
                                                    }
                                                    Ok(false) => break,
                                                    Err(_) => {
                                                        directory_error = true;
                                                        break;
                                                    }
                                                }
                                            }

                                            if directory_error {
                                                kprintln!(
                                                    "[UDF] FAIL: Root directory enumeration failed."
                                                );
                                            } else if found_hello && found_nested {
                                                kprintln!(
                                                    "[UDF] PASS: Root directory entries verified."
                                                );
                                            } else {
                                                kprintln!(
                                                    "[UDF] FAIL: Expected root entries not found."
                                                );
                                            }
                                        }
                                        Err(_) => kprintln!(
                                            "[UDF] FAIL: Could not mount the GPT data partition as UDF."
                                        ),
                                    }
                                }
                                Err(_) => kprintln!("[UDF] SKIP: No Aera data partition found."),
                            }

                            match fat32::Fat32::mount(disk, partition) {
                                Ok(mut filesystem) => {
                                    kprintln!(
                                        "[FAT32] PASS: Mounted volume; root cluster={}, clusters={}, sectors={}.",
                                        filesystem.root_cluster(),
                                        filesystem.cluster_count(),
                                        filesystem.volume_sectors()
                                    );

                                    let expected = b"AERA FAT32 READ TEST OK\n";
                                    let mut contents = [0u8; 32];

                                    match vfs::FileSystem::read(
                                        &mut filesystem,
                                        "/AERA.TXT",
                                        0,
                                        &mut contents
                                    ) {
                                        Ok(count)
                                            if count == expected.len()
                                                && contents[..count] == expected[..] =>
                                        {
                                            kprintln!(
                                                "[FAT32] PASS: Read AERA.TXT; 24 bytes verified."
                                            );
                                        }
                                        Ok(count) => kprintln!(
                                            "[FAT32] FAIL: AERA.TXT content mismatch; read {} bytes.",
                                            count
                                        ),
                                        Err(_) => kprintln!(
                                            "[FAT32] FAIL: Could not read AERA.TXT."
                                        ),
                                    }

                                    let long_expected = b"AERA LONG FILENAME TEST OK\n";
                                    let mut long_contents = [0u8; 32];

                                    match vfs::FileSystem::read(
                                        &mut filesystem,
                                        "/Aera Long Filename Read Test.txt",
                                        0,
                                        &mut long_contents
                                    ) {
                                        Ok(count)
                                            if count == long_expected.len()
                                                && long_contents[..count] == long_expected[..] =>
                                        {
                                            kprintln!(
                                                "[FAT32] PASS: Long filename read; 27 bytes verified."
                                            );
                                        }
                                        Ok(count) => kprintln!(
                                            "[FAT32] FAIL: Long filename content mismatch; read {} bytes.",
                                            count
                                        ),
                                        Err(_) => kprintln!(
                                            "[FAT32] FAIL: Could not resolve or read long filename."
                                        ),
                                    }

                                    let mut long_name_found = false;
                                    let mut directory_error = false;

                                    for index in 0..16u32 {
                                        let mut entry = vfs::DirectoryEntry::empty();

                                        match vfs::FileSystem::read_dir(
                                            &mut filesystem,
                                            "/",
                                            index,
                                            &mut entry,
                                        ) {
                                            Ok(true) => {
                                                if entry.name()
                                                    == b"Aera Long Filename Read Test.txt"
                                                {
                                                    long_name_found = true;
                                                    break;
                                                }
                                            }
                                            Ok(false) => break,
                                            Err(_) => {
                                                directory_error = true;
                                                break;
                                            }
                                        }
                                    }

                                    if long_name_found {
                                        kprintln!(
                                            "[FAT32] PASS: Directory listing returned the full long filename."
                                        );
                                    } else if directory_error {
                                        kprintln!(
                                            "[FAT32] FAIL: Root directory enumeration returned an error."
                                        );
                                    } else {
                                        kprintln!(
                                            "[FAT32] FAIL: Full long filename missing from directory listing."
                                        );
                                    }
                                }
                                Err(error) => {
                                    kprintln!(
                                        "[FAT32] FAIL: Could not mount the GPT partition: {:?}.",
                                        error
                                    )
                                }
                            }
                        }
                        Err(error) => kprintln!("[GPT] FAIL: Real disk GPT read: {}", error),
                    }
                }
                Err(error) => kprintln!(
                    "[AHCI] ERROR: Controller found but disk initialization failed: {}",
                    error
                ),
            }
        }
        None => kprintln!("[PCI] No AHCI controller found; storage probe skipped."),
    }

    match address_space::kernel_root() {
        Ok(kernel_root) => match process::validate_kernel_storage(kernel_root) {
            Ok(pages) => {
                kprintln!(
                    "[PROCESS] PASS: Permanent process storage validated ({} pages).",
                    pages
                );
            }
            Err(error) => {
                kprintln!("[PROCESS] FAIL: Kernel stack storage validation: {}", error);
            }
        },
        Err(error) => {
            kprintln!(
                "[PROCESS] FAIL: Cannot obtain permanent kernel root: {}",
                error
            );
        }
    }

    // D21-E: prefer the validated ACPI xAPIC/IOAPIC route. Any discovery or
    // setup failure retains the legacy PIC route as a fallback.
    match unsafe { apic::init() } {
        Ok(()) => {
            kprintln!("[APIC] PASS: PIT IRQ0 routed through IOAPIC; LAPIC EOI active.");
            match smp::start() {
                Ok(1) => kprintln!("[SMP-D24B] PASS: exactly one AP admitted Online; additional APs are pre-bootstrapped on private guarded AERA stacks but remain Initializing; scheduler remains BSP-only."),
                Ok(_) => {
                    kprintln!("[SMP-D24B] FATAL: startup returned an unexpected AP count.");
                    loop { unsafe { core::arch::asm!("cli; hlt", options(nomem, nostack)); } }
                }
                Err(error) => {
                    kprintln!("[SMP-D24B] FATAL: AP startup failed: {}", error);
                    loop { unsafe { core::arch::asm!("cli; hlt", options(nomem, nostack)); } }
                }
            }
            match smp::self_test() {
                Ok(()) => kprintln!("[SMP-D24B] PASS: BSP/AP lifecycle, distinct identities, private GDT/TSS/IDT and idle-stack audits, and online count verified."),
                Err(error) => {
                    kprintln!("[SMP-D24B] FATAL: CPU lifecycle audit failed: {}", error);
                    loop { unsafe { core::arch::asm!("cli; hlt", options(nomem, nostack)); } }
                }
            }
        }
        Err(error) => {
            kprintln!(
                "[SMP-D24B] FATAL: xAPIC initialization failed; AP startup cannot proceed: {}",
                error
            );
            loop {
                unsafe {
                    core::arch::asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }
    }

    // D36-A-R2: initialize the real PS/2 keyboard only after the IDT, xAPIC,
    // and MADT-aware IOAPIC route are installed. CPU IF remains clear here.
    match unsafe { keyboard::init_hardware() } {
        Ok(()) => kprintln!("[PS2-KBD] PASS: 8042 configured, Set-1 translation enabled, MADT IRQ1 route installed at IDT vector 0x21; awaiting actual key-event verification."),
        Err(error) => {
            // PS/2 is optional on modern systems. Keep the kernel bootable if
            // firmware has disabled/omitted the legacy controller.
            kprintln!("[PS2-KBD] INFO: hardware input unavailable: {}", error);
        }
    }

    // D36-B: attach the auxiliary PS/2 device only after keyboard IRQ1 is live.
    match unsafe { mouse::init_hardware() } {
        Ok(()) => kprintln!("[PS2-MOUSE] PASS: auxiliary device configured, 3-byte packet mode enabled, MADT IRQ12 routed at IDT vector 0x2c."),
        Err(error) => kprintln!("[PS2-MOUSE] INFO: hardware mouse unavailable: {}", error),
    }

    // Configure PIT channel 0 after the selected interrupt route is ready.
    unsafe {
        timer::init();
    }
    if apic::using_apic() {
        kprintln!(
            "[TIMER] PIT configured at {} Hz; IRQ0 delivered through IOAPIC vector 0x20.",
            timer::frequency_hz()
        );
    } else {
        kprintln!(
            "[TIMER] PIT configured at {} Hz; PIC IRQ0 mapped to vector 0x20.",
            timer::frequency_hz()
        );
    }
    kprintln!("[SCHED] Ring-3 timer preemption enabled; kernel-worker CPL0 preemption enabled with guarded five-tick quantum.");

    kprintln!("[BOOT] Exception and hardware IRQ handling are installed.");
    kprintln!("[BOOT] Memory map discovery completed.");
    kprintln!("[BOOT] Kernel foundation ready.");

    match process::test_lifecycle() {
        Ok(()) => {
            kprintln!("[PROCESS] PASS: First process created, validated, terminated and reaped.");
        }
        Err(error) => {
            kprintln!("[PROCESS] FAIL: First-process lifecycle: {}", error);
            loop {
                unsafe {
                    core::arch::asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }
    }

    // D21-E acceptance probe: prove real IRQ0 delivery through the selected
    // APIC/IOAPIC or PIC route before entering Ring 3. This catches a route
    // that initializes successfully but never reaches the CPU.
    match timer::verify_irq_delivery() {
        Ok(delivered) => kprintln!(
            "[TIMER] PASS: Interrupt route delivered {} PIT ticks during the Ring-0 probe.",
            delivered
        ),
        Err(error) => {
            kprintln!("[TIMER] FAIL: {}", error);
            loop {
                unsafe {
                    core::arch::asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }
    }

    // D24-D runs after the PIT route has been configured and proven. Its
    // reciprocal AP->BSP IPI requires the BSP to accept maskable interrupts;
    // ipi_self_test temporarily enables IF and restores the caller's state.
    match smp::ipi_self_test() {
        Ok(()) => kprintln!("[SMP-D24D] PASS: 64 ordered BSP->AP requests and AP->BSP echo IPIs acknowledged exactly once per CPU; no unexpected deliveries; scheduler remains BSP-only."),
        Err(error) => {
            kprintln!("[SMP-D24D] FATAL: bidirectional IPI round-trip test failed: {}", error);
            loop { unsafe { core::arch::asm!("cli; hlt", options(nomem, nostack)); } }
        }
    }

    // D24-E: prove that a shared kernel PTE replacement is followed by a
    // targeted AP-local INVLPG before the AP resumes and reads the page.
    match smp::tlb_shootdown_self_test() {
        Ok(()) => kprintln!("[SMP-D24E] PASS: AP stale translation was invalidated by the targeted BSP->AP TLB IPI; replacement frame observed; BSP-only scheduler retained."),
        Err(error) => {
            kprintln!("[SMP-D24E] FATAL: remote TLB shootdown test failed: {}", error);
            loop { unsafe { core::arch::asm!("cli; hlt", options(nomem, nostack)); } }
        }
    }

    // D24-F: prove the shared IRQ-save spin lock serializes real cross-core
    // contention. The AP remains in interrupt/idle context, not the scheduler.
    match smp::cross_core_lock_self_test() {
        Ok(()) => kprintln!("[SMP-D24F] PASS: 64 forced BSP/AP cross-core lock-contention rounds serialized; AP acquired the shared IRQ-save lock only after BSP release; exact protected updates and acknowledgements; BSP-only scheduler retained."),
        Err(error) => {
            kprintln!("[SMP-D24F] FATAL: cross-core lock contention test failed: {}", error);
            loop { unsafe { core::arch::asm!("cli; hlt", options(nomem, nostack)); } }
        }
    }

    // D24-H: force the AP to contend on the production physical-frame ownership
    // pool lock. This validates only the record/free-list pool, not TheLevel's
    // higher-level resource table or unrestricted AP kernel execution.
    match smp::ownership_pool_self_test() {
        Ok(()) => kprintln!("[SMP-D24H] PASS: 64 forced BSP/AP ownership-pool contention rounds serialized; AP record allocation, frame readback and release completed exactly once; free-list count restored; BSP-only scheduler retained."),
        Err(error) => {
            kprintln!("[SMP-D24H] FATAL: cross-core ownership-pool test failed: {}", error);
            loop { unsafe { core::arch::asm!("cli; hlt", options(nomem, nostack)); } }
        }
    }
    // D24-I: validate that the physical-frame allocator itself, not only the
    // ownership-record pool, serializes real BSP/AP allocation and release.
    match smp::pmm_allocator_self_test() {
        Ok(()) => kprintln!("[SMP-D24I] PASS: 64 forced BSP/AP physical-frame allocator contention rounds serialized; two-frame allocation, atomic batch release, exact LIFO reuse and available-frame count restoration verified; BSP-only scheduler retained."),
        Err(error) => {
            kprintln!("[SMP-D24I] FATAL: cross-core physical allocator test failed: {}", error);
            loop { unsafe { core::arch::asm!("cli; hlt", options(nomem, nostack)); } }
        }
    }

    // D24-J: force AP inspection of a real private page-table tree to wait
    // for the BSP-held production address-space ownership lock.
    match smp::address_space_self_test() {
        Ok(()) => kprintln!("[SMP-D24J] PASS: 64 forced BSP/AP address-space lock-contention rounds serialized; AP inspected the real private user PTE only after BSP release; exact acknowledgements; BSP-only scheduler retained."),
        Err(error) => {
            kprintln!("[SMP-D24J] FATAL: cross-core address-space ownership test failed: {}", error);
            loop { unsafe { core::arch::asm!("cli; hlt", options(nomem, nostack)); } }
        }
    }

    // D24-K: prove real AP user-translation residency, remote INVLPG, and
    // delayed physical-frame reclamation behind an acknowledged barrier.
    match smp::address_space_tlb_lifetime_self_test() {
        Ok(()) => kprintln!("[SMP-D24K] PASS: 64 AP-resident user-translation rounds; stale translation observed before targeted remote INVLPG; replacement observed before old-frame reclamation; exact PMM reuse; AP restored kernel CR3; BSP-only scheduler retained."),
        Err(error) => {
            kprintln!("[SMP-D24K] FATAL: cross-core address-space TLB/lifetime test failed: {}", error);
            loop { unsafe { core::arch::asm!("cli; hlt", options(nomem, nostack)); } }
        }
    }

    // D24-M: each D24-L AP work item runs behind a full per-CPU XSTATE boundary.
    match smp::ap_work_self_test() {
        Ok(()) => kprintln!("[SMP-D24M] PASS: 64 consecutive AP Rust callbacks deliberately clobbered x87/SSE/MXCSR/policy-enabled AVX and the boundary restored/matched the complete 4096-byte entry XSTATE image; before/inside/after RSP, both idle-stack guards and exact wakeup/execution/completion counts verified; BSP-only scheduler retained."),
        Err(error) => {
            kprintln!("[SMP-D24N] FATAL: AP execution/interrupt-state isolation test failed: {}", error);
            loop { unsafe { core::arch::asm!("cli; hlt", options(nomem, nostack)); } }
        }
    }

    // D25: only after the complete two-CPU D24 regression has passed, release
    // the remaining APs and verify a simultaneous multi-AP execution barrier.
    match smp::multi_ap_self_test() {
        Ok(()) => {}
        Err(error) => {
            kprintln!(
                "[SMP-D25] FATAL: multi-AP execution/isolation test failed: {}",
                error
            );
            loop {
                unsafe {
                    core::arch::asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }
    }

    // D37-C-R7: prove real xAPIC NMI delivery, dedicated IST2 entry and
    // IRETQ resumption on both an AP and the BSP before scheduler workloads.
    match smp::nmi_self_test() {
        Ok(()) => {}
        Err(error) => {
            kprintln!(
                "[SMP-NMI] FATAL: runtime NMI/IST2 acceptance failed: {}",
                error
            );
            loop {
                unsafe {
                    core::arch::asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }
    }

    match cpu::scheduler_accounting_self_test() {
        Ok(()) => kprintln!("[CPU] PASS: Per-CPU PIT tick mirror and bounded scheduler quantum accounting verified."),
        Err(error) => {
            kprintln!("[CPU] FAIL: Per-CPU scheduler accounting: {}", error);
            loop { unsafe { core::arch::asm!("cli; hlt", options(nomem, nostack)); } }
        }
    }

    // D22-B: exercise cooperative supervisor-thread context switching before
    // Ring-3 scheduling starts after the verified kernel-worker preemption/blocking tests.
    match kernel_threads::self_test() {
        Ok(()) => {}
        Err(error) => {
            kprintln!("[KTHREAD] FAIL: {}", error);
            loop {
                unsafe {
                    core::arch::asm!("cli; hlt", options(nomem, nostack));
                }
            }
        }
    }

    // D26 and D27 run after the established CPU-accounting and kernel-thread
    // regressions. A scheduler milestone failure is recorded but must not
    // suppress the legacy Ring-3 process suite (including PID 11/PID 12),
    // syscalls, TheLevel, or CopperList checks. D27 is gated on D26 acceptance.
    match percpu_scheduler::self_test() {
        Ok(()) => match percpu_scheduler::stress_test() {
            Ok(()) => {}
            Err(error) => {
                kprintln!(
                    "[SCHED-D27] FAIL: multi-AP stress acceptance failed: {}",
                    error
                );
            }
        },
        Err(error) => {
            kprintln!(
                "[SCHED-D26] FAIL: per-CPU scheduler acceptance failed: {}",
                error
            );
            kprintln!("[SCHED-D27] SKIP: D26 prerequisite did not pass");
        }
    }

    usermode::test();
}

#[cfg(not(test))]
#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
    loop {
        unsafe {
            core::arch::asm!("cli; hlt");
        }
    }
}
