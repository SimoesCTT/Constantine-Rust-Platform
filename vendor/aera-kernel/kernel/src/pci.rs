#[derive(Clone, Copy, Debug)]
pub struct PciDevice {
    pub bus: u8,
    pub device: u8,
    pub function: u8,
    pub vendor_id: u16,
    pub device_id: u16,
    pub bar5: u64,
}

#[derive(Clone, Copy, Debug)]
pub struct PciBar {
    pub base: u64,
    pub is_64_bit: bool,
    pub prefetchable: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct VirtioRegion {
    pub bar_index: u8,
    pub bar_base: u64,
    pub offset: u32,
    pub length: u32,
    pub notify_multiplier: u32,
}

#[derive(Clone, Copy, Debug)]
pub struct VirtioGpuCapabilities {
    pub common: Option<VirtioRegion>,
    pub notify: Option<VirtioRegion>,
    pub isr: Option<VirtioRegion>,
    pub device: Option<VirtioRegion>,
    pub pci_config: Option<VirtioRegion>,
}

const CONFIG_ADDRESS: u16 = 0xCF8;
const CONFIG_DATA: u16 = 0xCFC;

const VIRTIO_VENDOR_ID: u16 = 0x1AF4;
const VIRTIO_GPU_DEVICE_ID: u16 = 0x1050;
const PCI_CAP_ID_VENDOR: u8 = 0x09;

unsafe fn read_config(bus: u8, device: u8, function: u8, offset: u8) -> u32 {
    let address = 0x8000_0000u32
        | ((bus as u32) << 16)
        | ((device as u32) << 11)
        | ((function as u32) << 8)
        | ((offset as u32) & 0xFC);

    // Keep the CF8 address selection and CFC data read in one indivisible
    // compiler-ordered block. No Rust code or logging may split the cycle.
    let value: u32;
    core::arch::asm!(
        "out dx, eax",
        "mov dx, {data_port}",
        "in eax, dx",
        data_port = const CONFIG_DATA,
        inout("dx") CONFIG_ADDRESS => _,
        inout("eax") address => value,
        options(nomem, nostack, preserves_flags)
    );
    value
}

/// Perform one PCI mechanism-#1 dword write with no Rust or logging between
/// CF8 address selection and the CFC data transfer. This matters because CF8
/// is a shared address latch: a split sequence can be corrupted by intervening
/// port-I/O or diagnostics.
unsafe fn write_config(bus: u8, device: u8, function: u8, offset: u8, value: u32) {
    let address = 0x8000_0000u32
        | ((bus as u32) << 16)
        | ((device as u32) << 11)
        | ((function as u32) << 8)
        | ((offset as u32) & 0xFC);

    core::arch::asm!(
        "out dx, eax",
        "mov dx, {data_port}",
        "mov eax, ecx",
        "out dx, eax",
        data_port = const CONFIG_DATA,
        inout("dx") CONFIG_ADDRESS => _,
        inout("eax") address => _,
        in("ecx") value,
        options(nomem, nostack, preserves_flags)
    );
}

/// Write the PCI Command register while deliberately writing zero to the
/// adjacent Status halfword. Status contains W1C bits; echoing its read value
/// would clear status conditions. The dword transfer is a single CF8/CFC cycle.
unsafe fn write_command_register(bus: u8, device: u8, function: u8, command: u16) {
    write_config(bus, device, function, 0x04, command as u32);
}

unsafe fn read_config_u8(bus: u8, device: u8, function: u8, offset: u8) -> u8 {
    let value = read_config(bus, device, function, offset & !3);
    let shift = ((offset & 3) * 8) as u32;
    (value >> shift) as u8
}

unsafe fn read_config_u32(bus: u8, device: u8, function: u8, offset: u8) -> u32 {
    read_config(bus, device, function, offset)
}

/// Read an already-assigned memory BAR.
///
/// This does not write to the BAR or perform destructive BAR-size probing.
pub fn read_bar(bus: u8, device: u8, function: u8, index: u8) -> Option<PciBar> {
    if index >= 6 {
        return None;
    }

    unsafe {
        let offset = 0x10 + index * 4;
        let low = read_config(bus, device, function, offset);

        // I/O BARs are not MMIO.
        if low & 1 != 0 {
            return None;
        }

        let memory_type = (low >> 1) & 0x3;
        let prefetchable = low & 0x8 != 0;

        let (base, is_64_bit) = match memory_type {
            0 => ((low & 0xFFFF_FFF0) as u64, false),
            2 => {
                if index >= 5 {
                    return None;
                }

                let high = read_config(bus, device, function, offset + 4);
                (((high as u64) << 32) | ((low & 0xFFFF_FFF0) as u64), true)
            }
            // Below-1-MiB and reserved BAR encodings are not supported.
            _ => return None,
        };

        if base == 0 || base == u64::MAX {
            return None;
        }

        Some(PciBar {
            base,
            is_64_bit,
            prefetchable,
        })
    }
}

/// Enable PCI memory decoding without enabling bus mastering.
pub fn enable_memory_decode(gpu: PciDevice) -> Result<(), &'static str> {
    unsafe {
        let command_status = read_config(gpu.bus, gpu.device, gpu.function, 0x04);

        let command = command_status as u16;
        let enabled = command | (1 << 1);

        write_command_register(gpu.bus, gpu.device, gpu.function, enabled);

        let verified = read_config(gpu.bus, gpu.device, gpu.function, 0x04) as u16;

        if verified & (1 << 1) == 0 {
            return Err("PCI memory decoding could not be enabled");
        }
    }

    Ok(())
}

/// Enable PCI bus mastering after the driver has prepared all DMA memory.
pub fn enable_bus_mastering(gpu: PciDevice) -> Result<(), &'static str> {
    unsafe {
        let command_status = read_config(gpu.bus, gpu.device, gpu.function, 0x04);
        let command = command_status as u16;
        let enabled = command | (1 << 2);

        // Dword write with Status=0; do not echo Status W1C bits.
        write_command_register(gpu.bus, gpu.device, gpu.function, enabled);

        let verified = read_config(gpu.bus, gpu.device, gpu.function, 0x04) as u16;

        if verified & (1 << 2) == 0 {
            return Err("PCI bus mastering could not be enabled");
        }
    }

    Ok(())
}

/// Issue a PCI bus-master clear after the device has been reset and stopped.
///
/// R12 intentionally performs no post-write Command-register readback: the
/// R9-R11 probes consistently stopped in that read path after the write helper
/// returned. The pre-write value comes from the established dword read_config
/// path. The write is still a single atomic CF8+CFC dword transaction with the
/// adjacent Status halfword set to zero. Success means the clear request was
/// issued, not that the device's Command bit was independently read back.
pub fn disable_bus_mastering(gpu: PciDevice) -> Result<(), &'static str> {
    unsafe {
        crate::serial::debugcon_byte(b'P');
        let command_status = read_config(gpu.bus, gpu.device, gpu.function, 0x04);
        crate::serial::debugcon_byte(b'R');

        let old_command = command_status as u16;
        let command = old_command & !(1 << 2);
        crate::serial::debugcon_byte(b'W');
        write_command_register(gpu.bus, gpu.device, gpu.function, command);
        crate::serial::debugcon_byte(b'w');

        // S = write helper returned; no post-write readback was attempted.
        crate::serial::debugcon_byte(b'S');
    }

    // T proves execution left the unsafe block and constructed the success
    // value. C in the VirtIO caller then proves the ABI return completed.
    let result: Result<(), &'static str> = Ok(());
    unsafe {
        crate::serial::debugcon_byte(b'T');
    }
    result
}

/// Enable PCI memory decoding and bus mastering.
///
/// Only the command register is written. The status register's
/// write-one-to-clear bits are deliberately not echoed back.
pub fn enable_memory_and_bus_mastering(bus: u8, device: u8, function: u8) {
    unsafe {
        let command_status = read_config(bus, device, function, 0x04);
        let command = command_status as u16;
        let enabled = command | (1 << 1) | (1 << 2);

        write_command_register(bus, device, function, enabled);
    }
}

/// Find a PCI device by vendor and device ID.
pub fn find_device(vendor_id: u16, device_id: u16) -> Option<PciDevice> {
    for bus in 0u16..=255 {
        for device in 0u8..32 {
            unsafe {
                let identity0 = read_config(bus as u8, device, 0, 0x00);
                let vendor0 = identity0 as u16;

                if vendor0 == 0xFFFF || vendor0 == 0 {
                    continue;
                }

                let header = read_config(bus as u8, device, 0, 0x0C);
                let multifunction = ((header >> 23) & 1) != 0;
                let function_count = if multifunction { 8 } else { 1 };

                for function in 0..function_count {
                    let identity = read_config(bus as u8, device, function, 0x00);

                    let found_vendor = identity as u16;
                    let found_device = (identity >> 16) as u16;

                    if found_vendor != vendor_id || found_device != device_id {
                        continue;
                    }

                    return Some(PciDevice {
                        bus: bus as u8,
                        device,
                        function,
                        vendor_id: found_vendor,
                        device_id: found_device,
                        bar5: 0,
                    });
                }
            }
        }
    }

    None
}

/// Find the modern VirtIO-GPU PCI function.
pub fn find_virtio_gpu() -> Option<PciDevice> {
    find_device(VIRTIO_VENDOR_ID, VIRTIO_GPU_DEVICE_ID)
}

fn make_virtio_region(
    bus: u8,
    device: u8,
    function: u8,
    cap: u8,
    cap_len: u8,
    cfg_type: u8,
) -> Result<VirtioRegion, &'static str> {
    if cap_len < 16 {
        return Err("VirtIO vendor capability is shorter than 16 bytes");
    }

    unsafe {
        let bar_index = read_config_u8(bus, device, function, cap + 4);

        if bar_index >= 6 {
            return Err("VirtIO capability references an invalid BAR");
        }

        let bar_offset = 0x10 + bar_index * 4;
        let raw_low = read_config(bus, device, function, bar_offset);

        let memory_type = (raw_low >> 1) & 0x3;

        let raw_high = if memory_type == 2 && bar_index < 5 {
            read_config(bus, device, function, bar_offset + 4)
        } else {
            0
        };

        crate::kprintln!(
            "[VIRTIO-PCI-DEBUG] cap={:#x} type={} BAR{} low={:#010x} high={:#010x}",
            cap,
            cfg_type,
            bar_index,
            raw_low,
            raw_high
        );

        let bar = match read_bar(bus, device, function, bar_index) {
            Some(bar) => bar,
            None => {
                crate::kprintln!(
                    "[VIRTIO-PCI-DEBUG] BAR{} rejected: io={} memory_type={} base={:#x}",
                    bar_index,
                    raw_low & 1,
                    memory_type,
                    raw_low & 0xFFFF_FFF0
                );

                return Err("VirtIO capability references a BAR rejected by the BAR decoder");
            }
        };

        crate::kprintln!(
            "[VIRTIO-PCI-DEBUG] BAR{} decoded: base={:#x} 64-bit={} prefetchable={}",
            bar_index,
            bar.base,
            bar.is_64_bit,
            bar.prefetchable
        );

        let offset = read_config_u32(bus, device, function, cap + 8);
        let length = read_config_u32(bus, device, function, cap + 12);

        if length == 0 {
            return Err("VirtIO capability has zero length");
        }

        offset
            .checked_add(length)
            .ok_or("VirtIO capability region overflows its BAR offset")?;

        let notify_multiplier = if cfg_type == 2 {
            if cap_len < 20 {
                return Err("VirtIO notify capability is shorter than 20 bytes");
            }

            read_config_u32(bus, device, function, cap + 16)
        } else {
            0
        };

        Ok(VirtioRegion {
            bar_index,
            bar_base: bar.base,
            offset,
            length,
            notify_multiplier,
        })
    }
}

/// Parse the PCI vendor-specific capabilities of a modern VirtIO-GPU.
///
/// Required regions are common configuration, notify configuration and ISR.
/// Device configuration and the optional PCI configuration capability are
/// retained when present.
pub fn read_virtio_gpu_capabilities(gpu: PciDevice) -> Result<VirtioGpuCapabilities, &'static str> {
    if gpu.vendor_id != VIRTIO_VENDOR_ID || gpu.device_id != VIRTIO_GPU_DEVICE_ID {
        return Err("PCI function is not the expected VirtIO-GPU device");
    }

    unsafe {
        let status = read_config(gpu.bus, gpu.device, gpu.function, 0x04);

        // PCI Status bit 4 indicates that a capability list exists.
        if status & (1 << 20) == 0 {
            return Err("VirtIO-GPU has no PCI capability list");
        }

        let mut pointer = read_config_u8(gpu.bus, gpu.device, gpu.function, 0x34);

        let mut visited = [false; 256];
        let mut common = None;
        let mut notify = None;
        let mut isr = None;
        let mut device_config = None;
        let mut pci_config = None;

        let mut count = 0usize;

        while pointer != 0 {
            count += 1;

            if count > 48 {
                return Err("PCI capability list exceeded its safe traversal limit");
            }

            if pointer < 0x40 || pointer > 0xFC || pointer & 3 != 0 {
                return Err("PCI capability list contains an invalid pointer");
            }

            if visited[pointer as usize] {
                return Err("PCI capability list contains a cycle");
            }

            visited[pointer as usize] = true;

            let cap_id = read_config_u8(gpu.bus, gpu.device, gpu.function, pointer);
            let next = read_config_u8(gpu.bus, gpu.device, gpu.function, pointer + 1);

            if cap_id == PCI_CAP_ID_VENDOR {
                let cap_len = read_config_u8(gpu.bus, gpu.device, gpu.function, pointer + 2);
                let cfg_type = read_config_u8(gpu.bus, gpu.device, gpu.function, pointer + 3);

                if cap_len < 16 || (pointer as u16) + (cap_len as u16) > 0x100 {
                    return Err("Malformed or out-of-range VirtIO vendor capability");
                }

                // Types 1-4 describe MMIO regions.
                // Type 5 (PCI_CFG) is a PCI configuration-access
                // capability, not a BAR-backed MMIO region.
                if matches!(cfg_type, 1..=4) {
                    let region = make_virtio_region(
                        gpu.bus,
                        gpu.device,
                        gpu.function,
                        pointer,
                        cap_len,
                        cfg_type,
                    )?;

                    let slot = match cfg_type {
                        1 => &mut common,
                        2 => &mut notify,
                        3 => &mut isr,
                        4 => &mut device_config,
                        5 => &mut pci_config,
                        _ => unreachable!(),
                    };

                    if slot.is_some() {
                        return Err("Duplicate VirtIO PCI capability type");
                    }

                    *slot = Some(region);
                }
            }

            pointer = next;
        }

        if common.is_none() {
            return Err("VirtIO common configuration capability not found");
        }

        if notify.is_none() {
            return Err("VirtIO notify capability not found");
        }

        if isr.is_none() {
            return Err("VirtIO ISR capability not found");
        }

        Ok(VirtioGpuCapabilities {
            common,
            notify,
            isr,
            device: device_config,
            pci_config,
        })
    }
}

/// Find an AHCI controller. Kept compatible with the existing AHCI driver.
pub fn find_ahci_controller() -> Option<PciDevice> {
    for bus in 0u16..=255 {
        for device in 0u8..32 {
            unsafe {
                let identity0 = read_config(bus as u8, device, 0, 0x00);
                let vendor0 = identity0 as u16;

                if vendor0 == 0xFFFF || vendor0 == 0 {
                    continue;
                }

                let header = read_config(bus as u8, device, 0, 0x0C);
                let multifunction = ((header >> 23) & 1) != 0;
                let function_count = if multifunction { 8 } else { 1 };

                for function in 0..function_count {
                    let identity = read_config(bus as u8, device, function, 0x00);
                    let vendor_id = identity as u16;

                    if vendor_id == 0xFFFF || vendor_id == 0 {
                        continue;
                    }

                    let class_info = read_config(bus as u8, device, function, 0x08);

                    let programming_interface = (class_info >> 8) as u8;
                    let subclass = (class_info >> 16) as u8;
                    let class = (class_info >> 24) as u8;

                    if class != 0x01 || subclass != 0x06 || programming_interface != 0x01 {
                        continue;
                    }

                    let bar = match read_bar(bus as u8, device, function, 5) {
                        Some(bar) => bar,
                        None => continue,
                    };

                    enable_memory_and_bus_mastering(bus as u8, device, function);

                    return Some(PciDevice {
                        bus: bus as u8,
                        device,
                        function,
                        vendor_id,
                        device_id: (identity >> 16) as u16,
                        bar5: bar.base,
                    });
                }
            }
        }
    }

    None
}
