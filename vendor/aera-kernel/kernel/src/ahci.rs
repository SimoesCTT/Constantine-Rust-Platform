use crate::block::{BlockDevice, BlockError, SECTOR_SIZE};
use crate::{hhdm, memory, pci::PciDevice};

const HBA_CAP: usize = 0x00;
const HBA_GHC: usize = 0x04;
const HBA_PI: usize = 0x0C;
const HBA_CAP2: usize = 0x24;
const HBA_BOHC: usize = 0x28;

const PORT_BASE: usize = 0x100;
const PORT_STRIDE: usize = 0x80;

const PX_CLB: usize = 0x00;
const PX_CLBU: usize = 0x04;
const PX_FB: usize = 0x08;
const PX_FBU: usize = 0x0C;
const PX_IS: usize = 0x10;
const PX_IE: usize = 0x14;
const PX_CMD: usize = 0x18;
const PX_TFD: usize = 0x20;
const PX_SIG: usize = 0x24;
const PX_SSTS: usize = 0x28;
const PX_SERR: usize = 0x30;
const PX_CI: usize = 0x38;

const SATA_SIGNATURE: u32 = 0x0000_0101;
const ATA_READ_DMA_EXT: u8 = 0x25;
const ATA_IDENTIFY: u8 = 0xEC;

const TIMEOUT: usize = 5_000_000;

#[repr(C)]
struct CommandHeader {
    flags: u16,
    prdt_length: u16,
    transferred: u32,
    command_table_base: u64,
    reserved: [u32; 4],
}

#[repr(C)]
struct PrdtEntry {
    data_base: u32,
    data_base_upper: u32,
    reserved: u32,
    byte_count_and_flags: u32,
}

#[repr(C)]
struct CommandTable {
    fis: [u8; 64],
    atapi_command: [u8; 16],
    reserved: [u8; 48],
    prdt: [PrdtEntry; 1],
}

#[derive(Clone, Copy)]
struct DmaPage {
    physical: u64,
    virtual_address: *mut u8,
}

fn allocate_dma_page() -> Result<DmaPage, &'static str> {
    let physical = memory::allocate_frame().ok_or("DMA frame allocation failed")?;

    if physical & 0xFFF != 0 {
        return Err("DMA frame is not page aligned");
    }

    let virtual_address = hhdm::phys_to_virt(physical).ok_or("DMA frame has no HHDM mapping")?;

    unsafe {
        core::ptr::write_bytes(virtual_address, 0, 4096);
    }

    Ok(DmaPage {
        physical,
        virtual_address,
    })
}

unsafe fn read_register(base: *mut u8, offset: usize) -> u32 {
    core::ptr::read_volatile(base.add(offset).cast::<u32>())
}

unsafe fn write_register(base: *mut u8, offset: usize, value: u32) {
    core::ptr::write_volatile(base.add(offset).cast::<u32>(), value);
}

fn wait_register_clear(base: *mut u8, offset: usize, mask: u32) -> Result<(), &'static str> {
    for _ in 0..TIMEOUT {
        let value = unsafe { read_register(base, offset) };

        if value & mask == 0 {
            return Ok(());
        }
    }

    Err("AHCI register timeout")
}

pub struct AhciDisk {
    port: *mut u8,
    command_list: DmaPage,
    _received_fis: DmaPage,
    command_table: DmaPage,
    bounce: DmaPage,
    sectors: u64,
}

impl AhciDisk {
    pub fn probe(controller: PciDevice) -> Result<Self, &'static str> {
        let hba = hhdm::phys_to_virt(controller.bar5).ok_or("AHCI MMIO BAR has no HHDM mapping")?;

        unsafe {
            let cap = read_register(hba, HBA_CAP);
            let cap2 = read_register(hba, HBA_CAP2);

            if cap & (1 << 31) == 0 {
                return Err("AHCI controller lacks 64-bit DMA support");
            }

            // BIOS/OS handoff, when implemented.
            if cap2 & 1 != 0 {
                let bohc = read_register(hba, HBA_BOHC);
                write_register(hba, HBA_BOHC, bohc | (1 << 1));

                let mut handed_off = false;

                for _ in 0..TIMEOUT {
                    let state = read_register(hba, HBA_BOHC);

                    if state & ((1 << 0) | (1 << 4)) == 0 {
                        handed_off = true;
                        break;
                    }
                }

                if !handed_off {
                    return Err("AHCI BIOS handoff timed out");
                }
            }

            // Enable AHCI mode.
            let ghc = read_register(hba, HBA_GHC);
            write_register(hba, HBA_GHC, ghc | (1 << 31));

            let implemented = read_register(hba, HBA_PI);

            for index in 0..32u8 {
                if implemented & (1u32 << index) == 0 {
                    continue;
                }

                let port = hba.add(PORT_BASE + index as usize * PORT_STRIDE);
                let sata_status = read_register(port, PX_SSTS);
                let signature = read_register(port, PX_SIG);

                let device_detect = sata_status & 0x0F;
                let interface_power = (sata_status >> 8) & 0x0F;

                if device_detect != 3 || interface_power != 1 || signature != SATA_SIGNATURE {
                    continue;
                }

                let mut disk = Self::initialize_port(port)?;

                let sectors = disk.identify()?;

                if sectors == 0 {
                    return Err("ATA device reported zero sectors");
                }

                disk.sectors = sectors;

                crate::kprintln!(
                    "[AHCI] SATA disk on port {}: {} sectors ({} MiB).",
                    index,
                    sectors,
                    sectors / 2048
                );

                return Ok(disk);
            }
        }

        Err("No ready SATA ATA disk found")
    }

    fn initialize_port(port: *mut u8) -> Result<Self, &'static str> {
        unsafe {
            // Stop command processing before changing DMA addresses.
            let mut command = read_register(port, PX_CMD);
            command &= !(1 << 0);
            write_register(port, PX_CMD, command);

            wait_register_clear(port, PX_CMD, 1 << 15)?;

            command = read_register(port, PX_CMD);
            command &= !(1 << 4);
            write_register(port, PX_CMD, command);

            wait_register_clear(port, PX_CMD, 1 << 14)?;
        }

        let command_list = allocate_dma_page()?;
        let received_fis = allocate_dma_page()?;
        let command_table = allocate_dma_page()?;
        let bounce = allocate_dma_page()?;

        unsafe {
            write_register(port, PX_CLB, command_list.physical as u32);
            write_register(port, PX_CLBU, (command_list.physical >> 32) as u32);

            write_register(port, PX_FB, received_fis.physical as u32);
            write_register(port, PX_FBU, (received_fis.physical >> 32) as u32);

            write_register(port, PX_IS, u32::MAX);
            write_register(port, PX_SERR, u32::MAX);
            write_register(port, PX_IE, 0);

            // Start FIS receive, then command processing.
            let command = read_register(port, PX_CMD);
            write_register(port, PX_CMD, command | (1 << 4));
            write_register(port, PX_CMD, command | (1 << 4) | 1);
        }

        Ok(Self {
            port,
            command_list,
            _received_fis: received_fis,
            command_table,
            bounce,
            sectors: 0,
        })
    }

    fn issue(&mut self, fis: &[u8; 20]) -> Result<(), &'static str> {
        unsafe {
            let tfd = read_register(self.port, PX_TFD);

            if tfd & ((1 << 7) | (1 << 3)) != 0 {
                return Err("SATA device is busy");
            }

            if read_register(self.port, PX_CI) & 1 != 0 {
                return Err("AHCI command slot zero is busy");
            }

            let table = &mut *self.command_table.virtual_address.cast::<CommandTable>();

            core::ptr::write_bytes(table.fis.as_mut_ptr(), 0, 64);
            core::ptr::copy_nonoverlapping(fis.as_ptr(), table.fis.as_mut_ptr(), fis.len());

            table.prdt[0] = PrdtEntry {
                data_base: self.bounce.physical as u32,
                data_base_upper: (self.bounce.physical >> 32) as u32,
                reserved: 0,
                byte_count_and_flags: (SECTOR_SIZE as u32 - 1) | (1 << 31),
            };

            let header = &mut *self.command_list.virtual_address.cast::<CommandHeader>();

            header.flags = 5; // Register H2D FIS, 5 DWORDs.
            header.prdt_length = 1;
            header.transferred = 0;
            header.command_table_base = self.command_table.physical;
            header.reserved = [0; 4];

            write_register(self.port, PX_IS, u32::MAX);
            write_register(self.port, PX_SERR, u32::MAX);

            core::arch::asm!("mfence", options(nostack, preserves_flags));

            write_register(self.port, PX_CI, 1);

            let mut completed = false;

            for _ in 0..TIMEOUT {
                let interrupt_status = read_register(self.port, PX_IS);

                if interrupt_status & (1 << 30) != 0 {
                    return Err("AHCI task-file error");
                }

                if read_register(self.port, PX_CI) & 1 == 0 {
                    completed = true;
                    break;
                }
            }

            if !completed {
                return Err("AHCI command timed out");
            }

            let tfd = read_register(self.port, PX_TFD);

            if tfd & 1 != 0 {
                return Err("ATA device reported command error");
            }

            core::arch::asm!("mfence", options(nostack, preserves_flags));
        }

        Ok(())
    }

    fn identify(&mut self) -> Result<u64, &'static str> {
        let mut fis = [0u8; 20];

        fis[0] = 0x27; // Register H2D FIS.
        fis[1] = 0x80; // Command bit.
        fis[2] = ATA_IDENTIFY;

        self.issue(&fis)?;

        let bytes = unsafe { core::slice::from_raw_parts(self.bounce.virtual_address, 512) };

        let mut capacity = [0u8; 8];
        capacity.copy_from_slice(&bytes[200..208]);

        let lba48 = u64::from_le_bytes(capacity);

        if lba48 != 0 {
            return Ok(lba48);
        }

        let mut legacy = [0u8; 4];
        legacy.copy_from_slice(&bytes[120..124]);

        Ok(u32::from_le_bytes(legacy) as u64)
    }

    fn read_lba(&mut self, lba: u64) -> Result<(), &'static str> {
        if lba >= self.sectors {
            return Err("LBA outside disk capacity");
        }

        let mut fis = [0u8; 20];

        fis[0] = 0x27;
        fis[1] = 0x80;
        fis[2] = ATA_READ_DMA_EXT;

        fis[4] = lba as u8;
        fis[5] = (lba >> 8) as u8;
        fis[6] = (lba >> 16) as u8;
        fis[7] = 1 << 6; // LBA mode.
        fis[8] = (lba >> 24) as u8;
        fis[9] = (lba >> 32) as u8;
        fis[10] = (lba >> 40) as u8;
        fis[12] = 1; // One sector.

        self.issue(&fis)
    }
}

impl BlockDevice for AhciDisk {
    fn sector_count(&self) -> u64 {
        self.sectors
    }

    fn read_sector(&mut self, lba: u64, buffer: &mut [u8; SECTOR_SIZE]) -> Result<(), BlockError> {
        if lba >= self.sectors {
            return Err(BlockError::OutOfRange);
        }

        self.read_lba(lba).map_err(|_| BlockError::DeviceFailure)?;

        unsafe {
            core::ptr::copy_nonoverlapping(
                self.bounce.virtual_address,
                buffer.as_mut_ptr(),
                SECTOR_SIZE,
            );
        }

        Ok(())
    }
}
