use crate::block::{BlockDevice, BlockError, SECTOR_SIZE};

const GPT_SIGNATURE: &[u8; 8] = b"EFI PART";

const HEADER_MIN_SIZE: usize = 92;
const MAX_ENTRIES: u32 = 128;
const ENTRY_SIZE: u32 = 128;

const ESP_GUID: [u8; 16] = [
    0x28, 0x73, 0x2a, 0xc1, 0x1f, 0xf8, 0xd2, 0x11, 0xba, 0x4b, 0x00, 0xa0, 0xc9, 0x3e, 0xc9, 0x3b,
];

#[derive(Clone, Copy, Debug)]
pub struct Partition {
    pub type_guid: [u8; 16],
    pub unique_guid: [u8; 16],
    pub first_lba: u64,
    pub last_lba: u64,
}

impl Partition {
    pub fn sector_count(&self) -> u64 {
        self.last_lba - self.first_lba + 1
    }
}

fn u32_at(data: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes([
        data[offset],
        data[offset + 1],
        data[offset + 2],
        data[offset + 3],
    ])
}

fn u64_at(data: &[u8], offset: usize) -> u64 {
    u64::from_le_bytes([
        data[offset],
        data[offset + 1],
        data[offset + 2],
        data[offset + 3],
        data[offset + 4],
        data[offset + 5],
        data[offset + 6],
        data[offset + 7],
    ])
}

fn crc32_update(mut crc: u32, bytes: &[u8]) -> u32 {
    for &byte in bytes {
        crc ^= byte as u32;

        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xedb88320
            } else {
                crc >> 1
            };
        }
    }

    crc
}

fn crc32(bytes: &[u8]) -> u32 {
    !crc32_update(!0u32, bytes)
}

fn read_sector<D: BlockDevice>(
    device: &mut D,
    lba: u64,
    buffer: &mut [u8; SECTOR_SIZE],
) -> Result<(), &'static str> {
    if lba >= device.sector_count() {
        return Err("Sector outside device");
    }

    device
        .read_sector(lba, buffer)
        .map_err(|_| "Block-device read failed")
}

fn find_partition_by_type_guid<D: BlockDevice>(
    device: &mut D,
    target_guid: &[u8; 16],
) -> Result<Partition, &'static str> {
    if device.sector_count() < 34 {
        return Err("Disk too small for GPT");
    }

    let mut sector = [0u8; SECTOR_SIZE];

    // Read and validate the primary GPT header.
    read_sector(device, 1, &mut sector)?;

    if &sector[0..8] != GPT_SIGNATURE {
        return Err("Invalid GPT signature");
    }

    let revision = u32_at(&sector, 8);
    let header_size = u32_at(&sector, 12) as usize;
    let stored_header_crc = u32_at(&sector, 16);

    if revision != 0x0001_0000 {
        return Err("Unsupported GPT revision");
    }

    if !(HEADER_MIN_SIZE..=SECTOR_SIZE).contains(&header_size) {
        return Err("Invalid GPT header size");
    }

    let mut header_copy = sector;
    header_copy[16..20].fill(0);

    if crc32(&header_copy[..header_size]) != stored_header_crc {
        return Err("GPT header CRC mismatch");
    }

    let current_lba = u64_at(&sector, 24);
    let backup_lba = u64_at(&sector, 32);
    let first_usable = u64_at(&sector, 40);
    let last_usable = u64_at(&sector, 48);
    let entries_lba = u64_at(&sector, 72);
    let entry_count = u32_at(&sector, 80);
    let entry_size = u32_at(&sector, 84);
    let stored_entries_crc = u32_at(&sector, 88);

    if current_lba != 1 || backup_lba >= device.sector_count() {
        return Err("Invalid GPT header locations");
    }

    if first_usable > last_usable || last_usable >= device.sector_count() {
        return Err("Invalid GPT usable-sector range");
    }

    if entry_count == 0 || entry_count > MAX_ENTRIES {
        return Err("Unsupported GPT entry count");
    }

    if entry_size != ENTRY_SIZE {
        return Err("Unsupported GPT entry size");
    }

    let total_bytes = (entry_count as u64)
        .checked_mul(entry_size as u64)
        .ok_or("GPT entry-array size overflow")?;

    let total_sectors = total_bytes
        .checked_add((SECTOR_SIZE as u64) - 1)
        .ok_or("GPT entry-array size overflow")?
        / SECTOR_SIZE as u64;

    let entries_end = entries_lba
        .checked_add(total_sectors)
        .ok_or("GPT entry-array range overflow")?;

    if entries_lba < 2 || entries_end > device.sector_count() {
        return Err("GPT entry array outside device");
    }

    // Validate the complete entry-array CRC while looking for the ESP.
    let mut crc = !0u32;
    let mut found: Option<Partition> = None;
    let mut remaining = total_bytes;

    for sector_index in 0..total_sectors {
        read_sector(device, entries_lba + sector_index, &mut sector)?;

        let valid_bytes = remaining.min(SECTOR_SIZE as u64) as usize;
        crc = crc32_update(crc, &sector[..valid_bytes]);
        remaining -= valid_bytes as u64;

        for slot in 0..(valid_bytes / ENTRY_SIZE as usize) {
            let offset = slot * ENTRY_SIZE as usize;

            if sector[offset..offset + 16] != target_guid[..] {
                continue;
            }

            if found.is_some() {
                return Err("Multiple matching GPT partitions found");
            }

            let mut type_guid = [0u8; 16];
            let mut unique_guid = [0u8; 16];

            type_guid.copy_from_slice(&sector[offset..offset + 16]);
            unique_guid.copy_from_slice(&sector[offset + 16..offset + 32]);

            let first_lba = u64_at(&sector, offset + 32);
            let last_lba = u64_at(&sector, offset + 40);

            if first_lba > last_lba || first_lba < first_usable || last_lba > last_usable {
                return Err("Invalid GPT partition boundaries");
            }

            found = Some(Partition {
                type_guid,
                unique_guid,
                first_lba,
                last_lba,
            });
        }
    }

    if !remaining.eq(&0) {
        return Err("Incomplete GPT entry array");
    }

    if !crc != stored_entries_crc {
        return Err("GPT entry-array CRC mismatch");
    }

    found.ok_or("Matching GPT partition not found")
}

pub fn find_efi_system_partition<D: BlockDevice>(
    device: &mut D,
) -> Result<Partition, &'static str> {
    find_partition_by_type_guid(device, &ESP_GUID)
}

// GPT Linux filesystem data partition type GUID (on-disk byte order).
const AERA_DATA_GUID: [u8; 16] = [
    0xaf, 0x3d, 0xc6, 0x0f, 0x83, 0x84, 0x72, 0x47, 0x8e, 0x79, 0x3d, 0x69, 0xd8, 0x47, 0x7d, 0xe4,
];

pub fn find_aera_data_partition<D: BlockDevice>(device: &mut D) -> Result<Partition, &'static str> {
    find_partition_by_type_guid(device, &AERA_DATA_GUID)
}

// A deterministic parser test using a memory-backed disk.
// It exercises the same BlockDevice interface as a real driver.
pub fn test() -> Result<Partition, &'static str> {
    struct TestDisk {
        sectors: [[u8; SECTOR_SIZE]; 34],
    }

    impl BlockDevice for TestDisk {
        fn sector_count(&self) -> u64 {
            131072
        }

        fn read_sector(
            &mut self,
            lba: u64,
            buffer: &mut [u8; SECTOR_SIZE],
        ) -> Result<(), BlockError> {
            let source = self
                .sectors
                .get(lba as usize)
                .ok_or(BlockError::OutOfRange)?;

            buffer.copy_from_slice(source);
            Ok(())
        }
    }

    let mut disk = TestDisk {
        sectors: [[0; SECTOR_SIZE]; 34],
    };

    // Create one standard 128-entry GPT partition array.
    let entry = &mut disk.sectors[2][0..128];
    entry[0..16].copy_from_slice(&ESP_GUID);
    entry[16] = 1;
    entry[32..40].copy_from_slice(&2048u64.to_le_bytes());
    entry[40..48].copy_from_slice(&131038u64.to_le_bytes());

    let mut entries_crc = !0u32;

    for sector_index in 0..32 {
        entries_crc = crc32_update(entries_crc, &disk.sectors[2 + sector_index]);
    }

    let entries_crc = !entries_crc;

    // Construct the primary GPT header.
    let header = &mut disk.sectors[1];

    header[0..8].copy_from_slice(GPT_SIGNATURE);
    header[8..12].copy_from_slice(&0x0001_0000u32.to_le_bytes());
    header[12..16].copy_from_slice(&92u32.to_le_bytes());
    header[24..32].copy_from_slice(&1u64.to_le_bytes());
    header[32..40].copy_from_slice(&131071u64.to_le_bytes());
    header[40..48].copy_from_slice(&34u64.to_le_bytes());
    header[48..56].copy_from_slice(&131038u64.to_le_bytes());
    header[56] = 0x41;
    header[72..80].copy_from_slice(&2u64.to_le_bytes());
    header[80..84].copy_from_slice(&128u32.to_le_bytes());
    header[84..88].copy_from_slice(&128u32.to_le_bytes());
    header[88..92].copy_from_slice(&entries_crc.to_le_bytes());

    let header_crc = crc32(&header[..92]);
    header[16..20].copy_from_slice(&header_crc.to_le_bytes());

    let partition = find_efi_system_partition(&mut disk)?;

    if partition.type_guid != ESP_GUID || partition.unique_guid[0] != 1 {
        return Err("GPT partition GUID fields were not preserved");
    }
    if partition.first_lba != 2048 || partition.last_lba != 131038 {
        return Err("GPT test partition boundaries incorrect");
    }

    Ok(partition)
}
