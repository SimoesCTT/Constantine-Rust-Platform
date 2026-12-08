use crate::block::{BlockDevice, SECTOR_SIZE};
use crate::gpt::Partition;
use crate::vfs::FsError;

const FAT32_EOC: u32 = 0x0fff_fff8;
const FAT32_MASK: u32 = 0x0fff_ffff;
const FAT32_BAD_CLUSTER: u32 = 0x0fff_fff7;
const FAT32_RESERVED_START: u32 = 0x0fff_fff0;

fn u16_at(data: &[u8], offset: usize) -> u16 {
    u16::from_le_bytes([data[offset], data[offset + 1]])
}

fn u32_at(data: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes([
        data[offset],
        data[offset + 1],
        data[offset + 2],
        data[offset + 3],
    ])
}

pub struct Fat32<D: BlockDevice> {
    device: D,
    partition: Partition,
    sectors_per_cluster: u32,
    sectors_per_fat: u32,
    first_fat_sector: u32,
    total_sectors: u32,
    first_data_sector: u32,
    cluster_count: u32,
    root_cluster: u32,
}

impl<D: BlockDevice> Fat32<D> {
    pub fn mount(mut device: D, partition: Partition) -> Result<Self, FsError> {
        if partition.first_lba > partition.last_lba || partition.last_lba >= device.sector_count() {
            return Err(FsError::CorruptFilesystem);
        }

        let mut boot = [0u8; SECTOR_SIZE];

        device
            .read_sector(partition.first_lba, &mut boot)
            .map_err(|_| FsError::IoError)?;

        if boot[510] != 0x55 || boot[511] != 0xAA {
            return Err(FsError::CorruptFilesystem);
        }

        let bytes_per_sector = u16_at(&boot, 11);
        let sectors_per_cluster = boot[13] as u32;
        let reserved_sectors = u16_at(&boot, 14) as u32;
        let fat_count = boot[16] as u32;
        let root_entries = u16_at(&boot, 17);
        let total16 = u16_at(&boot, 19);
        let fat16 = u16_at(&boot, 22);
        let total32 = u32_at(&boot, 32);
        let sectors_per_fat = u32_at(&boot, 36);
        let extended_flags = u16_at(&boot, 40);
        let root_cluster = u32_at(&boot, 44);
        let fs_version = u16_at(&boot, 42);
        let total_sectors = total32;

        if bytes_per_sector as usize != SECTOR_SIZE
            || sectors_per_cluster == 0
            || !sectors_per_cluster.is_power_of_two()
            || sectors_per_cluster > 128
            || reserved_sectors == 0
            || !(1..=2).contains(&fat_count)
            || root_entries != 0
            || total16 != 0
            || fat16 != 0
            || sectors_per_fat == 0
            || fs_version != 0
            || total_sectors == 0
            || extended_flags & 0xFF70 != 0
            || (extended_flags & 0x0080 == 0 && extended_flags & 0x000F != 0)
        {
            return Err(FsError::CorruptFilesystem);
        }

        let active_fat = if extended_flags & 0x0080 != 0 {
            (extended_flags & 0x000F) as u32
        } else {
            0
        };

        if active_fat >= fat_count {
            return Err(FsError::CorruptFilesystem);
        }

        if total_sectors as u64 > partition.sector_count() {
            return Err(FsError::CorruptFilesystem);
        }

        let fat_area = fat_count
            .checked_mul(sectors_per_fat)
            .ok_or(FsError::CorruptFilesystem)?;

        let first_fat_sector = reserved_sectors
            .checked_add(
                active_fat
                    .checked_mul(sectors_per_fat)
                    .ok_or(FsError::CorruptFilesystem)?,
            )
            .ok_or(FsError::CorruptFilesystem)?;

        let first_data_sector = reserved_sectors
            .checked_add(fat_area)
            .ok_or(FsError::CorruptFilesystem)?;

        let selected_fat_end = first_fat_sector
            .checked_add(sectors_per_fat)
            .ok_or(FsError::CorruptFilesystem)?;

        if first_data_sector >= total_sectors || selected_fat_end > first_data_sector {
            return Err(FsError::CorruptFilesystem);
        }

        let cluster_count = (total_sectors - first_data_sector) / sectors_per_cluster;

        // Reject FAT12/FAT16 volumes and malformed FAT32 geometry.
        if cluster_count <= 65_525 || cluster_count > 0x0FFF_FFEE {
            return Err(FsError::Unsupported);
        }

        let max_cluster = cluster_count
            .checked_add(1)
            .ok_or(FsError::CorruptFilesystem)?;

        let fat_capacity = (sectors_per_fat as u64 * SECTOR_SIZE as u64) / 4;

        if fat_capacity < cluster_count as u64 + 2 {
            return Err(FsError::CorruptFilesystem);
        }

        if root_cluster < 2 || root_cluster > max_cluster {
            return Err(FsError::CorruptFilesystem);
        }

        Ok(Self {
            device,
            partition,
            sectors_per_cluster,
            sectors_per_fat,
            first_fat_sector,
            total_sectors,
            first_data_sector,
            cluster_count,
            root_cluster,
        })
    }

    fn read_volume_sector(
        &mut self,
        relative_sector: u32,
        buffer: &mut [u8; SECTOR_SIZE],
    ) -> Result<(), FsError> {
        if relative_sector >= self.total_sectors {
            return Err(FsError::CorruptFilesystem);
        }

        let lba = self
            .partition
            .first_lba
            .checked_add(relative_sector as u64)
            .ok_or(FsError::CorruptFilesystem)?;

        if lba > self.partition.last_lba {
            return Err(FsError::CorruptFilesystem);
        }

        self.device
            .read_sector(lba, buffer)
            .map_err(|_| FsError::IoError)
    }

    pub fn cluster_count(&self) -> u32 {
        self.cluster_count
    }

    pub fn root_cluster(&self) -> u32 {
        self.root_cluster
    }

    pub fn volume_sectors(&self) -> u32 {
        self.total_sectors
    }
}

impl<D: BlockDevice> Fat32<D> {
    /// Read the next cluster from the selected FAT.
    /// None means end-of-chain.
    pub fn next_cluster(&mut self, cluster: u32) -> Result<Option<u32>, FsError> {
        let max_cluster = self
            .cluster_count
            .checked_add(1)
            .ok_or(FsError::CorruptFilesystem)?;

        if cluster < 2 || cluster > max_cluster {
            return Err(FsError::CorruptFilesystem);
        }

        let fat_offset = (cluster as u64)
            .checked_mul(4)
            .ok_or(FsError::CorruptFilesystem)?;

        let fat_sector_offset = u32::try_from(fat_offset / SECTOR_SIZE as u64)
            .map_err(|_| FsError::CorruptFilesystem)?;

        let fat_sector = self
            .first_fat_sector
            .checked_add(fat_sector_offset)
            .ok_or(FsError::CorruptFilesystem)?;

        let fat_end = self
            .first_fat_sector
            .checked_add(self.sectors_per_fat)
            .ok_or(FsError::CorruptFilesystem)?;

        if fat_sector >= fat_end {
            return Err(FsError::CorruptFilesystem);
        }

        let entry_offset = (fat_offset % SECTOR_SIZE as u64) as usize;
        let mut sector = [0u8; SECTOR_SIZE];

        self.read_volume_sector(fat_sector, &mut sector)?;

        let value = u32_at(&sector, entry_offset) & FAT32_MASK;

        if value >= FAT32_EOC {
            return Ok(None);
        }

        if value == FAT32_BAD_CLUSTER
            || value >= FAT32_RESERVED_START
            || value < 2
            || value > max_cluster
        {
            return Err(FsError::CorruptFilesystem);
        }

        Ok(Some(value))
    }

    // Floyd's tortoise-and-hare check. `current` is the cluster
    // reached by the normal one-step traversal; `fast` advances twice.
    fn check_chain_cycle(&mut self, fast: &mut Option<u32>, current: u32) -> Result<(), FsError> {
        let first = match *fast {
            Some(cluster) => self.next_cluster(cluster)?,
            None => None,
        };

        *fast = match first {
            Some(cluster) => self.next_cluster(cluster)?,
            None => None,
        };

        if *fast == Some(current) {
            return Err(FsError::CorruptFilesystem);
        }

        Ok(())
    }

    /// Read one sector belonging to a data cluster.
    pub fn read_cluster_sector(
        &mut self,
        cluster: u32,
        sector_index: u32,
        buffer: &mut [u8; SECTOR_SIZE],
    ) -> Result<(), FsError> {
        let max_cluster = self
            .cluster_count
            .checked_add(1)
            .ok_or(FsError::CorruptFilesystem)?;

        if cluster < 2 || cluster > max_cluster || sector_index >= self.sectors_per_cluster {
            return Err(FsError::CorruptFilesystem);
        }

        let relative = self
            .first_data_sector
            .checked_add(
                (cluster - 2)
                    .checked_mul(self.sectors_per_cluster)
                    .ok_or(FsError::CorruptFilesystem)?,
            )
            .and_then(|v| v.checked_add(sector_index))
            .ok_or(FsError::CorruptFilesystem)?;

        self.read_volume_sector(relative, buffer)
    }

    pub fn cluster_size_bytes(&self) -> usize {
        self.sectors_per_cluster as usize * SECTOR_SIZE
    }
}

#[derive(Clone, Copy)]
struct FatDirRecord {
    name: [u8; 11],
    attributes: u8,
    cluster: u32,
    size: u32,
    long_name: [u8; crate::vfs::MAX_NAME_BYTES],
    long_name_len: u16,
}

impl FatDirRecord {
    fn from_bytes(data: &[u8]) -> Result<Self, FsError> {
        let cluster_high = u16_at(data, 20);

        if cluster_high & 0xF000 != 0 {
            return Err(FsError::CorruptFilesystem);
        }

        let mut name = [0u8; 11];
        name.copy_from_slice(&data[..11]);

        Ok(Self {
            name,
            attributes: data[11],
            cluster: ((cluster_high as u32) << 16) | u16_at(data, 26) as u32,
            size: u32_at(data, 28),
            long_name: [0; crate::vfs::MAX_NAME_BYTES],
            long_name_len: 0,
        })
    }

    fn is_directory(&self) -> bool {
        self.attributes & 0x10 != 0
    }

    fn is_dot(&self) -> bool {
        self.name == *b".          "
    }

    fn is_dotdot(&self) -> bool {
        self.name == *b"..         "
    }
}

impl<D: BlockDevice> Fat32<D> {
    fn root_record(&self) -> FatDirRecord {
        FatDirRecord {
            name: [b' '; 11],
            attributes: 0x10,
            cluster: self.root_cluster,
            size: 0,
            long_name: [0; crate::vfs::MAX_NAME_BYTES],
            long_name_len: 0,
        }
    }

    fn short_name_matches(record: &FatDirRecord, requested: &str) -> bool {
        let mut name = [0u8; 13];
        let mut length = 0usize;

        let base_end = record.name[..8]
            .iter()
            .rposition(|&b| b != b' ')
            .map(|i| i + 1)
            .unwrap_or(0);

        let extension_end = record.name[8..11]
            .iter()
            .rposition(|&b| b != b' ')
            .map(|i| i + 1)
            .unwrap_or(0);

        for &byte in &record.name[..base_end] {
            name[length] = byte;
            length += 1;
        }

        if extension_end != 0 {
            name[length] = b'.';
            length += 1;

            for &byte in &record.name[8..8 + extension_end] {
                name[length] = byte;
                length += 1;
            }
        }

        name[..length].eq_ignore_ascii_case(requested.as_bytes())
    }

    /// Find a directory entry by index or short filename.
    /// LFN and volume-label entries are skipped.
    fn scan_directory(
        &mut self,
        directory_cluster: u32,
        target_index: Option<u32>,
        target_name: Option<&str>,
    ) -> Result<Option<FatDirRecord>, FsError> {
        let max_cluster = self
            .cluster_count
            .checked_add(1)
            .ok_or(FsError::CorruptFilesystem)?;

        if directory_cluster < 2 || directory_cluster > max_cluster {
            return Err(FsError::CorruptFilesystem);
        }

        let mut cluster = directory_cluster;
        let mut fast = Some(directory_cluster);
        let mut ordinal = 0u32;
        let mut sector = [0u8; SECTOR_SIZE];
        let mut lfn = crate::fat32_lfn::LfnState::new();

        for _ in 0..self.cluster_count {
            for sector_index in 0..self.sectors_per_cluster {
                self.read_cluster_sector(cluster, sector_index, &mut sector)?;

                for slot in 0..16usize {
                    let offset = slot * 32;
                    let entry = &sector[offset..offset + 32];

                    if entry[0] == 0 {
                        lfn.reset();
                        return Ok(None);
                    }

                    if entry[0] == 0xE5 {
                        lfn.reset();
                        continue;
                    }

                    if entry[11] == 0x0F {
                        let lfn_entry: &[u8; 32] =
                            entry.try_into().map_err(|_| FsError::CorruptFilesystem)?;
                        lfn.push(lfn_entry);
                        continue;
                    }

                    let attributes = entry[11];

                    if attributes & 0xC0 != 0 || (attributes & 0x08 != 0 && attributes & 0x10 != 0)
                    {
                        return Err(FsError::CorruptFilesystem);
                    }

                    // Volume labels are not directory entries.
                    if attributes & 0x08 != 0 {
                        lfn.reset();
                        continue;
                    }

                    let mut record = FatDirRecord::from_bytes(entry)?;

                    if (record.is_dot() || record.is_dotdot()) && !record.is_directory() {
                        return Err(FsError::CorruptFilesystem);
                    }

                    if record.is_directory() {
                        if record.size != 0 {
                            return Err(FsError::CorruptFilesystem);
                        }

                        if record.cluster == 0 {
                            if !record.is_dotdot() {
                                return Err(FsError::CorruptFilesystem);
                            }
                        } else if record.cluster < 2 || record.cluster > max_cluster {
                            return Err(FsError::CorruptFilesystem);
                        }

                        if record.is_dot() && record.cluster != directory_cluster {
                            return Err(FsError::CorruptFilesystem);
                        }
                    } else if record.cluster == 0 {
                        if record.size != 0 {
                            return Err(FsError::CorruptFilesystem);
                        }
                    } else if record.cluster < 2 || record.cluster > max_cluster {
                        return Err(FsError::CorruptFilesystem);
                    }

                    if let Some(length) = lfn.finish(&record.name, &mut record.long_name) {
                        record.long_name_len = length;
                    }

                    let matches = match target_name {
                        Some(name) => {
                            let long_match = record.long_name_len != 0
                                && record.long_name[..record.long_name_len as usize]
                                    .eq_ignore_ascii_case(name.as_bytes());

                            long_match || Self::short_name_matches(&record, name)
                        }
                        None => false,
                    };

                    if matches || target_index == Some(ordinal) {
                        return Ok(Some(record));
                    }

                    ordinal = ordinal.checked_add(1).ok_or(FsError::CorruptFilesystem)?;
                }
            }

            match self.next_cluster(cluster)? {
                Some(next) => {
                    self.check_chain_cycle(&mut fast, next)?;
                    cluster = next;
                }
                None => return Ok(None),
            }
        }

        Err(FsError::CorruptFilesystem)
    }

    fn find_child(&mut self, directory_cluster: u32, name: &str) -> Result<FatDirRecord, FsError> {
        self.scan_directory(directory_cluster, None, Some(name))?
            .ok_or(FsError::NotFound)
    }

    fn resolve_path(&mut self, path: &str) -> Result<FatDirRecord, FsError> {
        if path.as_bytes().contains(&0) {
            return Err(FsError::InvalidPath);
        }

        let mut current = self.root_record();

        for component in path.split('/').filter(|part| !part.is_empty()) {
            if !current.is_directory() {
                return Err(FsError::NotDirectory);
            }

            if component == "." {
                continue;
            }

            if component == ".." {
                if current.cluster == self.root_cluster {
                    current = self.root_record();
                    continue;
                }

                let parent = self.find_child(current.cluster, "..")?;

                if !parent.is_directory() {
                    return Err(FsError::CorruptFilesystem);
                }

                if parent.cluster == 0 {
                    current = self.root_record();
                } else if parent.cluster < 2
                    || parent.cluster
                        > self
                            .cluster_count
                            .checked_add(1)
                            .ok_or(FsError::CorruptFilesystem)?
                {
                    return Err(FsError::CorruptFilesystem);
                } else {
                    current = parent;
                }

                continue;
            }

            current = self.find_child(current.cluster, component)?;
        }

        Ok(current)
    }

    fn export_directory_entry(record: FatDirRecord, output: &mut crate::vfs::DirectoryEntry) {
        use crate::vfs::{DirectoryEntry, NodeKind};

        *output = DirectoryEntry::empty();

        if record.long_name_len != 0 {
            let length = record.long_name_len as usize;
            output.name[..length].copy_from_slice(&record.long_name[..length]);
            output.name_len = record.long_name_len;
        } else {
            let mut length = 0usize;

            let base_end = record.name[..8]
                .iter()
                .rposition(|&b| b != b' ')
                .map(|i| i + 1)
                .unwrap_or(0);

            let extension_end = record.name[8..11]
                .iter()
                .rposition(|&b| b != b' ')
                .map(|i| i + 1)
                .unwrap_or(0);

            for &byte in &record.name[..base_end] {
                if !byte.is_ascii() {
                    return;
                }
                output.name[length] = byte;
                length += 1;
            }

            if extension_end != 0 {
                output.name[length] = b'.';
                length += 1;

                for &byte in &record.name[8..8 + extension_end] {
                    if !byte.is_ascii() {
                        return;
                    }
                    output.name[length] = byte;
                    length += 1;
                }
            }

            output.name_len = length as u16;
        }

        output.kind = if record.is_directory() {
            NodeKind::Directory
        } else {
            NodeKind::File
        };
        output.size = record.size as u64;
    }

    fn read_file_data(
        &mut self,
        record: FatDirRecord,
        offset: u64,
        buffer: &mut [u8],
    ) -> Result<usize, FsError> {
        if record.is_directory() {
            return Err(FsError::IsDirectory);
        }

        if offset >= record.size as u64 || buffer.is_empty() {
            return Ok(0);
        }

        let max_cluster = self
            .cluster_count
            .checked_add(1)
            .ok_or(FsError::CorruptFilesystem)?;

        if record.cluster < 2 || record.cluster > max_cluster {
            return Err(FsError::CorruptFilesystem);
        }

        let available = record.size as u64 - offset;
        let mut remaining = buffer.len().min(available as usize);

        let cluster_size = self.cluster_size_bytes() as u64;

        let required_clusters = (record.size as u64)
            .checked_add(cluster_size - 1)
            .ok_or(FsError::CorruptFilesystem)?
            / cluster_size;

        if required_clusters > self.cluster_count as u64 {
            return Err(FsError::CorruptFilesystem);
        }

        let cluster_skip = offset / cluster_size;
        let mut cluster = record.cluster;
        let mut fast = Some(record.cluster);
        let mut hops = 0u32;

        for _ in 0..cluster_skip {
            let next = self
                .next_cluster(cluster)?
                .ok_or(FsError::CorruptFilesystem)?;

            hops = hops.checked_add(1).ok_or(FsError::CorruptFilesystem)?;

            if hops >= self.cluster_count {
                return Err(FsError::CorruptFilesystem);
            }

            self.check_chain_cycle(&mut fast, next)?;
            cluster = next;
        }

        let mut sector_index = ((offset % cluster_size) / SECTOR_SIZE as u64) as u32;
        let mut sector_offset = ((offset % cluster_size) % SECTOR_SIZE as u64) as usize;

        let mut copied = 0usize;
        let mut sector = [0u8; SECTOR_SIZE];

        while remaining != 0 {
            self.read_cluster_sector(cluster, sector_index, &mut sector)?;

            let count = (SECTOR_SIZE - sector_offset).min(remaining);

            buffer[copied..copied + count]
                .copy_from_slice(&sector[sector_offset..sector_offset + count]);

            copied += count;
            remaining -= count;

            sector_offset = 0;
            sector_index += 1;

            if remaining != 0 && sector_index >= self.sectors_per_cluster {
                let next = self
                    .next_cluster(cluster)?
                    .ok_or(FsError::CorruptFilesystem)?;

                hops = hops.checked_add(1).ok_or(FsError::CorruptFilesystem)?;

                if hops >= self.cluster_count {
                    return Err(FsError::CorruptFilesystem);
                }

                self.check_chain_cycle(&mut fast, next)?;
                cluster = next;
                sector_index = 0;
            }
        }

        Ok(copied)
    }
}

impl<D: BlockDevice> crate::vfs::FileSystem for Fat32<D> {
    fn filesystem_type(&self) -> &'static str {
        "FAT32"
    }

    fn stat(&mut self, path: &str, metadata: &mut crate::vfs::Metadata) -> Result<(), FsError> {
        use crate::vfs::{Metadata, NodeKind};

        let record = self.resolve_path(path)?;

        *metadata = Metadata {
            kind: if record.is_directory() {
                NodeKind::Directory
            } else {
                NodeKind::File
            },
            size: record.size as u64,
            read_only: record.attributes & 0x01 != 0,
        };

        Ok(())
    }

    fn read(&mut self, path: &str, offset: u64, buffer: &mut [u8]) -> Result<usize, FsError> {
        let record = self.resolve_path(path)?;
        self.read_file_data(record, offset, buffer)
    }

    fn read_dir(
        &mut self,
        path: &str,
        index: u32,
        entry: &mut crate::vfs::DirectoryEntry,
    ) -> Result<bool, FsError> {
        let record = self.resolve_path(path)?;

        if !record.is_directory() {
            return Err(FsError::NotDirectory);
        }

        match self.scan_directory(record.cluster, Some(index), None)? {
            Some(found) => {
                Self::export_directory_entry(found, entry);
                Ok(true)
            }
            None => Ok(false),
        }
    }
}
