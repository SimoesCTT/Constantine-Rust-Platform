use crate::block::{BlockDevice, BlockError, SECTOR_SIZE};
use crate::gpt::Partition;
use crate::vfs::{DirectoryEntry, FileSystem, FsError, Metadata, NodeKind, MAX_NAME_BYTES};

const MAX_BLOCK_SIZE: usize = 4096;
const MAX_PARTITIONS: usize = 12;
const MAX_MAPS: usize = 12;

const TAG_AVDP: u16 = 2;
const TAG_VDP: u16 = 3;
const TAG_IUVD: u16 = 4;
const TAG_USD: u16 = 7;
const TAG_LVID: u16 = 9;
const TAG_PVD: u16 = 1;
const TAG_PARTITION: u16 = 5;
const TAG_LVD: u16 = 6;
const TAG_TERMINATING: u16 = 8;
const TAG_FSD: u16 = 256;
const TAG_FID: u16 = 257;
const TAG_FILE_ENTRY: u16 = 261;

#[derive(Clone, Copy)]
struct LongAd {
    extent_length: u32,
    logical_block: u32,
    partition_ref: u16,
}

impl LongAd {
    fn parse(data: &[u8]) -> Result<Self, FsError> {
        if data.len() < 16 {
            return Err(FsError::CorruptFilesystem);
        }

        Ok(Self {
            extent_length: u32_at(data, 0),
            logical_block: u32_at(data, 4),
            partition_ref: u16_at(data, 8),
        })
    }

    fn length(&self) -> u32 {
        self.extent_length & 0x3fff_ffff
    }

    fn extent_type(&self) -> u8 {
        (self.extent_length >> 30) as u8
    }
}

#[derive(Clone, Copy)]
struct PartitionInfo {
    number: u16,
    start: u32,
    length: u32,
}

impl PartitionInfo {
    const EMPTY: Self = Self {
        number: 0,
        start: 0,
        length: 0,
    };
}

#[derive(Clone, Copy)]
struct Node {
    icb: LongAd,
    size: u64,
    is_directory: bool,
    allocation_type: u8,
    allocation_offset: usize,
    allocation_length: usize,
}

struct Fid {
    characteristics: u8,
    icb: LongAd,
    name: [u8; MAX_NAME_BYTES],
    name_len: usize,
    record_len: usize,
}

pub struct Udf<'a, D: BlockDevice> {
    device: &'a mut D,
    volume_start: u64,
    volume_sectors: u64,
    block_size: usize,
    partitions: [PartitionInfo; MAX_PARTITIONS],
    partition_count: usize,
    maps: [u16; MAX_MAPS],
    map_count: usize,
    root: LongAd,
}

impl<'a, D: BlockDevice> Udf<'a, D> {
    pub fn mount(device: &'a mut D, partition: Partition) -> Result<Self, FsError> {
        if partition.first_lba > partition.last_lba || partition.last_lba >= device.sector_count() {
            return Err(FsError::CorruptFilesystem);
        }

        let volume_sectors = partition
            .last_lba
            .checked_sub(partition.first_lba)
            .and_then(|value| value.checked_add(1))
            .ok_or(FsError::CorruptFilesystem)?;

        let mut udf = Self {
            device,
            volume_start: partition.first_lba,
            volume_sectors,
            block_size: 0,
            partitions: [PartitionInfo::EMPTY; MAX_PARTITIONS],
            partition_count: 0,
            maps: [0; MAX_MAPS],
            map_count: 0,
            root: LongAd {
                extent_length: 0,
                logical_block: 0,
                partition_ref: 0,
            },
        };

        udf.validate_vrs()?;
        let (block_size, vds_location, vds_length) = udf.find_anchor()?;
        udf.block_size = block_size;

        let fsd_location = udf.read_vds(vds_location, vds_length)?;
        udf.root = udf.read_fsd(fsd_location)?;

        // Validate the root ICB before exposing the mounted filesystem.
        let root = udf.read_icb(udf.root)?;
        if !root.is_directory {
            return Err(FsError::CorruptFilesystem);
        }

        Ok(udf)
    }

    fn volume_bytes(&self) -> Result<u64, FsError> {
        self.volume_sectors
            .checked_mul(SECTOR_SIZE as u64)
            .ok_or(FsError::CorruptFilesystem)
    }

    fn read_bytes(&mut self, offset: u64, output: &mut [u8]) -> Result<(), FsError> {
        let end = offset
            .checked_add(output.len() as u64)
            .ok_or(FsError::CorruptFilesystem)?;

        if end > self.volume_bytes()? {
            return Err(FsError::CorruptFilesystem);
        }

        let mut position = offset;
        let mut written = 0usize;
        let mut sector = [0u8; SECTOR_SIZE];

        while written < output.len() {
            let sector_index = position / SECTOR_SIZE as u64;
            let sector_offset = (position % SECTOR_SIZE as u64) as usize;

            let lba = self
                .volume_start
                .checked_add(sector_index)
                .ok_or(FsError::CorruptFilesystem)?;

            self.device
                .read_sector(lba, &mut sector)
                .map_err(map_block_error)?;

            let amount = (SECTOR_SIZE - sector_offset).min(output.len() - written);

            output[written..written + amount]
                .copy_from_slice(&sector[sector_offset..sector_offset + amount]);

            position = position
                .checked_add(amount as u64)
                .ok_or(FsError::CorruptFilesystem)?;

            written += amount;
        }

        Ok(())
    }

    fn read_logical_block(
        &mut self,
        location: u32,
        output: &mut [u8; MAX_BLOCK_SIZE],
    ) -> Result<(), FsError> {
        if self.block_size == 0 || self.block_size > MAX_BLOCK_SIZE {
            return Err(FsError::CorruptFilesystem);
        }

        let offset = (location as u64)
            .checked_mul(self.block_size as u64)
            .ok_or(FsError::CorruptFilesystem)?;

        output[..self.block_size].fill(0);
        self.read_bytes(offset, &mut output[..self.block_size])
    }

    fn validate_vrs(&mut self) -> Result<(), FsError> {
        let mut offset = 16u64 * 2048;
        let mut buffer = [0u8; 2048];

        let mut found_bea = false;
        let mut found_nsr02 = false;
        let mut found_tea = false;

        for _ in 0..16 {
            self.read_bytes(offset, &mut buffer)?;

            if buffer[0] == 0 && buffer[6] == 1 {
                match &buffer[1..6] {
                    b"BEA01" => found_bea = true,
                    b"NSR02" if found_bea => found_nsr02 = true,
                    b"TEA01" if found_nsr02 => {
                        found_tea = true;
                        break;
                    }
                    _ => {}
                }
            }

            offset = offset.checked_add(2048).ok_or(FsError::CorruptFilesystem)?;
        }

        if found_bea && found_nsr02 && found_tea {
            Ok(())
        } else {
            Err(FsError::Unsupported)
        }
    }

    fn find_anchor(&mut self) -> Result<(usize, u32, u32), FsError> {
        for block_size in [512usize, 1024, 2048, 4096] {
            let anchor_offset = 256u64
                .checked_mul(block_size as u64)
                .ok_or(FsError::CorruptFilesystem)?;

            if anchor_offset
                .checked_add(512)
                .ok_or(FsError::CorruptFilesystem)?
                > self.volume_bytes()?
            {
                continue;
            }

            let mut buffer = [0u8; 512];
            self.read_bytes(anchor_offset, &mut buffer)?;

            if validate_tag(&buffer, TAG_AVDP, 256).is_err() {
                continue;
            }

            let length = u32_at(&buffer, 16);
            let location = u32_at(&buffer, 20);

            if length < 512 {
                continue;
            }

            let end = (location as u64)
                .checked_mul(block_size as u64)
                .and_then(|value| value.checked_add(length as u64));

            let volume_bytes = self.volume_bytes()?;
            if match end {
                Some(value) => value > volume_bytes,
                None => true,
            } {
                continue;
            }

            return Ok((block_size, location, length));
        }

        Err(FsError::CorruptFilesystem)
    }

    fn read_vds(&mut self, location: u32, length: u32) -> Result<LongAd, FsError> {
        let block_count = (length as u64)
            .checked_add(self.block_size as u64 - 1)
            .ok_or(FsError::CorruptFilesystem)?
            / self.block_size as u64;

        let mut lvd = [0u8; 512];
        let mut found_lvd = false;
        let mut found_terminator = false;

        for index in 0..block_count {
            let current = (location as u64)
                .checked_add(index)
                .ok_or(FsError::CorruptFilesystem)?;

            if current > u32::MAX as u64 {
                return Err(FsError::CorruptFilesystem);
            }

            let mut buffer = [0u8; MAX_BLOCK_SIZE];
            self.read_logical_block(current as u32, &mut buffer)?;

            let descriptor = &buffer[..512];
            let tag_id = u16_at(descriptor, 0);

            match tag_id {
                TAG_PVD => {
                    validate_tag(descriptor, TAG_PVD, current as u32)?;
                }
                TAG_PARTITION => {
                    validate_tag(descriptor, TAG_PARTITION, current as u32)?;

                    if &descriptor[25..31] != b"+NSR02" || u16_at(descriptor, 20) & 1 == 0 {
                        return Err(FsError::Unsupported);
                    }

                    if self.partition_count >= MAX_PARTITIONS {
                        return Err(FsError::Unsupported);
                    }

                    self.partitions[self.partition_count] = PartitionInfo {
                        number: u16_at(descriptor, 22),
                        start: u32_at(descriptor, 188),
                        length: u32_at(descriptor, 192),
                    };

                    self.partition_count += 1;
                }
                TAG_LVD => {
                    validate_tag(descriptor, TAG_LVD, current as u32)?;

                    if u32_at(descriptor, 212) as usize != self.block_size {
                        return Err(FsError::Unsupported);
                    }

                    // The domain identifier must identify OSTA UDF.
                    let domain = &descriptor[217..240];
                    let domain_id = b"*OSTA UDF Compliant";

                    if !domain.starts_with(domain_id)
                        || domain[domain_id.len()..].iter().any(|byte| *byte != 0)
                        || u16_at(descriptor, 240) != 0x0102
                    {
                        return Err(FsError::Unsupported);
                    }

                    lvd.copy_from_slice(descriptor);
                    found_lvd = true;
                }
                TAG_TERMINATING => {
                    validate_tag(descriptor, TAG_TERMINATING, current as u32)?;
                    found_terminator = true;
                    break;
                }
                TAG_VDP => return Err(FsError::Unsupported),
                TAG_IUVD | TAG_USD | TAG_LVID => {
                    validate_tag(descriptor, tag_id, current as u32)?;
                }
                _ => return Err(FsError::Unsupported),
            }
        }

        if !found_lvd || !found_terminator {
            return Err(FsError::CorruptFilesystem);
        }

        let map_length = u32_at(&lvd, 264) as usize;
        let map_count = u32_at(&lvd, 268) as usize;

        if map_length > 72 || map_count > MAX_MAPS {
            return Err(FsError::Unsupported);
        }

        let mut offset = 440usize;
        let map_end = offset
            .checked_add(map_length)
            .ok_or(FsError::CorruptFilesystem)?;

        if map_end > 512 {
            return Err(FsError::CorruptFilesystem);
        }

        for _ in 0..map_count {
            if offset + 2 > map_end {
                return Err(FsError::CorruptFilesystem);
            }

            let map_type = lvd[offset];
            let map_size = lvd[offset + 1] as usize;

            if map_size < 2 || offset + map_size > map_end {
                return Err(FsError::CorruptFilesystem);
            }

            // Initial implementation supports only Type 1 partition maps.
            if map_type != 1 || map_size != 6 {
                return Err(FsError::Unsupported);
            }

            self.maps[self.map_count] = u16_at(&lvd, offset + 4);
            self.map_count += 1;
            offset += map_size;
        }

        if offset != map_end || self.map_count != map_count {
            return Err(FsError::CorruptFilesystem);
        }

        LongAd::parse(&lvd[248..264])
    }
    fn partition_for_ref(&self, partition_ref: u16) -> Result<PartitionInfo, FsError> {
        let map = self
            .maps
            .get(partition_ref as usize)
            .filter(|_| (partition_ref as usize) < self.map_count)
            .ok_or(FsError::Unsupported)?;

        self.partitions[..self.partition_count]
            .iter()
            .find(|partition| partition.number == *map)
            .copied()
            .ok_or(FsError::CorruptFilesystem)
    }

    fn read_fsd(&mut self, location: LongAd) -> Result<LongAd, FsError> {
        if location.extent_type() != 0 || location.length() < 512 {
            return Err(FsError::Unsupported);
        }

        let partition = self.partition_for_ref(location.partition_ref)?;
        if location.logical_block >= partition.length {
            return Err(FsError::CorruptFilesystem);
        }

        let absolute = partition
            .start
            .checked_add(location.logical_block)
            .ok_or(FsError::CorruptFilesystem)?;

        let mut buffer = [0u8; MAX_BLOCK_SIZE];
        self.read_logical_block(absolute, &mut buffer)?;

        validate_tag(&buffer[..self.block_size], TAG_FSD, location.logical_block)?;

        LongAd::parse(&buffer[400..416])
    }

    fn read_icb(&mut self, location: LongAd) -> Result<Node, FsError> {
        if location.extent_type() != 0 || location.length() < 176 {
            return Err(FsError::Unsupported);
        }

        let partition = self.partition_for_ref(location.partition_ref)?;

        if location.logical_block >= partition.length {
            return Err(FsError::CorruptFilesystem);
        }

        let absolute_block = partition
            .start
            .checked_add(location.logical_block)
            .ok_or(FsError::CorruptFilesystem)?;

        let partition_end = (partition.start as u64)
            .checked_add(partition.length as u64)
            .ok_or(FsError::CorruptFilesystem)?;

        if absolute_block as u64 >= partition_end {
            return Err(FsError::CorruptFilesystem);
        }

        let mut buffer = [0u8; MAX_BLOCK_SIZE];
        self.read_logical_block(absolute_block, &mut buffer)?;

        let descriptor = &buffer[..self.block_size];

        validate_tag(descriptor, TAG_FILE_ENTRY, location.logical_block)?;

        let file_type = descriptor[27];
        let is_directory = match file_type {
            4 => true,
            5 => false,
            _ => return Err(FsError::Unsupported),
        };

        let information_length = u64::from_le_bytes([
            descriptor[56],
            descriptor[57],
            descriptor[58],
            descriptor[59],
            descriptor[60],
            descriptor[61],
            descriptor[62],
            descriptor[63],
        ]);

        let allocation_type = (u16_at(descriptor, 34) & 0x0007) as u8;

        if allocation_type > 3 || allocation_type == 2 {
            return Err(FsError::Unsupported);
        }

        let extended_attribute_length = u32_at(descriptor, 168) as usize;
        let allocation_length = u32_at(descriptor, 172) as usize;

        let allocation_offset = 176usize
            .checked_add(extended_attribute_length)
            .ok_or(FsError::CorruptFilesystem)?;

        let allocation_end = allocation_offset
            .checked_add(allocation_length)
            .ok_or(FsError::CorruptFilesystem)?;

        if allocation_end > self.block_size {
            return Err(FsError::CorruptFilesystem);
        }

        match allocation_type {
            0 if allocation_length % 8 != 0 => {
                return Err(FsError::CorruptFilesystem);
            }
            1 if allocation_length % 16 != 0 => {
                return Err(FsError::CorruptFilesystem);
            }
            _ => {}
        }

        if allocation_type == 3 && (allocation_length as u64) < information_length {
            return Err(FsError::CorruptFilesystem);
        }

        Ok(Node {
            icb: location,
            size: information_length,
            is_directory,
            allocation_type,
            allocation_offset,
            allocation_length,
        })
    }

    fn read_node_data(
        &mut self,
        node: Node,
        offset: u64,
        output: &mut [u8],
    ) -> Result<usize, FsError> {
        if output.is_empty() || offset >= node.size {
            return Ok(0);
        }

        let requested = output
            .len()
            .min(usize::try_from(node.size - offset).unwrap_or(usize::MAX));

        if node.allocation_type == 3 {
            if offset > usize::MAX as u64 {
                return Err(FsError::CorruptFilesystem);
            }

            let partition = self.partition_for_ref(node.icb.partition_ref)?;
            let absolute_block = partition
                .start
                .checked_add(node.icb.logical_block)
                .ok_or(FsError::CorruptFilesystem)?;

            let mut block = [0u8; MAX_BLOCK_SIZE];
            self.read_logical_block(absolute_block, &mut block)?;

            let start = node
                .allocation_offset
                .checked_add(offset as usize)
                .ok_or(FsError::CorruptFilesystem)?;
            let end = start
                .checked_add(requested)
                .ok_or(FsError::CorruptFilesystem)?;

            if end > node.allocation_offset + node.allocation_length || end > self.block_size {
                return Err(FsError::CorruptFilesystem);
            }

            output[..requested].copy_from_slice(&block[start..end]);
            return Ok(requested);
        }

        let partition = self.partition_for_ref(node.icb.partition_ref)?;
        let absolute_block = partition
            .start
            .checked_add(node.icb.logical_block)
            .ok_or(FsError::CorruptFilesystem)?;

        let mut block = [0u8; MAX_BLOCK_SIZE];
        self.read_logical_block(absolute_block, &mut block)?;

        validate_tag(
            &block[..self.block_size],
            TAG_FILE_ENTRY,
            node.icb.logical_block,
        )?;

        let allocation_end = node
            .allocation_offset
            .checked_add(node.allocation_length)
            .ok_or(FsError::CorruptFilesystem)?;

        if allocation_end > self.block_size {
            return Err(FsError::CorruptFilesystem);
        }

        let descriptor_size = match node.allocation_type {
            0 => 8usize,
            1 => 16usize,
            _ => return Err(FsError::Unsupported),
        };

        if node.allocation_length % descriptor_size != 0 {
            return Err(FsError::CorruptFilesystem);
        }

        let request_end = offset
            .checked_add(requested as u64)
            .ok_or(FsError::CorruptFilesystem)?;

        let mut file_position = 0u64;
        let mut copied = 0usize;

        for descriptor_offset in (node.allocation_offset..allocation_end).step_by(descriptor_size) {
            let descriptor = &block[descriptor_offset..descriptor_offset + descriptor_size];

            let (extent_length, logical_block, partition_ref) = if node.allocation_type == 0 {
                (
                    u32_at(descriptor, 0),
                    u32_at(descriptor, 4),
                    node.icb.partition_ref,
                )
            } else {
                let ad = LongAd::parse(descriptor)?;
                (ad.extent_length, ad.logical_block, ad.partition_ref)
            };

            let extent_type = (extent_length >> 30) as u8;
            let length = (extent_length & 0x3fff_ffff) as u64;

            if extent_type == 3 {
                return Err(FsError::Unsupported);
            }

            if length == 0 {
                continue;
            }

            let extent_partition = self.partition_for_ref(partition_ref)?;
            let extent_blocks = length
                .checked_add(self.block_size as u64 - 1)
                .ok_or(FsError::CorruptFilesystem)?
                / self.block_size as u64;

            let extent_end_block = (logical_block as u64)
                .checked_add(extent_blocks)
                .ok_or(FsError::CorruptFilesystem)?;

            if extent_end_block > extent_partition.length as u64 {
                return Err(FsError::CorruptFilesystem);
            }

            let file_end = file_position
                .checked_add(length)
                .ok_or(FsError::CorruptFilesystem)?;

            let overlap_start = offset.max(file_position);
            let overlap_end = request_end.min(file_end);

            if overlap_start < overlap_end {
                let amount = usize::try_from(overlap_end - overlap_start)
                    .map_err(|_| FsError::CorruptFilesystem)?;

                let destination_start = usize::try_from(overlap_start - offset)
                    .map_err(|_| FsError::CorruptFilesystem)?;

                let destination_end = destination_start
                    .checked_add(amount)
                    .ok_or(FsError::CorruptFilesystem)?;

                let extent_offset = overlap_start - file_position;

                match extent_type {
                    0 => {
                        let physical_block = (extent_partition.start as u64)
                            .checked_add(logical_block as u64)
                            .ok_or(FsError::CorruptFilesystem)?;

                        let physical_offset = physical_block
                            .checked_mul(self.block_size as u64)
                            .and_then(|value| value.checked_add(extent_offset))
                            .ok_or(FsError::CorruptFilesystem)?;

                        self.read_bytes(
                            physical_offset,
                            &mut output[destination_start..destination_end],
                        )?;
                    }
                    1 | 2 => {
                        output[destination_start..destination_end].fill(0);
                    }
                    _ => return Err(FsError::Unsupported),
                }

                copied = copied
                    .checked_add(amount)
                    .ok_or(FsError::CorruptFilesystem)?;
            }

            file_position = file_end;
        }

        if file_position < node.size || copied != requested {
            return Err(FsError::CorruptFilesystem);
        }

        Ok(requested)
    }

    fn node_partition_block_at(
        &mut self,
        node: Node,
        file_offset: u64,
    ) -> Result<(u16, u32, usize), FsError> {
        if file_offset >= node.size {
            return Err(FsError::CorruptFilesystem);
        }

        if node.allocation_type == 3 {
            let byte_offset = node
                .allocation_offset
                .checked_add(usize::try_from(file_offset).map_err(|_| FsError::CorruptFilesystem)?)
                .ok_or(FsError::CorruptFilesystem)?;

            if byte_offset >= self.block_size {
                return Err(FsError::CorruptFilesystem);
            }

            return Ok((node.icb.partition_ref, node.icb.logical_block, byte_offset));
        }

        let partition = self.partition_for_ref(node.icb.partition_ref)?;
        let absolute_block = partition
            .start
            .checked_add(node.icb.logical_block)
            .ok_or(FsError::CorruptFilesystem)?;

        let mut block = [0u8; MAX_BLOCK_SIZE];
        self.read_logical_block(absolute_block, &mut block)?;

        validate_tag(
            &block[..self.block_size],
            TAG_FILE_ENTRY,
            node.icb.logical_block,
        )?;

        let allocation_end = node
            .allocation_offset
            .checked_add(node.allocation_length)
            .ok_or(FsError::CorruptFilesystem)?;

        if allocation_end > self.block_size {
            return Err(FsError::CorruptFilesystem);
        }

        let descriptor_size = match node.allocation_type {
            0 => 8usize,
            1 => 16usize,
            _ => return Err(FsError::Unsupported),
        };

        if node.allocation_length % descriptor_size != 0 {
            return Err(FsError::CorruptFilesystem);
        }

        let mut position = 0u64;

        for descriptor_offset in (node.allocation_offset..allocation_end).step_by(descriptor_size) {
            let descriptor = &block[descriptor_offset..descriptor_offset + descriptor_size];

            let (extent_length, logical_block, partition_ref) = if node.allocation_type == 0 {
                (
                    u32_at(descriptor, 0),
                    u32_at(descriptor, 4),
                    node.icb.partition_ref,
                )
            } else {
                let ad = LongAd::parse(descriptor)?;
                (ad.extent_length, ad.logical_block, ad.partition_ref)
            };

            let extent_type = (extent_length >> 30) as u8;
            let length = (extent_length & 0x3fff_ffff) as u64;

            if extent_type == 3 {
                return Err(FsError::Unsupported);
            }

            let extent_end = position
                .checked_add(length)
                .ok_or(FsError::CorruptFilesystem)?;

            if file_offset >= position && file_offset < extent_end {
                if extent_type != 0 || length == 0 {
                    return Err(FsError::CorruptFilesystem);
                }

                let relative = file_offset - position;
                let block_delta = relative / self.block_size as u64;
                let byte_offset = (relative % self.block_size as u64) as usize;

                let logical = (logical_block as u64)
                    .checked_add(block_delta)
                    .ok_or(FsError::CorruptFilesystem)?;

                let extent_partition = self.partition_for_ref(partition_ref)?;

                if logical >= extent_partition.length as u64 || logical > u32::MAX as u64 {
                    return Err(FsError::CorruptFilesystem);
                }

                return Ok((partition_ref, logical as u32, byte_offset));
            }

            position = extent_end;
        }

        Err(FsError::CorruptFilesystem)
    }

    fn read_fid(&mut self, directory: Node, offset: u64) -> Result<Fid, FsError> {
        if !directory.is_directory {
            return Err(FsError::NotDirectory);
        }

        let mut record = [0u8; 1024];

        let header_read = self.read_node_data(directory, offset, &mut record[..38])?;

        if header_read != 38 {
            return Err(FsError::CorruptFilesystem);
        }

        if u16_at(&record, 0) != TAG_FID {
            return Err(FsError::CorruptFilesystem);
        }

        let characteristics = record[18];
        let identifier_length = record[19] as usize;
        let implementation_length = u16_at(&record, 36) as usize;

        if implementation_length > 512 {
            return Err(FsError::Unsupported);
        }

        let unaligned_length = 38usize
            .checked_add(implementation_length)
            .and_then(|value| value.checked_add(identifier_length))
            .ok_or(FsError::CorruptFilesystem)?;

        let record_length = unaligned_length
            .checked_add(3)
            .ok_or(FsError::CorruptFilesystem)?
            & !3;

        if record_length > record.len()
            || record_length as u64 > directory.size.saturating_sub(offset)
        {
            return Err(FsError::CorruptFilesystem);
        }

        let total_read = self.read_node_data(directory, offset, &mut record[..record_length])?;

        if total_read != record_length {
            return Err(FsError::CorruptFilesystem);
        }

        let (_partition_ref, logical_block, block_offset) =
            self.node_partition_block_at(directory, offset)?;

        let record_end = block_offset
            .checked_add(record_length)
            .ok_or(FsError::CorruptFilesystem)?;

        if record_end > self.block_size {
            return Err(FsError::Unsupported);
        }

        validate_tag(&record[..record_length], TAG_FID, logical_block)?;

        let icb = LongAd::parse(&record[20..36])?;

        let name_start = 38 + implementation_length;
        let name_end = name_start + identifier_length;

        let mut name = [0u8; MAX_NAME_BYTES];

        let name_len = if identifier_length == 0 {
            if characteristics & 0x08 == 0 {
                return Err(FsError::CorruptFilesystem);
            }
            0
        } else {
            decode_cs0(&record[name_start..name_end], &mut name)?
        };

        Ok(Fid {
            characteristics,
            icb,
            name,
            name_len,
            record_len: record_length,
        })
    }

    fn read_directory_record(
        &mut self,
        directory: Node,
        offset: u64,
    ) -> Result<Option<Fid>, FsError> {
        if !directory.is_directory {
            return Err(FsError::NotDirectory);
        }

        if offset >= directory.size {
            return Ok(None);
        }

        let mut tag = [0u8; 2];
        let count = self.read_node_data(directory, offset, &mut tag)?;

        if count != 2 {
            return Err(FsError::CorruptFilesystem);
        }

        if tag == [0, 0] {
            return Ok(None);
        }

        self.read_fid(directory, offset).map(Some)
    }

    fn next_directory_offset(&self, offset: u64) -> Result<u64, FsError> {
        let block_size = self.block_size as u64;

        (offset / block_size)
            .checked_add(1)
            .and_then(|value| value.checked_mul(block_size))
            .ok_or(FsError::CorruptFilesystem)
    }

    fn find_child(&mut self, directory: Node, name: &[u8]) -> Result<LongAd, FsError> {
        if !directory.is_directory {
            return Err(FsError::NotDirectory);
        }

        let mut offset = 0u64;

        while offset < directory.size {
            match self.read_directory_record(directory, offset)? {
                Some(fid) => {
                    let next = offset
                        .checked_add(fid.record_len as u64)
                        .ok_or(FsError::CorruptFilesystem)?;

                    let visible =
                        fid.characteristics & 0x04 == 0 && fid.characteristics & 0x08 == 0;

                    if visible && fid.name_len == name.len() && &fid.name[..fid.name_len] == name {
                        return Ok(fid.icb);
                    }

                    offset = next;
                }
                None => {
                    offset = self.next_directory_offset(offset)?;
                }
            }
        }

        Err(FsError::NotFound)
    }

    fn find_parent(&mut self, directory: Node) -> Result<LongAd, FsError> {
        if directory.icb.logical_block == self.root.logical_block
            && directory.icb.partition_ref == self.root.partition_ref
        {
            return Ok(self.root);
        }

        let mut offset = 0u64;

        while offset < directory.size {
            match self.read_directory_record(directory, offset)? {
                Some(fid) => {
                    let next = offset
                        .checked_add(fid.record_len as u64)
                        .ok_or(FsError::CorruptFilesystem)?;

                    if fid.characteristics & 0x08 != 0 {
                        return Ok(fid.icb);
                    }

                    offset = next;
                }
                None => {
                    offset = self.next_directory_offset(offset)?;
                }
            }
        }

        Err(FsError::CorruptFilesystem)
    }

    fn resolve_path(&mut self, path: &str) -> Result<Node, FsError> {
        let mut current = self.read_icb(self.root)?;

        for component in path.split('/') {
            if component.is_empty() || component == "." {
                continue;
            }

            if component == ".." {
                let parent = self.find_parent(current)?;
                current = self.read_icb(parent)?;
                continue;
            }

            if !current.is_directory {
                return Err(FsError::NotDirectory);
            }

            let child = self.find_child(current, component.as_bytes())?;
            current = self.read_icb(child)?;
        }

        Ok(current)
    }

    fn directory_entry_at(
        &mut self,
        directory: Node,
        requested_index: u32,
        entry: &mut DirectoryEntry,
    ) -> Result<bool, FsError> {
        if !directory.is_directory {
            return Err(FsError::NotDirectory);
        }

        let mut offset = 0u64;
        let mut visible_index = 0u32;

        while offset < directory.size {
            match self.read_directory_record(directory, offset)? {
                Some(fid) => {
                    let next = offset
                        .checked_add(fid.record_len as u64)
                        .ok_or(FsError::CorruptFilesystem)?;

                    let visible =
                        fid.characteristics & 0x04 == 0 && fid.characteristics & 0x08 == 0;

                    if visible {
                        if visible_index == requested_index {
                            let child = self.read_icb(fid.icb)?;

                            entry.name.fill(0);
                            entry.name[..fid.name_len].copy_from_slice(&fid.name[..fid.name_len]);
                            entry.name_len = fid.name_len as u16;
                            entry.kind = if child.is_directory {
                                NodeKind::Directory
                            } else {
                                NodeKind::File
                            };
                            entry.size = child.size;

                            return Ok(true);
                        }

                        visible_index = visible_index
                            .checked_add(1)
                            .ok_or(FsError::CorruptFilesystem)?;
                    }

                    offset = next;
                }
                None => {
                    offset = self.next_directory_offset(offset)?;
                }
            }
        }

        Ok(false)
    }
}

impl<'a, D: BlockDevice> FileSystem for Udf<'a, D> {
    fn filesystem_type(&self) -> &'static str {
        "UDF 1.02"
    }

    fn stat(&mut self, path: &str, metadata: &mut Metadata) -> Result<(), FsError> {
        let node = self.resolve_path(path)?;

        metadata.kind = if node.is_directory {
            NodeKind::Directory
        } else {
            NodeKind::File
        };
        metadata.size = node.size;
        metadata.read_only = true;

        Ok(())
    }

    fn read(&mut self, path: &str, offset: u64, buffer: &mut [u8]) -> Result<usize, FsError> {
        let node = self.resolve_path(path)?;

        if node.is_directory {
            return Err(FsError::IsDirectory);
        }

        self.read_node_data(node, offset, buffer)
    }

    fn read_dir(
        &mut self,
        path: &str,
        index: u32,
        entry: &mut DirectoryEntry,
    ) -> Result<bool, FsError> {
        let directory = self.resolve_path(path)?;
        self.directory_entry_at(directory, index, entry)
    }
}

fn decode_cs0(input: &[u8], output: &mut [u8]) -> Result<usize, FsError> {
    if input.is_empty() {
        return Err(FsError::CorruptFilesystem);
    }

    let compression = input[0];
    let mut written = 0usize;

    match compression {
        8 => {
            for byte in &input[1..] {
                if *byte == 0 {
                    return Err(FsError::CorruptFilesystem);
                }

                written = append_utf8(*byte as u32, output, written)?;
            }
        }
        16 => {
            let encoded = &input[1..];

            if encoded.len() % 2 != 0 {
                return Err(FsError::CorruptFilesystem);
            }

            let mut index = 0usize;

            while index < encoded.len() {
                let first = u16::from_be_bytes([encoded[index], encoded[index + 1]]);
                index += 2;

                let codepoint = if (0xD800..=0xDBFF).contains(&first) {
                    if index + 1 >= encoded.len() {
                        return Err(FsError::CorruptFilesystem);
                    }

                    let second = u16::from_be_bytes([encoded[index], encoded[index + 1]]);
                    index += 2;

                    if !(0xDC00..=0xDFFF).contains(&second) {
                        return Err(FsError::CorruptFilesystem);
                    }

                    0x10000 + (((first as u32 - 0xD800) << 10) | (second as u32 - 0xDC00))
                } else if (0xDC00..=0xDFFF).contains(&first) {
                    return Err(FsError::CorruptFilesystem);
                } else {
                    first as u32
                };

                if codepoint == 0 {
                    return Err(FsError::CorruptFilesystem);
                }

                written = append_utf8(codepoint, output, written)?;
            }
        }
        _ => return Err(FsError::Unsupported),
    }

    Ok(written)
}

fn append_utf8(codepoint: u32, output: &mut [u8], offset: usize) -> Result<usize, FsError> {
    let mut bytes = [0u8; 4];

    let length = match codepoint {
        0x0001..=0x007F => {
            bytes[0] = codepoint as u8;
            1
        }
        0x0080..=0x07FF => {
            bytes[0] = 0xC0 | (codepoint >> 6) as u8;
            bytes[1] = 0x80 | (codepoint & 0x3F) as u8;
            2
        }
        0x0800..=0xFFFF => {
            bytes[0] = 0xE0 | (codepoint >> 12) as u8;
            bytes[1] = 0x80 | ((codepoint >> 6) & 0x3F) as u8;
            bytes[2] = 0x80 | (codepoint & 0x3F) as u8;
            3
        }
        0x10000..=0x10FFFF => {
            bytes[0] = 0xF0 | (codepoint >> 18) as u8;
            bytes[1] = 0x80 | ((codepoint >> 12) & 0x3F) as u8;
            bytes[2] = 0x80 | ((codepoint >> 6) & 0x3F) as u8;
            bytes[3] = 0x80 | (codepoint & 0x3F) as u8;
            4
        }
        _ => return Err(FsError::CorruptFilesystem),
    };

    let end = offset
        .checked_add(length)
        .ok_or(FsError::CorruptFilesystem)?;

    if end > output.len() {
        return Err(FsError::Unsupported);
    }

    output[offset..end].copy_from_slice(&bytes[..length]);
    Ok(end)
}

fn map_block_error(error: BlockError) -> FsError {
    match error {
        BlockError::OutOfRange => FsError::CorruptFilesystem,
        BlockError::DeviceFailure => FsError::IoError,
    }
}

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

fn validate_tag(descriptor: &[u8], expected: u16, location: u32) -> Result<(), FsError> {
    if descriptor.len() < 16
        || u16_at(descriptor, 0) != expected
        || !matches!(u16_at(descriptor, 2), 2 | 3)
        || descriptor[5] != 0
        || u32_at(descriptor, 12) != location
    {
        return Err(FsError::CorruptFilesystem);
    }

    let mut checksum = 0u8;
    for (index, byte) in descriptor[..16].iter().enumerate() {
        if index != 4 {
            checksum = checksum.wrapping_add(*byte);
        }
    }

    if checksum != descriptor[4] {
        return Err(FsError::CorruptFilesystem);
    }

    let crc_length = u16_at(descriptor, 10) as usize;
    if crc_length > descriptor.len() - 16 {
        return Err(FsError::CorruptFilesystem);
    }

    if crc_length != 0 {
        let computed = crc16(&descriptor[16..16 + crc_length]);
        if computed != u16_at(descriptor, 8) {
            return Err(FsError::CorruptFilesystem);
        }
    }

    Ok(())
}

fn crc16(data: &[u8]) -> u16 {
    let mut crc = 0u16;

    for byte in data {
        crc ^= (*byte as u16) << 8;

        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }

    crc
}
