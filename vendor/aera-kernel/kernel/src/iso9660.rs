use crate::block::{BlockDevice, BlockError, SECTOR_SIZE};
use crate::gpt::Partition;
use crate::vfs::{DirectoryEntry, FileSystem, FsError, Metadata, NodeKind, MAX_NAME_BYTES};

use hadris_iso::sync::read::IsoReader;
use hadris_iso::sync::{
    Error as IsoError, ErrorKind as IsoErrorKind, Read as IsoRead, Seek as IsoSeek, SeekFrom,
};

type IsoResult<T> = hadris_iso::sync::IoResult<T>;

struct PartitionReader<'a, D: BlockDevice> {
    device: &'a mut D,
    first_lba: u64,
    sector_count: u64,
    byte_length: u64,
    position: u64,
}

impl<'a, D: BlockDevice> PartitionReader<'a, D> {
    fn new(device: &'a mut D, partition: Partition) -> Result<Self, FsError> {
        if partition.first_lba > partition.last_lba || partition.last_lba >= device.sector_count() {
            return Err(FsError::CorruptFilesystem);
        }

        let sector_count = partition
            .last_lba
            .checked_sub(partition.first_lba)
            .and_then(|count| count.checked_add(1))
            .ok_or(FsError::CorruptFilesystem)?;

        let byte_length = sector_count
            .checked_mul(SECTOR_SIZE as u64)
            .ok_or(FsError::CorruptFilesystem)?;

        Ok(Self {
            device,
            first_lba: partition.first_lba,
            sector_count,
            byte_length,
            position: 0,
        })
    }

    fn io_error(error: BlockError) -> IsoError {
        match error {
            BlockError::OutOfRange => IsoError::from_kind(IsoErrorKind::UnexpectedEof),
            BlockError::DeviceFailure => IsoError::from_kind(IsoErrorKind::Other),
        }
    }
}

impl<D: BlockDevice> IsoRead for PartitionReader<'_, D> {
    type Error = IsoErrorKind;

    fn read(&mut self, output: &mut [u8]) -> IsoResult<usize> {
        if output.is_empty() || self.position >= self.byte_length {
            return Ok(0);
        }

        let wanted = output
            .len()
            .min((self.byte_length - self.position) as usize);

        let mut written = 0;
        let mut sector = [0u8; SECTOR_SIZE];

        while written < wanted {
            let sector_index = self.position / SECTOR_SIZE as u64;
            if sector_index >= self.sector_count {
                break;
            }

            let sector_offset = (self.position % SECTOR_SIZE as u64) as usize;
            let lba = self
                .first_lba
                .checked_add(sector_index)
                .ok_or_else(|| IsoError::from_kind(IsoErrorKind::InvalidInput))?;

            self.device
                .read_sector(lba, &mut sector)
                .map_err(Self::io_error)?;

            let amount = (SECTOR_SIZE - sector_offset).min(wanted - written);

            output[written..written + amount]
                .copy_from_slice(&sector[sector_offset..sector_offset + amount]);

            self.position = self
                .position
                .checked_add(amount as u64)
                .ok_or_else(|| IsoError::from_kind(IsoErrorKind::InvalidInput))?;

            written += amount;
        }

        Ok(written)
    }
}

impl<D: BlockDevice> IsoSeek for PartitionReader<'_, D> {
    type Error = IsoErrorKind;

    fn seek(&mut self, from: SeekFrom) -> IsoResult<u64> {
        let target = match from {
            SeekFrom::Start(position) => position as i128,
            SeekFrom::Current(offset) => self.position as i128 + offset as i128,
            SeekFrom::End(offset) => self.byte_length as i128 + offset as i128,
        };

        if target < 0 {
            return Err(IsoError::from_kind(IsoErrorKind::InvalidInput));
        }

        if target > self.byte_length as i128 {
            return Err(IsoError::from_kind(IsoErrorKind::UnexpectedEof));
        }

        self.position = target as u64;
        Ok(self.position)
    }
}

/// Read-only ISO 9660 filesystem using Hadris' allocation-free reader.
///
/// The block device is borrowed for the lifetime of this mount.
pub struct Iso9660<'a, D: BlockDevice> {
    reader: IsoReader<PartitionReader<'a, D>>,
}

impl<'a, D: BlockDevice> Iso9660<'a, D> {
    pub fn mount(device: &'a mut D, partition: Partition) -> Result<Self, FsError> {
        let source = PartitionReader::new(device, partition)?;

        let reader = IsoReader::open(source).map_err(map_iso_error)?;

        Ok(Self { reader })
    }
}

fn map_iso_error(error: IsoError) -> FsError {
    match error.kind() {
        IsoErrorKind::InvalidInput => FsError::InvalidPath,
        IsoErrorKind::UnexpectedEof => FsError::CorruptFilesystem,
        IsoErrorKind::Other => FsError::IoError,
        _ => FsError::CorruptFilesystem,
    }
}

fn is_root_path(path: &str) -> bool {
    path.is_empty() || path.chars().all(|character| character == '/')
}

impl<D: BlockDevice> FileSystem for Iso9660<'_, D> {
    fn filesystem_type(&self) -> &'static str {
        "iso9660"
    }

    fn stat(&mut self, path: &str, metadata: &mut Metadata) -> Result<(), FsError> {
        if is_root_path(path) {
            metadata.kind = NodeKind::Directory;
            metadata.size = self.reader.preferred_root().size() as u64;
            metadata.read_only = true;
            return Ok(());
        }

        let item = self
            .reader
            .find_path(path)
            .map_err(map_iso_error)?
            .ok_or(FsError::NotFound)?;

        metadata.kind = if item.is_directory() {
            NodeKind::Directory
        } else {
            NodeKind::File
        };
        metadata.size = item.total_size();
        metadata.read_only = true;

        Ok(())
    }

    fn read(&mut self, path: &str, offset: u64, buffer: &mut [u8]) -> Result<usize, FsError> {
        if is_root_path(path) {
            return Err(FsError::IsDirectory);
        }

        let item = self
            .reader
            .find_path(path)
            .map_err(map_iso_error)?
            .ok_or(FsError::NotFound)?;

        if item.is_directory() {
            return Err(FsError::IsDirectory);
        }

        if buffer.is_empty() || offset >= item.total_size() {
            return Ok(0);
        }

        let mut file = self.reader.open_file(&item).map_err(map_iso_error)?;

        let mut remaining = offset;
        let mut scratch = [0u8; SECTOR_SIZE];

        while remaining != 0 {
            let amount = remaining.min(scratch.len() as u64) as usize;
            let skipped = file
                .read_chunk(&mut scratch[..amount])
                .map_err(map_iso_error)?;

            if skipped == 0 {
                return Ok(0);
            }

            remaining -= skipped as u64;
        }

        file.read_chunk(buffer).map_err(map_iso_error)
    }

    fn read_dir(
        &mut self,
        path: &str,
        index: u32,
        output: &mut DirectoryEntry,
    ) -> Result<bool, FsError> {
        if !is_root_path(path) {
            let item = self
                .reader
                .find_path(path)
                .map_err(map_iso_error)?
                .ok_or(FsError::NotFound)?;

            if !item.is_directory() {
                return Err(FsError::NotDirectory);
            }

            // Hadris' allocation-free public directory iterator currently
            // supports opening an ISO root, not arbitrary child directories.
            return Err(FsError::Unsupported);
        }

        let root = self.reader.preferred_root();
        let mut directory = self.reader.open_dir(root);
        let mut current_index = 0u32;

        for result in directory.by_ref() {
            let item = result.map_err(map_iso_error)?;

            if item.name().matches(".") || item.name().matches("..") {
                continue;
            }

            if current_index != index {
                current_index = current_index
                    .checked_add(1)
                    .ok_or(FsError::CorruptFilesystem)?;
                continue;
            }

            let decoded_name = item
                .name()
                .decode_into(&mut output.name)
                .map_err(|_| FsError::Unsupported)?;

            let name_length = decoded_name.len();
            if name_length > MAX_NAME_BYTES || name_length > u16::MAX as usize {
                return Err(FsError::Unsupported);
            }

            output.name_len = name_length as u16;
            output.kind = if item.is_directory() {
                NodeKind::Directory
            } else {
                NodeKind::File
            };
            output.size = item.total_size();

            return Ok(true);
        }

        Ok(false)
    }
}
