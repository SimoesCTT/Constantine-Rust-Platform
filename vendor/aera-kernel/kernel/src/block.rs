pub const SECTOR_SIZE: usize = 512;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BlockError {
    OutOfRange,
    DeviceFailure,
}

pub trait BlockDevice {
    fn sector_count(&self) -> u64;

    fn read_sector(&mut self, lba: u64, buffer: &mut [u8; SECTOR_SIZE]) -> Result<(), BlockError>;
}
