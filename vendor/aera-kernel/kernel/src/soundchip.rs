#![no_std]

pub struct Ay38910 {
    pub regs: [u8; 16],
    pub channel_timers: [u32; 3],
    pub output: [i16; 3],
}

impl Ay38910 {
    pub const fn new() -> Self {
        Self {
            regs: [0; 16],
            channel_timers: [0; 3],
            output: [0; 3],
        }
    }

    pub fn write_reg(&mut self, reg: usize, val: u8) {
        if reg < 16 { self.regs[reg] = val; }
    }

    pub fn tick(&mut self) {
        // Generate a square wave on channel 0
        let freq = (self.regs[0] as u32) | ((self.regs[1] as u32 & 0x0F) << 8);
        let period = if freq == 0 { 1 } else { freq };

        self.channel_timers[0] += 1;
        if self.channel_timers[0] >= period {
            self.channel_timers[0] = 0;
            self.output[0] = if self.output[0] == 0 { 1000 } else { 0 };
        }
    }
}

static mut PSG: Ay38910 = Ay38910::new();

pub unsafe fn init() {
    // Set channel 0 frequency (e.g., 440 Hz)
    // Period = 48kHz / 440Hz = ~109
    PSG.write_reg(0, 109);
    PSG.write_reg(1, 0);
    // Enable channel 0 (volume)
    PSG.write_reg(8, 0x0F);
}

pub unsafe fn tick() -> i16 {
    PSG.tick();
    PSG.output[0]
}
