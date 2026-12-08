#![no_std]

use crate::process::{ProcessControlBlock, ProcessState};

const MAX_PROCESSES: usize = 4;
const CTT_ALPHA_FIXED: u32 = 302;
const CTT_LAYERS: usize = 32;

pub struct CttScheduler {
    pub processes: [Option<ProcessControlBlock>; MAX_PROCESSES],
    pub current_index: usize,
    temporal_layer: usize,
    energy_bound_scaled: u32,
    dissipation_rate_scaled: u32,
}

impl CttScheduler {
    pub const fn new() -> Self {
        Self {
            processes: [None, None, None, None],
            current_index: 0,
            temporal_layer: 0,
            energy_bound_scaled: 10000,
            dissipation_rate_scaled: 302,
        }
    }

    pub fn add_process(&mut self, pcb: ProcessControlBlock) -> bool {
        for slot in self.processes.iter_mut() {
            if slot.is_none() { *slot = Some(pcb); return true; }
        }
        false
    }

    pub fn advance_temporal_layer(&mut self) {
        if self.temporal_layer < CTT_LAYERS {
            self.temporal_layer += 1;
            let decay_factor = 10000_u32 - CTT_ALPHA_FIXED;
            self.energy_bound_scaled = (self.energy_bound_scaled * decay_factor) / 10000;
            self.dissipation_rate_scaled = (self.energy_bound_scaled * CTT_ALPHA_FIXED) / 10000;
        } else {
            self.temporal_layer = 0;
            self.energy_bound_scaled = 10000;
            self.dissipation_rate_scaled = 302;
        }
    }

    pub fn schedule_next(&mut self) -> Option<usize> {
        let start_idx = self.current_index;
        for i in 1..=MAX_PROCESSES {
            let idx = (start_idx + i) % MAX_PROCESSES;
            if let Some(ref pcb) = self.processes[idx] {
                if matches!(pcb.state, ProcessState::Ready | ProcessState::Running) {
                    self.current_index = idx;
                    return Some(idx);
                }
            }
        }
        None
    }

    pub fn get_temporal_layer(&self) -> usize { self.temporal_layer }
    pub fn get_dissipation_rate_scaled(&self) -> u32 { self.dissipation_rate_scaled }
}
