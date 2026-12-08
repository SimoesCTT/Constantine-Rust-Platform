pub struct LfnState {
    units: [u16; 260],
    checksum: u8,
    total_entries: u8,
    expected_sequence: u8,
    active: bool,
}

impl LfnState {
    pub const fn new() -> Self {
        Self {
            units: [0xFFFF; 260],
            checksum: 0,
            total_entries: 0,
            expected_sequence: 0,
            active: false,
        }
    }

    pub fn reset(&mut self) {
        self.units = [0xFFFF; 260];
        self.checksum = 0;
        self.total_entries = 0;
        self.expected_sequence = 0;
        self.active = false;
    }

    fn short_checksum(name: &[u8; 11]) -> u8 {
        let mut sum = 0u8;
        for byte in name {
            sum = sum.rotate_right(1).wrapping_add(*byte);
        }
        sum
    }

    pub fn push(&mut self, entry: &[u8; 32]) {
        let sequence = entry[0] & 0x1F;
        let is_last = entry[0] & 0x40 != 0;

        if is_last {
            self.reset();

            if sequence == 0 || sequence > 20 {
                return;
            }

            self.active = true;
            self.total_entries = sequence;
            self.expected_sequence = sequence;
            self.checksum = entry[13];
        }

        if !self.active
            || entry[0] & 0xA0 != 0
            || sequence == 0
            || sequence != self.expected_sequence
            || entry[11] != 0x0F
            || entry[12] != 0
            || u16::from_le_bytes([entry[26], entry[27]]) != 0
            || entry[13] != self.checksum
        {
            self.reset();
            return;
        }

        let offset = (sequence as usize - 1) * 13;
        let positions = [1usize, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30];

        for (index, position) in positions.iter().enumerate() {
            self.units[offset + index] =
                u16::from_le_bytes([entry[*position], entry[*position + 1]]);
        }

        self.expected_sequence = sequence - 1;
    }

    pub fn finish(&mut self, short_name: &[u8; 11], output: &mut [u8; 765]) -> Option<u16> {
        if !self.active
            || self.expected_sequence != 0
            || self.checksum != Self::short_checksum(short_name)
        {
            self.reset();
            return None;
        }

        let count = self.total_entries as usize * 13;
        let mut index = 0usize;
        let mut output_len = 0usize;
        let mut terminated = false;

        while index < count {
            let first = self.units[index];

            if first == 0 {
                terminated = true;
                break;
            }

            if first == 0xFFFF || index >= 255 {
                self.reset();
                return None;
            }

            let codepoint = if (0xD800..=0xDBFF).contains(&first) {
                if index + 1 >= count {
                    self.reset();
                    return None;
                }

                let second = self.units[index + 1];

                if !(0xDC00..=0xDFFF).contains(&second) {
                    self.reset();
                    return None;
                }

                index += 1;

                0x10000 + (((first as u32 - 0xD800) << 10) | (second as u32 - 0xDC00))
            } else if (0xDC00..=0xDFFF).contains(&first) {
                self.reset();
                return None;
            } else {
                first as u32
            };

            let encoded = if codepoint <= 0x7F {
                [codepoint as u8, 0, 0, 0]
            } else if codepoint <= 0x7FF {
                [
                    (0xC0 | (codepoint >> 6)) as u8,
                    (0x80 | (codepoint & 0x3F)) as u8,
                    0,
                    0,
                ]
            } else if codepoint <= 0xFFFF {
                [
                    (0xE0 | (codepoint >> 12)) as u8,
                    (0x80 | ((codepoint >> 6) & 0x3F)) as u8,
                    (0x80 | (codepoint & 0x3F)) as u8,
                    0,
                ]
            } else {
                [
                    (0xF0 | (codepoint >> 18)) as u8,
                    (0x80 | ((codepoint >> 12) & 0x3F)) as u8,
                    (0x80 | ((codepoint >> 6) & 0x3F)) as u8,
                    (0x80 | (codepoint & 0x3F)) as u8,
                ]
            };

            let encoded_len = if codepoint <= 0x7F {
                1
            } else if codepoint <= 0x7FF {
                2
            } else if codepoint <= 0xFFFF {
                3
            } else {
                4
            };

            if output_len + encoded_len > output.len() {
                self.reset();
                return None;
            }

            output[output_len..output_len + encoded_len].copy_from_slice(&encoded[..encoded_len]);

            output_len += encoded_len;
            index += 1;
        }

        if output_len == 0 {
            self.reset();
            return None;
        }

        if terminated {
            for unit in &self.units[index + 1..count] {
                if *unit != 0xFFFF {
                    self.reset();
                    return None;
                }
            }
        }

        let result = output_len as u16;
        self.reset();
        Some(result)
    }
}

#[cfg(test)]
mod tests {
    use super::LfnState;
    use std::string::String;
    use std::vec::Vec;

    const SHORT_NAME: &[u8; 11] = b"LONGNA~1TXT";

    const POSITIONS: [usize; 13] = [1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30];

    fn make_entries(units: &[u16]) -> Vec<[u8; 32]> {
        assert!(!units.is_empty());
        assert!(units.len() <= 255);

        let total = (units.len() + 12) / 13;
        let mut entries = Vec::new();

        for sequence in (1..=total).rev() {
            let mut entry = [0u8; 32];
            entry[0] = sequence as u8;

            if sequence == total {
                entry[0] |= 0x40;
            }

            entry[11] = 0x0F;
            entry[12] = 0;
            entry[13] = LfnState::short_checksum(SHORT_NAME);
            entry[26] = 0;
            entry[27] = 0;

            let offset = (sequence - 1) * 13;

            for (slot, position) in POSITIONS.iter().enumerate() {
                let index = offset + slot;

                let unit = if index < units.len() {
                    units[index]
                } else if index == units.len() {
                    0
                } else {
                    0xFFFF
                };

                entry[*position] = unit as u8;
                entry[*position + 1] = (unit >> 8) as u8;
            }

            entries.push(entry);
        }

        entries
    }

    fn decode_units(units: &[u16]) -> Option<String> {
        let entries = make_entries(units);
        let mut state = LfnState::new();

        for entry in &entries {
            state.push(entry);
        }

        let mut output = [0u8; 765];
        let length = state.finish(SHORT_NAME, &mut output)? as usize;

        String::from_utf8(output[..length].to_vec()).ok()
    }

    fn decode_text(name: &str) -> Option<String> {
        let units: Vec<u16> = name.encode_utf16().collect();
        decode_units(&units)
    }

    #[test]
    fn accepts_valid_long_filename() {
        let name = "Aera Long Filename Read Test.txt";
        assert_eq!(decode_text(name).as_deref(), Some(name));
    }

    #[test]
    fn rejects_invalid_short_name_checksum() {
        let mut entries = make_entries(
            &"A long filename for checksum testing"
                .encode_utf16()
                .collect::<Vec<_>>(),
        );
        entries[0][13] ^= 0x5A;

        let mut state = LfnState::new();
        for entry in &entries {
            state.push(entry);
        }

        let mut output = [0u8; 765];
        assert_eq!(state.finish(SHORT_NAME, &mut output), None);
    }

    #[test]
    fn rejects_invalid_entry_attributes() {
        let mut entries = make_entries(
            &"A filename with invalid attributes"
                .encode_utf16()
                .collect::<Vec<_>>(),
        );
        entries[0][11] = 0x0E;

        let mut state = LfnState::new();
        for entry in &entries {
            state.push(entry);
        }

        let mut output = [0u8; 765];
        assert_eq!(state.finish(SHORT_NAME, &mut output), None);
    }

    #[test]
    fn rejects_reserved_sequence_flags() {
        let mut entries = make_entries(
            &"A filename with reserved flags"
                .encode_utf16()
                .collect::<Vec<_>>(),
        );
        entries[0][0] |= 0x20;

        let mut state = LfnState::new();
        for entry in &entries {
            state.push(entry);
        }

        let mut output = [0u8; 765];
        assert_eq!(state.finish(SHORT_NAME, &mut output), None);
    }

    #[test]
    fn rejects_out_of_order_sequence_numbers() {
        let entries = make_entries(
            &"A filename long enough for two LFN entries"
                .encode_utf16()
                .collect::<Vec<_>>(),
        );
        assert!(entries.len() >= 2);

        let mut state = LfnState::new();

        for entry in entries.iter().rev() {
            state.push(entry);
        }

        let mut output = [0u8; 765];
        assert_eq!(state.finish(SHORT_NAME, &mut output), None);
    }

    #[test]
    fn accepts_maximum_255_utf16_unit_name() {
        let name = "\u{0800}".repeat(255);
        let decoded = decode_text(&name).expect("maximum-length name should decode");

        assert_eq!(decoded, name);
        assert_eq!(decoded.len(), 765);
    }

    #[test]
    fn decodes_valid_surrogate_pair() {
        let name = "A\u{1F600}B";
        assert_eq!(decode_text(name).as_deref(), Some(name));
    }

    #[test]
    fn rejects_unpaired_high_surrogate() {
        assert_eq!(decode_units(&[0xD800]), None);
    }

    #[test]
    fn rejects_unpaired_low_surrogate() {
        assert_eq!(decode_units(&[0xDC00]), None);
    }
}
