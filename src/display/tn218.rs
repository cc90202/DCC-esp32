//! Original 24 by 24 monochrome glyphs, row-major, most significant bit first.
//! Regenerate with node docs/specs/dcc-a-survey/build-icons.cjs.

/// Bytes per packed monochrome symbol.
pub const BYTES: usize = 24 * 3;
pub(crate) static CATALOG: &[u8; 143 * BYTES] = include_bytes!("tn218.bin");

/// TN-218 railway codes, excluding road vehicles and reserved entries.
#[must_use]
pub fn bitmap(code: u16) -> Option<&'static [u8]> {
    let index = match code {
        0..=127 => code,
        192..=206 => code - 64,
        _ => return None,
    };
    let start = usize::from(index) * BYTES;
    Some(&CATALOG[start..start + BYTES])
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn every_railway_code_has_distinct_ink() {
        let mut seen = std::collections::BTreeSet::new();
        for code in 0..=255 {
            if matches!(code,0..=127|192..=206) {
                let bytes = bitmap(code).unwrap();
                assert!(bytes.iter().any(|b| *b != 0));
                assert!(seen.insert(bytes));
            } else {
                assert!(bitmap(code).is_none());
            }
        }
        assert_eq!(seen.len(), 143);
    }
}
