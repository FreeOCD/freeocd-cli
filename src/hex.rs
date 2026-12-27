// Copyright (c) 2026, FreeOCD
// SPDX-License-Identifier: BSD-3-Clause

//! Intel HEX firmware parsing.
//!
//! Parses an Intel HEX file into a single contiguous binary image plus its
//! start address. Gaps between records are filled with `0xFF` (the erased
//! flash value).

use anyhow::{ensure, Context, Result};
use ihex::Record;

const MAX_IMAGE_SPAN: u64 = 16 * 1024 * 1024;
const ADDRESS_LIMIT: u64 = 1 << 32;

/// A parsed firmware image: a contiguous byte buffer and where it starts.
#[derive(Debug, Clone)]
pub struct Firmware {
    /// Contiguous firmware bytes (gaps filled with `0xFF`).
    pub data: Vec<u8>,
    /// Absolute start address of `data[0]`.
    pub start_address: u64,
    /// Length of `data` in bytes.
    pub size: u64,
}

/// Parse an Intel HEX image with only whitespace after EOF. Later data records win on overlap.
pub fn parse_intel_hex(hex: &str) -> Result<Firmware> {
    let mut min_address: u64 = u64::MAX;
    let mut max_address: u64 = 0;
    visit_data_records(hex, |start, bytes| {
        min_address = min_address.min(start);
        max_address = max_address.max(start + bytes.len() as u64);
        ensure!(
            max_address - min_address <= MAX_IMAGE_SPAN,
            "HEX image span exceeds the {MAX_IMAGE_SPAN}-byte limit"
        );
        Ok(())
    })?;
    ensure!(min_address != u64::MAX, "No data found in HEX file");

    let size = max_address - min_address;
    let mut data =
        vec![0xFF; usize::try_from(size).context("HEX image span does not fit in memory")?];
    visit_data_records(hex, |start, bytes| {
        let offset = usize::try_from(start - min_address)?;
        data[offset..offset + bytes.len()].copy_from_slice(bytes);
        Ok(())
    })?;

    Ok(Firmware {
        data,
        start_address: min_address,
        size,
    })
}

enum AddressBase {
    Linear(u64),
    Segment(u64),
}

fn visit_data_records(hex: &str, mut visit: impl FnMut(u64, &[u8]) -> Result<()>) -> Result<()> {
    let mut base = AddressBase::Linear(0);
    let mut lines = hex.lines();

    while let Some(line) = lines.next() {
        if line.is_empty() {
            continue;
        }
        let record = line
            .parse::<Record>()
            .context("Failed to parse Intel HEX record")?;
        match record {
            Record::Data { offset, value } if !value.is_empty() => match base {
                AddressBase::Linear(base) => {
                    let start = base + u64::from(offset);
                    ensure!(
                        start + value.len() as u64 <= ADDRESS_LIMIT,
                        "HEX data exceeds the 32-bit address space"
                    );
                    visit(start, &value)?;
                }
                AddressBase::Segment(base) => {
                    let before_wrap = (usize::from(u16::MAX - offset) + 1).min(value.len());
                    let (head, tail) = value.split_at(before_wrap);
                    visit(base + u64::from(offset), head)?;
                    if !tail.is_empty() {
                        visit(base, tail)?;
                    }
                }
            },
            // Extended Segment Address: segment base, shifted left by 4.
            Record::ExtendedSegmentAddress(segment) => {
                base = AddressBase::Segment(u64::from(segment) << 4);
            }
            // Extended Linear Address: upper 16 bits of a 32-bit address.
            Record::ExtendedLinearAddress(high) => {
                base = AddressBase::Linear(u64::from(high) << 16);
            }
            Record::EndOfFile => {
                ensure!(
                    lines.all(|line| line.trim().is_empty()),
                    "Unexpected content after Intel HEX EOF record"
                );
                return Ok(());
            }
            Record::Data { .. }
            | Record::StartSegmentAddress { .. }
            | Record::StartLinearAddress(_) => {}
        }
    }

    anyhow::bail!("Missing Intel HEX EOF record")
}

#[cfg(test)]
mod tests {
    use super::*;

    // Classic Intel HEX sample: two 16-byte data records at 0x0100 then EOF.
    const SAMPLE: &str = ":10010000214601360121470136007EFE09D2190140\n\
         :100110002146017E17C20001FF5F16002148011928\n\
         :00000001FF\n";

    /// Two adjacent data records parse into one 32-byte image at 0x0100.
    #[test]
    fn parses_contiguous_image() {
        let fw = parse_intel_hex(SAMPLE).expect("valid hex");
        assert_eq!(fw.start_address, 0x0100);
        assert_eq!(fw.size, 32);
        assert_eq!(fw.data.len(), 32);
        assert_eq!(fw.data[0], 0x21);
        assert_eq!(fw.data[16], 0x21);
    }

    /// A one-byte hole between records is filled with the erased value `0xFF`.
    #[test]
    fn fills_gaps_with_ff() {
        // Two data records with a one-byte gap between them at 0x00..0x02.
        let hex = ":0100000000FF\n:01000200 AA53\n:00000001FF\n".replace(' ', "");
        let fw = parse_intel_hex(&hex).expect("valid hex");
        assert_eq!(fw.start_address, 0x0000);
        assert_eq!(fw.size, 3);
        assert_eq!(fw.data, vec![0x00, 0xFF, 0xAA]);
    }

    /// A HEX file with no data records is rejected.
    #[test]
    fn rejects_empty() {
        assert!(parse_intel_hex(":00000001FF\n").is_err());
    }

    #[test]
    fn rejects_missing_eof_and_bad_checksum() {
        let missing = parse_intel_hex(":01000000AA55\n").unwrap_err();
        assert!(missing.to_string().contains("Missing Intel HEX EOF"));
        let malformed = parse_intel_hex(":01000000AA56\n:00000001FF\n").unwrap_err();
        assert!(format!("{malformed:#}").contains("invalid checksum"));
    }

    #[test]
    fn rejects_non_whitespace_after_eof() {
        for trailing in ["trailing garbage", ":01000000BB44\n:00000001FF\n"] {
            let input = format!(":01000000AA55\n:00000001FF\n{trailing}");
            let error = parse_intel_hex(&input).unwrap_err();
            assert_eq!(
                error.to_string(),
                "Unexpected content after Intel HEX EOF record"
            );
        }
    }

    #[test]
    fn permits_trailing_blank_lines_after_eof() {
        let image = parse_intel_hex(":01000000AA55\r\n:00000001FF\r\n\r\n \t\r\n").unwrap();
        assert_eq!(image.data, [0xAA]);
    }

    #[test]
    fn bounds_sparse_image_span() {
        let error = parse_intel_hex(":01000000AA55\n:020000040100F9\n:01000000AA55\n:00000001FF\n")
            .unwrap_err();
        assert!(error.to_string().contains("HEX image span exceeds"));
    }

    #[test]
    fn bounds_addresses_to_32_bits() {
        let image = parse_intel_hex(":02000004FFFFFC\n:01FFFF00AA57\n:00000001FF\n").unwrap();
        assert_eq!(image.start_address, u64::from(u32::MAX));
        assert_eq!(image.data, [0xAA]);
        let error = parse_intel_hex(":02000004FFFFFC\n:02FFFF00AABB9B\n:00000001FF\n").unwrap_err();
        assert!(error.to_string().contains("32-bit address space"));
    }

    #[test]
    fn segment_data_wraps_at_the_end_of_the_64_kib_offset_range() {
        let image =
            parse_intel_hex(":020000020010EC\n:06FFFC001122334455669A\n:00000001FF\n").unwrap();
        assert_eq!(image.start_address, 0x100);
        assert_eq!(image.size, 0x10000);
        assert_eq!(&image.data[..2], &[0x55, 0x66]);
        assert!(image.data[2..0xFFFC].iter().all(|&byte| byte == 0xFF));
        assert_eq!(&image.data[0xFFFC..], &[0x11, 0x22, 0x33, 0x44]);
    }

    #[test]
    fn linear_data_remains_contiguous_across_a_64_kib_boundary() {
        let image = parse_intel_hex(
            ":020000020010EC\n:020000040001F9\n:06FFFC001122334455669A\n:00000001FF\n",
        )
        .unwrap();
        assert_eq!(image.start_address, 0x1FFFC);
        assert_eq!(image.size, 6);
        assert_eq!(image.data, [0x11, 0x22, 0x33, 0x44, 0x55, 0x66]);
    }

    #[test]
    fn later_duplicates_win_and_empty_records_do_not_extend_span() {
        let image = parse_intel_hex(
            ":01000000AA55\n:01000000BB44\n:02000004FFFFFC\n:0000000000\n:00000001FF\n",
        )
        .unwrap();
        assert_eq!(image.data, [0xBB]);
    }
}
