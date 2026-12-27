// SPDX-License-Identifier: MIT
//
// Copyright (C) 2021 Ciro Cattuto <ciro.cattuto@gmail.com>
// Copyright (c) 2026 FreeOCD
//
// This file is a Rust port of dapjs `examples/rtt/rtt.js` (MIT License). See the
// LICENSE file in this directory for the full MIT license text.

//! SEGGER RTT (Real-Time Transfer) support.
//!
//! Locates the RTT control block in target RAM by scanning for the
//! `"SEGGER RTT"` signature, then performs up-buffer (target -> host) reads and
//! down-buffer (host -> target) writes through probe-rs's MEM-AP memory
//! interface. RTT uses background memory access, so the target keeps running.

use anyhow::{bail, ensure, Context, Result};

use crate::dap::arm::TargetMemory;

/// RTT control-block scan configuration.
#[derive(Debug, Clone, Copy)]
pub struct RttConfig {
    /// First address to scan.
    pub scan_start: u64,
    /// Number of bytes to scan from `scan_start`.
    pub scan_range: u64,
    /// Window size for each block read.
    pub scan_block: u64,
    /// Stride between scan windows.
    pub scan_stride: u64,
}

impl Default for RttConfig {
    /// Defaults targeting the common Cortex-M SRAM window (0x2000_0000, 64 KiB).
    fn default() -> Self {
        Self {
            scan_start: 0x2000_0000,
            scan_range: 0x1_0000, // 64 KiB
            scan_block: 0x1000,   // 4 KiB
            scan_stride: 0x0800,  // 2 KiB
        }
    }
}

impl RttConfig {
    pub fn validate(&self) -> Result<()> {
        ensure!(
            self.scan_range > 0,
            "RTT scan range must be greater than zero"
        );
        let end = self
            .scan_start
            .checked_add(self.scan_range)
            .context("RTT scan range overflows")?;
        ensure!(
            end <= ADDRESS_LIMIT,
            "RTT scan range exceeds the 32-bit address space"
        );
        ensure!(
            self.scan_block > 0 && self.scan_stride > 0,
            "Invalid RTT scan window"
        );
        Ok(())
    }
}

/// `"SEGGER RTT"` control-block signature.
const RTT_SIGNATURE: &[u8] = b"SEGGER RTT";
/// Defensive upper bound on the buffer counts read from the control block.
const MAX_BUFFERS: u32 = 64;
pub const MAX_POLL_READ: u32 = 4096;
const ADDRESS_LIMIT: u64 = 1 << 32;

/// A single RTT ring buffer descriptor.
#[derive(Debug, Clone, Copy)]
struct RttBuffer {
    /// Address of this descriptor inside the control block.
    descriptor_addr: u64,
    /// Address of the ring buffer storage in target memory.
    buffer_ptr: u32,
    /// Ring buffer size in bytes.
    size: u32,
}

impl RttBuffer {
    fn validate_offsets(&self, write_off: u32, read_off: u32) -> Result<()> {
        ensure!(
            self.size >= 2
                && self.buffer_ptr != 0
                && u64::from(self.buffer_ptr) + u64::from(self.size) <= ADDRESS_LIMIT,
            "Invalid RTT ring buffer (address=0x{:08X}, size={})",
            self.buffer_ptr,
            self.size
        );
        ensure!(
            write_off < self.size && read_off < self.size,
            "Invalid RTT ring offsets (write={write_off}, read={read_off}, size={})",
            self.size
        );
        Ok(())
    }
}

/// An attached RTT session.
pub struct Rtt {
    up: Vec<RttBuffer>,
    down: Vec<RttBuffer>,
}

impl Rtt {
    /// Scan for and attach to the RTT control block.
    pub fn attach(
        mem: &mut dyn TargetMemory,
        config: &RttConfig,
        cancelled: impl Fn() -> bool,
    ) -> Result<Option<Rtt>> {
        let Some(ctrl_addr) = Self::find_control_block(mem, config, &cancelled)? else {
            return Ok(None);
        };
        if cancelled() {
            return Ok(None);
        }
        tracing::info!("Found RTT control block at 0x{ctrl_addr:08X}");

        // Control block header: char acID[16]; i32 MaxNumUpBuffers; i32 MaxNumDownBuffers.
        let mut header = [0u8; 24];
        ensure!(
            ctrl_addr + header.len() as u64 <= ADDRESS_LIMIT,
            "RTT control block header exceeds the address space"
        );
        mem.read_8(ctrl_addr, &mut header)?;
        if cancelled() {
            return Ok(None);
        }
        let num_up = u32::from_le_bytes(header[16..20].try_into().unwrap());
        let num_down = u32::from_le_bytes(header[20..24].try_into().unwrap());

        if num_up > MAX_BUFFERS || num_down > MAX_BUFFERS {
            bail!("Implausible RTT buffer counts (up={num_up}, down={num_down}); aborting");
        }
        tracing::info!("RTT: {num_up} up buffer(s), {num_down} down buffer(s)");

        // Each ring buffer descriptor is 24 bytes: const char* sName; char* pBuffer;
        // u32 SizeOfBuffer; u32 WrOff; u32 RdOff; u32 Flags.
        let total = (num_up + num_down) as usize;
        let mut descriptors = vec![0u8; total * 24];
        ensure!(
            ctrl_addr + 24 + descriptors.len() as u64 <= ADDRESS_LIMIT,
            "RTT descriptor table exceeds the address space"
        );
        if total > 0 {
            mem.read_8(ctrl_addr + 24, &mut descriptors)?;
        }

        let parse = |index: usize| -> RttBuffer {
            let base = index * 24;
            RttBuffer {
                descriptor_addr: ctrl_addr + 24 + base as u64,
                buffer_ptr: u32::from_le_bytes(descriptors[base + 4..base + 8].try_into().unwrap()),
                size: u32::from_le_bytes(descriptors[base + 8..base + 12].try_into().unwrap()),
            }
        };

        let up = (0..num_up as usize).map(parse).collect();
        let down = (num_up as usize..total).map(parse).collect();

        Ok((!cancelled()).then_some(Rtt { up, down }))
    }

    /// Number of (up, down) channels.
    pub fn channel_counts(&self) -> (usize, usize) {
        (self.up.len(), self.down.len())
    }

    /// Read a bounded chunk of pending bytes from an up-buffer (target -> host).
    pub fn read_up(&self, mem: &mut dyn TargetMemory, channel: usize) -> Result<Vec<u8>> {
        let Some(buf) = self.up.get(channel) else {
            bail!("RTT up-buffer {channel} does not exist");
        };

        let write_off = mem.read_word_32(buf.descriptor_addr + 12)?;
        let read_off = mem.read_word_32(buf.descriptor_addr + 16)?;
        buf.validate_offsets(write_off, read_off)?;

        let pending = if write_off >= read_off {
            write_off - read_off
        } else {
            (buf.size - read_off) + write_off
        };
        let count = pending.min(MAX_POLL_READ);
        if count == 0 {
            return Ok(Vec::new());
        }
        let buffer_ptr = u64::from(buf.buffer_ptr);
        let tail = count.min(buf.size - read_off);
        let mut data = vec![0; count as usize];
        let (first, second) = data.split_at_mut(tail as usize);
        mem.read_8(buffer_ptr + u64::from(read_off), first)?;
        if !second.is_empty() {
            mem.read_8(buffer_ptr, second)?;
        }
        let next_read_off = if tail == buf.size - read_off {
            count - tail
        } else {
            read_off + tail
        };
        mem.write_word_32(buf.descriptor_addr + 16, next_read_off)?;
        Ok(data)
    }

    /// Write bytes to a down-buffer (host -> target).
    ///
    /// Returns the number of bytes written, or `0` if the buffer cannot hold
    /// the whole payload right now.
    pub fn write_down(
        &self,
        mem: &mut dyn TargetMemory,
        channel: usize,
        data: &[u8],
    ) -> Result<usize> {
        let Some(buf) = self.down.get(channel) else {
            bail!("RTT down-buffer {channel} does not exist");
        };

        let read_off = mem.read_word_32(buf.descriptor_addr + 16)?;
        let mut write_off = mem.read_word_32(buf.descriptor_addr + 12)?;
        buf.validate_offsets(write_off, read_off)?;

        let available = ring_free_space(buf.size, write_off, read_off);
        if (available as usize) < data.len() {
            return Ok(0);
        }

        let buffer_ptr = u64::from(buf.buffer_ptr);
        for &byte in data {
            mem.write_8(buffer_ptr + u64::from(write_off), &[byte])?;
            write_off += 1;
            if write_off == buf.size {
                write_off = 0;
            }
        }
        mem.write_word_32(buf.descriptor_addr + 12, write_off)?;
        Ok(data.len())
    }

    /// Scan target memory for the RTT control block signature.
    fn find_control_block(
        mem: &mut dyn TargetMemory,
        config: &RttConfig,
        cancelled: impl Fn() -> bool,
    ) -> Result<Option<u64>> {
        config.validate()?;
        let mut block = vec![0; usize::try_from(config.scan_block.min(config.scan_range))?];
        let mut offset = 0u64;
        while offset < config.scan_range {
            if cancelled() {
                return Ok(None);
            }
            let remaining = config.scan_range - offset;
            let addr = config.scan_start + offset;
            let window = &mut block[..usize::try_from(remaining.min(config.scan_block))?];
            match mem.read_8(addr, window) {
                Ok(()) => {
                    if let Some(index) = find_subslice(window, RTT_SIGNATURE) {
                        return Ok(Some(addr + index as u64));
                    }
                }
                Err(err) => {
                    tracing::debug!("RTT scan read error at 0x{addr:08X}: {err}");
                }
            }
            offset += config.scan_stride.min(remaining);
        }
        if cancelled() {
            return Ok(None);
        }
        bail!("RTT control block not found in scan range");
    }
}

/// Find the first index of `needle` within `haystack`.
fn find_subslice(haystack: &[u8], needle: &[u8]) -> Option<usize> {
    if needle.is_empty() || haystack.len() < needle.len() {
        return None;
    }
    haystack.windows(needle.len()).position(|w| w == needle)
}

/// Bytes that can be written to a SEGGER RTT ring buffer of `size` bytes given
/// the current write/read offsets.
///
/// One slot is always left unused so that a full buffer (`free == 0`) stays
/// distinguishable from an empty one (`write_off == read_off`). Writing more
/// than this would wrap `write_off` onto `read_off`, which the target reads as
/// an empty buffer, silently discarding the data.
fn ring_free_space(size: u32, write_off: u32, read_off: u32) -> u32 {
    if write_off >= read_off {
        size - 1 - (write_off - read_off)
    } else {
        read_off - write_off - 1
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::Cell;

    #[test]
    fn scan_config_checks_exclusive_end_of_the_32_bit_address_space() {
        let mut config = RttConfig {
            scan_start: u64::from(u32::MAX),
            scan_range: 1,
            ..Default::default()
        };
        config.validate().unwrap();
        config.scan_range = 2;
        assert!(config
            .validate()
            .unwrap_err()
            .to_string()
            .contains("32-bit address space"));
        config.scan_range = 0;
        assert!(config
            .validate()
            .unwrap_err()
            .to_string()
            .contains("greater than zero"));
        config.scan_start = u64::MAX;
        config.scan_range = 1;
        assert!(config
            .validate()
            .unwrap_err()
            .to_string()
            .contains("overflows"));
    }

    #[derive(Default)]
    struct TestMemory {
        reads: Vec<(u64, usize)>,
        write_off: u32,
        read_off: u32,
    }

    impl TargetMemory for TestMemory {
        fn read_8(&mut self, addr: u64, bytes: &mut [u8]) -> Result<()> {
            self.reads.push((addr, bytes.len()));
            Ok(())
        }

        fn write_8(&mut self, _: u64, _: &[u8]) -> Result<()> {
            unreachable!()
        }

        fn read_32(&mut self, _: u64, _: &mut [u32]) -> Result<()> {
            unreachable!()
        }

        fn write_32(&mut self, _: u64, _: &[u32]) -> Result<()> {
            unreachable!()
        }

        fn read_word_32(&mut self, addr: u64) -> Result<u32> {
            Ok(match addr {
                12 => self.write_off,
                16 => self.read_off,
                _ => unreachable!(),
            })
        }

        fn write_word_32(&mut self, addr: u64, value: u32) -> Result<()> {
            assert_eq!(addr, 16);
            self.read_off = value;
            Ok(())
        }
    }

    #[test]
    fn scan_clamps_last_window_and_stops_when_cancelled() {
        let mut mem = TestMemory::default();
        let config = RttConfig {
            scan_start: 0x2000_0000,
            scan_range: 18,
            scan_block: 16,
            scan_stride: 8,
        };
        let err = Rtt::find_control_block(&mut mem, &config, || false).unwrap_err();
        assert!(err.to_string().contains("control block not found"));
        assert_eq!(
            mem.reads,
            [(0x2000_0000, 16), (0x2000_0008, 10), (0x2000_0010, 2)]
        );

        mem.reads.clear();
        let checks = Cell::new(0);
        let found = Rtt::find_control_block(&mut mem, &config, || {
            checks.set(checks.get() + 1);
            checks.get() > 1
        })
        .unwrap();
        assert_eq!(found, None);
        assert_eq!(mem.reads, [(0x2000_0000, 16)]);
    }

    #[test]
    fn ring_validates_size_and_offsets_before_transfer() {
        let mut buf = RttBuffer {
            descriptor_addr: 0,
            buffer_ptr: 0x1000,
            size: 0,
        };
        assert!(buf.validate_offsets(0, 0).is_err());
        buf.size = 16;
        let rtt = Rtt {
            up: vec![buf],
            down: vec![buf],
        };
        let mut mem = TestMemory {
            read_off: 16,
            ..Default::default()
        };
        assert!(rtt.read_up(&mut mem, 0).is_err());
        assert!(rtt.write_down(&mut mem, 0, b"x").is_err());
        assert!(mem.reads.is_empty());
    }

    #[test]
    fn up_read_handles_empty_and_bounds_wrapped_transfers() {
        let size = 10_000;
        let rtt = Rtt {
            up: vec![RttBuffer {
                descriptor_addr: 0,
                buffer_ptr: 0x1000,
                size,
            }],
            down: vec![],
        };
        let mut mem = TestMemory::default();
        assert!(rtt.read_up(&mut mem, 0).unwrap().is_empty());
        assert!(mem.reads.is_empty());
        mem.read_off = 9000;
        mem.write_off = 5000;
        let data = rtt.read_up(&mut mem, 0).unwrap();
        assert_eq!(data.len(), MAX_POLL_READ as usize);
        assert_eq!(mem.reads, [(0x1000 + 9000, 1000), (0x1000, 3096)]);
        assert_eq!(mem.read_off, 3096);
    }

    /// `find_subslice` locates a present needle and returns `None` when absent.
    #[test]
    fn finds_signature() {
        let mut data = vec![0u8; 100];
        data[40..50].copy_from_slice(b"SEGGER RTT");
        assert_eq!(find_subslice(&data, b"SEGGER RTT"), Some(40));
        assert_eq!(find_subslice(&data, b"NOPE"), None);
    }

    /// The ring buffer always reserves one slot, so a `size`-byte buffer holds
    /// at most `size - 1` bytes and an empty buffer never reports `size` free.
    #[test]
    fn ring_free_space_reserves_one_slot() {
        // Empty buffer (write_off == read_off): all but one slot is free.
        assert_eq!(ring_free_space(16, 0, 0), 15);
        assert_eq!(ring_free_space(16, 8, 8), 15);
        // Write ahead of read (no wrap).
        assert_eq!(ring_free_space(16, 10, 4), 9);
        // Read ahead of write (wrapped).
        assert_eq!(ring_free_space(16, 4, 10), 5);
        // One slot before the read offset stays reserved (buffer full).
        assert_eq!(ring_free_space(16, 7, 8), 0);
        assert_eq!(ring_free_space(16, 15, 0), 0);
    }
}
