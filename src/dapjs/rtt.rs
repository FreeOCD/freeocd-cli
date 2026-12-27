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
const MAX_POLL_READ: u32 = 4096;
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

pub struct UpReadAck {
    addr: u64,
    next_read_off: u32,
}

impl UpReadAck {
    pub fn commit(self, mem: &mut dyn TargetMemory) -> Result<()> {
        mem.write_word_32(self.addr, self.next_read_off)?;
        mem.flush()
            .context("Failed to flush RTT up-buffer read offset")
    }
}

impl RttBuffer {
    fn is_configured(&self) -> bool {
        self.buffer_ptr != 0 && self.size != 0
    }

    fn validate_layout(&self) -> Result<()> {
        ensure!(
            self.size >= 2
                && self.buffer_ptr != 0
                && u64::from(self.buffer_ptr) + u64::from(self.size) <= ADDRESS_LIMIT,
            "Invalid RTT ring buffer (address=0x{:08X}, size={})",
            self.buffer_ptr,
            self.size
        );
        Ok(())
    }

    fn validate_offsets(&self, write_off: u32, read_off: u32) -> Result<()> {
        self.validate_layout()?;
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
        Self::find_control_block(mem, config, cancelled)
    }

    fn read_control_block(
        mem: &mut dyn TargetMemory,
        ctrl_addr: u64,
        cancelled: &impl Fn() -> bool,
    ) -> Result<Option<Self>> {
        ensure!(
            ctrl_addr.is_multiple_of(4),
            "RTT control block address must be 4-byte aligned"
        );
        // Control block header: char acID[16]; i32 MaxNumUpBuffers; i32 MaxNumDownBuffers.
        let mut header = [0u8; 24];
        ensure!(
            ctrl_addr + header.len() as u64 <= ADDRESS_LIMIT,
            "RTT control block header exceeds the address space"
        );
        mem.read_8(ctrl_addr, &mut header)
            .context("Could not read RTT control block header")?;
        if cancelled() {
            return Ok(None);
        }
        let num_up = u32::from_le_bytes(header[16..20].try_into().unwrap());
        let num_down = u32::from_le_bytes(header[20..24].try_into().unwrap());

        ensure!(
            header.starts_with(RTT_SIGNATURE),
            "RTT signature changed while attaching"
        );
        if num_up > MAX_BUFFERS || num_down > MAX_BUFFERS {
            bail!("Implausible RTT buffer counts (up={num_up}, down={num_down}); aborting");
        }
        ensure!(
            num_up != 0 || num_down != 0,
            "RTT control block has no channels"
        );

        // Each ring buffer descriptor is 24 bytes: const char* sName; char* pBuffer;
        // u32 SizeOfBuffer; u32 WrOff; u32 RdOff; u32 Flags.
        let total = (num_up + num_down) as usize;
        let mut descriptors = vec![0u8; total * 24];
        ensure!(
            ctrl_addr + 24 + descriptors.len() as u64 <= ADDRESS_LIMIT,
            "RTT descriptor table exceeds the address space"
        );
        mem.read_8(ctrl_addr + 24, &mut descriptors)
            .context("Could not read RTT descriptor table")?;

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

        let rtt = Rtt { up, down };
        let validate_channel_zero = |index: usize, buf: Option<&RttBuffer>| -> Result<()> {
            let Some(buf) = buf.filter(|buf| buf.is_configured()) else {
                return Ok(());
            };
            let base = index * 24;
            let write_off =
                u32::from_le_bytes(descriptors[base + 12..base + 16].try_into().unwrap());
            let read_off =
                u32::from_le_bytes(descriptors[base + 16..base + 20].try_into().unwrap());
            buf.validate_offsets(write_off, read_off)
        };
        validate_channel_zero(0, rtt.up.first()).context("Invalid RTT up channel 0")?;
        validate_channel_zero(num_up as usize, rtt.down.first())
            .context("Invalid RTT down channel 0")?;
        let (up_active, down_active) = rtt.channel_zero_availability();
        ensure!(
            up_active || down_active,
            "RTT control block has no active channel 0"
        );
        Ok((!cancelled()).then_some(rtt))
    }

    /// Number of advertised (up, down) descriptor slots, including reserved slots.
    pub fn channel_counts(&self) -> (usize, usize) {
        (self.up.len(), self.down.len())
    }

    pub fn channel_zero_availability(&self) -> (bool, bool) {
        (
            self.up.first().is_some_and(RttBuffer::is_configured),
            self.down.first().is_some_and(RttBuffer::is_configured),
        )
    }

    /// Read a bounded chunk without advancing the target's read offset.
    pub fn read_up(
        &self,
        mem: &mut dyn TargetMemory,
        channel: usize,
    ) -> Result<Option<(Vec<u8>, UpReadAck)>> {
        let Some(buf) = self.up.get(channel) else {
            bail!("RTT up-buffer {channel} does not exist");
        };
        ensure!(
            buf.is_configured(),
            "RTT up-buffer {channel} is not configured"
        );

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
            return Ok(None);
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
        Ok(Some((
            data,
            UpReadAck {
                addr: buf.descriptor_addr + 16,
                next_read_off,
            },
        )))
    }

    /// Write bytes to a down-buffer (host -> target).
    ///
    /// Returns the number of bytes written, which may be less than requested.
    pub fn write_down(
        &self,
        mem: &mut dyn TargetMemory,
        channel: usize,
        data: &[u8],
    ) -> Result<usize> {
        let Some(buf) = self.down.get(channel) else {
            bail!("RTT down-buffer {channel} does not exist");
        };
        ensure!(
            buf.is_configured(),
            "RTT down-buffer {channel} is not configured"
        );

        let read_off = mem.read_word_32(buf.descriptor_addr + 16)?;
        let write_off = mem.read_word_32(buf.descriptor_addr + 12)?;
        buf.validate_offsets(write_off, read_off)?;

        let available = ring_free_space(buf.size, write_off, read_off);
        let count = data.len().min(available as usize);
        if count == 0 {
            return Ok(0);
        }

        let buffer_ptr = u64::from(buf.buffer_ptr);
        let tail = count.min((buf.size - write_off) as usize);
        mem.write_8(buffer_ptr + u64::from(write_off), &data[..tail])?;
        if tail < count {
            mem.write_8(buffer_ptr, &data[tail..count])?;
        }
        let next_write_off = (u64::from(write_off) + count as u64) % u64::from(buf.size);
        mem.write_word_32(buf.descriptor_addr + 12, next_write_off as u32)?;
        mem.flush()
            .context("Failed to flush RTT down-buffer write offset")?;
        Ok(count)
    }

    /// Scan target memory for the RTT control block signature.
    fn find_control_block(
        mem: &mut dyn TargetMemory,
        config: &RttConfig,
        cancelled: impl Fn() -> bool,
    ) -> Result<Option<Self>> {
        config.validate()?;
        let mut block = vec![0; usize::try_from(config.scan_block.min(config.scan_range))?];
        let mut offset = 0u64;
        let mut read_succeeded = false;
        let mut first_read_error = None;
        let mut first_candidate_error = None;
        let mut next_candidate_addr = config.scan_start;
        while offset < config.scan_range {
            if cancelled() {
                return Ok(None);
            }
            let remaining = config.scan_range - offset;
            let addr = config.scan_start + offset;
            let window = &mut block[..usize::try_from(remaining.min(config.scan_block))?];
            match mem.read_8(addr, window) {
                Ok(()) => {
                    read_succeeded = true;
                    let mut start = usize::try_from(next_candidate_addr.saturating_sub(addr))?;
                    while let Some(index) = window
                        .get(start..)
                        .and_then(|rest| find_subslice(rest, RTT_SIGNATURE))
                    {
                        if cancelled() {
                            return Ok(None);
                        }
                        let candidate = addr + (start + index) as u64;
                        match Self::read_control_block(mem, candidate, &cancelled) {
                            Ok(rtt) => {
                                if let Some(rtt) = &rtt {
                                    let (up, down) = rtt.channel_counts();
                                    tracing::info!("Found RTT control block at 0x{candidate:08X} ({up} up, {down} down)");
                                }
                                return Ok(rtt);
                            }
                            Err(err) => {
                                tracing::debug!(
                                    "Skipping invalid RTT candidate at 0x{candidate:08X}: {err:#}"
                                );
                                first_candidate_error.get_or_insert_with(|| {
                                    err.context(format!(
                                        "Invalid RTT candidate at 0x{candidate:08X}"
                                    ))
                                });
                            }
                        }
                        start += index + 1;
                        next_candidate_addr = addr + start as u64;
                    }
                }
                Err(err) => {
                    tracing::debug!("RTT scan read error at 0x{addr:08X}: {err}");
                    first_read_error.get_or_insert_with(|| {
                        err.context(format!("RTT scan read failed at 0x{addr:08X}"))
                    });
                }
            }
            offset += config.scan_stride.min(remaining);
        }
        if cancelled() {
            return Ok(None);
        }
        if let (false, Some(err)) = (read_succeeded, first_read_error) {
            return Err(err);
        }
        if let Some(err) = first_candidate_error {
            return Err(err.context("No valid RTT control block found in scan range"));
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
        contents: Vec<u8>,
        fail_reads: bool,
        defer_word_writes: bool,
        queued_word: Option<(u64, u32)>,
        fail_flush: bool,
    }

    impl TestMemory {
        fn write_word_now(&mut self, addr: u64, value: u32) -> Result<()> {
            if !self.contents.is_empty() {
                return self.write_8(addr, &value.to_le_bytes());
            }
            assert_eq!(addr, 16);
            self.read_off = value;
            Ok(())
        }
    }

    impl TargetMemory for TestMemory {
        fn read_8(&mut self, addr: u64, bytes: &mut [u8]) -> Result<()> {
            self.reads.push((addr, bytes.len()));
            ensure!(!self.fail_reads, "probe disconnected");
            if !self.contents.is_empty() {
                let addr = addr as usize;
                bytes.copy_from_slice(&self.contents[addr..addr + bytes.len()]);
            }
            Ok(())
        }

        fn write_8(&mut self, addr: u64, bytes: &[u8]) -> Result<()> {
            let addr = addr as usize;
            self.contents[addr..addr + bytes.len()].copy_from_slice(bytes);
            Ok(())
        }

        fn read_32(&mut self, _: u64, _: &mut [u32]) -> Result<()> {
            unreachable!()
        }

        fn write_32(&mut self, _: u64, _: &[u32]) -> Result<()> {
            unreachable!()
        }

        fn read_word_32(&mut self, addr: u64) -> Result<u32> {
            if !self.contents.is_empty() {
                let addr = addr as usize;
                return Ok(u32::from_le_bytes(
                    self.contents[addr..addr + 4].try_into().unwrap(),
                ));
            }
            Ok(match addr {
                12 => self.write_off,
                16 => self.read_off,
                _ => unreachable!(),
            })
        }

        fn write_word_32(&mut self, addr: u64, value: u32) -> Result<()> {
            if self.defer_word_writes {
                assert!(self.queued_word.replace((addr, value)).is_none());
                Ok(())
            } else {
                self.write_word_now(addr, value)
            }
        }

        fn flush(&mut self) -> Result<()> {
            ensure!(!self.fail_flush, "probe disconnected");
            if let Some((addr, value)) = self.queued_word.take() {
                self.write_word_now(addr, value)?;
            }
            Ok(())
        }
    }

    fn collect_up(rtt: &Rtt, mem: &mut TestMemory) -> Result<Vec<u8>> {
        let Some((data, ack)) = rtt.read_up(mem, 0)? else {
            return Ok(Vec::new());
        };
        ack.commit(mem)?;
        Ok(data)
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
        let err = Rtt::find_control_block(&mut mem, &config, || false)
            .err()
            .unwrap();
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
        assert!(found.is_none());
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
        assert!(collect_up(&rtt, &mut mem).is_err());
        assert!(rtt.write_down(&mut mem, 0, b"x").is_err());
        assert!(mem.reads.is_empty());
    }

    #[test]
    fn reserved_channel_zero_does_not_disable_the_other_direction() {
        let config = RttConfig {
            scan_start: 0,
            scan_range: 72,
            ..Default::default()
        };
        let mut mem = TestMemory {
            contents: vec![0; 128],
            ..Default::default()
        };
        mem.contents[..10].copy_from_slice(RTT_SIGNATURE);
        mem.write_word_32(16, 1).unwrap();
        mem.write_word_32(20, 1).unwrap();

        mem.write_word_32(28, 96).unwrap();
        mem.write_word_32(32, 16).unwrap();
        mem.write_word_32(36, 3).unwrap();
        mem.write_8(96, b"log").unwrap();
        let rtt = Rtt::attach(&mut mem, &config, || false).unwrap().unwrap();
        assert_eq!(rtt.channel_zero_availability(), (true, false));
        assert_eq!(collect_up(&rtt, &mut mem).unwrap(), b"log");
        assert_eq!(mem.read_word_32(40).unwrap(), 3);
        assert!(rtt
            .write_down(&mut mem, 0, b"x")
            .unwrap_err()
            .to_string()
            .contains("not configured"));

        mem.write_word_32(28, 0).unwrap();
        mem.write_word_32(52, 96).unwrap();
        assert!(format!(
            "{:#}",
            Rtt::attach(&mut mem, &config, || false).err().unwrap()
        )
        .contains("no active channel 0"));

        mem.write_word_32(56, 16).unwrap();
        let rtt = Rtt::attach(&mut mem, &config, || false).unwrap().unwrap();
        assert_eq!(rtt.channel_zero_availability(), (false, true));
        assert_eq!(rtt.write_down(&mut mem, 0, b"in").unwrap(), 2);
        assert_eq!(&mem.contents[96..98], b"in");

        mem.write_word_32(28, 96).unwrap();
        mem.write_word_32(32, 1).unwrap();
        assert!(format!(
            "{:#}",
            Rtt::attach(&mut mem, &config, || false).err().unwrap()
        )
        .contains("Invalid RTT up channel 0"));
    }

    #[test]
    fn scan_reports_transport_error_if_no_window_was_read() {
        let mut mem = TestMemory {
            fail_reads: true,
            ..Default::default()
        };
        let config = RttConfig {
            scan_start: 0x2000_0000,
            scan_range: 24,
            scan_block: 16,
            scan_stride: 8,
        };
        let err = Rtt::attach(&mut mem, &config, || false).err().unwrap();
        assert_eq!(err.to_string(), "RTT scan read failed at 0x20000000");
        assert_eq!(err.root_cause().to_string(), "probe disconnected");
        assert_eq!(mem.reads.len(), 3);
    }

    #[test]
    fn scan_skips_invalid_candidates_and_keeps_searching_the_same_window() {
        let mut mem = TestMemory {
            contents: vec![0; 192],
            ..Default::default()
        };
        for (address, up) in [(0, 0u32), (32, u32::MAX), (64, 1), (112, 1)] {
            mem.contents[address..address + 10].copy_from_slice(RTT_SIGNATURE);
            mem.contents[address + 16..address + 20].copy_from_slice(&up.to_le_bytes());
        }
        mem.contents[140..144].copy_from_slice(&160u32.to_le_bytes());
        mem.contents[144..148].copy_from_slice(&16u32.to_le_bytes());
        let config = RttConfig {
            scan_start: 0,
            scan_range: 160,
            ..Default::default()
        };
        let rtt = Rtt::attach(&mut mem, &config, || false).unwrap().unwrap();
        assert_eq!(rtt.channel_counts(), (1, 0));
        assert_eq!(
            mem.reads,
            [
                (0, 160),
                (0, 24),
                (32, 24),
                (64, 24),
                (88, 24),
                (112, 24),
                (136, 24)
            ]
        );
    }

    #[test]
    fn scan_skips_candidates_with_invalid_channel_zero_offsets() {
        let config = RttConfig {
            scan_start: 0,
            scan_range: 128,
            ..Default::default()
        };
        let first_only = RttConfig {
            scan_range: 72,
            ..config
        };
        for (offset_addr, direction) in [(36, "up"), (40, "up"), (60, "down"), (64, "down")] {
            let mut mem = TestMemory {
                contents: vec![0; 160],
                ..Default::default()
            };
            mem.write_8(0, RTT_SIGNATURE).unwrap();
            mem.write_word_32(16, 1).unwrap();
            mem.write_word_32(20, 1).unwrap();
            for (descriptor, ring) in [(24, 136), (48, 144), (104, 152)] {
                mem.write_word_32(descriptor + 4, ring).unwrap();
                mem.write_word_32(descriptor + 8, 8).unwrap();
            }
            mem.write_word_32(offset_addr, 8).unwrap();

            mem.write_8(80, RTT_SIGNATURE).unwrap();
            mem.write_word_32(96, 1).unwrap();
            mem.write_word_32(116, 3).unwrap();
            mem.write_8(152, b"log").unwrap();

            let err = Rtt::attach(&mut mem, &first_only, || false).err().unwrap();
            assert!(format!("{err:#}").contains(&format!("Invalid RTT {direction} channel 0")));
            assert!(err
                .root_cause()
                .to_string()
                .contains("Invalid RTT ring offsets"));

            let rtt = Rtt::attach(&mut mem, &config, || false).unwrap().unwrap();
            assert_eq!(collect_up(&rtt, &mut mem).unwrap(), b"log");
        }
    }

    #[test]
    fn scan_skips_unaligned_control_blocks_but_allows_unaligned_ring_data() {
        let mut mem = TestMemory {
            contents: vec![0; 160],
            ..Default::default()
        };
        for (address, ring) in [(3, 120u32), (64, 129)] {
            mem.write_8(address, RTT_SIGNATURE).unwrap();
            for (offset, value) in [(16, 1u32), (28, ring), (32, 8), (36, 3)] {
                mem.write_8(address + offset, &value.to_le_bytes()).unwrap();
            }
        }
        mem.write_8(120, b"old").unwrap();
        mem.write_8(129, b"log").unwrap();
        let config = RttConfig {
            scan_start: 1,
            scan_range: 112,
            ..Default::default()
        };
        let unaligned_only = RttConfig {
            scan_range: 63,
            ..config
        };

        let err = Rtt::attach(&mut mem, &unaligned_only, || false)
            .err()
            .unwrap();
        assert_eq!(
            err.root_cause().to_string(),
            "RTT control block address must be 4-byte aligned"
        );
        let rtt = Rtt::attach(&mut mem, &config, || false).unwrap().unwrap();
        assert_eq!(collect_up(&rtt, &mut mem).unwrap(), b"log");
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
        assert!(rtt.read_up(&mut mem, 0).unwrap().is_none());
        assert!(mem.reads.is_empty());
        mem.read_off = 9000;
        mem.write_off = 5000;
        mem.defer_word_writes = true;
        let data = collect_up(&rtt, &mut mem).unwrap();
        assert_eq!(data.len(), MAX_POLL_READ as usize);
        assert_eq!(mem.reads, [(0x1000 + 9000, 1000), (0x1000, 3096)]);
        assert_eq!(mem.read_off, 3096);
    }

    #[test]
    fn down_write_reports_success_only_once_the_offset_is_flushed() {
        let rtt = Rtt {
            up: vec![],
            down: vec![RttBuffer {
                descriptor_addr: 0,
                buffer_ptr: 64,
                size: 8,
            }],
        };
        for fail_flush in [false, true] {
            let mut mem = TestMemory {
                contents: vec![0; 72],
                defer_word_writes: true,
                fail_flush,
                ..Default::default()
            };

            assert_eq!(rtt.write_down(&mut mem, 0, b"").unwrap(), 0);
            assert!(mem.queued_word.is_none());
            let result = rtt.write_down(&mut mem, 0, b"x");
            if fail_flush {
                let error = result.unwrap_err();
                assert_eq!(
                    error.to_string(),
                    "Failed to flush RTT down-buffer write offset"
                );
                assert_eq!(error.root_cause().to_string(), "probe disconnected");
                assert_eq!(mem.contents[12], 0);
                assert_eq!(mem.queued_word, Some((12, 1)));
            } else {
                assert_eq!(result.unwrap(), 1);
                assert_eq!(mem.contents[12], 1);
                assert!(mem.queued_word.is_none());
            }
            assert_eq!(mem.contents[64], b'x');
        }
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
