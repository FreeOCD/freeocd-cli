// Copyright (c) 2026, FreeOCD
// SPDX-License-Identifier: BSD-3-Clause

//! Low-level ARM Debug Access Port helpers on top of probe-rs.
//!
//! Provides retrying Access Port register read/write wrappers (used for Nordic
//! CTRL-AP access) and the default MEM-AP address, delegating the actual
//! transfers to probe-rs's `DapAccess` implementation.

use std::{thread::sleep, time::Duration};

use anyhow::Result;
use probe_rs::architecture::arm::{
    memory::ArmMemoryInterface, ArmDebugInterface, FullyQualifiedApAddress,
};

pub trait DebugInterface {
    fn reinitialize(&mut self) -> Result<()>;
    fn read_raw_ap(&mut self, ap: u8, reg: u64) -> Result<u32>;
    fn write_raw_ap(&mut self, ap: u8, reg: u64, value: u32) -> Result<()>;
    fn flush(&mut self) -> Result<()>;
    fn memory(&mut self) -> Result<Box<dyn TargetMemory + '_>>;
}

pub trait TargetMemory {
    fn read_8(&mut self, addr: u64, data: &mut [u8]) -> Result<()>;
    fn write_8(&mut self, addr: u64, data: &[u8]) -> Result<()>;
    fn read_32(&mut self, addr: u64, data: &mut [u32]) -> Result<()>;
    fn write_32(&mut self, addr: u64, data: &[u32]) -> Result<()>;
    fn read_word_32(&mut self, addr: u64) -> Result<u32>;
    fn write_word_32(&mut self, addr: u64, value: u32) -> Result<()>;
    fn flush(&mut self) -> Result<()>;
}

pub(super) struct ProbeInterface(pub Box<dyn ArmDebugInterface>);

impl DebugInterface for ProbeInterface {
    fn reinitialize(&mut self) -> Result<()> {
        Ok(self.0.reinitialize()?)
    }

    fn read_raw_ap(&mut self, ap: u8, reg: u64) -> Result<u32> {
        let addr = FullyQualifiedApAddress::v1_with_default_dp(ap);
        Ok(self.0.read_raw_ap_register(&addr, reg)?)
    }

    fn write_raw_ap(&mut self, ap: u8, reg: u64, value: u32) -> Result<()> {
        let addr = FullyQualifiedApAddress::v1_with_default_dp(ap);
        Ok(self.0.write_raw_ap_register(&addr, reg, value)?)
    }

    fn flush(&mut self) -> Result<()> {
        Ok(self.0.flush()?)
    }

    fn memory(&mut self) -> Result<Box<dyn TargetMemory + '_>> {
        let mem_ap = FullyQualifiedApAddress::v1_with_default_dp(0);
        Ok(Box::new(ProbeMemory(self.0.memory_interface(&mem_ap)?)))
    }
}

struct ProbeMemory<'a>(Box<dyn ArmMemoryInterface + 'a>);

impl TargetMemory for ProbeMemory<'_> {
    fn read_8(&mut self, addr: u64, data: &mut [u8]) -> Result<()> {
        Ok(self.0.read_8(addr, data)?)
    }

    fn write_8(&mut self, addr: u64, data: &[u8]) -> Result<()> {
        Ok(self.0.write_8(addr, data)?)
    }

    fn read_32(&mut self, addr: u64, data: &mut [u32]) -> Result<()> {
        Ok(self.0.read_32(addr, data)?)
    }

    fn write_32(&mut self, addr: u64, data: &[u32]) -> Result<()> {
        Ok(self.0.write_32(addr, data)?)
    }

    fn read_word_32(&mut self, addr: u64) -> Result<u32> {
        Ok(self.0.read_word_32(addr)?)
    }

    fn write_word_32(&mut self, addr: u64, value: u32) -> Result<()> {
        Ok(self.0.write_word_32(addr, value)?)
    }

    fn flush(&mut self) -> Result<()> {
        Ok(self.0.flush()?)
    }
}

/// Number of attempts for a single AP register transfer.
const RETRY_COUNT: usize = 3;
/// Delay between retry attempts.
const RETRY_DELAY: Duration = Duration::from_millis(50);

/// Read an Access Port register, retrying on transient transfer errors.
pub fn read_ap(iface: &mut dyn DebugInterface, ap: u8, reg: u64) -> Result<u32> {
    let mut last_err = None;
    for attempt in 0..RETRY_COUNT {
        match iface.read_raw_ap(ap, reg) {
            Ok(value) => return Ok(value),
            Err(err) => {
                last_err = Some(err);
                if attempt + 1 < RETRY_COUNT {
                    sleep(RETRY_DELAY);
                }
            }
        }
    }
    Err(last_err.expect("RETRY_COUNT is non-zero"))
}

/// Write an Access Port register, retrying on transient transfer errors.
pub fn write_ap(iface: &mut dyn DebugInterface, ap: u8, reg: u64, value: u32) -> Result<()> {
    let mut last_err = None;
    for attempt in 0..RETRY_COUNT {
        match iface.write_raw_ap(ap, reg, value) {
            Ok(()) => return Ok(()),
            Err(err) => {
                last_err = Some(err);
                if attempt + 1 < RETRY_COUNT {
                    sleep(RETRY_DELAY);
                }
            }
        }
    }
    Err(last_err.expect("RETRY_COUNT is non-zero"))
}

/// Best-effort AP register read returning `None` on failure (used for polling
/// loops where a missing value should be retried rather than treated fatally).
pub fn try_read_ap(iface: &mut dyn DebugInterface, ap: u8, reg: u64) -> Option<u32> {
    read_ap(iface, ap, reg).ok()
}
