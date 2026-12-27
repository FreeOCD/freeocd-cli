// Copyright (c) 2026, FreeOCD
// SPDX-License-Identifier: BSD-3-Clause

//! Nordic Semiconductor platform handler.
//!
//! Implements CTRL-AP mass-erase recovery, RRAMC/NVMC flash programming,
//! verification and reset for Nordic nRF series microcontrollers, driven by the
//! shared target definition JSON. The low-level transfers are performed through
//! the debug interface (CTRL-AP for recovery, flash/verify via the
//! MEM-AP `MemoryInterface`).

use std::{thread::sleep, time::Duration};

use anyhow::{anyhow, bail, ensure, Context, Result};

use super::{PlatformHandler, ProgressFn, VerifyOutcome};
use crate::dap::arm::{self as dap_arm, DebugInterface};
use crate::hex::Firmware;
use crate::targets::definition::{CtrlAp, EraseAllStatus, TargetConfig};

// CTRL-AP register offsets (common across the Nordic nRF series).
const CTRL_AP_RESET: u64 = 0x000;
const CTRL_AP_ERASEALL: u64 = 0x004;
const CTRL_AP_ERASEALLSTATUS: u64 = 0x008;
const CTRL_AP_ERASEPROTECTSTATUS: u64 = 0x00C;
const CTRL_AP_IDR: u64 = 0x0FC;

// Number of 100 ms polling iterations while waiting for ERASEALL transitions.
const ERASE_TIMEOUT: usize = 300;
// Word chunk size for streaming flash writes / verify reads.
const WORD_CHUNK: usize = 256;

/// Nordic platform handler.
pub struct NordicHandler {
    cfg: TargetConfig,
}

impl NordicHandler {
    /// Create a handler bound to a parsed target definition.
    pub fn new(cfg: TargetConfig) -> Self {
        Self { cfg }
    }

    /// Borrow the target's CTRL-AP definition, or error if it is missing.
    fn ctrl_ap(&self) -> Result<&CtrlAp> {
        self.cfg
            .ctrl_ap
            .as_ref()
            .ok_or_else(|| anyhow!("target '{}' has no ctrlAp definition", self.cfg.id))
    }

    /// Borrow the target's ERASEALLSTATUS code mapping, or error if missing.
    fn erase_status(&self) -> Result<&EraseAllStatus> {
        self.cfg
            .erase_all_status
            .as_ref()
            .ok_or_else(|| anyhow!("target '{}' has no eraseAllStatus definition", self.cfg.id))
    }

    /// Trigger ERASEALL and wait for completion. Returns `false` (rather than an
    /// error) on a recoverable failure so the caller can retry.
    fn attempt_erase_all(
        &self,
        iface: &mut dyn DebugInterface,
        progress: &mut ProgressFn,
        is_retry: bool,
    ) -> Result<bool> {
        let ap = self.ctrl_ap()?.num;
        let status = self.erase_status()?.clone();
        let prefix = if is_retry { "[Retry] " } else { "" };

        tracing::info!("{prefix}Resetting ERASEALL task...");
        dap_arm::write_ap(iface, ap, CTRL_AP_ERASEALL, 0)?;
        sleep(Duration::from_millis(10));

        tracing::info!("{prefix}Triggering mass erase (ERASEALL)...");
        dap_arm::write_ap(iface, ap, CTRL_AP_ERASEALL, 1)?;

        // Phase 1: wait for the BUSY state to appear.
        tracing::info!("{prefix}Waiting for erase to start...");
        let mut last: Option<u32> = None;
        for i in 0..ERASE_TIMEOUT {
            last = dap_arm::try_read_ap(iface, ap, CTRL_AP_ERASEALLSTATUS);
            match last {
                Some(v) if v == status.busy => {
                    tracing::info!("{prefix}Erase in progress (BUSY)...");
                    break;
                }
                Some(v) if v == status.error => {
                    tracing::error!("{prefix}Erase failed with ERROR status");
                    return Ok(false);
                }
                Some(v) if v == status.ready_to_reset => {
                    tracing::info!("{prefix}Device already erased (READYTORESET)");
                    return Ok(true);
                }
                _ => {
                    sleep(Duration::from_millis(100));
                    progress((i as f64 / ERASE_TIMEOUT as f64) * 30.0);
                }
            }
        }

        match last {
            Some(v) if v == status.busy => {}
            Some(v) if v == status.ready_to_reset => return Ok(true),
            _ => {
                tracing::error!("{prefix}Timeout waiting for erase to start");
                return Ok(false);
            }
        }

        // Phase 2: wait for READYTORESET.
        tracing::info!("{prefix}Waiting for erase to complete...");
        for i in 0..ERASE_TIMEOUT {
            match dap_arm::try_read_ap(iface, ap, CTRL_AP_ERASEALLSTATUS) {
                Some(v) if v == status.ready_to_reset => {
                    tracing::info!("{prefix}Erase completed successfully (READYTORESET)");
                    return Ok(true);
                }
                Some(v) if v == status.error => {
                    tracing::error!("{prefix}Erase failed with ERROR status");
                    return Ok(false);
                }
                _ => {
                    sleep(Duration::from_millis(100));
                    progress(30.0 + (i as f64 / ERASE_TIMEOUT as f64) * 50.0);
                }
            }
        }

        tracing::error!("{prefix}Timeout waiting for erase to complete");
        Ok(false)
    }

    /// Confirm the device is accessible and unlocked after recovery.
    fn verify_recovery(&self, iface: &mut dyn DebugInterface) -> Result<()> {
        let ap = self.ctrl_ap()?.num;
        tracing::info!("Verifying device accessibility...");

        if let Some(idr) = dap_arm::try_read_ap(iface, ap, CTRL_AP_IDR) {
            tracing::info!("Post-erase CTRL-AP IDR: 0x{idr:08X}");
        }

        match dap_arm::read_ap(iface, ap, CTRL_AP_ERASEPROTECTSTATUS) {
            Ok(protect) if protect >= 1 => {
                tracing::info!("Device is unlocked (ERASEPROTECTSTATUS: {protect})");
                return Ok(());
            }
            Ok(protect) => tracing::warn!(
                "Device may still be locked (ERASEPROTECTSTATUS: {protect}); retrying"
            ),
            Err(err) => tracing::warn!("Could not read ERASEPROTECTSTATUS: {err}; retrying"),
        }

        sleep(Duration::from_millis(500));
        iface
            .reinitialize()
            .context("Reconnect before retrying recovery verification failed")?;
        sleep(Duration::from_millis(200));
        let protect = dap_arm::read_ap(iface, ap, CTRL_AP_ERASEPROTECTSTATUS)
            .context("Could not read ERASEPROTECTSTATUS after recovery retry")?;
        ensure!(
            protect >= 1,
            "Device still appears locked after recovery retry (ERASEPROTECTSTATUS: {protect})"
        );
        tracing::info!("Device is unlocked (ERASEPROTECTSTATUS: {protect})");
        Ok(())
    }

    fn flash_registers(&self) -> Result<(&str, u64, u32, u64)> {
        let fc = self.cfg.flash_controller.as_ref().with_context(|| {
            format!("target '{}' has no flashController definition", self.cfg.id)
        })?;
        let (name, config_offset, enable_value, ready_offset) = match fc.kind.as_str() {
            "rramc" => {
                let regs = fc
                    .registers
                    .as_ref()
                    .context("RRAMC requires a registers definition")?;
                ensure!(
                    regs.config.enable_value & 1 != 0,
                    "RRAMC CONFIG enableValue must set WEN"
                );
                (
                    "RRAMC",
                    regs.config.offset,
                    regs.config.enable_value,
                    regs.ready.offset,
                )
            }
            "nvmc" => ("NVMC", 0x504, 1, 0x400),
            other => bail!("Unknown flash controller type: {other}"),
        };
        let config = fc
            .base
            .checked_add(config_offset)
            .context("Flash CONFIG address overflows")?;
        let ready = fc
            .base
            .checked_add(ready_offset)
            .context("Flash READY address overflows")?;
        ensure!(
            [config, ready]
                .into_iter()
                .all(|addr| addr.is_multiple_of(4) && addr <= u64::from(u32::MAX)),
            "{name} CONFIG and READY must be word-aligned 32-bit addresses"
        );
        Ok((name, config, enable_value, ready))
    }

    fn init_flash_controller(&self, iface: &mut dyn DebugInterface) -> Result<()> {
        let (name, config_addr, config_value, ready_addr) = self.flash_registers()?;
        tracing::info!("Configuring {name} for flash programming...");
        let mut mem = iface.memory()?;

        if name == "RRAMC" {
            if let Ok(current) = mem.read_word_32(config_addr) {
                tracing::info!("Current RRAMC CONFIG: 0x{current:08X}");
            }
        }
        mem.write_word_32(config_addr, config_value)
            .with_context(|| format!("Failed to write {name} CONFIG"))?;

        if name == "RRAMC" {
            match mem.read_word_32(config_addr) {
                Ok(new) => {
                    tracing::info!("New RRAMC CONFIG: 0x{new:08X}");
                    if new & 0x1 != 1 {
                        tracing::warn!("RRAMC WEN bit not set");
                    }
                }
                Err(err) => tracing::warn!("Could not read back RRAMC CONFIG: {err}"),
            }
        }

        for attempt in 0..=100 {
            let ready = mem
                .read_word_32(ready_addr)
                .with_context(|| format!("Failed to read {name} READY at 0x{ready_addr:08X}"))?;
            if ready & 0x1 != 0 {
                tracing::info!("{name} is ready for programming");
                return Ok(());
            }
            if attempt < 100 {
                sleep(Duration::from_millis(10));
            }
        }
        bail!("Timed out waiting for {name} READY at 0x{ready_addr:08X}")
    }
}

impl PlatformHandler for NordicHandler {
    fn validate_flash(&self, firmware: &Firmware) -> Result<()> {
        self.ctrl_ap()?;
        self.erase_status()?;
        self.flash_registers()?;
        ensure!(
            firmware.start_address.is_multiple_of(4),
            "Firmware start address 0x{:08X} must be word-aligned",
            firmware.start_address
        );
        let padded_size = (firmware.data.len() as u64).div_ceil(4) * 4;
        self.cfg
            .validate_flash_range(firmware.start_address, padded_size)
    }

    /// Unlock the device with a CTRL-AP mass erase (with one reinit+retry
    /// fallback), then reset and confirm the device is accessible.
    fn recover(&self, iface: &mut dyn DebugInterface, progress: &mut ProgressFn) -> Result<()> {
        let ap = self.ctrl_ap()?.num;
        let expected_idr = self.ctrl_ap()?.idr;

        tracing::info!("Initializing DAP connection for recovery...");
        match dap_arm::try_read_ap(iface, ap, CTRL_AP_IDR) {
            Some(idr) => {
                tracing::info!("CTRL-AP IDR: 0x{idr:08X}");
                if idr != expected_idr {
                    tracing::warn!("Unexpected CTRL-AP IDR (expected 0x{expected_idr:08X})");
                }
            }
            None => tracing::warn!("Could not read CTRL-AP IDR; attempting mass erase anyway"),
        }

        let mut erased = self.attempt_erase_all(iface, progress, false)?;
        if !erased {
            tracing::warn!("Mass erase failed; attempting fallback (reinit + retry)...");
            iface
                .reinitialize()
                .context("Reinitialize before fallback erase failed")?;
            sleep(Duration::from_millis(200));
            erased = self.attempt_erase_all(iface, progress, true)?;
            if !erased {
                bail!("Both mass erase and fallback erase failed");
            }
        }

        progress(80.0);

        // Reset the device after erase.
        sleep(Duration::from_millis(10));
        tracing::info!("Resetting device...");
        dap_arm::write_ap(iface, ap, CTRL_AP_RESET, 2)?;
        sleep(Duration::from_millis(10));
        dap_arm::write_ap(iface, ap, CTRL_AP_RESET, 0)?;
        dap_arm::write_ap(iface, ap, CTRL_AP_ERASEALL, 0)?;

        tracing::info!("Waiting for device to stabilize...");
        sleep(Duration::from_millis(500));
        progress(85.0);

        tracing::info!("Reconnecting to verify recovery...");
        iface
            .reinitialize()
            .context("Reconnect before recovery verification failed")?;
        sleep(Duration::from_millis(200));
        progress(90.0);

        self.verify_recovery(iface)?;
        progress(100.0);
        tracing::info!("Mass erase completed successfully!");
        Ok(())
    }

    /// Enable the flash controller, then stream the image to flash as
    /// little-endian 32-bit words, finishing with a read-back that flushes the
    /// controller's write buffer so the final word is committed.
    fn flash(
        &self,
        iface: &mut dyn DebugInterface,
        firmware: &Firmware,
        progress: &mut ProgressFn,
    ) -> Result<()> {
        tracing::info!(
            "Flashing {} bytes starting at 0x{:08X}...",
            firmware.data.len(),
            firmware.start_address
        );

        // Enable the flash controller (its own MEM-AP borrow is dropped here).
        self.init_flash_controller(iface)?;

        // Pad to a 32-bit word boundary and convert to little-endian words.
        let mut padded = firmware.data.clone();
        while !padded.len().is_multiple_of(4) {
            padded.push(0xFF);
        }
        let words: Vec<u32> = padded
            .as_chunks::<4>()
            .0
            .iter()
            .map(|&c| u32::from_le_bytes(c))
            .collect();
        let total = words.len();

        tracing::info!("Writing {total} words...");
        let mut mem = iface.memory()?;
        let mut written = 0usize;
        for chunk in words.chunks(WORD_CHUNK) {
            let addr = firmware.start_address + (written as u64) * 4;
            mem.write_32(addr, chunk)
                .with_context(|| format!("Flash write failed at 0x{addr:08X}"))?;
            written += chunk.len();
            progress((written as f64 / total as f64) * 100.0);
        }

        // Flush the flash controller's write buffer. The nRF54L RRAM holds the
        // most recently written word(s) in a small buffer and only commits them
        // to non-volatile storage on a coherency event; a MEM-AP read of the
        // RRAM forces that commit, whereas the peripheral-register writes used to
        // program it do not. Reading the tail of the freshly written region back
        // guarantees the final word is committed before the device is reset.
        // Without it the last word is silently lost (a `--verify` pass hides the
        // bug because reading the whole image back performs the same flush).
        let flush_words = total.min(WORD_CHUNK);
        if flush_words > 0 {
            let tail_addr = firmware.start_address + ((total - flush_words) as u64) * 4;
            let mut scratch = vec![0u32; flush_words];
            mem.read_32(tail_addr, &mut scratch)
                .with_context(|| format!("Flash flush read-back failed at 0x{tail_addr:08X}"))?;
        }

        tracing::info!("Firmware write completed!");
        Ok(())
    }

    /// Read the whole image back from flash and count byte mismatches against
    /// the expected firmware.
    fn verify(
        &self,
        iface: &mut dyn DebugInterface,
        firmware: &Firmware,
        progress: &mut ProgressFn,
    ) -> Result<VerifyOutcome> {
        tracing::info!("Verifying firmware (reading back entire image)...");

        let size = firmware.data.len();
        let total_words = size.div_ceil(4);
        let mut mismatches = 0usize;

        let mut mem = iface.memory()?;
        let mut buf = vec![0u32; WORD_CHUNK];
        let mut word_idx = 0usize;
        while word_idx < total_words {
            let n = WORD_CHUNK.min(total_words - word_idx);
            let addr = firmware.start_address + (word_idx as u64) * 4;
            mem.read_32(addr, &mut buf[..n])
                .with_context(|| format!("Verify read failed at 0x{addr:08X}"))?;

            for (w, word) in buf[..n].iter().enumerate() {
                let bytes = word.to_le_bytes();
                for (b, &actual) in bytes.iter().enumerate() {
                    let byte_idx = (word_idx + w) * 4 + b;
                    if byte_idx >= size {
                        break;
                    }
                    let expected = firmware.data[byte_idx];
                    if actual != expected {
                        mismatches += 1;
                        if mismatches <= 5 {
                            tracing::warn!(
                                "Verify mismatch at 0x{:08X}: expected 0x{:02X}, got 0x{:02X}",
                                firmware.start_address + byte_idx as u64,
                                expected,
                                actual
                            );
                        }
                    }
                }
            }

            word_idx += n;
            progress((word_idx as f64 / total_words as f64) * 100.0);
        }

        if mismatches > 0 {
            tracing::error!("Verification failed: {mismatches} byte mismatches in {size} bytes");
            Ok(VerifyOutcome {
                success: false,
                mismatches,
            })
        } else {
            tracing::info!("Verification passed: all {size} bytes match");
            Ok(VerifyOutcome {
                success: true,
                mismatches: 0,
            })
        }
    }

    /// Pulse the CTRL-AP RESET register to reset the device.
    fn reset(&self, iface: &mut dyn DebugInterface) -> Result<()> {
        let ap = self.ctrl_ap()?.num;
        tracing::info!("Resetting device via CTRL-AP...");

        dap_arm::write_ap(iface, ap, CTRL_AP_RESET, 2).context("Failed to assert CTRL-AP reset")?;
        sleep(Duration::from_millis(10));
        dap_arm::write_ap(iface, ap, CTRL_AP_RESET, 0)
            .context("Failed to release CTRL-AP reset")?;
        sleep(Duration::from_millis(100));
        tracing::info!("Device reset completed");
        Ok(())
    }
}
