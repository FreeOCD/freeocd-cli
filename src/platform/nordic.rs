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

use super::{PlatformHandler, ProgressFn};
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

#[derive(Debug)]
enum EraseOutcome {
    Complete,
    Retry(&'static str),
}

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

    fn attempt_erase_all(
        &self,
        iface: &mut dyn DebugInterface,
        progress: &mut ProgressFn,
        is_retry: bool,
    ) -> Result<EraseOutcome> {
        let ctrl = self.ctrl_ap()?;
        let ap = ctrl.num;
        let status = self.erase_status()?;
        let prefix = if is_retry { "[Retry] " } else { "" };

        let idr = dap_arm::read_ap(iface, ap, CTRL_AP_IDR)
            .with_context(|| format!("{prefix}Could not read CTRL-AP IDR before mass erase"))?;
        ensure!(
            idr == ctrl.idr,
            "{prefix}Unexpected CTRL-AP IDR 0x{idr:08X} (expected 0x{:08X}); mass erase not attempted",
            ctrl.idr
        );
        tracing::info!("{prefix}CTRL-AP IDR: 0x{idr:08X}");

        tracing::info!("{prefix}Resetting ERASEALL task...");
        dap_arm::write_ap(iface, ap, CTRL_AP_ERASEALL, 0)
            .with_context(|| format!("{prefix}Could not clear ERASEALL before trigger"))?;
        iface
            .flush()
            .with_context(|| format!("{prefix}Failed to flush ERASEALL clear before trigger"))?;
        sleep(Duration::from_millis(10));

        tracing::info!("{prefix}Triggering mass erase (ERASEALL)...");
        dap_arm::write_ap(iface, ap, CTRL_AP_ERASEALL, 1)
            .with_context(|| format!("{prefix}Could not trigger ERASEALL"))?;
        iface
            .flush()
            .with_context(|| format!("{prefix}Failed to flush ERASEALL trigger"))?;

        Self::wait_for_erase(iface, ap, status, progress, prefix, ERASE_TIMEOUT)
    }

    fn wait_for_erase(
        iface: &mut dyn DebugInterface,
        ap: u8,
        status: &EraseAllStatus,
        progress: &mut ProgressFn,
        prefix: &str,
        poll_limit: usize,
    ) -> Result<EraseOutcome> {
        for (phase, base, span) in [("start", 0.0, 30.0), ("complete", 30.0, 50.0)] {
            tracing::info!("{prefix}Waiting for erase to {phase}...");
            let mut busy = false;
            for i in 0..poll_limit {
                let value = dap_arm::read_ap(iface, ap, CTRL_AP_ERASEALLSTATUS).with_context(|| {
                    format!("{prefix}Could not read ERASEALLSTATUS while waiting for erase to {phase}")
                })?;
                if value == status.ready_to_reset {
                    tracing::info!("{prefix}Erase completed successfully (READYTORESET)");
                    return Ok(EraseOutcome::Complete);
                }
                if value == status.error {
                    return Ok(EraseOutcome::Retry("Erase failed with ERROR status"));
                }
                if phase == "start" && value == status.busy {
                    tracing::info!("{prefix}Erase in progress (BUSY)...");
                    busy = true;
                    break;
                }
                sleep(Duration::from_millis(100));
                progress(base + (i as f64 / poll_limit as f64) * span);
            }
            if !busy {
                return Ok(EraseOutcome::Retry(if phase == "start" {
                    "Timeout waiting for erase to start"
                } else {
                    "Timeout waiting for erase to complete"
                }));
            }
        }
        unreachable!("the completion phase returns an outcome")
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

    fn pulse_reset(iface: &mut dyn DebugInterface, ap: u8) -> Result<()> {
        dap_arm::write_ap(iface, ap, CTRL_AP_RESET, 2).context("Failed to assert CTRL-AP reset")?;
        iface
            .flush()
            .context("Failed to flush CTRL-AP reset assert")?;
        sleep(Duration::from_millis(10));
        dap_arm::write_ap(iface, ap, CTRL_AP_RESET, 0)
            .context("Failed to release CTRL-AP reset")?;
        iface
            .flush()
            .context("Failed to flush CTRL-AP reset release")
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
            let new = mem
                .read_word_32(config_addr)
                .context("Could not read back RRAMC CONFIG")?;
            tracing::info!("New RRAMC CONFIG: 0x{new:08X}");
            ensure!(new & 1 != 0, "RRAMC WEN bit not set (CONFIG: 0x{new:08X})");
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
        self.validate_verify(firmware)
    }

    fn validate_verify(&self, firmware: &Firmware) -> Result<()> {
        self.cfg
            .validate_flash_word_access(firmware.start_address, firmware.data.len())
    }

    /// Unlock the device with a CTRL-AP mass erase (with one reinit+retry
    /// fallback), then reset and confirm the device is accessible.
    fn recover(&self, iface: &mut dyn DebugInterface, progress: &mut ProgressFn) -> Result<()> {
        let ap = self.ctrl_ap()?.num;

        tracing::info!("Initializing DAP connection for recovery...");
        if let EraseOutcome::Retry(reason) = self.attempt_erase_all(iface, progress, false)? {
            tracing::warn!("{reason}; attempting fallback (reinit + retry)...");
            iface
                .reinitialize()
                .context("Reinitialize before fallback erase failed")?;
            sleep(Duration::from_millis(200));
            if let EraseOutcome::Retry(retry_reason) =
                self.attempt_erase_all(iface, progress, true)?
            {
                bail!("Mass erase failed: {reason}; fallback erase failed: {retry_reason}");
            }
        }

        progress(80.0);

        // Reset the device after erase.
        sleep(Duration::from_millis(10));
        tracing::info!("Resetting device...");
        Self::pulse_reset(iface, ap).context("Could not reset device after erase")?;
        dap_arm::write_ap(iface, ap, CTRL_AP_ERASEALL, 0)
            .context("Could not clear ERASEALL after reset")?;
        iface
            .flush()
            .context("Failed to flush ERASEALL clear after reset")?;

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
            progress((written as f64 / total as f64) * 99.0);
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

        progress(100.0);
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
    ) -> Result<()> {
        tracing::info!("Verifying firmware (reading back entire image)...");

        let size = firmware.data.len();
        let total_words = size.div_ceil(4);
        let mut mismatches = 0usize;
        let mut first_mismatch = None;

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
                        let addr = firmware.start_address + byte_idx as u64;
                        first_mismatch.get_or_insert((addr, expected, actual));
                        if mismatches <= 5 {
                            tracing::warn!(
                                "Verify mismatch at 0x{addr:08X}: expected 0x{expected:02X}, got 0x{actual:02X}"
                            );
                        }
                    }
                }
            }

            word_idx += n;
            progress((word_idx as f64 / total_words as f64) * 100.0);
        }

        if let Some((addr, expected, actual)) = first_mismatch {
            bail!(
                "Verification failed: {mismatches} byte mismatch(es); first at 0x{addr:08X}: expected 0x{expected:02X}, got 0x{actual:02X}"
            );
        }
        tracing::info!("Verification passed: all {size} bytes match");
        Ok(())
    }

    /// Pulse the CTRL-AP RESET register to reset the device.
    fn reset(&self, iface: &mut dyn DebugInterface) -> Result<()> {
        let ap = self.ctrl_ap()?.num;
        tracing::info!("Resetting device via CTRL-AP...");

        Self::pulse_reset(iface, ap)?;
        sleep(Duration::from_millis(100));
        tracing::info!("Device reset completed");
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dap::arm::TargetMemory;

    struct EraseStatusProbe(Option<u32>);

    impl DebugInterface for EraseStatusProbe {
        fn reinitialize(&mut self) -> Result<()> {
            unreachable!()
        }

        fn read_raw_ap(&mut self, ap: u8, reg: u64) -> Result<u32> {
            assert_eq!((ap, reg), (2, CTRL_AP_ERASEALLSTATUS));
            self.0.context("debug port disconnected")
        }

        fn write_raw_ap(&mut self, _: u8, _: u64, _: u32) -> Result<()> {
            unreachable!()
        }

        fn flush(&mut self) -> Result<()> {
            unreachable!()
        }

        fn memory(&mut self) -> Result<Box<dyn TargetMemory + '_>> {
            unreachable!()
        }
    }

    #[derive(Debug, PartialEq, Eq)]
    enum ResetTransfer {
        Write(u32),
        Flush,
    }

    #[derive(Default)]
    struct ResetProbe {
        transfers: Vec<ResetTransfer>,
        fail_after_writing: Option<u32>,
    }

    impl DebugInterface for ResetProbe {
        fn reinitialize(&mut self) -> Result<()> {
            unreachable!()
        }

        fn read_raw_ap(&mut self, _: u8, _: u64) -> Result<u32> {
            unreachable!()
        }

        fn write_raw_ap(&mut self, ap: u8, reg: u64, value: u32) -> Result<()> {
            assert_eq!((ap, reg), (2, CTRL_AP_RESET));
            self.transfers.push(ResetTransfer::Write(value));
            Ok(())
        }

        fn flush(&mut self) -> Result<()> {
            let should_fail = self
                .fail_after_writing
                .is_some_and(|value| self.transfers.last() == Some(&ResetTransfer::Write(value)));
            self.transfers.push(ResetTransfer::Flush);
            ensure!(!should_fail, "probe disconnected while sending reset");
            Ok(())
        }

        fn memory(&mut self) -> Result<Box<dyn TargetMemory + '_>> {
            unreachable!()
        }
    }

    #[test]
    fn reset_flushes_after_each_write() {
        use ResetTransfer::{Flush, Write};
        let mut probe = ResetProbe::default();

        NordicHandler::pulse_reset(&mut probe, 2).unwrap();
        assert_eq!(probe.transfers, [Write(2), Flush, Write(0), Flush]);
    }

    #[test]
    fn reset_flush_failure_reports_the_phase_and_stops() {
        use ResetTransfer::{Flush, Write};
        let both_phases = [Write(2), Flush, Write(0), Flush];
        for (value, phase, transfers) in [(2, "assert", 2), (0, "release", 4)] {
            let mut probe = ResetProbe {
                fail_after_writing: Some(value),
                ..Default::default()
            };

            let err = NordicHandler::pulse_reset(&mut probe, 2).unwrap_err();
            assert_eq!(
                err.to_string(),
                format!("Failed to flush CTRL-AP reset {phase}")
            );
            assert_eq!(
                err.root_cause().to_string(),
                "probe disconnected while sending reset"
            );
            assert_eq!(probe.transfers, both_phases[..transfers]);
        }
    }

    #[derive(Debug, PartialEq, Eq)]
    enum RecoveryTransfer {
        Read(u64),
        Write(u64, u32),
        Flush,
        Reinitialize,
    }

    struct RecoveryProbe {
        config: TargetConfig,
        transfers: Vec<RecoveryTransfer>,
        fail_at: Option<usize>,
    }

    impl DebugInterface for RecoveryProbe {
        fn reinitialize(&mut self) -> Result<()> {
            self.transfers.push(RecoveryTransfer::Reinitialize);
            Ok(())
        }

        fn read_raw_ap(&mut self, ap: u8, reg: u64) -> Result<u32> {
            let ctrl = self.config.ctrl_ap.as_ref().unwrap();
            assert_eq!(ap, ctrl.num);
            self.transfers.push(RecoveryTransfer::Read(reg));
            Ok(match reg {
                CTRL_AP_IDR => ctrl.idr,
                CTRL_AP_ERASEALLSTATUS => {
                    self.config
                        .erase_all_status
                        .as_ref()
                        .unwrap()
                        .ready_to_reset
                }
                CTRL_AP_ERASEPROTECTSTATUS => 1,
                _ => unreachable!(),
            })
        }

        fn write_raw_ap(&mut self, ap: u8, reg: u64, value: u32) -> Result<()> {
            assert_eq!(ap, self.config.ctrl_ap.as_ref().unwrap().num);
            self.transfers.push(RecoveryTransfer::Write(reg, value));
            Ok(())
        }

        fn flush(&mut self) -> Result<()> {
            self.transfers.push(RecoveryTransfer::Flush);
            ensure!(
                Some(self.transfers.len()) != self.fail_at,
                "probe disconnected while flushing recovery writes"
            );
            Ok(())
        }

        fn memory(&mut self) -> Result<Box<dyn TargetMemory + '_>> {
            unreachable!()
        }
    }

    const RECOVERY_TRANSFERS: [RecoveryTransfer; 15] = {
        use RecoveryTransfer::{Flush, Read, Reinitialize, Write};
        [
            Read(CTRL_AP_IDR),
            Write(CTRL_AP_ERASEALL, 0),
            Flush,
            Write(CTRL_AP_ERASEALL, 1),
            Flush,
            Read(CTRL_AP_ERASEALLSTATUS),
            Write(CTRL_AP_RESET, 2),
            Flush,
            Write(CTRL_AP_RESET, 0),
            Flush,
            Write(CTRL_AP_ERASEALL, 0),
            Flush,
            Reinitialize,
            Read(CTRL_AP_IDR),
            Read(CTRL_AP_ERASEPROTECTSTATUS),
        ]
    };

    #[test]
    fn recovery_flushes_each_eraseall_write_before_continuing() {
        let config = crate::targets::load_target("nordic/nrf54/nrf54l15").unwrap();
        let handler = NordicHandler::new(config.clone());
        let mut probe = RecoveryProbe {
            config,
            transfers: Vec::new(),
            fail_at: None,
        };

        handler.recover(&mut probe, &mut |_| {}).unwrap();
        assert_eq!(probe.transfers, RECOVERY_TRANSFERS);
    }

    #[test]
    fn eraseall_flush_failure_reports_the_phase_and_stops() {
        let config = crate::targets::load_target("nordic/nrf54/nrf54l15").unwrap();
        let handler = NordicHandler::new(config.clone());
        for (fail_at, phase) in [
            (3, "clear before trigger"),
            (5, "trigger"),
            (12, "clear after reset"),
        ] {
            let mut probe = RecoveryProbe {
                config: config.clone(),
                transfers: Vec::new(),
                fail_at: Some(fail_at),
            };
            let err = handler.recover(&mut probe, &mut |_| {}).unwrap_err();
            assert_eq!(err.to_string(), format!("Failed to flush ERASEALL {phase}"));
            assert_eq!(
                err.root_cause().to_string(),
                "probe disconnected while flushing recovery writes"
            );
            assert_eq!(probe.transfers, RECOVERY_TRANSFERS[..fail_at]);
        }
    }

    #[test]
    fn erase_status_read_failure_is_not_a_timeout() {
        let target = crate::targets::load_target("nordic/nrf54/nrf54l15").unwrap();
        let status = target.erase_all_status.unwrap();
        let poll = |value| {
            NordicHandler::wait_for_erase(
                &mut EraseStatusProbe(value),
                2,
                &status,
                &mut |_| {},
                "",
                1,
            )
        };

        let error = poll(None).unwrap_err();
        assert_eq!(
            error.to_string(),
            "Could not read ERASEALLSTATUS while waiting for erase to start"
        );
        assert_eq!(error.root_cause().to_string(), "debug port disconnected");
        assert!(matches!(
            poll(Some(status.ready)).unwrap(),
            EraseOutcome::Retry("Timeout waiting for erase to start")
        ));
        assert!(matches!(
            poll(Some(status.busy)).unwrap(),
            EraseOutcome::Retry("Timeout waiting for erase to complete")
        ));
        assert!(matches!(
            poll(Some(status.ready_to_reset)).unwrap(),
            EraseOutcome::Complete
        ));
    }
}
