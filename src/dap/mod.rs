// Copyright (c) 2026, FreeOCD
// SPDX-License-Identifier: BSD-3-Clause

//! Debug probe access via probe-rs.
//!
//! This module is the only place that knows how a probe is enumerated, selected
//! and opened. Everything above it operates on the debug interface abstraction,
//! so a future non-USB transport (e.g. a Bluetooth LE CMSIS-DAP
//! probe implemented as a custom `probe_rs::probe::DebugProbe`) can be slotted
//! in here without changing the platform/flash/RTT layers.

pub mod arm;

use anyhow::{anyhow, bail, Context, Result};
use probe_rs::architecture::arm::sequences::DefaultArmSequence;
use probe_rs::probe::{list::Lister, DebugProbeInfo, DebugProbeSelector, WireProtocol};

use arm::{DebugInterface, ProbeInterface};

pub const MAX_SWD_SPEED_KHZ: u32 = u32::MAX / 1_000;

/// Options controlling probe selection and configuration.
#[derive(Debug, Default, Clone)]
pub struct ProbeOptions {
    /// Optional probe selector string, e.g. `"2886:000c"` or `"vid:pid:serial"`.
    pub selector: Option<String>,
    /// Optional SWD clock speed in kHz.
    pub speed_khz: Option<u32>,
}

#[derive(Clone, Copy)]
pub enum ProbeSelection {
    RequireExplicit,
    FirstAvailable,
}

/// List all connected debug probes.
pub fn list_probes() -> Vec<DebugProbeInfo> {
    Lister::new().list_all()
}

/// Open a probe and initialize the ARM debug interface (SWD).
///
/// Uses [`DefaultArmSequence`], which brings up the debug port without needing
/// a chip-specific target definition. This is sufficient to reach the Nordic
/// CTRL-AP (for recovery) and the MEM-AP (for flashing / RTT).
pub fn open_interface(
    opts: &ProbeOptions,
    selection: ProbeSelection,
) -> Result<Box<dyn DebugInterface>> {
    let lister = Lister::new();
    let selector = select_probe(opts.selector.as_deref(), selection, || lister.list_all())?;

    let mut probe = lister
        .open(selector)
        .context("Failed to open the selected debug probe")?;
    tracing::info!("Opened probe: {}", probe.get_name());

    if let Err(err) = probe.select_protocol(WireProtocol::Swd) {
        tracing::warn!("Could not select SWD protocol: {err}");
    }
    if let Some(khz) = opts.speed_khz {
        match probe.set_speed(khz) {
            Ok(actual) => tracing::info!("Probe speed set to {actual} kHz"),
            Err(err) => tracing::warn!("Could not set speed to {khz} kHz: {err}"),
        }
    }

    probe
        .attach_to_unspecified()
        .context("Failed to attach to the debug probe")?;

    let interface = probe
        .try_into_arm_debug_interface(DefaultArmSequence::create())
        .map_err(|(_probe, err)| anyhow!("Failed to initialize ARM debug interface: {err}"))?;

    Ok(Box::new(ProbeInterface(interface)))
}

fn select_probe(
    explicit: Option<&str>,
    selection: ProbeSelection,
    list: impl FnOnce() -> Vec<DebugProbeInfo>,
) -> Result<DebugProbeSelector> {
    if let Some(raw) = explicit {
        let selector: DebugProbeSelector = raw
            .parse()
            .with_context(|| format!("Invalid --probe selector: {raw}"))?;
        if matches!(selection, ProbeSelection::RequireExplicit) {
            let probes = list();
            let matching: Vec<_> = probes
                .iter()
                .filter(|probe| selector.matches_probe(probe))
                .collect();
            if matching.len() > 1 {
                let names = matching
                    .iter()
                    .map(|probe| format!("  {probe}"))
                    .collect::<Vec<_>>()
                    .join("\n");
                bail!("--probe selector '{raw}' matches multiple probes. Disambiguate with --probe VID:PID:SERIAL.\nMatching probes:\n{names}");
            }
        }
        return Ok(selector);
    }
    let probes = list();
    match probes.len() {
        0 => bail!("No debug probes found. Connect a CMSIS-DAP probe and try again."),
        1 => {}
        n if matches!(selection, ProbeSelection::RequireExplicit) => {
            bail!("{n} probes found; specify --probe to choose one. Run `freeocd list` to see connected probes.");
        }
        n => tracing::warn!("{n} probes found; using the first. Use --probe to choose."),
    }
    selector_string(&probes[0])
        .parse()
        .context("Invalid selector for the detected probe")
}

/// Build a probe-rs selector string (`vid:pid` or `vid:pid:serial`, hex) from
/// probe info.
fn selector_string(info: &DebugProbeInfo) -> String {
    match &info.serial_number {
        Some(serial) => format!("{:04x}:{:04x}:{}", info.vendor_id, info.product_id, serial),
        None => format!("{:04x}:{:04x}", info.vendor_id, info.product_id),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use probe_rs::probe::cmsisdap::CmsisDapFactory;

    fn probes(count: usize) -> Vec<DebugProbeInfo> {
        (0..count)
            .map(|i| {
                DebugProbeInfo::new(
                    "test probe",
                    0x1234,
                    0x5678,
                    Some(i.to_string()),
                    &CmsisDapFactory,
                    None,
                    false,
                )
            })
            .collect()
    }

    #[test]
    fn destructive_selection_requires_an_explicit_probe_only_when_multiple_exist() {
        let policy = ProbeSelection::RequireExplicit;
        assert!(select_probe(None, policy, || probes(0))
            .unwrap_err()
            .to_string()
            .contains("No debug probes found"));
        assert_eq!(
            select_probe(None, policy, || probes(1))
                .unwrap()
                .serial_number
                .as_deref(),
            Some("0")
        );
        assert!(select_probe(None, policy, || probes(2))
            .unwrap_err()
            .to_string()
            .contains("specify --probe"));
        assert_eq!(
            select_probe(Some("1234:5678:1"), policy, || probes(2))
                .unwrap()
                .serial_number
                .as_deref(),
            Some("1")
        );
        assert_eq!(
            select_probe(None, ProbeSelection::FirstAvailable, || probes(2))
                .unwrap()
                .serial_number
                .as_deref(),
            Some("0")
        );
    }

    #[test]
    fn destructive_selection_rejects_an_ambiguous_vid_pid() {
        let policy = ProbeSelection::RequireExplicit;
        let error = select_probe(Some("1234:5678"), policy, || probes(2))
            .unwrap_err()
            .to_string();
        assert!(error.contains("matches multiple probes"));
        assert!(error.contains("VID:PID:SERIAL"));
        assert!(error.contains("test probe -- 1234:5678:0"));
        assert!(error.contains("test probe -- 1234:5678:1"));

        let selector = select_probe(Some("1234:5678:1"), policy, || probes(2)).unwrap();
        assert_eq!(selector.serial_number.as_deref(), Some("1"));
    }
}
