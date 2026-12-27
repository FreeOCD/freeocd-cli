// Copyright (c) 2026, FreeOCD
// SPDX-License-Identifier: BSD-3-Clause

//! Operation orchestration: ties together targets, probe access, platform
//! handlers and RTT for each CLI subcommand.

use std::io::{self, Read, Write};
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc};
use std::thread;
use std::time::Duration;

use anyhow::{bail, Context, Result};
use indicatif::{ProgressBar, ProgressStyle};
use serde::Serialize;

use crate::cli::{FlashArgs, ListArgs, ListFormat, RttArgs, TargetArgs, VerifyArgs};
use crate::dap::{
    self,
    arm::{DebugInterface, TargetMemory},
    ProbeSelection,
};
use crate::dapjs::rtt::{Rtt, RttConfig, UpReadAck};
use crate::hex::{self, Firmware};
use crate::platform;
use crate::targets::{self, TargetConfig};

const MAX_HEX_FILE_SIZE: u64 = 64 * 1024 * 1024;
const RTT_INPUT_QUEUE_CAPACITY: usize = 8;
const RTT_INPUT_CHUNK_SIZE: usize = 256;

/// `list`: show connected probes and available targets.
pub fn run_list(args: &ListArgs) -> Result<()> {
    let probes = dap::list_probes();
    let mut stdout = std::io::stdout().lock();
    if matches!(args.format, ListFormat::Json) {
        #[derive(Serialize)]
        struct ListedProbe<'a> {
            identifier: &'a str,
            vendor_id: u16,
            product_id: u16,
            serial_number: Option<&'a str>,
        }

        let probes: Vec<_> = probes
            .iter()
            .map(|p| ListedProbe {
                identifier: &p.identifier,
                vendor_id: p.vendor_id,
                product_id: p.product_id,
                serial_number: p.serial_number.as_deref(),
            })
            .collect();
        let targets = targets::list_targets()?;
        serde_json::to_writer(
            &mut stdout,
            &serde_json::json!({ "probes": probes, "targets": targets }),
        )?;
        writeln!(stdout)?;
        return Ok(());
    }

    let filters = targets::load_probe_filters();
    writeln!(&mut stdout, "Connected probes:")?;
    if probes.is_empty() {
        writeln!(&mut stdout, "  (none found)")?;
    } else {
        for (i, p) in probes.iter().enumerate() {
            let note = filters
                .iter()
                .find(|f| f.vid == p.vendor_id)
                .map(|f| match &f.comment {
                    // The comment is formatted "Vendor — Products"; show the vendor part.
                    Some(c) => format!("  [{}]", c.split('—').next().unwrap_or(c).trim()),
                    None => "  [known CMSIS-DAP vendor]".to_string(),
                })
                .unwrap_or_default();
            let serial = p.serial_number.as_deref().unwrap_or("-");
            writeln!(
                &mut stdout,
                "  {i}: {} ({:04x}:{:04x}) serial={serial}{note}",
                p.identifier, p.vendor_id, p.product_id
            )?;
        }
    }

    writeln!(&mut stdout, "\nAvailable targets:")?;
    for t in targets::list_targets()? {
        writeln!(
            &mut stdout,
            "  {} — {} [{}]",
            t.id,
            t.name,
            t.capabilities.join(", ")
        )?;
        if !t.description.is_empty() {
            writeln!(&mut stdout, "       {}", t.description)?;
        }
    }
    Ok(())
}

/// `flash`: recover, flash, optionally verify, then reset.
pub fn run_flash(args: &FlashArgs) -> Result<()> {
    let target = targets::load_target(&args.target)?;
    flash_firmware(
        &target,
        args.verify,
        || read_firmware(&args.file),
        || dap::open_interface(&args.probe.to_options(), ProbeSelection::RequireExplicit),
    )
}

fn flash_firmware(
    target: &TargetConfig,
    verify: bool,
    read: impl FnOnce() -> Result<Firmware>,
    open: impl FnOnce() -> Result<Box<dyn DebugInterface>>,
) -> Result<()> {
    ensure_capability(target, "flash")?;
    ensure_capability(target, "recover")?;
    if verify {
        ensure_capability(target, "verify")?;
    }
    let firmware = read()?;
    let handler = platform::handler_for(target)?;
    handler.validate_flash(&firmware)?;
    let mut iface = open()?;

    run_with_bar("recover", |cb| handler.recover(iface.as_mut(), cb))?;
    // Re-establish the debug port after the reset triggered by recovery.
    iface
        .reinitialize()
        .context("Reinitialize after recovery failed")?;

    run_with_bar("flash", |cb| handler.flash(iface.as_mut(), &firmware, cb))?;

    if verify {
        run_with_bar("verify", |cb| handler.verify(iface.as_mut(), &firmware, cb))?;
    }

    handler.reset(iface.as_mut())?;
    tracing::info!("Flash completed successfully");
    Ok(())
}

/// `recover`: mass-erase (unlock), then reset.
pub fn run_recover(args: &TargetArgs) -> Result<()> {
    let target = targets::load_target(&args.target)?;
    ensure_capability(&target, "recover")?;
    let handler = platform::handler_for(&target)?;
    let mut iface = dap::open_interface(&args.probe.to_options(), ProbeSelection::RequireExplicit)?;

    run_with_bar("recover", |cb| handler.recover(iface.as_mut(), cb))?;
    handler.reset(iface.as_mut())?;
    tracing::info!("Recover completed successfully");
    Ok(())
}

/// `verify`: read back flash and compare against a firmware file.
pub fn run_verify(args: &VerifyArgs) -> Result<()> {
    let target = targets::load_target(&args.target)?;
    verify_firmware(
        &target,
        || read_firmware(&args.file),
        || dap::open_interface(&args.probe.to_options(), ProbeSelection::FirstAvailable),
    )
}

fn verify_firmware(
    target: &TargetConfig,
    read: impl FnOnce() -> Result<Firmware>,
    open: impl FnOnce() -> Result<Box<dyn DebugInterface>>,
) -> Result<()> {
    ensure_capability(target, "verify")?;
    let firmware = read()?;
    let handler = platform::handler_for(target)?;
    handler.validate_verify(&firmware)?;
    let mut iface = open()?;

    run_with_bar("verify", |cb| handler.verify(iface.as_mut(), &firmware, cb))?;
    tracing::info!("Verification passed");
    Ok(())
}

/// `reset`: reset the target device.
pub fn run_reset(args: &TargetArgs) -> Result<()> {
    let target = targets::load_target(&args.target)?;
    let handler = platform::handler_for(&target)?;
    let mut iface = dap::open_interface(&args.probe.to_options(), ProbeSelection::RequireExplicit)?;
    handler.reset(iface.as_mut())?;
    Ok(())
}

/// `rtt`: open a bidirectional SEGGER RTT terminal.
pub fn run_rtt(args: &RttArgs) -> Result<()> {
    let target = targets::load_target(&args.target)?;
    ensure_capability(&target, "rtt")?;
    let mut config = RttConfig::default();
    if let Some(addr) = args.scan_addr {
        config.scan_start = addr;
    } else if let Some(sram) = &target.sram {
        config.scan_start = sram.address;
    }
    if let Some(range) = args.scan_range {
        config.scan_range = range;
    }
    config.validate()?;

    let selection = if args.reset {
        ProbeSelection::RequireExplicit
    } else {
        ProbeSelection::FirstAvailable
    };
    let mut iface = dap::open_interface(&args.probe.to_options(), selection)?;

    if args.reset {
        let handler = platform::handler_for(&target)?;
        handler.reset(iface.as_mut())?;
        iface
            .reinitialize()
            .context("Reinitialize after RTT reset failed")?;
    }

    let running = Arc::new(AtomicBool::new(true));
    let handler_running = running.clone();
    let polling_thread = thread::current();
    ctrlc::set_handler(move || {
        handler_running.store(false, Ordering::SeqCst);
        polling_thread.unpark();
    })
    .context("Failed to install RTT Ctrl-C handler")?;
    let cancelled = || !running.load(Ordering::SeqCst);

    let mut mem = iface.memory()?;
    let Some(rtt) = Rtt::attach(mem.as_mut(), &config, cancelled)? else {
        tracing::info!("RTT scan cancelled");
        return Ok(());
    };
    let (up, down) = rtt.channel_counts();
    tracing::info!("RTT attached: {up} up slot(s), {down} down slot(s). Press Ctrl-C to exit.");
    let (up_active, down_active) = rtt.channel_zero_availability();

    // Read stdin on a background thread and forward to the polling loop.
    let (tx, rx) = mpsc::sync_channel::<Vec<u8>>(RTT_INPUT_QUEUE_CAPACITY);
    if down_active {
        let running = running.clone();
        thread::spawn(move || {
            let mut stdin = std::io::stdin().lock();
            let mut buf = [0u8; RTT_INPUT_CHUNK_SIZE];
            while running.load(Ordering::SeqCst) {
                match stdin.read(&mut buf) {
                    Ok(0) => break,
                    Ok(n) => {
                        if tx.send(buf[..n].to_vec()).is_err() {
                            break;
                        }
                    }
                    Err(_) => break,
                }
            }
        });
    }

    let output = up_active
        .then(|| RttOutput::spawn(io::stdout()))
        .transpose()
        .context("Failed to start RTT output thread")?;
    let mut terminal = RttTerminal {
        output,
        input: down_active.then(|| (rx, PendingRttInput::default())),
    };
    terminal.run(
        &rtt,
        mem.as_mut(),
        Duration::from_millis(args.poll_ms),
        cancelled,
    )?;

    tracing::info!("RTT terminal closed");
    Ok(())
}

struct RttTerminal {
    output: Option<RttOutput>,
    input: Option<(mpsc::Receiver<Vec<u8>>, PendingRttInput)>,
}

impl RttTerminal {
    fn run(
        &mut self,
        rtt: &Rtt,
        mem: &mut dyn TargetMemory,
        poll: Duration,
        cancelled: impl Fn() -> bool,
    ) -> Result<()> {
        while !cancelled() {
            self.tick(rtt, mem, &cancelled)?;
            if !cancelled() {
                thread::park_timeout(poll);
            }
        }
        Ok(())
    }

    fn tick(
        &mut self,
        rtt: &Rtt,
        mem: &mut dyn TargetMemory,
        cancelled: impl Fn() -> bool,
    ) -> Result<()> {
        if let Some(output) = &mut self.output {
            output.poll(rtt, mem)?;
        }
        if let Some((rx, pending)) = &mut self.input {
            pending.flush(rx, rtt, mem, cancelled)?;
        }
        Ok(())
    }
}

struct RttOutput {
    chunks: mpsc::SyncSender<Vec<u8>>,
    outcomes: mpsc::Receiver<io::Result<()>>,
    in_flight: Option<UpReadAck>,
}

impl RttOutput {
    fn spawn(mut sink: impl Write + Send + 'static) -> io::Result<Self> {
        let (chunks, pending) = mpsc::sync_channel::<Vec<u8>>(1);
        let (completed, outcomes) = mpsc::channel();
        let polling_thread = thread::current();
        thread::Builder::new().spawn(move || {
            while let Ok(data) = pending.recv() {
                let result = sink.write_all(&data).and_then(|()| sink.flush());
                if completed.send(result).is_err() {
                    break;
                }
                polling_thread.unpark();
            }
        })?;
        Ok(Self {
            chunks,
            outcomes,
            in_flight: None,
        })
    }

    fn poll(&mut self, rtt: &Rtt, mem: &mut dyn TargetMemory) -> Result<()> {
        if let Some(ack) = self.in_flight.take() {
            match self.outcomes.try_recv() {
                Ok(result) => {
                    result?;
                    ack.commit(mem)?;
                }
                Err(mpsc::TryRecvError::Empty) => {
                    self.in_flight = Some(ack);
                    return Ok(());
                }
                Err(err) => return Err(err).context("RTT output thread stopped"),
            }
        }
        if let Some((data, ack)) = rtt.read_up(mem, 0)? {
            self.chunks
                .try_send(data)
                .context("Failed to queue RTT output")?;
            self.in_flight = Some(ack);
        }
        Ok(())
    }
}

#[derive(Default)]
struct PendingRttInput {
    chunk: Vec<u8>,
    sent: usize,
}

impl PendingRttInput {
    fn flush(
        &mut self,
        rx: &mpsc::Receiver<Vec<u8>>,
        rtt: &Rtt,
        mem: &mut dyn TargetMemory,
        cancelled: impl Fn() -> bool,
    ) -> Result<()> {
        for _ in 0..RTT_INPUT_QUEUE_CAPACITY {
            if cancelled() {
                break;
            }
            if self.sent == self.chunk.len() {
                let Ok(chunk) = rx.try_recv() else { break };
                self.chunk = chunk;
                self.sent = 0;
            }
            self.sent += rtt.write_down(mem, 0, &self.chunk[self.sent..])?;
            if self.sent < self.chunk.len() {
                break;
            }
        }
        Ok(())
    }
}

/// Run an operation with a percentage progress bar.
fn run_with_bar<T>(
    label: &str,
    op: impl FnOnce(&mut platform::ProgressFn) -> Result<T>,
) -> Result<T> {
    let bar = ProgressBar::new(100);
    bar.set_style(
        ProgressStyle::with_template("{prefix:>8} [{bar:40}] {pos:>3}%")
            .expect("valid template")
            .progress_chars("=>-"),
    );
    bar.set_prefix(label.to_string());

    let mut cb = |p: f64| bar.set_position(p.round() as u64);
    let result = op(&mut cb);
    if result.is_ok() {
        bar.finish_and_clear();
    } else {
        bar.abandon();
    }
    result
}

/// Read and parse an Intel HEX firmware file.
fn read_firmware(path: &Path) -> Result<Firmware> {
    let mut content = String::new();
    std::fs::File::open(path)
        .and_then(|file| {
            file.take(MAX_HEX_FILE_SIZE + 1)
                .read_to_string(&mut content)
        })
        .with_context(|| format!("Failed to read firmware file {}", path.display()))?;
    if content.len() as u64 > MAX_HEX_FILE_SIZE {
        bail!(
            "Firmware file {} exceeds the {MAX_HEX_FILE_SIZE}-byte limit",
            path.display()
        );
    }
    let firmware = hex::parse_intel_hex(&content)?;
    tracing::info!(
        "Loaded {} bytes from {} (start 0x{:08X})",
        firmware.size,
        path.display(),
        firmware.start_address
    );
    Ok(firmware)
}

/// Ensure the target advertises a capability (no-op if it lists none).
fn ensure_capability(target: &TargetConfig, capability: &str) -> Result<()> {
    if !target.capabilities.is_empty() && !target.has_capability(capability) {
        bail!(
            "Target '{}' does not support '{}' (capabilities: {})",
            target.id,
            capability,
            target.capabilities.join(", ")
        );
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dap::arm::TargetMemory;
    use std::cell::RefCell;
    use std::rc::Rc;

    const TARGET: &str = "nordic/nrf54/nrf54l15";

    struct RttMemory([u8; 128]);

    impl TargetMemory for RttMemory {
        fn read_8(&mut self, addr: u64, data: &mut [u8]) -> Result<()> {
            let addr = addr as usize;
            data.copy_from_slice(&self.0[addr..addr + data.len()]);
            Ok(())
        }

        fn write_8(&mut self, addr: u64, data: &[u8]) -> Result<()> {
            let addr = addr as usize;
            self.0[addr..addr + data.len()].copy_from_slice(data);
            Ok(())
        }

        fn read_32(&mut self, _: u64, _: &mut [u32]) -> Result<()> {
            unreachable!()
        }

        fn write_32(&mut self, _: u64, _: &[u32]) -> Result<()> {
            unreachable!()
        }

        fn read_word_32(&mut self, addr: u64) -> Result<u32> {
            let mut bytes = [0; 4];
            self.read_8(addr, &mut bytes)?;
            Ok(u32::from_le_bytes(bytes))
        }

        fn write_word_32(&mut self, addr: u64, word: u32) -> Result<()> {
            self.write_8(addr, &word.to_le_bytes())
        }

        fn flush(&mut self) -> Result<()> {
            Ok(())
        }
    }

    fn up_ring(with_down: bool) -> (RttMemory, Rtt) {
        let mut mem = RttMemory([0; 128]);
        mem.0[..10].copy_from_slice(b"SEGGER RTT");
        mem.0[80..83].copy_from_slice(b"log");
        for (addr, word) in [(16, 1), (28, 80), (32, 16), (36, 3)] {
            mem.write_word_32(addr, word).unwrap();
        }
        if with_down {
            for (addr, word) in [(20, 1), (52, 96), (56, 16)] {
                mem.write_word_32(addr, word).unwrap();
            }
        }
        let rtt = Rtt::attach(
            &mut mem,
            &RttConfig {
                scan_start: 0,
                scan_range: 48,
                ..Default::default()
            },
            || false,
        )
        .unwrap()
        .unwrap();
        (mem, rtt)
    }

    #[test]
    fn rtt_closed_stdout_leaves_the_read_offset_unchanged() {
        for buffered in [false, true] {
            let (mut mem, rtt) = up_ring(false);
            let (reader, writer) = io::pipe().unwrap();
            drop(reader);
            let sink: Box<dyn Write + Send> = if buffered {
                Box::new(io::BufWriter::new(writer))
            } else {
                Box::new(writer)
            };
            let mut terminal = RttTerminal {
                output: Some(RttOutput::spawn(sink).unwrap()),
                input: None,
            };
            let error = terminal
                .run(&rtt, &mut mem, Duration::from_millis(10), || false)
                .unwrap_err();
            assert_eq!(
                error.downcast_ref::<io::Error>().unwrap().kind(),
                io::ErrorKind::BrokenPipe
            );
            assert_eq!(mem.read_word_32(40).unwrap(), 0);
        }
    }

    #[test]
    fn rtt_delivers_stdin_while_stdout_is_blocked() {
        let (mut mem, rtt) = up_ring(true);
        assert_eq!(rtt.channel_zero_availability(), (true, true));
        let (started, entered_write) = mpsc::channel();
        let (release, unblock) = mpsc::channel();
        let (tx, rx) = mpsc::sync_channel(RTT_INPUT_QUEUE_CAPACITY);
        let mut terminal = RttTerminal {
            output: Some(
                RttOutput::spawn(BlockedOutput {
                    started,
                    release: unblock,
                })
                .unwrap(),
            ),
            input: Some((rx, PendingRttInput::default())),
        };
        terminal.tick(&rtt, &mut mem, || false).unwrap();
        entered_write.recv_timeout(Duration::from_secs(5)).unwrap();

        tx.send(b"x".to_vec()).unwrap();
        terminal.tick(&rtt, &mut mem, || false).unwrap();
        assert_eq!(mem.read_word_32(60).unwrap(), 1);
        assert_eq!(mem.0[96], b'x');
        assert_eq!(mem.read_word_32(40).unwrap(), 0);

        release.send(()).unwrap();
        let deadline = std::time::Instant::now() + Duration::from_secs(5);
        while mem.read_word_32(40).unwrap() == 0 {
            assert!(std::time::Instant::now() < deadline);
            terminal.tick(&rtt, &mut mem, || false).unwrap();
            if mem.read_word_32(40).unwrap() == 0 {
                thread::park_timeout(deadline.saturating_duration_since(std::time::Instant::now()));
            }
        }
        assert_eq!(mem.read_word_32(40).unwrap(), 3);
    }

    struct BlockedOutput {
        started: mpsc::Sender<()>,
        release: mpsc::Receiver<()>,
    }

    impl Write for BlockedOutput {
        fn write(&mut self, data: &[u8]) -> io::Result<usize> {
            assert_eq!(data, b"log");
            self.started.send(()).unwrap();
            self.release.recv_timeout(Duration::from_secs(5)).unwrap();
            Ok(data.len())
        }

        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    #[test]
    fn rtt_cancels_while_stdout_is_blocked_without_acknowledging_the_chunk() {
        let (started, entered_write) = mpsc::channel();
        let (release, unblock) = mpsc::channel();
        let (exited, completion) = mpsc::channel();
        let cancelled = Arc::new(AtomicBool::new(false));
        let worker_cancelled = cancelled.clone();
        let poller = thread::spawn(move || {
            let (mut mem, rtt) = up_ring(false);
            let mut terminal = RttTerminal {
                output: Some(
                    RttOutput::spawn(BlockedOutput {
                        started,
                        release: unblock,
                    })
                    .unwrap(),
                ),
                input: None,
            };
            terminal
                .run(&rtt, &mut mem, Duration::from_secs(5), || {
                    worker_cancelled.load(Ordering::SeqCst)
                })
                .unwrap();
            exited.send(mem.read_word_32(40).unwrap()).unwrap();
        });
        entered_write.recv_timeout(Duration::from_secs(5)).unwrap();
        cancelled.store(true, Ordering::SeqCst);
        poller.thread().unpark();
        let result = completion.recv_timeout(Duration::from_secs(2));
        release.send(()).unwrap();
        poller.join().unwrap();
        assert_eq!(result.unwrap(), 0);
    }

    #[test]
    fn rtt_drains_a_256_byte_stdin_chunk_across_a_16_byte_ring() {
        let mut mem = RttMemory([0; 128]);
        mem.0[..10].copy_from_slice(b"SEGGER RTT");
        mem.write_word_32(20, 1).unwrap();
        mem.write_word_32(28, 64).unwrap();
        mem.write_word_32(32, 16).unwrap();
        let rtt = Rtt::attach(
            &mut mem,
            &RttConfig {
                scan_start: 0,
                scan_range: 48,
                ..Default::default()
            },
            || false,
        )
        .unwrap()
        .unwrap();
        let (tx, rx) = mpsc::sync_channel(RTT_INPUT_QUEUE_CAPACITY);
        let payload: Vec<_> = (0..=255).collect();
        tx.send(payload.clone()).unwrap();
        drop(tx);
        let mut pending = PendingRttInput::default();
        let mut received = Vec::new();
        let mut read = 0;
        for tick in 0..=RTT_INPUT_CHUNK_SIZE.div_ceil(15) {
            pending.flush(&rx, &rtt, &mut mem, || false).unwrap();
            let write = mem.read_word_32(36).unwrap();
            if tick == 0 {
                assert_eq!(write, 15);
                pending.flush(&rx, &rtt, &mut mem, || false).unwrap();
                assert_eq!(mem.read_word_32(36).unwrap(), 15);
            }
            while read != write {
                received.push(mem.0[64 + read as usize]);
                read = (read + 1) % 16;
            }
            mem.write_word_32(40, read).unwrap();
        }
        assert_eq!(received, payload);
        assert_eq!(pending.sent, pending.chunk.len());
    }

    #[derive(Default)]
    struct DebugState {
        erases: usize,
        erase_writes: usize,
        reconnects: usize,
        writes: Vec<u32>,
        flushes: usize,
        wen_missing: bool,
        fail_config_read: bool,
    }

    struct FakeDebug {
        state: Rc<RefCell<DebugState>>,
        idr: Option<u32>,
        read_back: u32,
        fail_reconnect: bool,
        fail_flush: bool,
    }

    impl DebugInterface for FakeDebug {
        fn reinitialize(&mut self) -> Result<()> {
            let mut state = self.state.borrow_mut();
            state.reconnects += 1;
            if self.fail_reconnect && state.reconnects == 2 {
                bail!("debug port disconnected");
            }
            Ok(())
        }

        fn read_raw_ap(&mut self, ap: u8, reg: u64) -> Result<u32> {
            assert_eq!(ap, 2);
            Ok(match reg {
                0xFC => self.idr.context("debug port disconnected")?,
                0x08 | 0x0C => 1,
                _ => panic!("unexpected AP read at {reg:#x}"),
            })
        }

        fn write_raw_ap(&mut self, ap: u8, reg: u64, value: u32) -> Result<()> {
            assert_eq!(ap, 2);
            if reg == 0x04 {
                let mut state = self.state.borrow_mut();
                state.erase_writes += 1;
                if value == 1 {
                    state.erases += 1;
                }
            }
            Ok(())
        }

        fn memory(&mut self) -> Result<Box<dyn TargetMemory + '_>> {
            Ok(Box::new(FakeMemory(self)))
        }

        fn flush(&mut self) -> Result<()> {
            Ok(())
        }
    }

    struct FakeMemory<'a>(&'a FakeDebug);

    impl TargetMemory for FakeMemory<'_> {
        fn read_8(&mut self, _: u64, _: &mut [u8]) -> Result<()> {
            unreachable!()
        }

        fn write_8(&mut self, _: u64, _: &[u8]) -> Result<()> {
            unreachable!()
        }

        fn read_32(&mut self, addr: u64, words: &mut [u32]) -> Result<()> {
            assert_eq!(addr, 0);
            self.0.state.borrow_mut().flushes += 1;
            if self.0.fail_flush {
                bail!("debug port disconnected");
            }
            words.fill(self.0.read_back);
            Ok(())
        }

        fn write_32(&mut self, addr: u64, words: &[u32]) -> Result<()> {
            assert_eq!(addr, 0);
            self.0.state.borrow_mut().writes.extend_from_slice(words);
            Ok(())
        }

        fn read_word_32(&mut self, addr: u64) -> Result<u32> {
            if addr == 0x5004_B500 {
                let state = self.0.state.borrow();
                anyhow::ensure!(!state.fail_config_read, "debug port disconnected");
                return Ok(u32::from(!state.wen_missing));
            }
            Ok(1)
        }

        fn write_word_32(&mut self, _: u64, _: u32) -> Result<()> {
            Ok(())
        }

        fn flush(&mut self) -> Result<()> {
            unreachable!()
        }
    }

    fn firmware() -> Firmware {
        hex::parse_intel_hex(":03000000010203F7\n:00000001FF\n").unwrap()
    }

    #[test]
    fn recovery_rejects_unidentified_ctrl_ap_before_any_erase_write() {
        let target = targets::load_target(TARGET).unwrap();
        let handler = platform::handler_for(&target).unwrap();
        for (idr, expected_error) in [
            (None, "Could not read CTRL-AP IDR before mass erase"),
            (
                Some(0x1234),
                "Unexpected CTRL-AP IDR 0x00001234 (expected 0x32880000)",
            ),
        ] {
            let state = Rc::new(RefCell::new(DebugState::default()));
            let mut probe = FakeDebug {
                state: state.clone(),
                idr,
                read_back: 0,
                fail_reconnect: false,
                fail_flush: false,
            };
            let error = handler.recover(&mut probe, &mut |_| {}).unwrap_err();
            assert!(error.to_string().contains(expected_error));
            assert_eq!(state.borrow().erase_writes, 0);
        }
    }

    #[test]
    fn flash_completes_progress_only_after_successful_read_back() {
        let target = targets::load_target(TARGET).unwrap();
        let handler = platform::handler_for(&target).unwrap();
        for fail_flush in [false, true] {
            let state = Rc::new(RefCell::new(DebugState::default()));
            let mut probe = FakeDebug {
                state: state.clone(),
                idr: Some(0x3288_0000),
                read_back: 0,
                fail_reconnect: false,
                fail_flush,
            };
            let mut completed = false;
            let result = handler.flash(&mut probe, &firmware(), &mut |percent| {
                if percent == 100.0 {
                    assert_eq!(state.borrow().flushes, 1);
                    completed = true;
                }
            });
            assert_eq!(result.is_err(), fail_flush);
            assert_eq!(completed, !fail_flush);
        }
    }

    #[test]
    fn flash_requires_rramc_wen_read_back_before_writing_firmware() {
        let target = targets::load_target(TARGET).unwrap();
        let handler = platform::handler_for(&target).unwrap();
        for (fail_config_read, expected) in [
            (false, "RRAMC WEN bit not set (CONFIG: 0x00000000)"),
            (
                true,
                "Could not read back RRAMC CONFIG: debug port disconnected",
            ),
        ] {
            let state = Rc::new(RefCell::new(DebugState {
                wen_missing: true,
                fail_config_read,
                ..Default::default()
            }));
            let mut probe = FakeDebug {
                state: state.clone(),
                idr: None,
                read_back: 0,
                fail_reconnect: false,
                fail_flush: false,
            };
            let error = handler
                .flash(&mut probe, &firmware(), &mut |_| {})
                .unwrap_err();
            assert_eq!(format!("{error:#}"), expected);
            assert!(state.borrow().writes.is_empty());
            assert_eq!(state.borrow().flushes, 0);
        }
    }

    #[test]
    fn invalid_flash_preflight_does_not_open_probe() {
        let target = targets::load_target(TARGET).unwrap();
        let open = || panic!("preflight must finish before opening the probe");
        let malformed = || hex::parse_intel_hex(":00000001FF\n");
        let err = flash_firmware(&target, false, malformed, open).unwrap_err();
        assert!(err.to_string().contains("No data"));

        let mut limited = target.clone();
        limited.capabilities.retain(|cap| cap != "verify");
        let err = flash_firmware(&limited, true, || Ok(firmware()), open).unwrap_err();
        assert!(err.to_string().contains("does not support 'verify'"));
        limited.capabilities.retain(|cap| cap != "recover");
        let err = flash_firmware(&limited, false, || Ok(firmware()), open).unwrap_err();
        assert!(err.to_string().contains("does not support 'recover'"));

        let mut bad_controller = target.clone();
        bad_controller.flash_controller.as_mut().unwrap().registers = None;
        let err = flash_firmware(&bad_controller, false, || Ok(firmware()), open).unwrap_err();
        assert!(err
            .to_string()
            .contains("RRAMC requires a registers definition"));

        let mut unaligned = firmware();
        unaligned.start_address = 1;
        let err = flash_firmware(&target, false, || Ok(unaligned), open).unwrap_err();
        assert!(err.to_string().contains("must be word-aligned"));

        let mut too_small = target;
        too_small.flash.as_mut().unwrap().size = 3;
        let err = flash_firmware(&too_small, false, || Ok(firmware()), open).unwrap_err();
        assert!(err.to_string().contains("Padded firmware range"));
    }

    #[test]
    fn invalid_verify_range_does_not_open_probe() {
        let mut target = targets::load_target(TARGET).unwrap();
        let open = || panic!("verify must validate the image before opening a probe");
        let mut unaligned = firmware();
        unaligned.start_address = 1;
        let err = verify_firmware(&target, || Ok(unaligned), open).unwrap_err();
        assert!(err.to_string().contains("must be word-aligned"));

        let mut out_of_range = firmware();
        out_of_range.start_address = target.flash.as_ref().unwrap().size;
        let err = verify_firmware(&target, || Ok(out_of_range), open).unwrap_err();
        assert!(err.to_string().contains("Padded firmware range"));

        target.flash.as_mut().unwrap().size = 3;
        let err = verify_firmware(&target, || Ok(firmware()), open).unwrap_err();
        assert!(err.to_string().contains("Padded firmware range"));
    }

    #[test]
    fn verify_compares_trailing_bytes_but_not_word_padding() {
        let mut target = targets::load_target(TARGET).unwrap();
        target.flash_controller = None;
        target.ctrl_ap = None;
        let word = 0xAB03_0201u32;
        for len in 1..=3 {
            let data = word.to_le_bytes()[..len].to_vec();
            for mismatch in [false, true] {
                let mut data = data.clone();
                if mismatch {
                    data[len - 1] ^= 0xFF;
                }
                let fw = Firmware {
                    data,
                    start_address: 0,
                    size: len as u64,
                };
                let state = Rc::new(RefCell::new(DebugState::default()));
                let result = verify_firmware(
                    &target,
                    || Ok(fw),
                    || {
                        Ok(Box::new(FakeDebug {
                            state: state.clone(),
                            idr: None,
                            read_back: word,
                            fail_reconnect: false,
                            fail_flush: false,
                        }))
                    },
                );
                assert_eq!(state.borrow().flushes, 1);
                if mismatch {
                    let err = result.unwrap_err().to_string();
                    let actual = word.to_le_bytes()[len - 1];
                    let expected = actual ^ 0xFF;
                    assert!(err.contains("1 byte mismatch"));
                    assert!(err.contains(&format!(
                        "first at 0x{:08X}: expected 0x{expected:02X}, got 0x{actual:02X}",
                        len - 1
                    )));
                } else {
                    result.unwrap();
                }
            }
        }
    }

    fn flash_with_fake(fail_reconnect: bool, fail_flush: bool) -> (Result<()>, DebugState) {
        let target = targets::load_target(TARGET).unwrap();
        let state = Rc::new(RefCell::new(DebugState::default()));
        let result = flash_firmware(
            &target,
            false,
            || Ok(firmware()),
            || {
                Ok(Box::new(FakeDebug {
                    state: state.clone(),
                    idr: Some(0x3288_0000),
                    read_back: 0,
                    fail_reconnect,
                    fail_flush,
                }))
            },
        );
        (result, Rc::try_unwrap(state).ok().unwrap().into_inner())
    }

    #[test]
    fn flash_writes_padded_data_and_flushes() {
        let (result, state) = flash_with_fake(false, false);
        result.unwrap();
        assert_eq!(state.erases, 1);
        assert_eq!(state.writes, [0xFF03_0201]);
        assert_eq!(state.flushes, 1);
    }

    #[test]
    fn flash_stops_before_writing_if_reinitialization_fails() {
        let (result, state) = flash_with_fake(true, false);
        assert!(result
            .unwrap_err()
            .to_string()
            .contains("Reinitialize after recovery failed"));
        assert_eq!(state.erases, 1);
        assert!(state.writes.is_empty());
    }

    #[test]
    fn flash_fails_if_final_read_back_fails() {
        let (result, state) = flash_with_fake(false, true);
        assert!(result
            .unwrap_err()
            .to_string()
            .contains("Flash flush read-back failed"));
        assert_eq!(state.writes, [0xFF03_0201]);
        assert_eq!(state.flushes, 1);
    }
}
