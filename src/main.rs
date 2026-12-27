// Copyright (c) 2026, FreeOCD
// SPDX-License-Identifier: BSD-3-Clause

//! FreeOCD CLI entry point.
//!
//! A command-line debugger for ARM Cortex-M microcontrollers over CMSIS-DAP,
//! built on probe-rs. It reuses the freeocd-web target definition JSON (embedded
//! at build time) to drive flash / recover / verify / reset / RTT operations.

mod cli;
mod dap;
mod dapjs;
mod hex;
mod logging;
mod ops;
mod platform;
mod targets;

use std::io::{self, Write};

use clap::{CommandFactory, Parser};

use crate::cli::{Cli, Command};

/// Parse CLI arguments, initialize logging, dispatch the chosen subcommand and
/// exit with a non-zero status if the operation returns an error.
fn main() {
    let cli = Cli::parse();
    logging::init(cli.verbose);

    let result = match &cli.command {
        Some(Command::List(args)) => ops::run_list(args),
        Some(Command::Flash(args)) => ops::run_flash(args),
        Some(Command::Recover(args)) => ops::run_recover(args),
        Some(Command::Verify(args)) => ops::run_verify(args),
        Some(Command::Reset(args)) => ops::run_reset(args),
        Some(Command::Rtt(args)) => ops::run_rtt(args),
        None => write_default_help().map_err(Into::into),
    };

    if let Err(err) = result {
        let _ = writeln!(std::io::stderr(), "Error: {err:#}");
        std::process::exit(1);
    }
}

fn write_default_help() -> io::Result<()> {
    let mut stdout = io::stdout().lock();
    let result = Cli::command()
        .write_help(&mut stdout)
        .and_then(|()| writeln!(stdout))
        .and_then(|()| stdout.flush());
    match result {
        Err(err) if err.kind() == io::ErrorKind::BrokenPipe => Ok(()),
        result => result,
    }
}
