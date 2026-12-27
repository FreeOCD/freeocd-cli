use std::process::{Command, Output};

const TARGET: &str = "nordic/nrf54/nrf54l15";

fn freeocd(args: &[&str]) -> Output {
    run_freeocd(args, "")
}

fn run_freeocd(args: &[&str], log: &str) -> Output {
    Command::new(env!("CARGO_BIN_EXE_freeocd"))
        .args(args)
        .env("RUST_LOG", log)
        .env("NO_COLOR", "1")
        .output()
        .unwrap()
}

#[test]
fn help_lists_supported_commands() {
    let output = freeocd(&["--help"]);
    assert!(output.status.success());
    assert!(output.stderr.is_empty());
    let help = String::from_utf8(output.stdout).unwrap();
    for command in ["list", "flash", "recover", "verify", "reset", "rtt"] {
        assert!(help
            .lines()
            .any(|line| line.split_whitespace().next() == Some(command)));
    }
}

#[test]
fn no_arguments_prints_help() {
    let output = freeocd(&[]);
    assert!(output.status.success());
    assert!(output.stderr.is_empty());
    assert!(String::from_utf8_lossy(&output.stdout).contains("Usage: freeocd"));
}

#[test]
fn no_arguments_handles_closed_stdout_like_help() {
    let (reader, writer) = std::io::pipe().unwrap();
    drop(reader);
    let output = Command::new(env!("CARGO_BIN_EXE_freeocd"))
        .env("RUST_LOG", "off")
        .stdout(writer)
        .output()
        .unwrap();
    assert_eq!(output.status.code(), Some(0));
    assert!(output.stderr.is_empty(), "{:?}", output.stderr);
}

#[test]
fn runtime_error_preserves_exit_code_with_closed_stderr() {
    let (reader, writer) = std::io::pipe().unwrap();
    drop(reader);
    let output = Command::new(env!("CARGO_BIN_EXE_freeocd"))
        .args(["reset", "--target", "no-such-target"])
        .env("RUST_LOG", "off")
        .stderr(writer)
        .output()
        .unwrap();
    assert_eq!(output.status.code(), Some(1));
}

#[test]
fn flash_requires_a_file_argument() {
    let output = freeocd(&["flash", "--target", TARGET]);
    assert_eq!(output.status.code(), Some(2));
    assert!(output.stdout.is_empty());
    assert!(String::from_utf8_lossy(&output.stderr).contains("--file <FILE>"));
}

#[test]
fn flash_rejects_unknown_targets_before_reading_firmware() {
    let output = run_freeocd(
        &[
            "flash",
            "--target",
            "unknown-target",
            "--file",
            "unused.hex",
        ],
        "off",
    );
    assert_eq!(output.status.code(), Some(1));
    assert!(output.stdout.is_empty());
    let diagnostic = String::from_utf8_lossy(&output.stderr);
    assert!(diagnostic.starts_with("Error: Unknown target: unknown-target"));
    assert!(diagnostic.contains("`freeocd list`"));
}

#[test]
fn list_json_contains_all_embedded_targets_even_with_logging_enabled() {
    let output = run_freeocd(&["list", "--format", "json"], "debug");
    assert!(output.status.success(), "{:?}", output.stderr);
    let listing: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    assert!(listing["probes"].is_array());
    let ids: Vec<_> = listing["targets"]
        .as_array()
        .unwrap()
        .iter()
        .map(|target| target["id"].as_str().unwrap())
        .collect();
    let index: serde_json::Value = serde_json::from_str(include_str!(
        "../vendor/freeocd-web/public/targets/index.json"
    ))
    .unwrap();
    let expected: Vec<_> = index["targets"]
        .as_array()
        .unwrap()
        .iter()
        .map(|id| id.as_str().unwrap())
        .collect();
    assert!(!expected.is_empty());
    assert_eq!(ids, expected);
}

#[test]
fn default_list_retains_the_text_output() {
    let output = freeocd(&["list"]);
    assert!(output.status.success());
    let listing = String::from_utf8(output.stdout).unwrap();
    assert!(listing.starts_with("Connected probes:\n"));
    assert!(listing.contains("\nAvailable targets:\n"));
    assert!(listing.contains("  nordic/nrf54/nrf54l15 — nRF54L15 [recover, flash, verify, rtt]\n"));
}

#[test]
fn list_reports_broken_stdout_without_panicking_in_either_format() {
    for format in ["text", "json"] {
        let (reader, writer) = std::io::pipe().unwrap();
        drop(reader);
        let output = Command::new(env!("CARGO_BIN_EXE_freeocd"))
            .args(["list", "--format", format])
            .env("RUST_LOG", "off")
            .stdout(writer)
            .output()
            .unwrap();
        assert_eq!(output.status.code(), Some(1));
        let error = String::from_utf8(output.stderr).unwrap();
        assert!(error.starts_with("Error: "), "{error}");
        assert!(!error.contains("panicked"), "{error}");
    }
}

#[test]
fn speed_outside_cmsis_dap_clock_limits_is_a_usage_error() {
    for speed in ["0", "4294968"] {
        let output = freeocd(&["rtt", "--target", TARGET, "--speed", speed]);
        assert_eq!(output.status.code(), Some(2));
        assert!(String::from_utf8_lossy(&output.stderr).contains("--speed <SPEED>"));
    }
    for speed in ["1", "4294967"] {
        let output = freeocd(&[
            "rtt", "--target", TARGET, "--speed", speed, "--probe", "invalid",
        ]);
        assert_eq!(output.status.code(), Some(1));
        assert!(String::from_utf8_lossy(&output.stderr).contains("Invalid --probe selector"));
    }
}

#[test]
fn invalid_rtt_options_are_rejected_before_probe_selection_or_reset() {
    for (args, code, expected) in [
        (vec!["--poll-ms", "0"], 2, "--poll-ms <POLL_MS>"),
        (
            vec!["--scan-range", "0"],
            1,
            "RTT scan range must be greater than zero",
        ),
        (
            vec!["--scan-addr", "0xFFFFFFFF", "--scan-range", "2"],
            1,
            "RTT scan range exceeds the 32-bit address space",
        ),
        (
            vec!["--scan-addr", "0xFFFFFFFFFFFFFFFF", "--scan-range", "1"],
            1,
            "RTT scan range overflows",
        ),
    ] {
        let mut command = vec!["rtt", "--target", TARGET, "--reset", "--probe", "invalid"];
        command.extend(args);
        let output = freeocd(&command);
        assert_eq!(output.status.code(), Some(code));
        assert!(output.stdout.is_empty());
        let diagnostic = String::from_utf8_lossy(&output.stderr);
        assert!(diagnostic.contains(expected), "{diagnostic}");
        assert!(!diagnostic.contains("Invalid --probe selector"));
    }
}
