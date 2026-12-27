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
