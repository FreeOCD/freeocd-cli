use std::process::{Command, Output};

const TARGET: &str = "nordic/nrf54/nrf54l15";

fn freeocd(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_freeocd"))
        .args(args)
        .env_remove("RUST_LOG")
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
    let output = freeocd(&[
        "flash",
        "--target",
        "unknown-target",
        "--file",
        "unused.hex",
    ]);
    assert_eq!(output.status.code(), Some(1));
    let diagnostic = [output.stdout, output.stderr].concat();
    assert!(String::from_utf8_lossy(&diagnostic).contains("Unknown target: unknown-target"));
}
