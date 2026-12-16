use std::{io::IsTerminal, path::PathBuf, process::ExitCode};

use temucore_gyro_bridge::Config;
use tracing_subscriber::EnvFilter;

const USAGE: &str = "\
Usage: temucore-gyro-bridge [--device PATH] [--nt-url URL]

Reads the TemuCore gyro over USB serial and publishes it to NetworkTables.

  --device PATH   serial device (default: /dev/temucore-gyro)
  --nt-url URL    NT4 WebSocket URL (default: ws://127.0.0.1:5810/nt/temucore-gyro)

Send SIGUSR1 to ask the gyro to recalibrate its bias (keep the robot still for 3 s).
Log level: RUST_LOG (default: info).";

fn main() -> ExitCode {
    tracing_subscriber::fmt()
        .with_env_filter(EnvFilter::try_from_default_env().unwrap_or_else(|_| EnvFilter::new("info")))
        // journald adds its own timestamps.
        .without_time()
        .with_ansi(std::io::stderr().is_terminal())
        .with_writer(std::io::stderr)
        .init();

    let config = match parse_args(std::env::args().skip(1)) {
        Ok(Some(c)) => c,
        Ok(None) => {
            println!("{USAGE}");
            return ExitCode::SUCCESS;
        }
        Err(msg) => {
            eprintln!("{msg}\n\n{USAGE}");
            return ExitCode::from(2);
        }
    };

    let rt = match tokio::runtime::Builder::new_current_thread().enable_all().build() {
        Ok(rt) => rt,
        Err(e) => {
            eprintln!("can't start the runtime: {e}");
            return ExitCode::FAILURE;
        }
    };
    rt.block_on(async {
        tokio::select! {
            () = temucore_gyro_bridge::run(config) => {}
            _ = tokio::signal::ctrl_c() => tracing::info!("interrupted, exiting"),
        }
    });
    ExitCode::SUCCESS
}

/// `Ok(None)` means help was asked for.
fn parse_args(mut args: impl Iterator<Item = String>) -> Result<Option<Config>, String> {
    let mut config = Config::default();
    while let Some(arg) = args.next() {
        let mut value = || args.next().ok_or_else(|| format!("{arg} needs a value"));
        match arg.as_str() {
            "--device" => config.device = PathBuf::from(value()?),
            "--nt-url" => config.nt_url = value()?,
            "-h" | "--help" => return Ok(None),
            other => return Err(format!("unknown argument: {other}")),
        }
    }
    Ok(Some(config))
}
