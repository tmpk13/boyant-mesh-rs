//! Host tools for the cc1200-balloon firmware. `boyant help` lists them.

use std::process::ExitCode;

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let cmd = args.first().map(String::as_str).unwrap_or("help");
    match cmd {
        "config-example" => {
            let mut out = String::new();
            if boyant_proto::config::write_example(&mut out).is_err() {
                return ExitCode::FAILURE;
            }
            print!("{out}");
            ExitCode::SUCCESS
        }
        _ => {
            eprintln!("usage: boyant config-example");
            ExitCode::from(2)
        }
    }
}
