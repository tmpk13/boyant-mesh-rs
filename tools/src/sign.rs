//! Sign a command for the balloon (format: `boyant_proto::command`).
//!
//! The frame goes up either as the payload of an embedded-nano-mesh packet
//! to the balloon's mesh address, during its mesh slot, or as a 32-byte
//! packet on the CC1200's channel during its command window. The counter
//! must be above the last one the board accepted; the board's configuration
//! packet carries that one in its flight-log-size field, which AltosUI
//! shows.

use std::fs;

use aes::cipher::{BlockEncrypt, KeyInit};
use boyant_proto::cmac::BlockCipher;
use boyant_proto::command::{Command, Kind, FRAME_LEN};
use boyant_proto::config::key_by_name;

struct SoftAes(aes::Aes128);

impl BlockCipher for SoftAes {
    type Error = core::convert::Infallible;
    fn encrypt_block(&mut self, block: &mut [u8; 16]) -> Result<(), Self::Error> {
        self.0.encrypt_block(block.into());
        Ok(())
    }
}

pub fn read_key(path: &str) -> Result<[u8; 16], String> {
    let text = fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
    let hex: String = text.chars().filter(|c| c.is_ascii_hexdigit()).collect();
    if hex.len() != 32 {
        return Err(format!("{path}: want 32 hex digits, found {}", hex.len()));
    }
    let mut key = [0u8; 16];
    for (i, k) in key.iter_mut().enumerate() {
        *k = u8::from_str_radix(&hex[i * 2..i * 2 + 2], 16).map_err(|e| e.to_string())?;
    }
    Ok(key)
}

fn parse_kind(args: &[String]) -> Result<Kind, String> {
    let word = args.first().map(String::as_str).unwrap_or("");
    let num = |i: usize| -> Result<i64, String> {
        args.get(i).ok_or(format!("{word} needs an argument"))?.parse::<i64>().map_err(|e| e.to_string())
    };
    Ok(match word {
        "ping" => Kind::Ping,
        "arm" => Kind::Arm,
        "fire" => Kind::Fire,
        "disarm" => Kind::Disarm,
        "reset" => Kind::Reset,
        "mode" => Kind::Mode(u8::try_from(num(1)?).map_err(|e| e.to_string())?),
        "set" => {
            let name = args.get(1).ok_or("set needs a key")?;
            let key = key_by_name(name).ok_or(format!("no key called {name}"))?;
            Kind::Set {
                key: key.id,
                value: i32::try_from(num(2)?).map_err(|e| e.to_string())?,
            }
        }
        other => return Err(format!("unknown command {other:?}")),
    })
}

pub fn run(args: &[String]) -> Result<(), String> {
    if args.len() < 4 {
        return Err("sign needs <keyfile> <serial> <counter> <command> [args]".into());
    }
    let key = read_key(&args[0])?;
    let target: u16 = args[1].parse().map_err(|e| format!("serial: {e}"))?;
    let counter: u32 = args[2].parse().map_err(|e| format!("counter: {e}"))?;
    let kind = parse_kind(&args[3..])?;
    let cmd = Command { kind, target, counter };
    let Ok(frame) = cmd.sign(&mut SoftAes(aes::Aes128::new(&key.into())));
    let hex = |b: &[u8]| b.iter().map(|x| format!("{x:02x}")).collect::<String>();
    println!("mesh payload  {}", hex(&frame[..FRAME_LEN]));
    println!("cc1200 packet {}", hex(&frame));
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_signed_frame_verifies_on_the_board_side() {
        let key = [9u8; 16];
        let kind = parse_kind(&["set".into(), "ceiling_m".into(), "30000".into()]).expect("parses");
        let cmd = Command { kind, target: 3, counter: 12 };
        let Ok(frame) = cmd.sign(&mut SoftAes(aes::Aes128::new(&key.into())));
        let back = Command::verify(&frame, 3, 11, &mut SoftAes(aes::Aes128::new(&key.into()))).expect("valid");
        assert_eq!(back.kind, Kind::Set { key: 70, value: 30_000 });
    }

    #[test]
    fn unknown_commands_and_keys_are_refused() {
        assert!(parse_kind(&["launch".into()]).is_err());
        assert!(parse_kind(&["set".into(), "no_such".into(), "1".into()]).is_err());
    }
}
