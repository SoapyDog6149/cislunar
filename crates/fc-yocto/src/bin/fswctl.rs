//! `fswctl` — CLI control tool for inspecting and commanding `cislunar-fswd` over TCP
//! (`fswctl status | dmesg | ps | bus | gpio | pwm | iio | reload`).

use std::net::TcpStream;
use std::time::Duration;

use fc_yocto::protocol::{read_frame, write_frame, MsgKind, VBusFrame};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut addr = "127.0.0.1:9200".to_owned();
    let mut cmd_parts: Vec<String> = Vec::new();
    let mut i = 0;
    while i < args.len() {
        if args[i] == "--addr" && i + 1 < args.len() {
            addr = args[i + 1].clone();
            i += 2;
        } else {
            cmd_parts.push(args[i].clone());
            i += 1;
        }
    }
    let raw_cmd = if cmd_parts.is_empty() {
        "fswctl status".to_owned()
    } else if matches!(
        cmd_parts[0].as_str(),
        "bus" | "gpio" | "pwm" | "iio" | "stage4" | "status" | "reload"
    ) {
        format!("fswctl {}", cmd_parts.join(" "))
    } else {
        cmd_parts.join(" ")
    };

    let mut stream = match TcpStream::connect(&addr) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("fswctl: failed to connect to {addr}: {e}");
            std::process::exit(1);
        }
    };
    let _ = stream.set_read_timeout(Some(Duration::from_secs(2)));
    let frame = VBusFrame {
        kind: MsgKind::ConsoleInput,
        seq: 1,
        timestamp_ms: 0,
        payload: raw_cmd.into_bytes(),
    };
    if let Err(e) = write_frame(&mut stream, &frame) {
        eprintln!("fswctl: send error: {e}");
        std::process::exit(1);
    }
    match read_frame(&mut stream) {
        Ok(resp) => println!("{}", String::from_utf8_lossy(&resp.payload)),
        Err(e) => {
            eprintln!("fswctl: recv error: {e}");
            std::process::exit(1);
        }
    }
}
