//! `fswctl` — CLI utility inside the Yocto Linux guest (or host) to query/restart `cislunar-fswd`.
//!
//! Usage:
//!   fswctl [--addr 127.0.0.1:9200] status|restart|dmesg|ps|uptime

use std::net::TcpStream;
use std::time::Duration;

use fc_yocto::protocol::{read_frame, write_frame, MsgKind, VBusFrame};

fn main() -> std::io::Result<()> {
    let mut args = std::env::args().skip(1);
    let mut addr = "127.0.0.1:9200".to_owned();
    let mut cmd_parts = Vec::new();
    while let Some(arg) = args.next() {
        if arg == "--addr" {
            if let Some(a) = args.next() {
                addr = a;
            }
        } else {
            cmd_parts.push(arg);
        }
    }
    let sub = if cmd_parts.is_empty() {
        "fswctl status".to_owned()
    } else if matches!(cmd_parts[0].as_str(), "status" | "restart") {
        format!("fswctl {}", cmd_parts.join(" "))
    } else {
        cmd_parts.join(" ")
    };

    let mut stream = TcpStream::connect(&addr)?;
    let _ = stream.set_read_timeout(Some(Duration::from_secs(2)));
    let frame = VBusFrame {
        kind: MsgKind::ConsoleInput,
        seq: 1,
        timestamp_ms: 0,
        payload: sub.into_bytes(),
    };
    write_frame(&mut stream, &frame)?;
    let resp = read_frame(&mut stream)?;
    println!("{}", String::from_utf8_lossy(&resp.payload));
    Ok(())
}
