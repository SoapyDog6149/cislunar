//! `cislunar-fswd` — Flight-software daemon for Yocto Linux ARM64 guests and host-loopback.
//!
//! Usage:
//!   cislunar-fswd --listen 0.0.0.0:9200 [--live-qemu] [--hostname cislunar-fcc]
//!   cislunar-fswd --device /dev/virtio-ports/vport0p1 --live-qemu

use std::fs::OpenOptions;
use std::net::TcpListener;
use std::sync::atomic::AtomicBool;

use fc_yocto::bridge::serve_daemon_stream;

fn main() -> std::io::Result<()> {
    let mut args = std::env::args().skip(1);
    let mut listen_addr: Option<String> = None;
    let mut device_path: Option<String> = None;
    let mut live_qemu = false;
    let mut hostname = "cislunar-fcc".to_owned();

    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--listen" => listen_addr = args.next(),
            "--device" => device_path = args.next(),
            "--live-qemu" => live_qemu = true,
            "--hostname" => {
                if let Some(h) = args.next() {
                    hostname = h;
                }
            }
            "--help" | "-h" => {
                eprintln!(
                    "cislunar-fswd [--listen HOST:PORT | --device /dev/virtio-ports/vport0p1] [--live-qemu] [--hostname NAME]"
                );
                return Ok(());
            }
            _ => {}
        }
    }

    let shutdown = AtomicBool::new(false);

    if let Some(dev) = device_path {
        eprintln!("[cislunar-fswd] opening virtio-serial device {dev} (live_qemu={live_qemu})");
        let mut f = OpenOptions::new().read(true).write(true).open(&dev)?;
        serve_daemon_stream(&mut f, &hostname, live_qemu, &shutdown);
        return Ok(());
    }

    let addr = listen_addr.unwrap_or_else(|| "127.0.0.1:9200".to_owned());
    let listener = TcpListener::bind(&addr)?;
    eprintln!("[cislunar-fswd] listening on {addr} (live_qemu={live_qemu})");
    for incoming in listener.incoming() {
        if let Ok(mut stream) = incoming {
            let _ = stream.set_nodelay(true);
            serve_daemon_stream(&mut stream, &hostname, live_qemu, &shutdown);
        }
    }
    Ok(())
}
