# Apollo Guidance Computer (`yaAGC`) Out-of-Process IPC Integration

Cislunar integrates with the open-source [VirtualAGC `yaAGC`](https://www.ibiblio.org/apollo/) Block II Apollo Guidance Computer emulator via a strictly **out-of-process localhost TCP IPC bridge** (`crates/fc-yaagc/`).

## License Separation
- Upstream VirtualAGC `yaAGC` is licensed under **GPLv2**.
- Cislunar communicates with `yaAGC` exclusively over its standard 4-byte TCP channel wire protocol (no GPLv2 source or static linkage enters the workspace).
- **No ROM binaries are bundled.** Users supply their own verified public-domain NASA Luminary Block II core rope image (e.g., `Luminary099.bin`).

## Channel Mapping
| Octal Channel | Direction | Function |
|---|---|---|
| `005` / `006` | AGC → Sim | RCS Jet Quads Group A / B |
| `010` | AGC → Sim | DSKY Display Relay Word |
| `011` | AGC → Sim | DPS Engine Ignition Discrete & Annunciators |
| `012` | AGC → Sim | DPS Throttle DAC (10%–100%) |
| `015` | Sim → AGC | DSKY Keycode Input |
| `032`–`034` | Sim → AGC | IMU CDU X / Y / Z Pulses |
| `035` | Sim → AGC | Landing Radar Altitude Hook |

## Optional Local Setup
```bash
bash scripts/build_yaagc.sh
yaAGC --core=/path/to/Luminary099.bin --port=19697
```
When `yaAGC` or the ROM is absent, `crates/fc-yaagc` cleanly reports `yaAGC-NO-BIN` / `yaAGC-NO-ROM` and drives the 3D Virtual Cockpit DSKY with live fallback flight telemetry.
