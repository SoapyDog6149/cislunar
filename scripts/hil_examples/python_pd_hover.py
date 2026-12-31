#!/usr/bin/env python3
"""
Cislunar External HIL Guidance Example — PD Hover Controller (Python 3 stdlib)

Connects to the opt-in localhost HIL bridge (127.0.0.1:19690 by default, disabled
unless hil_bridge_enabled = true in config.toml), reads live altitude & vertical speed,
and computes a PD hover throttle command.

Protocol Mapping Stubs for Flight Frameworks:
  - NASA cFS (Core Flight System): map HilTelemetryPacket -> CFE_SB_MsgId_t (0x0880),
    HilActuatorCommand -> GNC_ACTUATOR_CMD_MID (0x1881) via TO_LAB / CI_LAB UDP/TCP bridge.
  - NASA F' (F Prime): map telemetry to Svc::TlmPacketizer channels and commands to
    Gnc::ActuatorCmdPort via TcpClient / GroundInterface.
  - ROS 2: publish HilTelemetryPacket on /cislunar/telemetry (nav_msgs/Odometry) and
    subscribe /cislunar/actuator_cmd (geometry_msgs/Wrench) in a rclpy node.
"""

import argparse
import json
import socket
import time


def compute_pd_hover_throttle(alt_m: float, vs_mps: float, target_alt_m: float = 25.0) -> float:
    """Simple PD hover law around lunar gravity (~1.625 m/s^2, hover throttle ~0.42)."""
    kp = 0.015
    kd = 0.085
    err = target_alt_m - alt_m
    cmd = 0.42 + kp * err - kd * vs_mps
    return max(0.0, min(1.0, cmd))


def main() -> None:
    ap = argparse.ArgumentParser(description="Cislunar HIL PD Hover Controller")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=19690)
    ap.add_argument("--token", default="cislunar-hil-local")
    ap.add_argument("--target-alt", type=float, default=25.0)
    ap.add_argument("--steps", type=int, default=20)
    args = ap.parse_args()

    with socket.create_connection((args.host, args.port), timeout=2.0) as sock:
        f = sock.makefile("rwb", buffering=0)
        throttle = 0.42
        for seq in range(1, args.steps + 1):
            req = {
                "token": args.token,
                "seq": seq,
                "throttle": round(throttle, 4),
                "tvc_pitch_rad": 0.0,
                "tvc_yaw_rad": 0.0,
                "rcs_torque_nm": [0.0, 0.0, 0.0],
            }
            f.write((json.dumps(req) + "\n").encode("utf-8"))
            raw = f.readline()
            if not raw:
                break
            resp = json.loads(raw.decode("utf-8"))
            if not resp.get("ok"):
                print(f"[HIL] rejected seq={seq}: {resp.get('error')}")
                break
            telem = resp.get("telemetry", {})
            alt = float(telem.get("alt_agl_m", args.target_alt))
            vs = float(telem.get("vs_mps", 0.0))
            throttle = compute_pd_hover_throttle(alt, vs, args.target_alt)
            print(f"[HIL] seq={seq:03d} alt={alt:7.2f}m vs={vs:+6.2f}m/s -> thr={throttle:.3f}")
            time.sleep(0.02)


if __name__ == "__main__":
    main()
