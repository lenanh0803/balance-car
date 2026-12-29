"""
Real-time Wi-Fi UDP Telemetry Logger & Sim-to-Real Overlay Plotter for ESP32 TWSBR.
Receives CSV packets from ESP32 on UDP port 5005:
  t_ms,mode,x,x_dot,theta_deg,theta_dot_dps,u_raw,u_safe,shield_lvl,vbat,curr_A,loop_us
Saves timestamped logs into results/hw_logs/ and optionally plots against simulation logs.
"""

from __future__ import annotations

import argparse
import csv
import datetime
import socket
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def record_udp(port: int = 5005, duration_s: float = 30.0, tag: str = "real_test") -> Path:
    out_dir = ROOT / "results" / "hw_logs"
    out_dir.mkdir(parents=True, exist_ok=True)
    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    out_csv = out_dir / f"hw_{tag}_{ts}.csv"

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", port))
    sock.settimeout(1.0)

    header = [
        "t_ms", "mode", "x", "x_dot", "theta_deg", "theta_dot_dps",
        "u_raw", "u_safe", "shield_lvl", "vbat", "curr_A", "loop_us",
    ]
    print(f"[UDP LOGGER] Listening on 0.0.0.0:{port} -> {out_csv} (Ctrl+C to stop)")

    count = 0
    with open(out_csv, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(header)
        t_start = datetime.datetime.now()
        try:
            while (datetime.datetime.now() - t_start).total_seconds() < duration_s:
                try:
                    data, addr = sock.recvfrom(512)
                except socket.timeout:
                    continue
                line = data.decode("utf-8", errors="ignore").strip()
                parts = line.split(",")
                if len(parts) == len(header):
                    writer.writerow(parts)
                    count += 1
                    if count % 25 == 0:
                        print(
                            f"  rx={count:5d} | mode={parts[1]} | theta={parts[4]} deg | "
                            f"u={parts[7]} V | shield=L{parts[8]} | Vbat={parts[9]} V | loop={parts[11]} us"
                        )
        except KeyboardInterrupt:
            pass
    sock.close()
    print(f"[UDP LOGGER] Saved {count} telemetry frames to {out_csv}")
    return out_csv


def main():
    ap = argparse.ArgumentParser(description="ESP32 TWSBR Wi-Fi UDP Telemetry Logger")
    ap.add_argument("--port", type=int, default=5005)
    ap.add_argument("--duration", type=float, default=30.0)
    ap.add_argument("--tag", type=str, default="rl_shield")
    args = ap.parse_args()
    record_udp(port=args.port, duration_s=args.duration, tag=args.tag)


if __name__ == "__main__":
    main()
