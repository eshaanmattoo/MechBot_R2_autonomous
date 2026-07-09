#!/usr/bin/env python3
"""Sensor-only SSH check for the autonomous rover stack."""

from __future__ import annotations

import argparse
import csv
import os
import sys
import time
from typing import Optional

from rover_packets import (
    SENSOR_LEN,
    SENSOR_SOF,
    STATUS_ENC_L_OK,
    STATUS_ENC_R_OK,
    STATUS_IR_DETECTED,
    STATUS_IR_OK,
    STATUS_GYRO_CAL_OK,
    STATUS_IMU_OK,
    STATUS_MAG_OK,
    FixedPacketParser,
    SensorPacket,
    parse_sensor_packet,
)


BAUD_DEFAULT = 115200
DEFAULT_PORTS = ("/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyUSB0", "/dev/ttyUSB1")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Check sensor Mega encoders and MPU9250/AK8963 over SSH.")
    parser.add_argument("--sensor-port", default=None, help="Serial port for the sensor Mega")
    parser.add_argument("--baud", type=int, default=BAUD_DEFAULT)
    parser.add_argument("--duration-s", type=float, default=0.0, help="0 means run until Ctrl+C")
    parser.add_argument("--csv", default=None, help="Optional CSV log path")
    parser.add_argument("--no-clear", action="store_true", help="Do not redraw the terminal screen")
    return parser.parse_args()


def discover_ports() -> list[str]:
    try:
        from serial.tools import list_ports

        ports = [port.device for port in list_ports.comports()]
        if ports:
            return ports
    except Exception:
        pass
    return [port for port in DEFAULT_PORTS if os.path.exists(port)]


def resolve_sensor_port(port: Optional[str]) -> str:
    if port:
        return port
    ports = discover_ports()
    if len(ports) == 1:
        return ports[0]
    if not ports:
        raise RuntimeError("No serial ports found. Pass --sensor-port explicitly.")
    raise RuntimeError(f"Multiple ports found, pass --sensor-port: {', '.join(ports)}")


def status_text(status: int) -> str:
    flags = []
    flags.append("IMU_OK" if status & STATUS_IMU_OK else "IMU_BAD")
    flags.append("ENC_L_OK" if status & STATUS_ENC_L_OK else "ENC_L_BAD")
    flags.append("ENC_R_OK" if status & STATUS_ENC_R_OK else "ENC_R_BAD")
    flags.append("IR_DETECTED" if status & STATUS_IR_DETECTED else "IR_CLEAR")
    if status & STATUS_IR_OK:
        flags.append("IR_OK")
    flags.append("MAG_OK" if status & STATUS_MAG_OK else "MAG_NOT_FRESH")
    flags.append("GYRO_CAL_OK" if status & STATUS_GYRO_CAL_OK else "GYRO_CAL_BAD")
    return " ".join(flags)


def clear_screen() -> None:
    sys.stdout.write("\033[2J\033[H")


def printable_sample(data: bytes) -> str:
    if not data:
        return "none"
    ascii_text = "".join(chr(byte) if 32 <= byte <= 126 else "." for byte in data)
    hex_text = " ".join(f"{byte:02X}" for byte in data)
    return f"hex=[{hex_text}] ascii=[{ascii_text}]"


def draw_waiting(
    sensor_port: str,
    baud: int,
    raw_bytes: int,
    bad_packets: int,
    sample: bytes,
    elapsed_s: float,
    clear: bool,
) -> None:
    if clear:
        clear_screen()

    print("Sensor Mega Check")
    print(f"Port: {sensor_port} @ {baud}")
    print(f"Waiting for valid binary packets for {elapsed_s:.1f}s...")
    print()
    print(f"Raw bytes seen: {raw_bytes}")
    print(f"Bad candidate packets: {bad_packets}")
    print(f"First bytes: {printable_sample(sample)}")
    print()
    print("If raw bytes stay at 0, check the port, cable, board power, and that Serial Monitor is closed.")
    print("If raw bytes are readable text, the wrong sketch is probably uploaded.")
    print("Expected stream: 28-byte binary packets starting with 0xBB, TYPE 0x11.")
    print("Press Ctrl+C to quit.")
    sys.stdout.flush()


def draw(
    packet: SensorPacket,
    start: SensorPacket,
    rate_hz: float,
    bad_packets: int,
    sensor_port: str,
    baud: int,
    clear: bool,
) -> None:
    if clear:
        clear_screen()

    left_delta = packet.left_ticks - start.left_ticks
    right_delta = packet.right_ticks - start.right_ticks
    avg_delta = (abs(left_delta) + abs(right_delta)) / 2.0
    yaw_delta = packet.yaw_deg - start.yaw_deg
    while yaw_delta > 180.0:
        yaw_delta -= 360.0
    while yaw_delta <= -180.0:
        yaw_delta += 360.0

    print("Sensor Mega Check")
    print(f"Port: {sensor_port} @ {baud}")
    print(f"Packet seq: {packet.seq:3d}    rate: {rate_hz:5.1f} Hz    bad packets: {bad_packets}")
    print()
    print("Encoders")
    print(f"  left ticks:  {packet.left_ticks:10d}    delta from start: {left_delta:10d}")
    print(f"  right ticks: {packet.right_ticks:10d}    delta from start: {right_delta:10d}")
    print(f"  avg abs delta: {avg_delta:.1f}")
    print()
    print("IMU")
    print(f"  yaw:   {packet.yaw_deg:9.2f} deg")
    print(f"  yaw delta from start: {yaw_delta:9.2f} deg")
    print(f"  pitch: {packet.pitch_deg:9.2f} deg")
    print(f"  roll:  {packet.roll_deg:9.2f} deg")
    print()
    print(f"Status: 0x{packet.status:02X}  {status_text(packet.status)}")
    print(f"Gripper IR: {'DETECTED' if packet.status & STATUS_IR_DETECTED else 'clear'}")
    print()
    print("Rotate the rover by hand to test yaw. Rotate each encoder wheel by hand to test tick changes.")
    print("MAG_OK means AK8963 heading correction is fresh; otherwise yaw falls back to gyro integration.")
    print("Press Ctrl+C to quit.")
    sys.stdout.flush()


def main() -> int:
    args = parse_args()
    try:
        sensor_port = resolve_sensor_port(args.sensor_port)
    except RuntimeError as exc:
        print(exc, file=sys.stderr)
        return 2

    try:
        import serial
    except ImportError:
        print("pyserial is missing. Install with: python3 -m pip install pyserial", file=sys.stderr)
        return 2

    csv_file = None
    writer = None
    if args.csv:
        csv_file = open(args.csv, "w", newline="", encoding="utf-8")
        writer = csv.DictWriter(
            csv_file,
            fieldnames=[
                "wall_time",
                "seq",
                "left_ticks",
                "right_ticks",
                "yaw_deg",
                "pitch_deg",
                "roll_deg",
                "timestamp_ms",
                "status",
            ],
        )
        writer.writeheader()

    parser = FixedPacketParser(SENSOR_SOF, SENSOR_LEN)
    start_packet: Optional[SensorPacket] = None
    last_packet: Optional[SensorPacket] = None
    packet_count = 0
    bad_packets = 0
    raw_bytes = 0
    raw_sample = bytearray()
    start_time = 0.0
    last_draw = 0.0

    try:
        with serial.Serial(sensor_port, args.baud, timeout=0.05) as sensor_serial:
            sensor_serial.reset_input_buffer()
            print(f"Opened {sensor_port} @ {args.baud}; waiting for sensor Arduino reset...")
            sys.stdout.flush()
            time.sleep(1.8)
            start_time = time.monotonic()
            print("Listening for sensor packets...")
            sys.stdout.flush()

            while True:
                if args.duration_s > 0 and time.monotonic() - start_time >= args.duration_s:
                    break

                data = sensor_serial.read(256)
                if data:
                    raw_bytes += len(data)
                    if len(raw_sample) < 32:
                        raw_sample.extend(data[: 32 - len(raw_sample)])

                    for raw_packet in parser.feed(data):
                        packet = parse_sensor_packet(raw_packet)
                        if packet is None:
                            bad_packets += 1
                            continue

                        if start_packet is None:
                            start_packet = packet
                        last_packet = packet
                        packet_count += 1

                        if writer is not None:
                            writer.writerow(
                                {
                                    "wall_time": f"{time.time():.3f}",
                                    "seq": packet.seq,
                                    "left_ticks": packet.left_ticks,
                                    "right_ticks": packet.right_ticks,
                                    "yaw_deg": f"{packet.yaw_deg:.3f}",
                                    "pitch_deg": f"{packet.pitch_deg:.3f}",
                                    "roll_deg": f"{packet.roll_deg:.3f}",
                                    "timestamp_ms": packet.timestamp_ms,
                                    "status": f"0x{packet.status:02X}",
                                }
                            )

                now = time.monotonic()
                if start_packet is not None and last_packet is not None and now - last_draw >= 0.2:
                    elapsed = max(0.001, now - start_time)
                    draw(
                        last_packet,
                        start_packet,
                        packet_count / elapsed,
                        bad_packets,
                        sensor_port,
                        args.baud,
                        clear=not args.no_clear,
                    )
                    last_draw = now
                elif start_packet is None and now - last_draw >= 1.0:
                    draw_waiting(
                        sensor_port,
                        args.baud,
                        raw_bytes,
                        bad_packets,
                        bytes(raw_sample),
                        now - start_time,
                        clear=not args.no_clear,
                    )
                    last_draw = now

    except KeyboardInterrupt:
        print("\nStopped.")
        return 0
    except OSError as exc:
        print(f"Serial error: {exc}", file=sys.stderr)
        return 1
    finally:
        if csv_file is not None:
            csv_file.close()

    if packet_count == 0:
        print("No valid sensor packets received.", file=sys.stderr)
        return 1

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
