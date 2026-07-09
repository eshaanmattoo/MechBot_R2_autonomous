#!/usr/bin/env python3
"""Simple macOS status checker for the Sensor Arduino.

Run:
  python3 mac_sensor_status.py --port /dev/cu.usbmodemXXXX

This expects the Sensor Arduino sketch to stream 28-byte binary packets:
SOF 0xBB, TYPE 0x11.
"""

from __future__ import annotations

import argparse
import glob
import os
import sys
import time
from dataclasses import dataclass
from typing import Optional


BAUD_DEFAULT = 115200
SENSOR_SOF = 0xBB
SENSOR_TYPE = 0x11
SENSOR_LEN = 28

STATUS_IMU_OK = 1 << 0
STATUS_ENC_L_OK = 1 << 1
STATUS_ENC_R_OK = 1 << 2
STATUS_IR_DETECTED = 1 << 3
STATUS_IR_OK = 1 << 4
STATUS_MAG_OK = 1 << 5
STATUS_GYRO_CAL_OK = 1 << 6


@dataclass(frozen=True)
class SensorPacket:
    seq: int
    left_ticks: int
    right_ticks: int
    yaw_deg: float
    pitch_deg: float
    roll_deg: float
    timestamp_ms: int
    status: int


class FixedPacketParser:
    def __init__(self, sof: int, length: int) -> None:
        self.sof = sof
        self.length = length
        self.buffer = bytearray()

    def feed(self, data: bytes) -> list[bytes]:
        packets: list[bytes] = []
        for byte in data:
            if not self.buffer:
                if byte == self.sof:
                    self.buffer.append(byte)
                continue

            self.buffer.append(byte)
            if len(self.buffer) == self.length:
                packets.append(bytes(self.buffer))
                self.buffer.clear()
        return packets


def crc8(data: bytes) -> int:
    crc = 0
    for value in data:
        crc ^= value
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def parse_packet(packet: bytes) -> Optional[SensorPacket]:
    if len(packet) != SENSOR_LEN or packet[0] != SENSOR_SOF:
        return None
    if packet[1] != SENSOR_TYPE:
        return None
    if crc8(packet[1:27]) != packet[27]:
        return None

    return SensorPacket(
        seq=packet[2],
        left_ticks=int.from_bytes(packet[3:7], "big", signed=True),
        right_ticks=int.from_bytes(packet[7:11], "big", signed=True),
        yaw_deg=int.from_bytes(packet[11:13], "big", signed=True) / 16.0,
        pitch_deg=int.from_bytes(packet[13:15], "big", signed=True) / 16.0,
        roll_deg=int.from_bytes(packet[15:17], "big", signed=True) / 16.0,
        timestamp_ms=int.from_bytes(packet[17:21], "big", signed=False),
        status=packet[24],
    )


def discover_ports() -> list[str]:
    patterns = (
        "/dev/cu.usbmodem*",
        "/dev/tty.usbmodem*",
        "/dev/cu.usbserial*",
        "/dev/tty.usbserial*",
    )
    ports: list[str] = []
    for pattern in patterns:
        ports.extend(glob.glob(pattern))
    return sorted(set(ports))


def resolve_port(port: Optional[str]) -> str:
    if port:
        return port

    ports = discover_ports()
    if len(ports) == 1:
        return ports[0]
    if not ports:
        raise RuntimeError("No Arduino serial ports found. Pass --port /dev/cu.usbmodemXXXX.")

    joined = "\n  ".join(ports)
    raise RuntimeError(f"Multiple ports found. Choose one with --port:\n  {joined}")


def status_flags(status: int) -> str:
    parts = [
        "IMU_OK" if status & STATUS_IMU_OK else "IMU_BAD",
        "ENC_L_OK" if status & STATUS_ENC_L_OK else "ENC_L_BAD",
        "ENC_R_OK" if status & STATUS_ENC_R_OK else "ENC_R_BAD",
        "IR_OK" if status & STATUS_IR_OK else "IR_BAD",
        "IR_DETECTED" if status & STATUS_IR_DETECTED else "IR_CLEAR",
        "MAG_OK" if status & STATUS_MAG_OK else "MAG_NOT_FRESH",
        "GYRO_CAL_OK" if status & STATUS_GYRO_CAL_OK else "GYRO_CAL_BAD",
    ]
    return " ".join(parts)


def printable_sample(data: bytes) -> str:
    if not data:
        return "none"
    hex_text = " ".join(f"{byte:02X}" for byte in data)
    ascii_text = "".join(chr(byte) if 32 <= byte <= 126 else "." for byte in data)
    return f"hex=[{hex_text}] ascii=[{ascii_text}]"


def clear_screen() -> None:
    sys.stdout.write("\033[2J\033[H")


def angle_error(target_deg: float, current_deg: float) -> float:
    error = target_deg - current_deg
    while error > 180.0:
        error -= 360.0
    while error <= -180.0:
        error += 360.0
    return error


def draw_packet(
    packet: SensorPacket,
    start_packet: SensorPacket,
    packet_rate_hz: float,
    elapsed_s: float,
    port: str,
    baud: int,
    no_clear: bool,
) -> None:
    if not no_clear:
        clear_screen()

    print("Sensor Arduino Status")
    print(f"Port: {port} @ {baud}")
    print(f"Packet seq: {packet.seq:3d}    packet rate: {packet_rate_hz:5.1f} Hz")
    print()
    print(f"Left encoder:  {packet.left_ticks:10d} ticks")
    print(f"Right encoder: {packet.right_ticks:10d} ticks")
    print()
    print(f"Yaw:   {packet.yaw_deg:8.2f} deg")
    print(f"Yaw drift from start: {angle_error(packet.yaw_deg, start_packet.yaw_deg):8.2f} deg over {elapsed_s:.1f}s")
    print(f"Pitch: {packet.pitch_deg:8.2f} deg")
    print(f"Roll:  {packet.roll_deg:8.2f} deg")
    print()
    print(f"Gripper IR: {'DETECTED' if packet.status & STATUS_IR_DETECTED else 'clear'}")
    print(f"Status: 0x{packet.status:02X}  {status_flags(packet.status)}")
    print(f"Arduino timestamp: {packet.timestamp_ms} ms")
    print()
    print("Ctrl+C to quit.")
    sys.stdout.flush()


def draw_waiting(port: str, baud: int, raw_bytes: int, bad_packets: int, sample: bytes, no_clear: bool) -> None:
    if not no_clear:
        clear_screen()

    print("Sensor Arduino Status")
    print(f"Port: {port} @ {baud}")
    print("Waiting for valid 28-byte binary packets...")
    print()
    print(f"Raw bytes seen: {raw_bytes}")
    print(f"Bad candidate packets: {bad_packets}")
    print(f"First bytes: {printable_sample(sample)}")
    print()
    print("Expected: SOF 0xBB, TYPE 0x11 from sensor_arduino.ino.")
    print("If raw bytes are 0, check port/cable/board power and close Serial Monitor.")
    print("If bytes are readable text, the board may have the wrong sketch or be stuck during boot.")
    print("Ctrl+C to quit.")
    sys.stdout.flush()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Simple macOS Sensor Arduino status checker.")
    parser.add_argument("--port", default=None, help="Example: /dev/cu.usbmodemXXXX")
    parser.add_argument("--baud", type=int, default=BAUD_DEFAULT)
    parser.add_argument("--duration-s", type=float, default=0.0, help="0 means run until Ctrl+C")
    parser.add_argument("--no-clear", action="store_true", help="Do not clear/redraw the terminal")
    parser.add_argument("--list-ports", action="store_true", help="List likely macOS Arduino ports and exit")
    return parser.parse_args()


def main() -> int:
    args = parse_args()

    if args.list_ports:
        ports = discover_ports()
        if not ports:
            print("No likely Arduino ports found.")
            return 1
        for port in ports:
            print(port)
        return 0

    try:
        port = resolve_port(args.port)
    except RuntimeError as exc:
        print(exc, file=sys.stderr)
        return 2

    try:
        import serial
    except ImportError:
        print("pyserial is missing. Install it with: python3 -m pip install pyserial", file=sys.stderr)
        return 2

    parser = FixedPacketParser(SENSOR_SOF, SENSOR_LEN)
    packet_count = 0
    bad_packets = 0
    raw_bytes = 0
    raw_sample = bytearray()
    last_packet: Optional[SensorPacket] = None
    start_packet: Optional[SensorPacket] = None
    last_draw = 0.0

    try:
        with serial.Serial(port, args.baud, timeout=0.05) as serial_port:
            serial_port.reset_input_buffer()
            print(f"Opened {port} @ {args.baud}. Waiting for Arduino reset...")
            sys.stdout.flush()
            time.sleep(1.8)

            start_time = time.monotonic()
            while True:
                now = time.monotonic()
                if args.duration_s > 0 and now - start_time >= args.duration_s:
                    break

                data = serial_port.read(256)
                if data:
                    raw_bytes += len(data)
                    if len(raw_sample) < 32:
                        raw_sample.extend(data[: 32 - len(raw_sample)])

                    for raw_packet in parser.feed(data):
                        packet = parse_packet(raw_packet)
                        if packet is None:
                            bad_packets += 1
                            continue
                        packet_count += 1
                        last_packet = packet
                        if start_packet is None:
                            start_packet = packet

                if now - last_draw >= 0.25:
                    if last_packet is None or start_packet is None:
                        draw_waiting(port, args.baud, raw_bytes, bad_packets, bytes(raw_sample), args.no_clear)
                    else:
                        elapsed = max(0.001, now - start_time)
                        draw_packet(
                            last_packet,
                            start_packet,
                            packet_count / elapsed,
                            elapsed,
                            port,
                            args.baud,
                            args.no_clear,
                        )
                    last_draw = now

    except KeyboardInterrupt:
        print("\nStopped.")
        return 0
    except OSError as exc:
        print(f"Serial error: {exc}", file=sys.stderr)
        return 1

    return 0 if packet_count > 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
