#!/usr/bin/env python3
"""Binary packet helpers for the autonomous rover stack."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, Optional


CMD_SOF = 0xAA
ACK_SOF = 0xAC
SENSOR_SOF = 0xBB

CMD_LEN = 10
ACK_LEN = 5
SENSOR_LEN = 28

TYPE_DRIVE = 0x01
TYPE_SERVO_RAW = 0x02
TYPE_STOPALL = 0x03
TYPE_PING = 0x04

TYPE_SENSOR_V2 = 0x11

DIR_STOP = 0x00
DIR_FWD = 0x01
DIR_REV = 0x02

SERVO_FL = 0
SERVO_FR = 1
SERVO_BL = 2
SERVO_BR = 3
SERVO_S1 = 4
SERVO_S2 = 5
SERVO_S3 = 6
SERVO_S4 = 7
SERVO_S5 = 8
SERVO_COUNT = 9

SERVO_NAMES = ("FL", "FR", "BL", "BR", "S1", "S2", "S3", "S4", "S5")
SERVO_NAME_TO_ID = {name.lower(): index for index, name in enumerate(SERVO_NAMES)}

ACK_OK = 0
ACK_CRC_ERROR = 1
ACK_BAD_TYPE = 2
ACK_BAD_DIR = 3
ACK_BAD_SERVO = 4

STATUS_IMU_OK = 1 << 0
STATUS_ENC_L_OK = 1 << 1
STATUS_ENC_R_OK = 1 << 2
STATUS_IR_DETECTED = 1 << 3
STATUS_IR_OK = 1 << 4
STATUS_MAG_OK = 1 << 5
STATUS_IMU_ACCURACY_VALID = STATUS_MAG_OK  # Backward-compatible alias.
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


@dataclass(frozen=True)
class AckPacket:
    packet_type: int
    seq: int
    status: int


def crc8(data: Iterable[int]) -> int:
    """CRC-8/ATM: polynomial 0x07, init 0x00, no reflection."""
    crc = 0
    for value in data:
        crc ^= value & 0xFF
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def clamp_u8(value: int) -> int:
    return max(0, min(255, int(value)))


def clamp_angle(value: int) -> int:
    return max(0, min(180, int(value)))


def direction_code(direction: str | int) -> int:
    if isinstance(direction, int):
        if direction in (DIR_STOP, DIR_FWD, DIR_REV):
            return direction
        raise ValueError(f"bad direction code: {direction}")

    normalized = direction.strip().upper()
    if normalized in ("F", "FWD", "FORWARD"):
        return DIR_FWD
    if normalized in ("R", "REV", "REVERSE"):
        return DIR_REV
    if normalized in ("S", "STOP", "0"):
        return DIR_STOP
    raise ValueError(f"bad direction: {direction}")


def pack_command(
    packet_type: int,
    seq: int,
    left_pwm: int = 0,
    left_dir: str | int = DIR_STOP,
    right_pwm: int = 0,
    right_dir: str | int = DIR_STOP,
    servo_id: int = 0,
    angle: int = 0,
) -> bytes:
    packet = bytearray(CMD_LEN)
    packet[0] = CMD_SOF
    packet[1] = packet_type & 0xFF
    packet[2] = clamp_u8(left_pwm)
    packet[3] = direction_code(left_dir)
    packet[4] = clamp_u8(right_pwm)
    packet[5] = direction_code(right_dir)
    packet[6] = max(0, min(SERVO_COUNT - 1, int(servo_id)))
    packet[7] = clamp_angle(angle)
    packet[8] = seq & 0xFF
    packet[9] = crc8(packet[1:9])
    return bytes(packet)


def pack_drive(seq: int, left_pwm: int, left_dir: str | int, right_pwm: int, right_dir: str | int) -> bytes:
    return pack_command(TYPE_DRIVE, seq, left_pwm, left_dir, right_pwm, right_dir)


def pack_servo_raw(seq: int, servo_id: int, angle: int) -> bytes:
    return pack_command(TYPE_SERVO_RAW, seq, servo_id=servo_id, angle=angle)


def pack_stopall(seq: int) -> bytes:
    return pack_command(TYPE_STOPALL, seq)


def pack_ping(seq: int) -> bytes:
    return pack_command(TYPE_PING, seq)


def parse_sensor_packet(packet: bytes) -> Optional[SensorPacket]:
    if len(packet) != SENSOR_LEN or packet[0] != SENSOR_SOF:
        return None
    if crc8(packet[1:27]) != packet[27]:
        return None
    if packet[1] != TYPE_SENSOR_V2:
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


def parse_ack_packet(packet: bytes) -> Optional[AckPacket]:
    if len(packet) != ACK_LEN or packet[0] != ACK_SOF:
        return None
    if crc8(packet[1:4]) != packet[4]:
        return None
    return AckPacket(packet_type=packet[1], seq=packet[2], status=packet[3])


class FixedPacketParser:
    """SOF-based parser for fixed-length binary packets."""

    def __init__(self, sof: int, length: int):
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
