#!/usr/bin/env python3
"""Command-only fixed mission runner for the rover.

This script talks only to the Command Mega. It does not open the Sensor Arduino
and does not use encoders, IMU, IR, or closed-loop correction. Movement is
time-based and therefore must be tuned on the floor before using near objects.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Optional

from rover_packets import (
    ACK_LEN,
    ACK_OK,
    ACK_SOF,
    DIR_FWD,
    DIR_REV,
    DIR_STOP,
    SERVO_NAME_TO_ID,
    SERVO_NAMES,
    AckPacket,
    FixedPacketParser,
    pack_drive,
    pack_ping,
    pack_servo_raw,
    pack_stopall,
    parse_ack_packet,
)


BAUD_DEFAULT = 115200
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_PORTS = ("/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyUSB0", "/dev/ttyUSB1")

SERVO_MIN = [0, 0, 0, 0, 0, 0, 0, 30, 0]
SERVO_MAX = [180, 180, 180, 180, 180, 180, 180, 160, 180]
SERVO_DEFAULTS = [0, 175, 180, 0, 82, 2, 180, 86, 90]

FLIPPER_POSES: dict[str, Optional[dict[str, int]]] = {
    "none": None,
    "v": {"fl": 0, "fr": 175, "bl": 180, "br": 0},
    "sflat": {"fl": 35, "fr": 140, "bl": 150, "br": 30},
    "flat": {"fl": 50, "fr": 125, "bl": 145, "br": 40},
    "vertical": {"fl": 115, "fr": 60, "bl": 65, "br": 115},
    "front-up": {"fl": 0, "fr": 175},
    "back-up": {"bl": 180, "br": 0},
}


@dataclass
class RuntimeState:
    lock: threading.Lock = field(default_factory=threading.Lock)
    condition: threading.Condition = field(init=False)
    ack_by_seq: dict[int, AckPacket] = field(default_factory=dict)
    ack_packets: int = 0
    ack_crc_errors: int = 0

    def __post_init__(self) -> None:
        self.condition = threading.Condition(self.lock)

    def note_ack(self, ack: Optional[AckPacket]) -> None:
        with self.condition:
            if ack is None:
                self.ack_crc_errors += 1
            else:
                self.ack_packets += 1
                self.ack_by_seq[ack.seq] = ack
            self.condition.notify_all()

    def wait_ack(self, seq: int, timeout_s: float) -> Optional[AckPacket]:
        deadline = time.monotonic() + timeout_s
        with self.condition:
            while seq not in self.ack_by_seq:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None
                self.condition.wait(remaining)
            return self.ack_by_seq.pop(seq)


class CommandLink:
    def __init__(self, serial_port) -> None:
        self.serial = serial_port
        self.seq = 0
        self.lock = threading.Lock()

    def next_seq(self) -> int:
        with self.lock:
            seq = self.seq
            self.seq = (self.seq + 1) & 0xFF
            return seq

    def write_packet(self, packet: bytes) -> None:
        with self.lock:
            self.serial.write(packet)

    def drive(self, left_pwm: int, left_dir: int, right_pwm: int, right_dir: int) -> int:
        seq = self.next_seq()
        self.write_packet(pack_drive(seq, left_pwm, left_dir, right_pwm, right_dir))
        return seq

    def servo_raw(self, servo_id: int, angle: int) -> int:
        seq = self.next_seq()
        self.write_packet(pack_servo_raw(seq, servo_id, angle))
        return seq

    def stopall(self) -> int:
        seq = self.next_seq()
        self.write_packet(pack_stopall(seq))
        return seq

    def ping(self) -> int:
        seq = self.next_seq()
        self.write_packet(pack_ping(seq))
        return seq


class FixedMissionController:
    def __init__(
        self,
        link: CommandLink,
        state: RuntimeState,
        send_hz: float,
        ack_timeout_s: float,
        servo_deg_per_sec: float,
    ) -> None:
        self.link = link
        self.state = state
        self.send_period_s = 1.0 / max(5.0, send_hz)
        self.ack_timeout_s = ack_timeout_s
        self.servo_deg_per_sec = servo_deg_per_sec
        self.servo_angles = SERVO_DEFAULTS[:]

    def wait_ok(self, seq: int, label: str, required: bool = False) -> None:
        ack = self.state.wait_ack(seq, self.ack_timeout_s)
        if ack is None:
            message = f"ACK missed for {label}, seq={seq}"
            if required:
                raise RuntimeError(message)
            print(f"  warning: {message}")
            return
        if ack.status != ACK_OK:
            raise RuntimeError(f"ACK error for {label}: status={ack.status}, seq={seq}")

    def ping(self) -> bool:
        seq = self.link.ping()
        ack = self.state.wait_ack(seq, 0.75)
        return ack is not None and ack.status == ACK_OK

    def stop(self) -> None:
        seq = self.link.stopall()
        self.wait_ok(seq, "stopall")

    def drive_for(self, left_pwm: int, left_dir: int, right_pwm: int, right_dir: int, duration_s: float) -> None:
        end = time.monotonic() + max(0.0, duration_s)
        last_seq: Optional[int] = None
        while time.monotonic() < end:
            last_seq = self.link.drive(left_pwm, left_dir, right_pwm, right_dir)
            time.sleep(self.send_period_s)
        if last_seq is not None:
            self.wait_ok(last_seq, "drive")
        self.stop()

    def move_pose(self, pose: dict[str, int], name: str) -> None:
        max_delta = 0
        for servo_name, raw_angle in pose.items():
            servo_id = servo_id_from_name(servo_name)
            target = clamp(int(raw_angle), SERVO_MIN[servo_id], SERVO_MAX[servo_id])
            max_delta = max(max_delta, abs(target - self.servo_angles[servo_id]))
            self.servo_angles[servo_id] = target
            seq = self.link.servo_raw(servo_id, target)
            self.wait_ok(seq, f"{name}:{servo_name}", required=True)
            time.sleep(0.02)

        wait_s = max(0.2, max_delta / max(1.0, self.servo_deg_per_sec))
        print(f"  servo wait {wait_s:.2f}s")
        time.sleep(wait_s)

    def apply_flipper_pose(self, pose_name: str) -> None:
        pose = FLIPPER_POSES[pose_name]
        if pose is None:
            return
        self.move_pose(pose, f"flipper_pose:{pose_name}")


def ack_reader(serial_port, state: RuntimeState, stop_event: threading.Event) -> None:
    parser = FixedPacketParser(ACK_SOF, ACK_LEN)
    while not stop_event.is_set():
        data = serial_port.read(128)
        if not data:
            continue
        for raw_packet in parser.feed(data):
            state.note_ack(parse_ack_packet(raw_packet))


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Run a fixed time-based mission using only the Command Mega.")
    parser.add_argument("mission_json", help="Mission JSON file")
    parser.add_argument("--cmd-port", default=None, help="Command Mega serial port")
    parser.add_argument("--baud", type=int, default=BAUD_DEFAULT)
    parser.add_argument("--send-hz", type=float, default=50.0, help="Drive packet refresh rate during timed moves")
    parser.add_argument("--ack-timeout-s", type=float, default=0.35)
    parser.add_argument("--startup-wait-s", type=float, default=2.0, help="Wait after opening serial for Arduino reset")
    parser.add_argument("--servo-deg-per-sec", type=float, default=50.0)
    parser.add_argument("--mm-per-sec", type=float, default=120.0, help="Fallback conversion for drive_mm steps")
    parser.add_argument("--deg-per-sec", type=float, default=45.0, help="Fallback conversion for turn_deg steps")
    parser.add_argument("--dry-run", action="store_true", help="Print steps without opening serial")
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


def resolve_cmd_port(cmd_port: Optional[str]) -> str:
    if cmd_port:
        return cmd_port
    ports = discover_ports()
    if len(ports) == 1:
        return ports[0]
    raise RuntimeError("Pass --cmd-port explicitly.")


def run_mission(controller: FixedMissionController, mission: dict[str, Any], args: argparse.Namespace) -> None:
    steps = mission.get("steps", [])
    labels = {step["name"]: index for index, step in enumerate(steps) if step.get("type") == "label" and "name" in step}
    pc = 0
    print(f"Fixed mission: {mission.get('name', 'unnamed')}")

    while pc < len(steps):
        step = steps[pc]
        step_type = str(step.get("type", "")).strip()
        name = step.get("name", step_type)
        print(f"\n[{pc + 1}/{len(steps)}] {name}")

        if step_type == "label":
            pc += 1
            continue
        if step_type == "wait_ms":
            time.sleep(float(step["duration_ms"]) / 1000.0)
            pc += 1
            continue
        if step_type == "stop":
            controller.stop()
            pc += 1
            continue
        if step_type == "goto":
            pc = labels[str(step["label"])]
            continue
        if step_type == "flipper_pose":
            controller.apply_flipper_pose(str(step.get("pose", "flat")))
            pc += 1
            continue
        if step_type == "arm_pose":
            controller.move_pose(step.get("pose", {}), str(name))
            pc += 1
            continue
        if step_type in ("drive_time", "drive_for"):
            left_pwm, left_dir, right_pwm, right_dir = drive_values_from_step(step)
            duration_s = duration_from_step(step)
            print(f"  drive L={left_pwm}/{dir_name(left_dir)} R={right_pwm}/{dir_name(right_dir)} for {duration_s:.2f}s")
            controller.drive_for(left_pwm, left_dir, right_pwm, right_dir, duration_s)
            pc += 1
            continue
        if step_type == "turn_time":
            pwm = int(step.get("pwm", 60))
            direction = str(step.get("direction", "left")).lower()
            duration_s = duration_from_step(step)
            if direction in ("left", "l", "ccw"):
                left_dir, right_dir = DIR_REV, DIR_FWD
            elif direction in ("right", "r", "cw"):
                left_dir, right_dir = DIR_FWD, DIR_REV
            else:
                raise ValueError(f"bad turn_time direction: {direction}")
            print(f"  turn {direction} at pwm {pwm} for {duration_s:.2f}s")
            controller.drive_for(pwm, left_dir, pwm, right_dir, duration_s)
            pc += 1
            continue
        if step_type == "drive_mm":
            pwm = int(step.get("pwm", 60))
            distance_mm = float(step["distance_mm"])
            duration_s = abs(distance_mm) / max(1.0, float(step.get("mm_per_sec", args.mm_per_sec)))
            direction = DIR_FWD if distance_mm >= 0 else DIR_REV
            print(f"  open-loop drive_mm {distance_mm:.1f}mm -> {duration_s:.2f}s at pwm {pwm}")
            controller.drive_for(pwm, direction, pwm, direction, duration_s)
            pc += 1
            continue
        if step_type == "turn_deg":
            pwm = int(step.get("pwm", 60))
            angle_deg = float(step["angle_deg"])
            duration_s = abs(angle_deg) / max(1.0, float(step.get("deg_per_sec", args.deg_per_sec)))
            # Match jetson_mission_cli convention: positive angle means left turn by default.
            left_dir, right_dir = (DIR_REV, DIR_FWD) if angle_deg >= 0 else (DIR_FWD, DIR_REV)
            print(f"  open-loop turn_deg {angle_deg:.1f}deg -> {duration_s:.2f}s at pwm {pwm}")
            controller.drive_for(pwm, left_dir, pwm, right_dir, duration_s)
            pc += 1
            continue

        raise ValueError(f"unknown fixed mission step type: {step_type}")


def drive_values_from_step(step: dict[str, Any]) -> tuple[int, int, int, int]:
    pwm = int(step.get("pwm", 60))
    left_pwm = int(step.get("left_pwm", pwm))
    right_pwm = int(step.get("right_pwm", pwm))
    motion = str(step.get("motion", step.get("direction", "forward"))).lower()

    if "left_dir" in step or "right_dir" in step:
        return left_pwm, parse_dir(step.get("left_dir", "stop")), right_pwm, parse_dir(step.get("right_dir", "stop"))
    if motion in ("forward", "fwd", "w"):
        return left_pwm, DIR_FWD, right_pwm, DIR_FWD
    if motion in ("reverse", "backward", "rev", "s"):
        return left_pwm, DIR_REV, right_pwm, DIR_REV
    if motion in ("left", "turn_left", "a"):
        return left_pwm, DIR_REV, right_pwm, DIR_FWD
    if motion in ("right", "turn_right", "d"):
        return left_pwm, DIR_FWD, right_pwm, DIR_REV
    if motion in ("stop", "none"):
        return 0, DIR_STOP, 0, DIR_STOP
    raise ValueError(f"bad drive motion: {motion}")


def duration_from_step(step: dict[str, Any]) -> float:
    if "duration_s" in step:
        return float(step["duration_s"])
    if "duration_ms" in step:
        return float(step["duration_ms"]) / 1000.0
    raise ValueError("timed step needs duration_s or duration_ms")


def parse_dir(value: Any) -> int:
    text = str(value).strip().lower()
    if text in ("f", "fwd", "forward", "1"):
        return DIR_FWD
    if text in ("r", "rev", "reverse", "backward", "2"):
        return DIR_REV
    if text in ("s", "stop", "0", "none"):
        return DIR_STOP
    raise ValueError(f"bad direction: {value}")


def dir_name(direction: int) -> str:
    if direction == DIR_FWD:
        return "FWD"
    if direction == DIR_REV:
        return "REV"
    return "STOP"


def servo_id_from_name(name: str) -> int:
    key = name.strip().lower()
    if key not in SERVO_NAME_TO_ID:
        raise ValueError(f"unknown servo name: {name}")
    return SERVO_NAME_TO_ID[key]


def clamp(value: int, minimum: int, maximum: int) -> int:
    return max(minimum, min(maximum, int(value)))


def print_dry_run(mission: dict[str, Any]) -> None:
    print(json.dumps(mission, indent=2))


def main() -> int:
    args = parse_args()
    with open(args.mission_json, "r", encoding="utf-8") as file:
        mission = json.load(file)

    if args.dry_run:
        print_dry_run(mission)
        return 0

    try:
        import serial
    except ImportError:
        print("pyserial is missing. Install with: python3 -m pip install pyserial", file=sys.stderr)
        return 2

    try:
        cmd_port = resolve_cmd_port(args.cmd_port)
    except RuntimeError as exc:
        print(exc, file=sys.stderr)
        return 2

    state = RuntimeState()
    stop_event = threading.Event()
    controller: Optional[FixedMissionController] = None

    try:
        with serial.Serial(cmd_port, args.baud, timeout=0.02, write_timeout=0.02) as cmd_serial:
            print(f"Command port: {cmd_port} @ {args.baud}")
            time.sleep(max(0.0, args.startup_wait_s))
            cmd_serial.reset_input_buffer()

            ack_thread = threading.Thread(target=ack_reader, args=(cmd_serial, state, stop_event), daemon=True)
            ack_thread.start()

            link = CommandLink(cmd_serial)
            controller = FixedMissionController(
                link,
                state,
                send_hz=args.send_hz,
                ack_timeout_s=args.ack_timeout_s,
                servo_deg_per_sec=args.servo_deg_per_sec,
            )
            print(f"Ping: {'OK' if controller.ping() else 'MISS'}")
            run_mission(controller, mission, args)
            controller.stop()
            print("\nFixed mission complete.")
            return 0
    except KeyboardInterrupt:
        print("\nInterrupted; stopping rover.")
        if controller is not None:
            controller.stop()
        return 130
    except Exception as exc:
        if controller is not None:
            try:
                controller.stop()
            except Exception:
                pass
        print(f"Error: {exc}", file=sys.stderr)
        return 1
    finally:
        stop_event.set()


if __name__ == "__main__":
    raise SystemExit(main())
