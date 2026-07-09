#!/usr/bin/env python3
"""SSH-friendly manual rover controller for the autonomous rover stack.

This controls the command Mega directly and can optionally display sensor
Arduino packets when --sensor-port is passed.
"""

from __future__ import annotations

import argparse
import json
import os
import select
import sys
import termios
import threading
import time
import tty
from dataclasses import dataclass
from typing import Optional

from rover_packets import (
    ACK_LEN,
    ACK_OK,
    ACK_SOF,
    DIR_FWD,
    DIR_REV,
    DIR_STOP,
    SENSOR_LEN,
    SENSOR_SOF,
    SERVO_BL,
    SERVO_BR,
    SERVO_COUNT,
    SERVO_FL,
    SERVO_FR,
    SERVO_NAMES,
    AckPacket,
    FixedPacketParser,
    SensorPacket,
    pack_drive,
    pack_ping,
    pack_servo_raw,
    pack_stopall,
    STATUS_IR_DETECTED,
    STATUS_IR_OK,
    parse_ack_packet,
    parse_sensor_packet,
)


BAUD_DEFAULT = 115200
DEFAULT_PORTS = ("/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyUSB0", "/dev/ttyUSB1")
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_POSE_FILE = os.path.join(SCRIPT_DIR, "saved_arm_poses.json")

SERVO_MIN = [0, 0, 0, 0, 0, 0, 0, 30, 0]
SERVO_MAX = [180, 180, 180, 180, 180, 180, 180, 160, 180]
ARM_SERVO_IDS = (4, 5, 6, 7, 8)

FLIPPER_PRESETS: dict[str, dict[int, int]] = {
    "v": {SERVO_FL: 0, SERVO_FR: 175, SERVO_BL: 180, SERVO_BR: 0},
    "sflat": {SERVO_FL: 35, SERVO_FR: 140, SERVO_BL: 150, SERVO_BR: 30},
    "flat": {SERVO_FL: 50, SERVO_FR: 125, SERVO_BL: 145, SERVO_BR: 40},
    "vertical": {SERVO_FL: 115, SERVO_FR: 60, SERVO_BL: 65, SERVO_BR: 115},
    "front-up": {SERVO_FL: 0, SERVO_FR: 175},
    "back-up": {SERVO_BL: 180, SERVO_BR: 0},
}

PRESET_KEYS = {
    "v": "v",
    "m": "sflat",
    "f": "flat",
    "t": "vertical",
}

ARM_HOME = {
    4: 82,
    5: 2,
    6: 180,
    7: 86,
    8: 90,
}


@dataclass(frozen=True)
class DriveIntent:
    left_dir: int
    right_dir: int


@dataclass
class ManualState:
    pwm: int
    turn_pwm: Optional[int]
    servo_step: int
    servo_angles: list[int]
    selected_servo: int = SERVO_FL
    last_drive: Optional[DriveIntent] = None
    drive_active_until: float = 0.0
    last_drive_send_at: float = 0.0
    boost_active_until: float = 0.0
    stop_sent: bool = True
    last_ack: Optional[AckPacket] = None
    ack_packets: int = 0
    ack_crc_errors: int = 0
    last_sensor: Optional[SensorPacket] = None
    sensor_packets: int = 0
    sensor_crc_errors: int = 0
    last_sensor_wall_time: float = 0.0
    last_message: str = "Ready"
    saved_pose_count: int = 0
    last_saved_pose_name: str = ""
    last_ir_detected: Optional[bool] = None
    last_ir_checked_at: float = 0.0


class TerminalMode:
    def __init__(self) -> None:
        self.fd = sys.stdin.fileno()
        self.old_settings: Optional[list] = None

    def __enter__(self) -> "TerminalMode":
        self.old_settings = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        termios.tcflush(self.fd, termios.TCIFLUSH)
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        if self.old_settings is not None:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old_settings)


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

    def drive(self, left_pwm: int, left_dir: int, right_pwm: int, right_dir: int) -> None:
        self.write_packet(pack_drive(self.next_seq(), left_pwm, left_dir, right_pwm, right_dir))

    def servo_raw(self, servo_id: int, angle: int) -> None:
        self.write_packet(pack_servo_raw(self.next_seq(), servo_id, angle))

    def stopall(self) -> None:
        self.write_packet(pack_stopall(self.next_seq()))

    def ping(self) -> None:
        self.write_packet(pack_ping(self.next_seq()))


def clamp(value: int, minimum: int, maximum: int) -> int:
    return max(minimum, min(maximum, int(value)))


def discover_ports() -> list[str]:
    try:
        from serial.tools import list_ports

        ports = [port.device for port in list_ports.comports()]
        if ports:
            return ports
    except Exception:
        pass
    return [port for port in DEFAULT_PORTS if os.path.exists(port)]


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Manual SSH controller for autonomous_rover_stack.")
    parser.add_argument("--cmd-port", default=None, help="Serial port for the command Mega")
    parser.add_argument("--sensor-port", default=None, help="Optional serial port for the sensor Arduino")
    parser.add_argument("--baud", type=int, default=BAUD_DEFAULT)
    parser.add_argument("--pwm", type=int, default=60, help="Drive PWM, 0-255")
    parser.add_argument("--turn-pwm", type=int, default=None, help="Optional different PWM for a/d turns")
    parser.add_argument("--left-trim", type=int, default=0)
    parser.add_argument("--right-trim", type=int, default=0)
    parser.add_argument("--left-start-boost", type=int, default=0)
    parser.add_argument("--right-start-boost", type=int, default=0)
    parser.add_argument("--start-boost-ms", type=int, default=0)
    parser.add_argument("--send-hz", type=float, default=50.0)
    parser.add_argument("--key-timeout-ms", type=int, default=900, help="Deadman timeout for held keys")
    parser.add_argument("--servo-step", type=int, default=5)
    parser.add_argument("--flipper-preset", choices=FLIPPER_PRESETS.keys(), default="v")
    parser.add_argument("--fl", type=int, default=None, help="Override starting FL angle")
    parser.add_argument("--fr", type=int, default=None, help="Override starting FR angle")
    parser.add_argument("--bl", type=int, default=None, help="Override starting BL angle")
    parser.add_argument("--br", type=int, default=None, help="Override starting BR angle")
    parser.add_argument("--s1", type=int, default=ARM_HOME[4])
    parser.add_argument("--s2", type=int, default=ARM_HOME[5])
    parser.add_argument("--s3", type=int, default=ARM_HOME[6])
    parser.add_argument("--s4", type=int, default=ARM_HOME[7])
    parser.add_argument("--s5", type=int, default=ARM_HOME[8])
    parser.add_argument("--pose-file", default=DEFAULT_POSE_FILE, help="JSON file used for saved arm poses")
    parser.add_argument("--sync-servos-on-start", action="store_true")
    parser.add_argument("--no-stop-on-exit", action="store_true")
    return parser.parse_args()


def resolve_ports(args: argparse.Namespace) -> tuple[str, Optional[str]]:
    if args.cmd_port:
        return args.cmd_port, args.sensor_port

    ports = discover_ports()
    if args.sensor_port:
        choices = [port for port in ports if port != args.sensor_port]
        if len(choices) == 1:
            return choices[0], args.sensor_port
        raise RuntimeError("Pass --cmd-port; could not infer it safely from detected ports.")

    if len(ports) == 1:
        return ports[0], None
    if len(ports) == 2:
        return ports[0], ports[1]
    if not ports:
        raise RuntimeError("Pass --cmd-port; no serial ports were auto-detected.")
    raise RuntimeError(f"Pass --cmd-port; multiple serial ports were found: {', '.join(ports)}")


def direction_text(direction: int) -> str:
    return {DIR_STOP: "STOP", DIR_FWD: "FWD", DIR_REV: "REV"}.get(direction, "?")


def movement_for_key(key: str) -> Optional[DriveIntent]:
    return {
        "w": DriveIntent(DIR_FWD, DIR_FWD),
        "s": DriveIntent(DIR_REV, DIR_REV),
        "a": DriveIntent(DIR_REV, DIR_FWD),
        "d": DriveIntent(DIR_FWD, DIR_REV),
    }.get(key)


def new_pose_store() -> dict:
    return {"version": 1, "poses": []}


def load_pose_store(path: str) -> dict:
    if not os.path.exists(path):
        return new_pose_store()
    with open(path, "r", encoding="utf-8") as file:
        store = json.load(file)
    if not isinstance(store, dict) or not isinstance(store.get("poses"), list):
        raise ValueError(f"bad pose file format: {path}")
    store.setdefault("version", 1)
    return store


def write_pose_store(path: str, store: dict) -> None:
    directory = os.path.dirname(os.path.abspath(path))
    if directory:
        os.makedirs(directory, exist_ok=True)
    with open(path, "w", encoding="utf-8") as file:
        json.dump(store, file, indent=2)
        file.write("\n")


def arm_pose_from_state(state: ManualState) -> dict[str, int]:
    return {SERVO_NAMES[servo_id].lower(): state.servo_angles[servo_id] for servo_id in ARM_SERVO_IDS}


def all_servos_from_state(state: ManualState) -> dict[str, int]:
    return {name.lower(): state.servo_angles[index] for index, name in enumerate(SERVO_NAMES)}


def next_pose_name(store: dict) -> str:
    return f"arm_pose_{len(store.get('poses', [])) + 1:03d}"


def save_current_arm_pose(path: str, state: ManualState) -> str:
    store = load_pose_store(path)
    pose = {
        "name": next_pose_name(store),
        "saved_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "arm": arm_pose_from_state(state),
        "all_servos": all_servos_from_state(state),
    }
    store["poses"].append(pose)
    write_pose_store(path, store)
    return pose["name"]


def latest_saved_arm_pose(path: str) -> Optional[dict[str, int]]:
    store = load_pose_store(path)
    poses = store.get("poses", [])
    if not poses:
        return None
    latest = poses[-1]
    arm = latest.get("arm")
    if not isinstance(arm, dict):
        return None
    return {str(name).lower(): int(angle) for name, angle in arm.items()}


def print_saved_poses(path: str) -> None:
    sys.stdout.write("\033[2J\033[H")
    print(f"Saved Arm Poses: {path}")
    try:
        store = load_pose_store(path)
    except Exception as exc:
        print(f"Could not read pose file: {exc}")
        return

    poses = store.get("poses", [])
    if not poses:
        print("No saved poses yet.")
        return

    for pose in poses[-12:]:
        name = pose.get("name", "unnamed")
        saved_at = pose.get("saved_at", "")
        arm = pose.get("arm", {})
        arm_text = " ".join(f"{key.upper()}={value}" for key, value in arm.items())
        print(f"{name:>12}  {saved_at}  {arm_text}")


def ack_reader(serial_port, state: ManualState, state_lock: threading.Lock, stop_event: threading.Event) -> None:
    parser = FixedPacketParser(ACK_SOF, ACK_LEN)
    while not stop_event.is_set():
        data = serial_port.read(128)
        if not data:
            continue
        for raw_packet in parser.feed(data):
            ack = parse_ack_packet(raw_packet)
            with state_lock:
                if ack is None:
                    state.ack_crc_errors += 1
                else:
                    state.last_ack = ack
                    state.ack_packets += 1
                    if ack.status != ACK_OK:
                        state.last_message = f"ACK error type=0x{ack.packet_type:02X} seq={ack.seq} status={ack.status}"


def sensor_reader(serial_port, state: ManualState, state_lock: threading.Lock, stop_event: threading.Event) -> None:
    parser = FixedPacketParser(SENSOR_SOF, SENSOR_LEN)
    while not stop_event.is_set():
        data = serial_port.read(256)
        if not data:
            continue
        for raw_packet in parser.feed(data):
            packet = parse_sensor_packet(raw_packet)
            with state_lock:
                if packet is None:
                    state.sensor_crc_errors += 1
                else:
                    state.last_sensor = packet
                    state.sensor_packets += 1
                    state.last_sensor_wall_time = time.monotonic()
                    if packet.status & STATUS_IR_OK:
                        state.last_ir_detected = bool(packet.status & STATUS_IR_DETECTED)
                        state.last_ir_checked_at = state.last_sensor_wall_time


def print_help() -> None:
    print(
        """
Controls
  w/s        forward / reverse
  a/d        turn left / turn right
  space/x/r  stop immediately

  v          flipper preset: v
  m          flipper preset: sflat
  f          flipper preset: flat
  t          flipper preset: vertical
  u/j        front flippers up / down
  i/k        back flippers up / down

  o          arm home: S1=82 S2=2 S3=180 S4=86 S5=90
  c          save current arm pose to JSON
  b          apply latest saved arm pose
  l          list saved arm poses
  g          show latest gripper IR sensor state from sensor Arduino D7
  1-9        select servo: FL FR BL BR S1 S2 S3 S4 S5
  ,/.        selected servo angle down / up
  [/]        servo step down / up

  +/-        PWM up / down
  p          ping command Mega
  h          help
  q          quit
""".strip()
    )


def draw(state: ManualState, cmd_port: str, sensor_port: Optional[str], args: argparse.Namespace) -> None:
    sys.stdout.write("\033[2J\033[H")
    print("Autonomous Rover Manual CLI")
    print(f"Command Mega:   {cmd_port} @ {args.baud}")
    print(f"Sensor Arduino: {sensor_port if sensor_port else 'not used'}")
    print(f"PWM: {state.pwm:3d}    turn_pwm: {state.turn_pwm if state.turn_pwm is not None else 'same'}    servo_step: {state.servo_step}")
    print(
        f"Motor trim: L={args.left_trim:+d} R={args.right_trim:+d}    "
        f"start boost: L={args.left_start_boost:+d} R={args.right_start_boost:+d} for {args.start_boost_ms} ms"
    )

    flippers = " ".join(f"{name}={state.servo_angles[i]:3d}" for i, name in enumerate(SERVO_NAMES[:4]))
    arm = " ".join(f"{name}={state.servo_angles[i]:3d}" for i, name in enumerate(SERVO_NAMES[4:], start=4))
    print(f"Flippers: {flippers}")
    print(f"Arm:      {arm}")
    print(f"Selected servo: {state.selected_servo + 1} {SERVO_NAMES[state.selected_servo]}={state.servo_angles[state.selected_servo]}")
    print(f"Saved arm poses: {state.saved_pose_count}    latest: {state.last_saved_pose_name or 'none'}")
    if state.last_ir_detected is None:
        print("Gripper IR: not checked")
    else:
        ir_age = time.monotonic() - state.last_ir_checked_at
        print(f"Gripper IR: {'DETECTED' if state.last_ir_detected else 'clear'}    age={ir_age:.2f}s")

    if state.last_sensor is None:
        print("Sensor: no packets")
    else:
        age = time.monotonic() - state.last_sensor_wall_time
        print(
            f"Sensor: L={state.last_sensor.left_ticks:8d} R={state.last_sensor.right_ticks:8d} "
            f"yaw={state.last_sensor.yaw_deg:7.2f} pitch={state.last_sensor.pitch_deg:7.2f} "
            f"roll={state.last_sensor.roll_deg:7.2f} status=0x{state.last_sensor.status:02X} age={age:.2f}s"
        )

    if state.last_ack is None:
        print("ACK: no ACK yet")
    else:
        print(f"ACK: type=0x{state.last_ack.packet_type:02X} seq={state.last_ack.seq:3d} status={state.last_ack.status}")

    print(
        f"Counts: sensor={state.sensor_packets} sensor_bad={state.sensor_crc_errors} "
        f"ack={state.ack_packets} ack_bad={state.ack_crc_errors}"
    )
    print(f"Last: {state.last_message}")
    print()
    print("W/S drive  A/D turn  V/M/F/T presets  U/J front  I/K back  O home  C save  B latest  L list  G IR  1-9 select  SPACE stop  Q quit")
    sys.stdout.flush()


def set_servo_angle(link: CommandLink, state: ManualState, servo_id: int, angle: int) -> int:
    constrained = clamp(angle, SERVO_MIN[servo_id], SERVO_MAX[servo_id])
    state.servo_angles[servo_id] = constrained
    link.servo_raw(servo_id, constrained)
    return constrained


def apply_servo_targets(link: CommandLink, state: ManualState, targets: dict[int, int]) -> None:
    for servo_id, angle in targets.items():
        set_servo_angle(link, state, servo_id, angle)
        time.sleep(0.015)


def side_pwm(base_pwm: int, trim: int, start_boost: int, boosting: bool) -> int:
    boost = start_boost if boosting else 0
    return clamp(base_pwm + trim + boost, 0, 255)


def handle_key(
    key: str,
    link: CommandLink,
    state: ManualState,
    state_lock: threading.Lock,
    args: argparse.Namespace,
) -> bool:
    key = key.lower()
    now = time.monotonic()

    if key == "h":
        print_help()
        print("\nPress any key to return...")
        sys.stdout.flush()
        sys.stdin.read(1)
        termios.tcflush(sys.stdin.fileno(), termios.TCIFLUSH)
        with state_lock:
            state.last_message = "Help closed"
        return True

    if key == "l":
        print_saved_poses(args.pose_file)
        print("\nPress any key to return...")
        sys.stdout.flush()
        sys.stdin.read(1)
        termios.tcflush(sys.stdin.fileno(), termios.TCIFLUSH)
        with state_lock:
            state.last_message = "Pose list closed"
        return True

    if key == "q":
        return False

    with state_lock:
        movement = movement_for_key(key)
        if movement is not None:
            was_inactive = state.last_drive is None or now > state.drive_active_until
            if was_inactive or state.last_drive != movement:
                state.last_drive_send_at = 0.0
                state.boost_active_until = now + max(0, args.start_boost_ms) / 1000.0
            state.last_drive = movement
            state.drive_active_until = now + args.key_timeout_ms / 1000.0
            state.stop_sent = False
            state.last_message = f"Drive L={direction_text(movement.left_dir)} R={direction_text(movement.right_dir)}"
            return True

        if key in (" ", "x", "r"):
            state.last_drive = None
            state.drive_active_until = 0.0
            state.last_drive_send_at = 0.0
            state.boost_active_until = 0.0
            state.stop_sent = True
            state.last_message = "Stopped"
            link.stopall()
            return True

        if key in PRESET_KEYS:
            preset_name = PRESET_KEYS[key]
            apply_servo_targets(link, state, FLIPPER_PRESETS[preset_name])
            state.last_message = f"Flipper preset {preset_name}"
            return True

        if key == "o":
            apply_servo_targets(link, state, ARM_HOME)
            state.last_message = "Arm home"
            return True

        if key == "c":
            try:
                name = save_current_arm_pose(args.pose_file, state)
                state.saved_pose_count += 1
                state.last_saved_pose_name = name
                state.last_message = f"Saved {name}"
            except Exception as exc:
                state.last_message = f"Save failed: {exc}"
            return True

        if key == "b":
            try:
                pose = latest_saved_arm_pose(args.pose_file)
                if pose is None:
                    state.last_message = "No saved arm pose"
                else:
                    targets = {SERVO_NAMES.index(name.upper()): angle for name, angle in pose.items()}
                    apply_servo_targets(link, state, targets)
                    state.last_message = "Applied latest saved arm pose"
            except Exception as exc:
                state.last_message = f"Load failed: {exc}"
            return True

        if key in ("1", "2", "3", "4", "5", "6", "7", "8", "9"):
            state.selected_servo = int(key) - 1
            name = SERVO_NAMES[state.selected_servo]
            angle = state.servo_angles[state.selected_servo]
            state.last_message = f"Selected {key} {name}={angle}"
            return True

        if key in (",", "<"):
            servo_id = state.selected_servo
            angle = set_servo_angle(link, state, servo_id, state.servo_angles[servo_id] - state.servo_step)
            state.last_message = f"{SERVO_NAMES[servo_id]}={angle}"
            return True

        if key in (".", ">"):
            servo_id = state.selected_servo
            angle = set_servo_angle(link, state, servo_id, state.servo_angles[servo_id] + state.servo_step)
            state.last_message = f"{SERVO_NAMES[servo_id]}={angle}"
            return True

        if key == "u":
            fl_angle = set_servo_angle(link, state, SERVO_FL, state.servo_angles[SERVO_FL] - state.servo_step)
            fr_angle = set_servo_angle(link, state, SERVO_FR, state.servo_angles[SERVO_FR] + state.servo_step)
            state.last_message = f"Front up FL={fl_angle} FR={fr_angle}"
            return True

        if key == "j":
            fl_angle = set_servo_angle(link, state, SERVO_FL, state.servo_angles[SERVO_FL] + state.servo_step)
            fr_angle = set_servo_angle(link, state, SERVO_FR, state.servo_angles[SERVO_FR] - state.servo_step)
            state.last_message = f"Front down FL={fl_angle} FR={fr_angle}"
            return True

        if key == "i":
            bl_angle = set_servo_angle(link, state, SERVO_BL, state.servo_angles[SERVO_BL] + state.servo_step)
            br_angle = set_servo_angle(link, state, SERVO_BR, state.servo_angles[SERVO_BR] - state.servo_step)
            state.last_message = f"Back up BL={bl_angle} BR={br_angle}"
            return True

        if key == "k":
            bl_angle = set_servo_angle(link, state, SERVO_BL, state.servo_angles[SERVO_BL] - state.servo_step)
            br_angle = set_servo_angle(link, state, SERVO_BR, state.servo_angles[SERVO_BR] + state.servo_step)
            state.last_message = f"Back down BL={bl_angle} BR={br_angle}"
            return True

        if key in ("+", "="):
            state.pwm = clamp(state.pwm + 5, 0, 255)
            state.last_message = f"PWM={state.pwm}"
            return True

        if key in ("-", "_"):
            state.pwm = clamp(state.pwm - 5, 0, 255)
            state.last_message = f"PWM={state.pwm}"
            return True

        if key == "]":
            state.servo_step = clamp(state.servo_step + 1, 1, 45)
            state.last_message = f"servo_step={state.servo_step}"
            return True

        if key == "[":
            state.servo_step = clamp(state.servo_step - 1, 1, 45)
            state.last_message = f"servo_step={state.servo_step}"
            return True

        if key == "p":
            link.ping()
            state.last_message = "PING sent"
            return True

        if key == "g":
            if state.last_ir_detected is None:
                state.last_message = "No sensor Arduino IR status yet"
            else:
                state.last_message = "IR detected" if state.last_ir_detected else "IR clear"
            return True

    return True


def service_drive(link: CommandLink, state: ManualState, state_lock: threading.Lock, args: argparse.Namespace) -> bool:
    now = time.monotonic()
    send_interval = 1.0 / max(1.0, args.send_hz)

    with state_lock:
        drive = state.last_drive
        if drive is not None and now <= state.drive_active_until:
            if now - state.last_drive_send_at >= send_interval:
                is_turn = drive.left_dir != drive.right_dir
                pwm = state.turn_pwm if state.turn_pwm is not None and is_turn else state.pwm
                boosting = now <= state.boost_active_until
                left_pwm = 0 if drive.left_dir == DIR_STOP else side_pwm(
                    pwm, args.left_trim, args.left_start_boost, boosting
                )
                right_pwm = 0 if drive.right_dir == DIR_STOP else side_pwm(
                    pwm, args.right_trim, args.right_start_boost, boosting
                )
                link.drive(left_pwm, drive.left_dir, right_pwm, drive.right_dir)
                state.last_drive_send_at = now
            return False

        if drive is not None and not state.stop_sent:
            link.stopall()
            state.last_drive = None
            state.boost_active_until = 0.0
            state.stop_sent = True
            state.last_message = "Deadman timeout: stopped"
            return True

    return False


def read_keys(timeout: float) -> list[str]:
    readable, _, _ = select.select([sys.stdin], [], [], timeout)
    if not readable:
        return []

    keys = [sys.stdin.read(1)]
    while select.select([sys.stdin], [], [], 0)[0]:
        keys.append(sys.stdin.read(1))
    return keys


def build_state(args: argparse.Namespace) -> ManualState:
    flipper_angles = FLIPPER_PRESETS[args.flipper_preset].copy()
    overrides = {
        SERVO_FL: args.fl,
        SERVO_FR: args.fr,
        SERVO_BL: args.bl,
        SERVO_BR: args.br,
    }
    for servo_id, angle in overrides.items():
        if angle is not None:
            flipper_angles[servo_id] = angle

    return ManualState(
        pwm=clamp(args.pwm, 0, 255),
        turn_pwm=clamp(args.turn_pwm, 0, 255) if args.turn_pwm is not None else None,
        servo_step=clamp(args.servo_step, 1, 45),
        servo_angles=[
            clamp(flipper_angles[SERVO_FL], SERVO_MIN[SERVO_FL], SERVO_MAX[SERVO_FL]),
            clamp(flipper_angles[SERVO_FR], SERVO_MIN[SERVO_FR], SERVO_MAX[SERVO_FR]),
            clamp(flipper_angles[SERVO_BL], SERVO_MIN[SERVO_BL], SERVO_MAX[SERVO_BL]),
            clamp(flipper_angles[SERVO_BR], SERVO_MIN[SERVO_BR], SERVO_MAX[SERVO_BR]),
            clamp(args.s1, SERVO_MIN[4], SERVO_MAX[4]),
            clamp(args.s2, SERVO_MIN[5], SERVO_MAX[5]),
            clamp(args.s3, SERVO_MIN[6], SERVO_MAX[6]),
            clamp(args.s4, SERVO_MIN[7], SERVO_MAX[7]),
            clamp(args.s5, SERVO_MIN[8], SERVO_MAX[8]),
        ],
    )


def main() -> int:
    args = parse_args()
    try:
        cmd_port, sensor_port = resolve_ports(args)
    except RuntimeError as exc:
        print(str(exc), file=sys.stderr)
        return 2

    try:
        import serial
    except ImportError:
        print("pyserial is missing. Install with: python3 -m pip install pyserial", file=sys.stderr)
        return 2

    state = build_state(args)
    try:
        pose_store = load_pose_store(args.pose_file)
        state.saved_pose_count = len(pose_store.get("poses", []))
        if state.saved_pose_count:
            state.last_saved_pose_name = str(pose_store["poses"][-1].get("name", ""))
    except Exception as exc:
        state.last_message = f"Pose file warning: {exc}"
    state_lock = threading.Lock()
    stop_event = threading.Event()

    try:
        with serial.Serial(cmd_port, args.baud, timeout=0.02, write_timeout=0.02) as cmd_serial:
            sensor_serial = None
            if sensor_port:
                sensor_serial = serial.Serial(sensor_port, args.baud, timeout=0.02, write_timeout=0.02)
            try:
                time.sleep(1.8)
                cmd_serial.reset_input_buffer()
                if sensor_serial:
                    sensor_serial.reset_input_buffer()

                link = CommandLink(cmd_serial)
                ack_thread = threading.Thread(
                    target=ack_reader,
                    args=(cmd_serial, state, state_lock, stop_event),
                    daemon=True,
                )
                ack_thread.start()

                sensor_thread = None
                if sensor_serial:
                    sensor_thread = threading.Thread(
                        target=sensor_reader,
                        args=(sensor_serial, state, state_lock, stop_event),
                        daemon=True,
                    )
                    sensor_thread.start()

                if args.sync_servos_on_start:
                    for servo_id, angle in enumerate(state.servo_angles):
                        link.servo_raw(servo_id, angle)
                        time.sleep(0.015)

                draw(state, cmd_port, sensor_port, args)
                try:
                    with TerminalMode():
                        running = True
                        next_draw = 0.0
                        while running:
                            keys = read_keys(0.002)
                            for key in keys:
                                running = handle_key(key, link, state, state_lock, args)
                                if not running:
                                    break

                            changed = service_drive(link, state, state_lock, args)
                            now = time.monotonic()
                            if changed or keys or now >= next_draw:
                                with state_lock:
                                    draw(state, cmd_port, sensor_port, args)
                                next_draw = now + 0.1
                finally:
                    if not args.no_stop_on_exit:
                        link.stopall()
                    stop_event.set()
                    ack_thread.join(timeout=0.2)
                    if sensor_thread:
                        sensor_thread.join(timeout=0.2)
                return 0
            finally:
                if sensor_serial:
                    sensor_serial.close()
    except KeyboardInterrupt:
        print("\nInterrupted.")
        return 130
    except OSError as exc:
        print(f"Serial error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
