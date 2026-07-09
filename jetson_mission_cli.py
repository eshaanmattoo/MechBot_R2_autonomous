#!/usr/bin/env python3
"""SSH mission and motion-test CLI for the autonomous rover stack."""

from __future__ import annotations

import argparse
import csv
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
    SENSOR_LEN,
    SENSOR_SOF,
    STATUS_IR_DETECTED,
    STATUS_IR_OK,
    STATUS_IMU_OK,
    SERVO_NAME_TO_ID,
    SERVO_NAMES,
    AckPacket,
    FixedPacketParser,
    SensorPacket,
    pack_drive,
    pack_ping,
    pack_servo_raw,
    pack_stopall,
    parse_ack_packet,
    parse_sensor_packet,
)


BAUD_DEFAULT = 115200
DEFAULT_PORTS = ("/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyUSB0", "/dev/ttyUSB1")
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))

DEFAULT_CONFIG: dict[str, Any] = {
    "ticks_per_mm": 1.0,
    "base_pwm": 70,
    "turn_pwm": 60,
    "min_active_pwm": 60,
    "heading_kp": 2.0,
    "heading_sign": 1,
    "max_heading_correction": 30,
    "distance_tolerance_mm": 15.0,
    "drive_coast_compensation_mm": 0.0,
    "heading_tolerance_deg": 3.0,
    "turn_positive_left": True,
    "servo_deg_per_sec": 50.0,
    "servo_min_wait_s": 0.4,
    "sensor_timeout_s": 0.5,
    "calibration_settle_s": 1.0,
    "drive_settle_s": 1.0,
}

SERVO_MIN = [0, 0, 0, 0, 0, 0, 0, 30, 0]
SERVO_MAX = [180, 180, 180, 180, 180, 180, 180, 160, 180]
# Default Jetson-side servo targets, order: FL, FR, BL, BR, S1, S2, S3, S4, S5.
# Keep S1-S5 synced with command_mega.ino and mission home poses when you change
# the robotic arm's home position.
SERVO_DEFAULTS = [0, 175, 180, 0, 82, 2, 180, 86, 90]

FLIPPER_POSES = {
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
    last_sensor: Optional[SensorPacket] = None
    last_sensor_time: float = 0.0
    sensor_packets: int = 0
    sensor_crc_errors: int = 0
    sensor_raw_bytes: int = 0
    sensor_raw_sample: bytearray = field(default_factory=bytearray)
    last_ack: Optional[AckPacket] = None
    ack_packets: int = 0
    ack_crc_errors: int = 0
    ack_by_seq: dict[int, AckPacket] = field(default_factory=dict)

    def __post_init__(self) -> None:
        self.condition = threading.Condition(self.lock)

    def note_sensor(self, packet: Optional[SensorPacket]) -> None:
        with self.condition:
            if packet is None:
                self.sensor_crc_errors += 1
            else:
                self.last_sensor = packet
                self.last_sensor_time = time.monotonic()
                self.sensor_packets += 1
            self.condition.notify_all()

    def note_sensor_bytes(self, data: bytes) -> None:
        with self.condition:
            self.sensor_raw_bytes += len(data)
            if len(self.sensor_raw_sample) < 48:
                self.sensor_raw_sample.extend(data[: 48 - len(self.sensor_raw_sample)])

    def note_ack(self, ack: Optional[AckPacket]) -> None:
        with self.condition:
            if ack is None:
                self.ack_crc_errors += 1
            else:
                self.last_ack = ack
                self.ack_packets += 1
                self.ack_by_seq[ack.seq] = ack
            self.condition.notify_all()

    def wait_sensor(self, timeout_s: float) -> SensorPacket:
        deadline = time.monotonic() + timeout_s
        with self.condition:
            while self.last_sensor is None:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("no sensor packet received")
                self.condition.wait(remaining)
            return self.last_sensor

    def latest_sensor(self, max_age_s: float) -> SensorPacket:
        with self.lock:
            if self.last_sensor is None:
                raise TimeoutError("no sensor packet received")
            age = time.monotonic() - self.last_sensor_time
            if age > max_age_s:
                raise TimeoutError(f"sensor packet is stale: {age:.3f}s old")
            return self.last_sensor

    def wait_ack(self, seq: int, timeout_s: float = 0.25) -> Optional[AckPacket]:
        deadline = time.monotonic() + timeout_s
        with self.condition:
            while seq not in self.ack_by_seq:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None
                self.condition.wait(remaining)
            return self.ack_by_seq.pop(seq)

    def sensor_diagnostics(self) -> str:
        with self.lock:
            return (
                f"raw_bytes={self.sensor_raw_bytes}, "
                f"bad_candidates={self.sensor_crc_errors}, "
                f"first_bytes={printable_sample(bytes(self.sensor_raw_sample))}"
            )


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


class CsvLogger:
    def __init__(self, path: str) -> None:
        self.path = path
        self.file = open(path, "w", newline="", encoding="utf-8")
        self.writer = csv.DictWriter(
            self.file,
            fieldnames=[
                "wall_time",
                "event",
                "target",
                "progress",
                "left_ticks",
                "right_ticks",
                "yaw_deg",
                "heading_error",
                "left_pwm",
                "right_pwm",
                "status",
                "note",
            ],
        )
        self.writer.writeheader()

    def close(self) -> None:
        self.file.close()

    def row(
        self,
        event: str,
        sensor: Optional[SensorPacket],
        target: Any = "",
        progress: Any = "",
        heading_error: Any = "",
        left_pwm: Any = "",
        right_pwm: Any = "",
        note: str = "",
    ) -> None:
        self.writer.writerow(
            {
                "wall_time": f"{time.time():.3f}",
                "event": event,
                "target": target,
                "progress": progress,
                "left_ticks": "" if sensor is None else sensor.left_ticks,
                "right_ticks": "" if sensor is None else sensor.right_ticks,
                "yaw_deg": "" if sensor is None else f"{sensor.yaw_deg:.3f}",
                "heading_error": heading_error,
                "left_pwm": left_pwm,
                "right_pwm": right_pwm,
                "status": "" if sensor is None else f"0x{sensor.status:02X}",
                "note": note,
            }
        )
        self.file.flush()


class RoverController:
    def __init__(self, link: CommandLink, state: RuntimeState, config: dict[str, Any], logger: CsvLogger) -> None:
        self.link = link
        self.state = state
        self.config = config
        self.logger = logger
        self.servo_angles = SERVO_DEFAULTS[:]

    def sensor_timeout(self) -> float:
        return float(self.config["sensor_timeout_s"])

    def latest_sensor(self) -> SensorPacket:
        return self.state.latest_sensor(self.sensor_timeout())

    def stop(self, wait_ack: bool = True) -> None:
        seq = self.link.stopall()
        if wait_ack:
            self.state.wait_ack(seq, 0.25)
        self.logger.row("stop", self.safe_sensor(), note="STOPALL")

    def ping(self) -> bool:
        seq = self.link.ping()
        ack = self.state.wait_ack(seq, 0.5)
        return ack is not None and ack.status == ACK_OK

    def check_ir(self, name: str = "check_ir") -> bool:
        sensor = self.latest_sensor()
        if not (sensor.status & STATUS_IR_OK):
            raise RuntimeError(f"IR input is not configured in sensor packet: status=0x{sensor.status:02X}")
        detected = bool(sensor.status & STATUS_IR_DETECTED)
        text = "detected" if detected else "clear"
        self.logger.row(name, sensor, progress=text, note=f"status=0x{sensor.status:02X}")
        print(f"IR sensor: {text}")
        return detected

    def safe_sensor(self) -> Optional[SensorPacket]:
        try:
            return self.latest_sensor()
        except TimeoutError:
            return None

    def require_imu(self, sensor: SensorPacket, operation: str) -> None:
        if not (sensor.status & STATUS_IMU_OK):
            raise RuntimeError(
                f"IMU is not fresh during {operation}: status=0x{sensor.status:02X}. "
                "Sensor Arduino is streaming encoders but not fresh MPU9250 yaw."
            )

    def sync_servos(self) -> None:
        for servo_id, angle in enumerate(self.servo_angles):
            seq = self.link.servo_raw(servo_id, angle)
            self.state.wait_ack(seq, 0.25)
            time.sleep(0.015)
        self.logger.row("sync_servos", self.safe_sensor(), note=servo_summary(self.servo_angles))

    def move_arm_pose(self, pose: dict[str, int], name: str = "arm_pose") -> None:
        max_delta = 0
        for key, value in pose.items():
            servo_id = servo_id_from_name(key)
            target = clamp(int(value), SERVO_MIN[servo_id], SERVO_MAX[servo_id])
            max_delta = max(max_delta, abs(target - self.servo_angles[servo_id]))
            self.servo_angles[servo_id] = target
            seq = self.link.servo_raw(servo_id, target)
            ack = self.state.wait_ack(seq, 0.3)
            if ack is None or ack.status != ACK_OK:
                raise RuntimeError(f"servo command failed for {key}={target}")
            time.sleep(0.02)

        wait_s = max(float(self.config["servo_min_wait_s"]), max_delta / float(self.config["servo_deg_per_sec"]))
        self.logger.row(name, self.safe_sensor(), target=pose, progress="sent", note=f"wait {wait_s:.2f}s")
        time.sleep(wait_s)

    def apply_flipper_pose(self, pose_name: str) -> None:
        pose = FLIPPER_POSES[pose_name]
        if pose is None:
            return
        print(f"Setting flipper pose: {pose_name}")
        self.move_arm_pose(pose, name=f"flipper_pose_{pose_name}")

    def drive_mm(
        self,
        distance_mm: float,
        pwm: Optional[int] = None,
        timeout_s: Optional[float] = None,
        settle_s: Optional[float] = None,
        coast_compensation_mm: Optional[float] = None,
        name: str = "drive_mm",
    ) -> dict[str, float]:
        ticks_per_mm = float(self.config["ticks_per_mm"])
        if ticks_per_mm <= 0:
            raise ValueError("ticks_per_mm must be calibrated before drive_mm")

        min_active_pwm = int(self.config["min_active_pwm"])
        base_pwm = active_pwm(clamp(int(pwm if pwm is not None else self.config["base_pwm"]), 0, 255), min_active_pwm)
        tolerance_mm = float(self.config["distance_tolerance_mm"])
        kp = float(self.config["heading_kp"])
        heading_sign = 1 if float(self.config["heading_sign"]) >= 0 else -1
        max_correction = int(self.config["max_heading_correction"])
        timeout_s = float(timeout_s if timeout_s is not None else max(5.0, abs(distance_mm) / 40.0))
        settle_s = max(0.0, float(self.config["drive_settle_s"] if settle_s is None else settle_s))
        coast_compensation_mm = max(
            0.0,
            float(
                self.config["drive_coast_compensation_mm"]
                if coast_compensation_mm is None
                else coast_compensation_mm
            ),
        )

        start = self.state.wait_sensor(2.0)
        self.require_imu(start, name)
        start_left = start.left_ticks
        start_right = start.right_ticks
        target_heading = start.yaw_deg
        target_abs_mm = abs(float(distance_mm))
        stop_target_abs_mm = max(0.0, target_abs_mm - coast_compensation_mm)
        direction = DIR_FWD if distance_mm >= 0 else DIR_REV
        start_time = time.monotonic()
        last_print = 0.0

        print(
            f"Driving {distance_mm:.1f} mm at PWM {base_pwm}, holding heading {target_heading:.2f} deg "
            f"(stop target {stop_target_abs_mm:.1f} mm, coast compensation {coast_compensation_mm:.1f} mm)"
        )
        self.logger.row(
            name,
            start,
            target=distance_mm,
            progress=0,
            note=f"start stop_target_mm={stop_target_abs_mm:.1f} coast_mm={coast_compensation_mm:.1f}",
        )

        try:
            while True:
                now = time.monotonic()
                if now - start_time > timeout_s:
                    raise TimeoutError(f"drive_mm timed out after {timeout_s:.1f}s")

                sensor = self.latest_sensor()
                self.require_imu(sensor, name)
                left_delta = sensor.left_ticks - start_left
                right_delta = sensor.right_ticks - start_right
                progress_mm = ((abs(left_delta) + abs(right_delta)) / 2.0) / ticks_per_mm
                remaining_mm = stop_target_abs_mm - progress_mm
                if remaining_mm <= tolerance_mm:
                    break

                heading_error = angle_error(target_heading, sensor.yaw_deg)
                correction = clamp(int(round(heading_sign * kp * heading_error)), -max_correction, max_correction)
                if direction == DIR_FWD:
                    left_pwm = active_pwm(clamp(base_pwm - correction, 0, 255), min_active_pwm)
                    right_pwm = active_pwm(clamp(base_pwm + correction, 0, 255), min_active_pwm)
                else:
                    left_pwm = active_pwm(clamp(base_pwm + correction, 0, 255), min_active_pwm)
                    right_pwm = active_pwm(clamp(base_pwm - correction, 0, 255), min_active_pwm)

                self.link.drive(left_pwm, direction, right_pwm, direction)
                self.logger.row(
                    name,
                    sensor,
                    target=f"{distance_mm:.1f}",
                    progress=f"{progress_mm:.1f}",
                    heading_error=f"{heading_error:.2f}",
                    left_pwm=left_pwm,
                    right_pwm=right_pwm,
                )

                if now - last_print > 0.25:
                    print(
                        f"  progress={progress_mm:7.1f} mm  yaw={sensor.yaw_deg:7.2f}  "
                        f"err={heading_error:6.2f}  pwm L/R={left_pwm}/{right_pwm}"
                    )
                    last_print = now
                time.sleep(0.02)
        finally:
            self.stop(wait_ack=False)

        stop_sensor = self.latest_sensor()
        stop_mm = ((abs(stop_sensor.left_ticks - start_left) + abs(stop_sensor.right_ticks - start_right)) / 2.0) / ticks_per_mm
        end = stop_sensor
        if settle_s > 0.0:
            settle_deadline = time.monotonic() + settle_s
            last_log = 0.0
            print(f"Settling {settle_s:.2f}s after STOPALL to capture final drive distance...")
            while time.monotonic() < settle_deadline:
                sensor = self.latest_sensor()
                settled_mm_now = ((abs(sensor.left_ticks - start_left) + abs(sensor.right_ticks - start_right)) / 2.0) / ticks_per_mm
                now = time.monotonic()
                if now - last_log >= 0.05:
                    self.logger.row(
                        f"{name}_settle",
                        sensor,
                        target=f"{distance_mm:.1f}",
                        progress=f"{settled_mm_now:.1f}",
                        note="post_stop",
                    )
                    last_log = now
                end = sensor
                time.sleep(0.02)
            end = self.latest_sensor()

        settled_mm = ((abs(end.left_ticks - start_left) + abs(end.right_ticks - start_right)) / 2.0) / ticks_per_mm
        final_error = angle_error(target_heading, end.yaw_deg)
        self.logger.row(
            name,
            end,
            target=distance_mm,
            progress=f"{settled_mm:.1f}",
            heading_error=f"{final_error:.2f}",
            note=f"done stop_estimated_mm={stop_mm:.1f} stop_target_mm={stop_target_abs_mm:.1f}",
        )
        print(
            f"Drive done: stop_estimated={stop_mm:.1f} mm, settled_estimated={settled_mm:.1f} mm, "
            f"target={distance_mm:.1f} mm, heading_error={final_error:.2f} deg"
        )
        return {
            "estimated_mm": settled_mm,
            "stop_estimated_mm": stop_mm,
            "stop_target_mm": stop_target_abs_mm,
            "heading_error_deg": final_error,
        }

    def turn_deg(
        self,
        angle_deg: float,
        pwm: Optional[int] = None,
        timeout_s: Optional[float] = None,
        name: str = "turn_deg",
    ) -> dict[str, float]:
        min_active_pwm = int(self.config["min_active_pwm"])
        turn_pwm = active_pwm(clamp(int(pwm if pwm is not None else self.config["turn_pwm"]), 0, 255), min_active_pwm)
        tolerance = float(self.config["heading_tolerance_deg"])
        timeout_s = float(timeout_s if timeout_s is not None else max(5.0, abs(angle_deg) / 20.0))
        positive_left = bool(self.config["turn_positive_left"])

        start = self.state.wait_sensor(2.0)
        self.require_imu(start, name)
        start_yaw = start.yaw_deg
        target_yaw = wrap180(start_yaw + angle_deg)
        start_time = time.monotonic()
        last_print = 0.0

        print(f"Turning {angle_deg:.1f} deg from {start_yaw:.2f} to {target_yaw:.2f} at PWM {turn_pwm}")
        self.logger.row(name, start, target=f"{angle_deg:.1f}", progress=0, note="start")

        try:
            while True:
                now = time.monotonic()
                if now - start_time > timeout_s:
                    raise TimeoutError(f"turn_deg timed out after {timeout_s:.1f}s")

                sensor = self.latest_sensor()
                self.require_imu(sensor, name)
                error = angle_error(target_yaw, sensor.yaw_deg)
                if abs(error) <= tolerance:
                    break

                turn_left = error > 0
                if not positive_left:
                    turn_left = not turn_left

                if turn_left:
                    left_dir, right_dir = DIR_REV, DIR_FWD
                else:
                    left_dir, right_dir = DIR_FWD, DIR_REV

                self.link.drive(turn_pwm, left_dir, turn_pwm, right_dir)
                self.logger.row(name, sensor, target=f"{target_yaw:.2f}", progress=f"{sensor.yaw_deg:.2f}", heading_error=f"{error:.2f}", left_pwm=turn_pwm, right_pwm=turn_pwm)

                if now - last_print > 0.25:
                    print(f"  yaw={sensor.yaw_deg:7.2f} target={target_yaw:7.2f} err={error:6.2f}")
                    last_print = now
                time.sleep(0.02)
        finally:
            self.stop(wait_ack=False)

        end = self.latest_sensor()
        final_error = angle_error(target_yaw, end.yaw_deg)
        turned = angle_error(end.yaw_deg, start_yaw)
        self.logger.row(name, end, target=f"{angle_deg:.1f}", progress=f"{turned:.1f}", heading_error=f"{final_error:.2f}", note="done")
        print(f"Turn done: turned={turned:.1f} deg, final_error={final_error:.2f} deg")
        return {"turned_deg": turned, "heading_error_deg": final_error}

    def drive_for_seconds(
        self,
        seconds: float,
        pwm: int,
        heading_hold: bool = True,
        settle_s: Optional[float] = None,
    ) -> dict[str, float]:
        start = self.state.wait_sensor(2.0)
        if heading_hold:
            self.require_imu(start, "calibrate_distance")
        target_heading = start.yaw_deg
        start_time = time.monotonic()
        min_active_pwm = int(self.config["min_active_pwm"])
        base_pwm = active_pwm(clamp(pwm, 0, 255), min_active_pwm)
        kp = float(self.config["heading_kp"])
        heading_sign = 1 if float(self.config["heading_sign"]) >= 0 else -1
        max_correction = int(self.config["max_heading_correction"])
        settle_s = max(0.0, float(self.config["calibration_settle_s"] if settle_s is None else settle_s))

        try:
            while time.monotonic() - start_time < seconds:
                sensor = self.latest_sensor()
                if heading_hold:
                    self.require_imu(sensor, "calibrate_distance")
                correction = 0
                if heading_hold:
                    correction = clamp(
                        int(round(heading_sign * kp * angle_error(target_heading, sensor.yaw_deg))),
                        -max_correction,
                        max_correction,
                    )
                left_pwm = active_pwm(clamp(base_pwm - correction, 0, 255), min_active_pwm)
                right_pwm = active_pwm(clamp(base_pwm + correction, 0, 255), min_active_pwm)
                self.link.drive(left_pwm, DIR_FWD, right_pwm, DIR_FWD)
                self.logger.row("calibrate_distance", sensor, target=f"{seconds:.2f}s", left_pwm=left_pwm, right_pwm=right_pwm)
                time.sleep(0.02)
        finally:
            self.stop(wait_ack=False)

        stop_sensor = self.latest_sensor()
        stop_left_delta = stop_sensor.left_ticks - start.left_ticks
        stop_right_delta = stop_sensor.right_ticks - start.right_ticks
        stop_avg_ticks = (abs(stop_left_delta) + abs(stop_right_delta)) / 2.0

        end = stop_sensor
        if settle_s > 0.0:
            settle_deadline = time.monotonic() + settle_s
            last_log = 0.0
            print(f"Settling {settle_s:.2f}s after STOPALL to capture coast ticks...")
            while time.monotonic() < settle_deadline:
                sensor = self.latest_sensor()
                left_delta_now = sensor.left_ticks - start.left_ticks
                right_delta_now = sensor.right_ticks - start.right_ticks
                avg_ticks_now = (abs(left_delta_now) + abs(right_delta_now)) / 2.0
                now = time.monotonic()
                if now - last_log >= 0.05:
                    self.logger.row(
                        "calibrate_distance_settle",
                        sensor,
                        target=f"{settle_s:.2f}s",
                        progress=f"{avg_ticks_now:.1f}",
                        note="post_stop",
                    )
                    last_log = now
                end = sensor
                time.sleep(0.02)
            end = self.latest_sensor()

        left_delta = end.left_ticks - start.left_ticks
        right_delta = end.right_ticks - start.right_ticks
        avg_ticks = (abs(left_delta) + abs(right_delta)) / 2.0
        post_stop_avg_ticks = avg_ticks - stop_avg_ticks
        self.logger.row(
            "calibrate_distance_settled",
            end,
            target=f"{seconds:.2f}s",
            progress=f"{avg_ticks:.1f}",
            note=f"post_stop_avg_ticks={post_stop_avg_ticks:.1f}",
        )
        return {
            "left_delta": float(left_delta),
            "right_delta": float(right_delta),
            "avg_ticks": avg_ticks,
            "stop_left_delta": float(stop_left_delta),
            "stop_right_delta": float(stop_right_delta),
            "stop_avg_ticks": stop_avg_ticks,
            "post_stop_avg_ticks": post_stop_avg_ticks,
            "settle_s": settle_s,
            "start_yaw": start.yaw_deg,
            "end_yaw": end.yaw_deg,
            "yaw_change": angle_error(end.yaw_deg, start.yaw_deg),
        }

def ack_reader(serial_port, state: RuntimeState, stop_event: threading.Event) -> None:
    parser = FixedPacketParser(ACK_SOF, ACK_LEN)
    while not stop_event.is_set():
        data = serial_port.read(128)
        if not data:
            continue
        for raw_packet in parser.feed(data):
            state.note_ack(parse_ack_packet(raw_packet))


def sensor_reader(serial_port, state: RuntimeState, stop_event: threading.Event) -> None:
    parser = FixedPacketParser(SENSOR_SOF, SENSOR_LEN)
    while not stop_event.is_set():
        data = serial_port.read(256)
        if not data:
            continue
        state.note_sensor_bytes(data)
        for raw_packet in parser.feed(data):
            state.note_sensor(parse_sensor_packet(raw_packet))


def printable_sample(data: bytes) -> str:
    if not data:
        return "none"
    hex_text = " ".join(f"{byte:02X}" for byte in data)
    ascii_text = "".join(chr(byte) if 32 <= byte <= 126 else "." for byte in data)
    return f"hex=[{hex_text}] ascii=[{ascii_text}]"


def run_mission(controller: RoverController, mission_path: str) -> None:
    with open(mission_path, "r", encoding="utf-8") as file:
        mission = json.load(file)

    steps = mission.get("steps", [])
    labels = {step["name"]: index for index, step in enumerate(steps) if step.get("type") == "label" and "name" in step}
    pc = 0
    print(f"Mission: {mission.get('name', os.path.basename(mission_path))}")

    while pc < len(steps):
        step = steps[pc]
        step_type = step.get("type")
        name = step.get("name", step_type)
        print(f"\n[{pc + 1}/{len(steps)}] {name}")

        if step_type == "label":
            pc += 1
            continue
        if step_type == "flipper_pose":
            controller.apply_flipper_pose(step.get("pose", "flat"))
            pc += 1
            continue
        if step_type == "drive_mm":
            controller.drive_mm(
                step["distance_mm"],
                pwm=step.get("pwm"),
                timeout_s=step.get("timeout_s"),
                settle_s=step.get("settle_s"),
                coast_compensation_mm=step.get("coast_mm"),
                name=name,
            )
            pc += 1
            continue
        if step_type == "turn_deg":
            controller.turn_deg(step["angle_deg"], pwm=step.get("pwm"), timeout_s=step.get("timeout_s"), name=name)
            pc += 1
            continue
        if step_type == "arm_pose":
            controller.move_arm_pose(step.get("pose", {}), name=name)
            pc += 1
            continue
        if step_type == "check_ir":
            detected = controller.check_ir(name=name)
            expected = parse_ir_expectation(step.get("expect"))
            if expected is not None and detected != expected:
                raise RuntimeError(
                    f"IR expectation failed for {name}: expected "
                    f"{'detected' if expected else 'clear'}, got {'detected' if detected else 'clear'}"
                )
            target_label = step.get("goto_if_detected") if detected else step.get("goto_if_clear")
            if target_label:
                pc = label_index(labels, target_label)
            else:
                pc += 1
            continue
        if step_type == "wait_ms":
            time.sleep(float(step["duration_ms"]) / 1000.0)
            pc += 1
            continue
        if step_type == "goto":
            pc = label_index(labels, step["label"])
            continue
        if step_type == "stop":
            controller.stop()
            pc += 1
            continue

        raise ValueError(f"unknown mission step type: {step_type}")


def label_index(labels: dict[str, int], name: str) -> int:
    if name not in labels:
        raise KeyError(f"mission label not found: {name}")
    return labels[name]


def parse_ir_expectation(value: Any) -> Optional[bool]:
    if value is None:
        return None
    if isinstance(value, bool):
        return value
    text = str(value).strip().lower()
    if text in ("detected", "detect", "present", "object", "true", "1", "yes"):
        return True
    if text in ("clear", "absent", "none", "false", "0", "no"):
        return False
    raise ValueError(f"bad IR expectation: {value}")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Jetson SSH rover mission controller.")
    parser.add_argument("--cmd-port", default=None, help="Serial port for command Mega")
    parser.add_argument("--sensor-port", default=None, help="Serial port for sensor Arduino")
    parser.add_argument("--baud", type=int, default=BAUD_DEFAULT)
    parser.add_argument("--calibration", default=os.path.join(SCRIPT_DIR, "calibration.json"))
    parser.add_argument("--log-dir", default=os.path.join(SCRIPT_DIR, "logs"))
    parser.add_argument("--sync-servos-on-start", action="store_true")
    parser.add_argument(
        "--sensor-reset-wait-s",
        type=float,
        default=2.5,
        help="Seconds to wait after opening serial ports for Arduino reset/IMU calibration",
    )
    parser.add_argument(
        "--sensor-first-packet-timeout-s",
        type=float,
        default=6.0,
        help="Seconds to wait for the first valid sensor packet before failing",
    )

    subparsers = parser.add_subparsers(dest="command", required=True)

    status = subparsers.add_parser("status", help="Print live sensor and ACK status")
    status.add_argument("--duration-s", type=float, default=10.0)

    calibrate = subparsers.add_parser("calibrate-distance", help="Drive briefly and compute ticks/mm from a measured distance")
    calibrate.add_argument("--seconds", type=float, default=2.0)
    calibrate.add_argument("--pwm", type=int, default=None)
    calibrate.add_argument("--measured-mm", type=float, default=None)
    calibrate.add_argument("--no-heading-hold", action="store_true")
    calibrate.add_argument("--save", action="store_true", help="Write computed ticks_per_mm back to calibration file")
    calibrate.add_argument("--flipper-pose", choices=FLIPPER_POSES.keys(), default="none")
    calibrate.add_argument(
        "--settle-s",
        type=float,
        default=None,
        help="Seconds to keep reading encoders after STOPALL; default comes from calibration_settle_s",
    )

    drive = subparsers.add_parser("drive-mm", help="Closed-loop straight drive using encoders + IMU heading hold")
    drive.add_argument("distance_mm", type=float)
    drive.add_argument("--pwm", type=int, default=None)
    drive.add_argument("--timeout-s", type=float, default=None)
    drive.add_argument(
        "--settle-s",
        type=float,
        default=None,
        help="Seconds to keep reading encoders after STOPALL; default comes from drive_settle_s",
    )
    drive.add_argument(
        "--coast-mm",
        type=float,
        default=None,
        help="Stop this many mm early to compensate for post-STOPALL coast",
    )
    drive.add_argument("--flipper-pose", choices=FLIPPER_POSES.keys(), default="none")

    turn = subparsers.add_parser("turn-deg", help="Turn using MPU9250 yaw feedback")
    turn.add_argument("angle_deg", type=float)
    turn.add_argument("--pwm", type=int, default=None)
    turn.add_argument("--timeout-s", type=float, default=None)
    turn.add_argument("--flipper-pose", choices=FLIPPER_POSES.keys(), default="none")

    arm = subparsers.add_parser("arm-pose", help="Send one arm/flipper pose")
    for name in SERVO_NAMES:
        arm.add_argument(f"--{name.lower()}", type=int, default=None)

    subparsers.add_parser("check-ir", help="Read the gripper IR sensor from the sensor Arduino D7 status bit")

    mission = subparsers.add_parser("mission", help="Run a JSON mission file")
    mission.add_argument("mission_json")

    return parser.parse_args()


def main() -> int:
    args = parse_args()
    config = load_config(args.calibration)
    sensor_required = command_requires_sensor(args.command)

    try:
        cmd_port, sensor_port = resolve_ports(args.cmd_port, args.sensor_port, sensor_required=sensor_required)
    except RuntimeError as exc:
        print(str(exc), file=sys.stderr)
        return 2

    try:
        import serial
    except ImportError:
        print("pyserial is missing. Install with: python3 -m pip install pyserial", file=sys.stderr)
        return 2

    os.makedirs(args.log_dir, exist_ok=True)
    log_path = os.path.join(args.log_dir, f"{args.command}_{time.strftime('%Y%m%d_%H%M%S')}.csv")
    logger = CsvLogger(log_path)
    state = RuntimeState()
    stop_event = threading.Event()
    controller: Optional[RoverController] = None
    sensor_serial = None

    try:
        with serial.Serial(cmd_port, args.baud, timeout=0.02, write_timeout=0.02) as cmd_serial:
            if sensor_port is not None:
                sensor_serial = serial.Serial(sensor_port, args.baud, timeout=0.02, write_timeout=0.02)
            cmd_serial.reset_input_buffer()
            if sensor_serial is not None:
                sensor_serial.reset_input_buffer()

            ack_thread = threading.Thread(target=ack_reader, args=(cmd_serial, state, stop_event), daemon=True)
            ack_thread.start()
            sensor_thread = None
            if sensor_serial is not None:
                sensor_thread = threading.Thread(target=sensor_reader, args=(sensor_serial, state, stop_event), daemon=True)
                sensor_thread.start()

            print(f"Command port: {cmd_port} @ {args.baud}")
            if sensor_serial is not None:
                print(f"Sensor port:  {sensor_port} @ {args.baud}")
            time.sleep(max(0.0, float(args.sensor_reset_wait_s)))

            link = CommandLink(cmd_serial)
            controller = RoverController(link, state, config, logger)
            if sensor_required:
                try:
                    state.wait_sensor(max(0.1, float(args.sensor_first_packet_timeout_s)))
                except TimeoutError as exc:
                    raise TimeoutError(
                        f"{exc}. Sensor diagnostics: {state.sensor_diagnostics()}. "
                        "If raw_bytes=0, the Jetson is on the wrong port or the board is not streaming. "
                        "If first_bytes is readable text, the sketch may still be booting or the wrong sketch is uploaded. "
                        "If bad_candidates increases, the packet format/baud may not match."
                    ) from exc

            print(f"Calibration file: {args.calibration}")
            print(f"ticks_per_mm: {float(config['ticks_per_mm']):.6f}")

            if args.sync_servos_on_start:
                controller.sync_servos()

            run_command(args, config, controller)
            print(f"\nLog written to: {log_path}")
            return 0
    except KeyboardInterrupt:
        print("\nInterrupted; stopping rover.")
        stop_controller(controller)
        return 130
    except Exception as exc:
        stop_controller(controller)
        print(f"Error: {exc}", file=sys.stderr)
        return 1
    finally:
        stop_event.set()
        if sensor_serial is not None and sensor_serial.is_open:
            sensor_serial.close()
        logger.close()


def run_command(args: argparse.Namespace, config: dict[str, Any], controller: RoverController) -> None:
    if args.command == "status":
        end = time.monotonic() + args.duration_s
        while time.monotonic() < end:
            sensor = controller.latest_sensor()
            ok = controller.ping()
            ir_text = "DET" if sensor.status & STATUS_IR_DETECTED else "clear"
            print(
                f"sensor seq={sensor.seq:3d} L={sensor.left_ticks:8d} R={sensor.right_ticks:8d} "
                f"yaw={sensor.yaw_deg:8.2f} pitch={sensor.pitch_deg:7.2f} "
                f"roll={sensor.roll_deg:7.2f} ir={ir_text:>5} status=0x{sensor.status:02X} "
                f"ack={'OK' if ok else 'MISS'}"
            )
            time.sleep(0.25)
        return

    if args.command == "calibrate-distance":
        controller.apply_flipper_pose(args.flipper_pose)
        pwm = int(args.pwm if args.pwm is not None else config["base_pwm"])
        result = controller.drive_for_seconds(
            args.seconds,
            pwm,
            heading_hold=not args.no_heading_hold,
            settle_s=args.settle_s,
        )
        print_calibration_result(result, args.measured_mm)
        if args.measured_mm:
            ticks_per_mm = result["avg_ticks"] / abs(args.measured_mm)
            if args.save:
                config["ticks_per_mm"] = ticks_per_mm
                save_config(args.calibration, config)
                print(f"Saved ticks_per_mm={ticks_per_mm:.6f} to {args.calibration}")
        return

    if args.command == "drive-mm":
        controller.apply_flipper_pose(args.flipper_pose)
        controller.drive_mm(
            args.distance_mm,
            pwm=args.pwm,
            timeout_s=args.timeout_s,
            settle_s=args.settle_s,
            coast_compensation_mm=args.coast_mm,
        )
        return

    if args.command == "turn-deg":
        controller.apply_flipper_pose(args.flipper_pose)
        controller.turn_deg(args.angle_deg, pwm=args.pwm, timeout_s=args.timeout_s)
        return

    if args.command == "arm-pose":
        pose = {name.lower(): getattr(args, name.lower()) for name in SERVO_NAMES if getattr(args, name.lower()) is not None}
        if not pose:
            raise ValueError("pass at least one servo angle, for example --s1 82")
        controller.move_arm_pose(pose)
        return

    if args.command == "check-ir":
        controller.check_ir()
        return

    if args.command == "mission":
        run_mission(controller, args.mission_json)
        return

    raise ValueError(f"unknown command: {args.command}")


def stop_controller(controller: Optional[RoverController]) -> None:
    if controller is None:
        return
    try:
        controller.stop(wait_ack=False)
    except Exception:
        pass


def print_calibration_result(result: dict[str, float], measured_mm: Optional[float]) -> None:
    print("\nCalibration run:")
    print(f"  stop_avg_ticks:      {result['stop_avg_ticks']:.1f}")
    print(f"  post_stop_avg_ticks: {result['post_stop_avg_ticks']:+.1f} over {result['settle_s']:.2f}s")
    print(f"  left_delta:          {result['left_delta']:.0f} ticks settled")
    print(f"  right_delta:         {result['right_delta']:.0f} ticks settled")
    print(f"  avg_ticks:           {result['avg_ticks']:.1f} settled, used for ticks/mm")
    print(f"  yaw_change:  {result['yaw_change']:.2f} deg")
    if measured_mm:
        ticks_per_mm = result["avg_ticks"] / abs(measured_mm)
        print(f"  measured:    {measured_mm:.1f} mm")
        print(f"  ticks/mm:    {ticks_per_mm:.6f}")
    else:
        print("  Measure actual distance, then rerun with --measured-mm to compute ticks/mm.")


def discover_ports() -> list[str]:
    try:
        from serial.tools import list_ports

        ports = [port.device for port in list_ports.comports()]
        if ports:
            return ports
    except Exception:
        pass
    return [port for port in DEFAULT_PORTS if os.path.exists(port)]


def command_requires_sensor(command: str) -> bool:
    return command in {"status", "calibrate-distance", "drive-mm", "turn-deg", "mission", "check-ir"}


def resolve_ports(cmd_port: Optional[str], sensor_port: Optional[str], sensor_required: bool = True) -> tuple[str, Optional[str]]:
    ports = discover_ports()
    if cmd_port and sensor_port:
        if cmd_port == sensor_port:
            raise RuntimeError("Command port and sensor port cannot be the same device.")
        return cmd_port, sensor_port
    if cmd_port:
        if not sensor_required:
            return cmd_port, sensor_port
        choices = [port for port in ports if port != cmd_port]
        if len(choices) == 1:
            return cmd_port, choices[0]
        raise RuntimeError("Pass --sensor-port; could not infer it safely.")
    if sensor_port:
        choices = [port for port in ports if port != sensor_port]
        if len(choices) == 1:
            return choices[0], sensor_port
        raise RuntimeError("Pass --cmd-port; could not infer it safely.")
    if not sensor_required and len(ports) == 1:
        return ports[0], None
    if len(ports) == 2:
        return ports[0], ports[1]
    if sensor_required:
        raise RuntimeError("Pass --cmd-port and --sensor-port explicitly.")
    raise RuntimeError("Pass --cmd-port explicitly.")


def load_config(path: str) -> dict[str, Any]:
    config = DEFAULT_CONFIG.copy()
    if os.path.exists(path):
        with open(path, "r", encoding="utf-8") as file:
            config.update(json.load(file))
    return config


def save_config(path: str, config: dict[str, Any]) -> None:
    with open(path, "w", encoding="utf-8") as file:
        json.dump(config, file, indent=2)
        file.write("\n")


def servo_id_from_name(name: str) -> int:
    key = name.lower()
    if key not in SERVO_NAME_TO_ID:
        raise KeyError(f"unknown servo name: {name}")
    return SERVO_NAME_TO_ID[key]


def servo_summary(angles: list[int]) -> str:
    return " ".join(f"{name}={angles[index]}" for index, name in enumerate(SERVO_NAMES))


def clamp(value: int, minimum: int, maximum: int) -> int:
    return max(minimum, min(maximum, int(value)))


def active_pwm(value: int, min_active_pwm: int) -> int:
    value = clamp(value, 0, 255)
    if value == 0 or min_active_pwm <= 0:
        return value
    return max(clamp(min_active_pwm, 0, 255), value)


def wrap180(angle: float) -> float:
    wrapped = (angle + 180.0) % 360.0 - 180.0
    if wrapped == -180.0:
        return 180.0
    return wrapped


def angle_error(target_deg: float, current_deg: float) -> float:
    return wrap180(target_deg - current_deg)


if __name__ == "__main__":
    raise SystemExit(main())
