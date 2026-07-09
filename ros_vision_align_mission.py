#!/usr/bin/env python3
"""Run a mission, align from RealSense ROS images, then run another mission.

This script is for the Jetson setup where realsense-ros is publishing color
images and the command Mega is connected over USB serial.

The alignment logic mirrors the R2_harvester detector idea:
  - optionally run a pre-alignment mission
  - run YOLO on the color image
  - pick a spearhead/coupler target if possible
  - compare the target x-position with the image center
  - move forward/reverse until the target is centered
  - stop and run a normal autonomous_rover_stack post-alignment mission JSON
"""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from typing import Optional

from rover_packets import DIR_FWD, DIR_REV, pack_drive, pack_stopall


SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_MODEL = os.path.join(SCRIPT_DIR, "models", "best.pt")
DEFAULT_MISSION = os.path.join(SCRIPT_DIR, "missions", "v_sflat_turn_drive_reverse.json")
DEFAULT_IMAGE_TOPIC = "/camera/camera/color/image_raw"
DEFAULT_PORTS = ("/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyUSB0", "/dev/ttyUSB1")

COUPLER_NAME = "coupler"
SPEARHEAD_NAME = "spearhead"


@dataclass
class Detection:
    class_id: int
    class_name: str
    confidence: float
    bbox: tuple[int, int, int, int]
    center: tuple[int, int]


@dataclass
class Target:
    center_x: int
    center_y: int
    label: str
    confidence: float
    source: str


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

    def write(self, packet: bytes) -> None:
        with self.lock:
            self.serial.write(packet)

    def drive(self, pwm: int, direction: int) -> None:
        seq = self.next_seq()
        self.write(pack_drive(seq, pwm, direction, pwm, direction))

    def stop(self) -> None:
        seq = self.next_seq()
        self.write(pack_stopall(seq))


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Run a mission, center a YOLO target from RealSense ROS, then run another mission.")
    parser.add_argument("--cmd-port", default=None, help="Command Mega serial port")
    parser.add_argument("--sensor-port", default=None, help="Optional sensor Arduino serial port passed to mission CLI")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--image-topic", default=DEFAULT_IMAGE_TOPIC)
    parser.add_argument("--model", default=DEFAULT_MODEL)
    parser.add_argument("--pre-mission", default=None, help="Mission JSON to run before vision alignment")
    parser.add_argument("--mission", default=DEFAULT_MISSION, help="Mission JSON to run after vision alignment")
    parser.add_argument("--confidence", type=float, default=0.55)
    parser.add_argument("--iou", type=float, default=0.45)
    parser.add_argument("--max-det", type=int, default=20)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--infer-hz", type=float, default=5.0)
    parser.add_argument("--pwm", type=int, default=60, help="Alignment forward/reverse PWM")
    parser.add_argument("--center-deadband-px", type=int, default=20)
    parser.add_argument("--stable-frames", type=int, default=5)
    parser.add_argument("--max-align-s", type=float, default=20.0)
    parser.add_argument(
        "--right-of-center-action",
        choices=("forward", "reverse"),
        default="forward",
        help="Action when target x is right of image center. Left uses the opposite action.",
    )
    parser.add_argument(
        "--lost-action",
        choices=("stop", "forward", "reverse"),
        default="stop",
        help="Action when no target is detected.",
    )
    parser.add_argument(
        "--center-on",
        choices=("spearhead", "coupler"),
        default="spearhead",
        help="Which paired object center to align to when both are detected.",
    )
    parser.add_argument(
        "--fallback-class",
        default=SPEARHEAD_NAME,
        help="Detection class to use if no spearhead/coupler pair is found. Use 'any' for highest confidence.",
    )
    parser.add_argument("--show", action="store_true", help="Show OpenCV debug window")
    parser.add_argument("--dry-run", action="store_true", help="Run detection/alignment decisions without motor commands")
    parser.add_argument("--no-pre-mission", action="store_true", help="Skip --pre-mission even if provided")
    parser.add_argument("--no-mission", action="store_true", help="Stop after centering instead of launching the post-alignment mission")
    return parser.parse_args()


def clamp_u8(value: int) -> int:
    return max(0, min(255, int(value)))


def discover_ports() -> list[str]:
    try:
        from serial.tools import list_ports

        ports = [port.device for port in list_ports.comports()]
        if ports:
            return ports
    except Exception:
        pass
    return [port for port in DEFAULT_PORTS if os.path.exists(port)]


def resolve_cmd_port(cmd_port: Optional[str], sensor_port: Optional[str]) -> str:
    if cmd_port:
        return cmd_port
    ports = discover_ports()
    if sensor_port:
        ports = [port for port in ports if port != sensor_port]
    if len(ports) == 1:
        return ports[0]
    if not ports:
        raise RuntimeError("Pass --cmd-port; no serial ports were auto-detected.")
    raise RuntimeError(f"Pass --cmd-port; multiple serial ports were found: {', '.join(ports)}")


def opposite_action(action: str) -> str:
    return "reverse" if action == "forward" else "forward"


def action_to_dir(action: str) -> Optional[int]:
    if action == "forward":
        return DIR_FWD
    if action == "reverse":
        return DIR_REV
    return None


def detections_from_result(result, names: dict[int, str]) -> list[Detection]:
    detections: list[Detection] = []
    boxes = getattr(result, "boxes", None)
    if boxes is None:
        return detections

    for box in boxes:
        class_id = int(box.cls[0])
        confidence = float(box.conf[0])
        x1, y1, x2, y2 = box.xyxy[0].tolist()
        bbox = (int(x1), int(y1), int(x2), int(y2))
        detections.append(
            Detection(
                class_id=class_id,
                class_name=str(names.get(class_id, class_id)),
                confidence=confidence,
                bbox=bbox,
                center=(int((x1 + x2) / 2), int((y1 + y2) / 2)),
            )
        )
    return detections


def distance_sq(p1: tuple[int, int], p2: tuple[int, int]) -> int:
    return (p1[0] - p2[0]) ** 2 + (p1[1] - p2[1]) ** 2


def pick_paired_target(detections: list[Detection], image_center_x: int, center_on: str) -> Optional[Target]:
    spearheads = [d for d in detections if d.class_name.lower() == SPEARHEAD_NAME]
    couplers = [d for d in detections if d.class_name.lower() == COUPLER_NAME]
    if not spearheads or not couplers:
        return None

    best_target: Optional[Target] = None
    best_score = float("inf")
    used_couplers: set[int] = set()

    for spear in sorted(spearheads, key=lambda d: d.confidence, reverse=True):
        nearest_index = None
        nearest_dist = float("inf")
        for index, coupler in enumerate(couplers):
            if index in used_couplers:
                continue
            dist = distance_sq(spear.center, coupler.center)
            if dist < nearest_dist:
                nearest_dist = dist
                nearest_index = index

        if nearest_index is None:
            continue

        used_couplers.add(nearest_index)
        coupler = couplers[nearest_index]
        chosen = coupler if center_on == "coupler" else spear
        score = abs(chosen.center[0] - image_center_x) - 20.0 * chosen.confidence
        if score < best_score:
            best_score = score
            best_target = Target(
                center_x=chosen.center[0],
                center_y=chosen.center[1],
                label=f"{spear.class_name}+{coupler.class_name}",
                confidence=min(spear.confidence, coupler.confidence),
                source=f"pair:{center_on}",
            )

    return best_target


def pick_fallback_target(detections: list[Detection], fallback_class: str, image_center_x: int) -> Optional[Target]:
    candidates = detections
    if fallback_class.lower() != "any":
        candidates = [d for d in detections if d.class_name.lower() == fallback_class.lower()]
    if not candidates:
        return None

    best = min(candidates, key=lambda d: abs(d.center[0] - image_center_x) - 20.0 * d.confidence)
    return Target(
        center_x=best.center[0],
        center_y=best.center[1],
        label=best.class_name,
        confidence=best.confidence,
        source="fallback",
    )


def choose_target(detections: list[Detection], width: int, center_on: str, fallback_class: str) -> Optional[Target]:
    image_center_x = width // 2
    return pick_paired_target(detections, image_center_x, center_on) or pick_fallback_target(
        detections,
        fallback_class,
        image_center_x,
    )


class VisionAlignNode:
    def __init__(self, args: argparse.Namespace, link: Optional[CommandLink]):
        try:
            import rclpy
            from cv_bridge import CvBridge
            from rclpy.node import Node
            from sensor_msgs.msg import Image
            from ultralytics import YOLO
        except ImportError as exc:
            raise RuntimeError(
                "Missing ROS/detection dependency. Source ROS first and install cv_bridge/ultralytics/pyserial as needed. "
                f"Import error: {exc}"
            ) from exc

        class _Node(Node):
            pass

        self.rclpy = rclpy
        self.Image = Image
        self.args = args
        self.link = link
        self.bridge = CvBridge()
        self.node = _Node("rover_vision_align_mission")
        self.model = YOLO(args.model)
        self.subscription = self.node.create_subscription(Image, args.image_topic, self.image_callback, 1)
        self.last_infer_time = 0.0
        self.start_time = time.monotonic()
        self.centered_frames = 0
        self.done = False
        self.timed_out = False
        self.last_action = "stop"
        self.latest_frame = None

        self.node.get_logger().info(f"Subscribed to {args.image_topic}")
        self.node.get_logger().info(f"Loaded model: {args.model}")

    def stop_rover(self) -> None:
        if self.args.dry_run or self.link is None:
            return
        self.link.stop()

    def send_action(self, action: str) -> None:
        self.last_action = action
        direction = action_to_dir(action)
        if direction is None:
            self.stop_rover()
            return
        if self.args.dry_run or self.link is None:
            return
        self.link.drive(clamp_u8(self.args.pwm), direction)

    def image_callback(self, msg) -> None:
        now = time.monotonic()
        if self.done:
            return
        if now - self.start_time > self.args.max_align_s:
            self.timed_out = True
            self.done = True
            self.stop_rover()
            self.node.get_logger().error("Alignment timed out; stopped rover.")
            return
        if now - self.last_infer_time < 1.0 / max(0.5, self.args.infer_hz):
            return

        self.last_infer_time = now
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        height, width = frame.shape[:2]
        center_x = width // 2

        results = self.model.predict(
            source=frame,
            conf=self.args.confidence,
            iou=self.args.iou,
            max_det=self.args.max_det,
            imgsz=self.args.imgsz,
            verbose=False,
        )

        detections: list[Detection] = []
        for result in results:
            detections.extend(detections_from_result(result, self.model.names))

        target = choose_target(detections, width, self.args.center_on, self.args.fallback_class)
        if target is None:
            self.centered_frames = 0
            self.send_action(self.args.lost_action)
            self.node.get_logger().info(f"No target. action={self.args.lost_action} detections={len(detections)}")
            self.show_debug(frame, None, center_x, 0)
            return

        error_px = target.center_x - center_x
        if abs(error_px) <= self.args.center_deadband_px:
            self.centered_frames += 1
            self.send_action("stop")
            action = "stop"
        elif error_px > 0:
            self.centered_frames = 0
            action = self.args.right_of_center_action
            self.send_action(action)
        else:
            self.centered_frames = 0
            action = opposite_action(self.args.right_of_center_action)
            self.send_action(action)

        self.node.get_logger().info(
            f"target={target.label} source={target.source} x={target.center_x}/{center_x} "
            f"err={error_px:+d}px stable={self.centered_frames}/{self.args.stable_frames} action={action}"
        )
        self.show_debug(frame, target, center_x, error_px)

        if self.centered_frames >= self.args.stable_frames:
            self.done = True
            self.stop_rover()
            self.node.get_logger().info("Target centered; alignment complete.")

    def show_debug(self, frame, target: Optional[Target], center_x: int, error_px: int) -> None:
        if not self.args.show:
            return
        import cv2

        cv2.line(frame, (center_x, 0), (center_x, frame.shape[0]), (0, 255, 255), 2)
        if target is not None:
            cv2.circle(frame, (target.center_x, target.center_y), 8, (0, 255, 0), -1)
            cv2.putText(
                frame,
                f"{target.label} err={error_px:+d}",
                (20, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 0),
                2,
            )
        cv2.imshow("rover vision align", frame)
        cv2.waitKey(1)


def run_mission_file(args: argparse.Namespace, mission_path: str, label: str) -> int:
    if not os.path.exists(mission_path):
        print(f"{label} mission not found: {mission_path}", file=sys.stderr)
        return 2

    mission_cmd = [
        sys.executable,
        os.path.join(SCRIPT_DIR, "jetson_mission_cli.py"),
        "--cmd-port",
        args.cmd_port,
    ]
    if args.sensor_port:
        mission_cmd.extend(["--sensor-port", args.sensor_port])
    mission_cmd.extend(["mission", mission_path])

    print(f"Launching {label} mission:")
    print(" ".join(mission_cmd))
    return subprocess.call(mission_cmd)


def run_pre_mission(args: argparse.Namespace) -> int:
    if args.no_pre_mission or not args.pre_mission:
        return 0
    if args.dry_run:
        print(f"DRY RUN: skipping pre-mission {args.pre_mission}")
        return 0
    return run_mission_file(args, args.pre_mission, "pre-alignment")


def run_post_mission(args: argparse.Namespace) -> int:
    if args.no_mission:
        print("Alignment complete; --no-mission set, not launching post-alignment mission.")
        return 0
    if args.dry_run:
        print(f"DRY RUN: skipping post-alignment mission {args.mission}")
        return 0
    return run_mission_file(args, args.mission, "post-alignment")


def main() -> int:
    args = parse_args()
    if args.dry_run and args.no_mission and args.cmd_port is None:
        args.cmd_port = "DRY_RUN"
    else:
        args.cmd_port = resolve_cmd_port(args.cmd_port, args.sensor_port)

    if not os.path.exists(args.model):
        print(f"Model not found: {args.model}", file=sys.stderr)
        return 2
    if args.pre_mission and not args.no_pre_mission and not os.path.exists(args.pre_mission):
        print(f"Pre-mission not found: {args.pre_mission}", file=sys.stderr)
        return 2
    if not args.no_mission and not os.path.exists(args.mission):
        print(f"Post-alignment mission not found: {args.mission}", file=sys.stderr)
        return 2

    pre_result = run_pre_mission(args)
    if pre_result != 0:
        return pre_result

    try:
        import rclpy
    except ImportError as exc:
        print(f"Missing ROS dependency: {exc}", file=sys.stderr)
        return 2

    serial = None
    if not args.dry_run:
        try:
            import serial
        except ImportError as exc:
            print(f"Missing serial dependency: {exc}", file=sys.stderr)
            return 2

    rclpy.init()
    serial_port = None
    node_wrapper = None
    try:
        if args.dry_run:
            link = None
            print("DRY RUN: no motor commands will be sent.")
        else:
            serial_port = serial.Serial(args.cmd_port, args.baud, timeout=0.02, write_timeout=0.02)
            time.sleep(1.8)
            serial_port.reset_input_buffer()
            link = CommandLink(serial_port)

        node_wrapper = VisionAlignNode(args, link)
        print("Alignment running. Press Ctrl-C to stop.")
        while rclpy.ok() and not node_wrapper.done:
            rclpy.spin_once(node_wrapper.node, timeout_sec=0.05)

        node_wrapper.stop_rover()
        if node_wrapper.timed_out:
            return 1
    except KeyboardInterrupt:
        print("\nInterrupted; stopping rover.")
        if node_wrapper is not None:
            node_wrapper.stop_rover()
        return 130
    except Exception as exc:
        print(f"Error: {exc}", file=sys.stderr)
        if node_wrapper is not None:
            node_wrapper.stop_rover()
        return 1
    finally:
        if node_wrapper is not None:
            node_wrapper.node.destroy_node()
        rclpy.shutdown()
        if serial_port is not None:
            serial_port.close()

    return run_post_mission(args)


if __name__ == "__main__":
    raise SystemExit(main())
