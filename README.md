# Autonomous Rover Stack

This folder is the automation-oriented stack. It keeps the Arduinos simple and makes the Jetson the mission controller.

```text
Laptop over SSH
        |
        v
Jetson
  |-- USB serial --> Command Mega
  |                  motors + flippers + arm servos
  |
  |-- USB serial <-- Sensor Arduino
                     encoders + MPU9250 IMU
```

## Files

| File | Purpose |
| --- | --- |
| `command_mega/command_mega.ino` | Actuator firmware copied from the current tested Mega stack. This keeps your latest pinout. |
| `sensor_arduino/sensor_arduino.ino` | Feedback firmware with full `int32` encoder ticks and MPU9250 yaw/pitch/roll. |
| `rover_packets.py` | Shared binary packet definitions for the Jetson scripts. |
| `jetson_mission_cli.py` | SSH-first calibration, closed-loop movement, arm pose, and mission runner CLI. |
| `jetson_manual_cli.py` | SSH keyboard controller for manual movement, flipper presets, and arm servos. |
| `ros_vision_align_mission.py` | ROS2 RealSense + YOLO aligner that centers a detected target, then runs a mission. |
| `calibration.json` | Tunable movement constants. Start by calibrating `ticks_per_mm`. |
| `missions/example_pickup_mission.json` | Example motion + arm mission without object sensing. |
| `missions/route_test_square_500mm.json` | Simple square route for repeated drive + turn testing. |
| `missions/v_sflat_turn_drive_reverse.json` | Short mission: V pose, semi-flat pose, turn, forward, turn back, reverse. |
| `logs/` | CSV logs written by each Jetson test run. |

## Arduino Uploads

Upload these sketches:

```text
Command Mega:
  autonomous_rover_stack/command_mega/command_mega.ino

Sensor Arduino:
  autonomous_rover_stack/sensor_arduino/sensor_arduino.ino
```

The Command Mega pinout is the pinout in `command_mega.ino`. The new folder intentionally preserves your current pin changes.

The Sensor Arduino is now configured for another Arduino Mega. The defaults are:

| Function | Pin |
| --- | --- |
| Left encoder A | 2, external interrupt |
| Left encoder B | 3, external interrupt |
| Right encoder A | 18, external interrupt |
| Right encoder B | 19, external interrupt |
| Gripper IR sensor digital output | 7 |
| MPU9250 SDA | 20 / SDA |
| MPU9250 SCL | 21 / SCL |

The encoder code uses the quadrature transition-table method for both encoders. On the Mega, pins `2`, `3`, `18`, and `19` are all external interrupt pins, so both A and B channel changes are counted directly. Pin `7` reads the gripper IR sensor. Pins `20` and `21` are left for I2C to the MPU9250 and its AK8963 magnetometer through bypass mode.

The gripper IR input uses `INPUT_PULLUP` and currently defaults to active-high detection:

```cpp
const uint8_t IR_SENSOR_PIN = 7;
const uint8_t IR_DETECTED_LEVEL = HIGH;
```

If your module outputs `LOW` when it sees an object, change `IR_DETECTED_LEVEL` to `LOW` in `sensor_arduino/sensor_arduino.ino`.

The MPU9250/MPU9255 normally appears at I2C address `0x68` or `0x69`. After bypass mode is enabled, the AK8963 magnetometer appears at `0x0C`. The sketch uses raw `Wire.h`, so no MPU library is required.

If one encoder counts downward when that side moves forward, flip the matching flag in `sensor_arduino.ino`:

```cpp
const bool LEFT_ENCODER_REVERSED = false;
const bool RIGHT_ENCODER_REVERSED = false;
```

## MPU9250 Notes

The MPU9250 does not do full sensor fusion internally, so `sensor_arduino.ino` estimates:

```text
pitch/roll = gyro integrated motion corrected by accelerometer tilt
yaw        = gyro integrated heading corrected by AK8963 magnetometer heading when fresh
```

`sensor_check_cli.py` status now means:

```text
IMU_OK   accel/gyro data is fresh
MAG_OK   AK8963 magnetometer heading is fresh
IR_OK    gripper IR input is configured
GYRO_CAL_OK startup gyro bias calibration completed
```

Keep the rover completely still for about `2 seconds` whenever the Sensor Arduino resets or when a serial program first opens the port. The sketch samples the MPU9250 gyro during that window and subtracts the measured bias; this is the main correction for stationary yaw drift.

Run:

```bash
python3 sensor_check_cli.py --sensor-port /dev/ttyACM1 --duration-s 20
```

Confirm yaw changes smoothly when you rotate the rover on the floor. `MAG_OK` should appear after the AK8963 is detected and streaming fresh data. If yaw rotates the wrong way, adjust these constants in `sensor_arduino/sensor_arduino.ino`:

```cpp
const float GYRO_Z_SIGN = 1.0f;
const float MAG_MOUNTING_OFFSET_DEG = 0.0f;
```

If the heading is noisy or pulled toward the wrong direction, keep the IMU away from motors, high-current wires, magnets, and steel structure. Then calibrate the magnetometer and update:

```cpp
const float MAG_BIAS_X_UT = 0.0f;
const float MAG_BIAS_Y_UT = 0.0f;
const float MAG_BIAS_Z_UT = 0.0f;
const float MAG_SCALE_X = 1.0f;
const float MAG_SCALE_Y = 1.0f;
const float MAG_SCALE_Z = 1.0f;
```

## Servo Startup And Arm Home

The Command Mega resets when the Jetson opens the serial port. To avoid the flippers dipping through a flat pose during that reset, the Command Mega startup `servoCurrent` and `servoTarget` values should be identical.

Edit the startup pose in:

```text
command_mega/command_mega.ino
```

Look for:

```cpp
int servoCurrent[SERVO_COUNT] = { 0, 175, 180, 0, 82, 2, 180, 86, 90 };
int servoTarget[SERVO_COUNT] = { 0, 175, 180, 0, 82, 2, 180, 86, 90 };
```

Order:

```text
FL, FR, BL, BR, S1, S2, S3, S4, S5
```

So the robotic arm home is the last five values:

```text
S1=82, S2=2, S3=180, S4=86, S5=90
```

If you change arm home, update all matching Jetson-side defaults too:

```text
jetson_mission_cli.py
  SERVO_DEFAULTS = [0, 175, 180, 0, S1, S2, S3, S4, S5]

missions/example_pickup_mission.json
  first "arm home" pose
```

## Jetson Setup

Install dependency:

```bash
python3 -m pip install pyserial
```

Run everything from this folder on the Jetson:

```bash
cd autonomous_rover_stack
```

Use explicit ports when testing:

```bash
ls /dev/ttyACM* /dev/ttyUSB*
```

Example:

```bash
python3 jetson_mission_cli.py --cmd-port /dev/ttyACM0 --sensor-port /dev/ttyACM1 status
```

## Testing Flow

### 1. Status Test

```bash
python3 jetson_mission_cli.py --cmd-port /dev/ttyACM0 --sensor-port /dev/ttyACM1 status --duration-s 10
```

Confirm:

```text
encoder ticks change when wheels rotate
yaw changes when rover turns
ack=OK appears
```

### Manual SSH Control

Use this for direct WASD driving, flipper presets, and arm-servo testing:

```bash
python3 jetson_manual_cli.py --cmd-port /dev/ttyACM0 --sensor-port /dev/ttyACM1 --pwm 60 --turn-pwm 60 --flipper-preset sflat --sync-servos-on-start
```

If the sensor Arduino or IMU is not connected, omit `--sensor-port`:

```bash
python3 jetson_manual_cli.py --cmd-port /dev/ttyACM0 --pwm 60 --turn-pwm 60 --flipper-preset sflat --sync-servos-on-start
```

Main keys:

```text
W/S        forward / reverse
A/D        turn left / right
SPACE      stop
V/M/F/T    flipper presets: v / sflat / flat / vertical
U/J        front flippers up / down
I/K        back flippers up / down
O          arm home
C          save current arm pose
B          apply latest saved arm pose
L          list saved arm poses
G          show latest gripper IR sensor state from sensor Arduino D7
1-9        select servo: FL FR BL BR S1 S2 S3 S4 S5
,/.        nudge selected servo
Q          quit
```

Saved arm poses are written to `saved_arm_poses.json` by default. To use another file:

```bash
python3 jetson_manual_cli.py --cmd-port /dev/ttyACM0 --pose-file my_arm_poses.json
```

### 2. Encoder Distance Calibration

Put the rover on the ground, mark the start position, and run a gentle timed drive:

```bash
python3 jetson_mission_cli.py --cmd-port /dev/ttyACM0 --sensor-port /dev/ttyACM1 calibrate-distance --seconds 2 --pwm 60 --flipper-pose flat
```

Measure the actual distance travelled in millimeters. Then rerun with that value:

```bash
python3 jetson_mission_cli.py --cmd-port /dev/ttyACM0 --sensor-port /dev/ttyACM1 calibrate-distance --seconds 2 --pwm 60 --measured-mm 500 --save --flipper-pose flat
```

Calibration keeps reading the encoders after `STOPALL` for `calibration_settle_s` seconds, so the saved `ticks_per_mm` includes the rover's coast after the motors are commanded off. The default settle time is `1.0` second and can be changed in `calibration.json` or overridden per run:

```bash
python3 jetson_mission_cli.py --cmd-port /dev/ttyACM0 --sensor-port /dev/ttyACM1 calibrate-distance --seconds 2 --pwm 60 --measured-mm 500 --save --flipper-pose flat --settle-s 1.0
```

This updates `ticks_per_mm` in `calibration.json` using the settled encoder count.

Use the same flipper pose for calibration and later driving. Because opening serial resets the Command Mega, set the flipper pose inside the same command with:

```text
--flipper-pose flat
--flipper-pose v
--flipper-pose vertical
```

If the motors do not move reliably below a certain PWM, keep that value in `calibration.json`:

```json
"min_active_pwm": 60
```

Heading correction will then avoid sending active motor commands below that threshold.

### 3. Closed-Loop Drive Test

```bash
python3 jetson_mission_cli.py --cmd-port /dev/ttyACM0 --sensor-port /dev/ttyACM1 drive-mm 500 --pwm 65 --flipper-pose flat
```

`drive-mm` also keeps reading encoders briefly after `STOPALL` and prints both the stop-time estimate and the settled estimate. This makes it easier to compare the CLI estimate with the real tape-measured distance.

If the rover consistently rolls past the target after `STOPALL`, use coast compensation. For example, if a `1000 mm` command physically travels about `1090 mm`, test a `90 mm` compensation:

```bash
python3 jetson_mission_cli.py --cmd-port /dev/ttyACM0 --sensor-port /dev/ttyACM1 drive-mm 1000 --pwm 60 --flipper-pose flat --coast-mm 90 --settle-s 1.0
```

Once the value is repeatable, save it in `calibration.json` as:

```json
"drive_coast_compensation_mm": 90.0
```

The Jetson:

```text
records starting encoder ticks
records starting yaw
drives until encoder distance reaches target
uses yaw error to trim left/right PWM
stops and logs the final estimated distance and heading error
```

If the rover corrects in the wrong direction, change this in `calibration.json`:

```json
"heading_sign": -1
```

If positive turns go the wrong way, change:

```json
"turn_positive_left": false
```

### 4. Turn Test

```bash
python3 jetson_mission_cli.py --cmd-port /dev/ttyACM0 --sensor-port /dev/ttyACM1 turn-deg 90 --pwm 55
```

### 5. Arm Pose Test

```bash
python3 jetson_mission_cli.py --cmd-port /dev/ttyACM0 --sensor-port /dev/ttyACM1 arm-pose --s1 82 --s2 2 --s3 180 --s4 86 --s5 90
```

### 5b. Gripper IR Test

```bash
python3 jetson_mission_cli.py --cmd-port /dev/ttyACM0 --sensor-port /dev/ttyACM1 check-ir
```

The CLI prints `IR clear` or `IR detected` from the Sensor Arduino packet. In the sensor packet status byte, bit `3` means detected and bit `4` means the IR input is configured.

### 6. Mission Test

First run with wheels lifted if the mission contains motion.

```bash
python3 jetson_mission_cli.py --cmd-port /dev/ttyACM0 --sensor-port /dev/ttyACM1 --sync-servos-on-start mission missions/example_pickup_mission.json
```

For route testing, start with the small square route:

```bash
python3 jetson_mission_cli.py --cmd-port /dev/ttyACM0 --sensor-port /dev/ttyACM1 mission missions/route_test_square_500mm.json
```

The route uses four `500 mm` drive segments and four `90 deg` turns. Adjust `distance_mm`, `angle_deg`, and `coast_mm` inside the JSON as the rover becomes more repeatable.

### 7. Mission, Vision Align, Mission

This requires `realsense-ros`, `cv_bridge`, `ultralytics`, and the command Mega connected over serial. The YOLO model is stored at:

```text
models/best.pt
```

First check the RealSense image topic:

```bash
ros2 topic list | grep image_raw
```

Dry-run detection without moving the rover:

```bash
python3 ros_vision_align_mission.py --dry-run --no-mission --show --image-topic /camera/camera/color/image_raw
```

Run a first mission, align to the detected object, then launch the post-alignment mission:

```bash
python3 ros_vision_align_mission.py \
  --cmd-port /dev/ttyACM1 \
  --sensor-port /dev/ttyACM0 \
  --image-topic /camera/camera/color/image_raw \
  --pre-mission missions/first_stage.json \
  --mission missions/v_sflat_turn_drive_reverse.json \
  --pwm 60 \
  --center-deadband-px 20 \
  --stable-frames 5
```

Flow:

```text
pre-mission -> YOLO centering -> post-alignment mission
```

If you only want vision alignment and no missions:

```bash
python3 ros_vision_align_mission.py --dry-run --no-pre-mission --no-mission --image-topic /camera/camera/color/image_raw
```

The default logic matches the R2 harvester alignment code: if the target is right of image center, the rover moves forward; if it is left of center, it reverses. If that is backward for your setup, add:

```bash
--right-of-center-action reverse
```

## Mission Step Types

Supported JSON step types:

| Type | Purpose |
| --- | --- |
| `flipper_pose` | Apply a named flipper preset such as `v`, `sflat`, `flat`, or `vertical`. |
| `drive_mm` | Drive a distance using encoders and yaw hold. |
| `turn_deg` | Turn using IMU yaw. |
| `arm_pose` | Send one or more servo targets. |
| `check_ir` | Read the gripper IR sensor and optionally branch by result. |
| `wait_ms` | Wait a fixed time. |
| `label` | Named mission position for branching. |
| `goto` | Jump to a label. |
| `stop` | Stop motors. |

Example IR mission step:

```json
{
  "type": "check_ir",
  "name": "check object at gripper",
  "goto_if_detected": "pickup",
  "goto_if_clear": "search_next"
}
```

## Confirmation

Every run writes a CSV file under `logs/`. Use those logs to confirm:

```text
target distance vs estimated encoder distance
heading error during drive
turn final yaw error
ACK / sensor packet reliability
```

The first goal is not perfect accuracy. First aim for repeatable motion within `20-50 mm`, then tune `ticks_per_mm`, `heading_kp`, `heading_sign`, and motor PWM values.
