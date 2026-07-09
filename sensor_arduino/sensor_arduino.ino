/*
  SENSOR ARDUINO - autonomous rover stack
  ---------------------------------------
  Role:
    Sensor Arduino -> Jetson binary feedback stream.
    Handles two quadrature encoders and an MPU9250 IMU (accel+gyro+AK8963
    magnetometer) over I2C. The AK8963 is accessed directly on the main I2C
    bus by enabling the MPU9250's I2C bypass, rather than through the
    MPU's I2C master passthrough.

  Sensor packet v2, 28 bytes:
    [0]  SOF 0xBB
    [1]  TYPE 0x11
    [2]  SEQ
    [3]  LEFT encoder signed int32 B3
    [4]  LEFT encoder signed int32 B2
    [5]  LEFT encoder signed int32 B1
    [6]  LEFT encoder signed int32 B0
    [7]  RIGHT encoder signed int32 B3
    [8]  RIGHT encoder signed int32 B2
    [9]  RIGHT encoder signed int32 B1
    [10] RIGHT encoder signed int32 B0
    [11] YAW signed int16, degrees * 16, high byte
    [12] YAW low byte
    [13] PITCH signed int16, degrees * 16, high byte
    [14] PITCH low byte
    [15] ROLL signed int16, degrees * 16, high byte
    [16] ROLL low byte
    [17] timestamp millis() uint32 B3
    [18] timestamp millis() uint32 B2
    [19] timestamp millis() uint32 B1
    [20] timestamp millis() uint32 B0
    [21] reserved 0
    [22] reserved 0
    [23] reserved 0
    [24] STATUS bits
    [25] reserved 0
    [26] reserved 0
    [27] CRC8 over bytes 1-26

  STATUS:
    bit0 IMU accel/gyro stream fresh
    bit1 left encoder configured
    bit2 right encoder configured
    bit3 gripper IR detected
    bit4 gripper IR input configured
    bit5 AK8963 magnetometer stream fresh (tilt-compensated heading available)
    bit6 gyro startup bias calibrated

  Encoder notes:
    This sketch is configured for an Arduino Mega sensor board.
    Left encoder A/B use D2/D3.
    Right encoder A/B use D18/D19.
    Gripper IR sensor digital output uses D7.
    Mega I2C stays on D20 SDA and D21 SCL for the MPU9250 (and AK8963, via bypass).

    All four encoder channels are external interrupt pins on the Mega, so both
    A and B channel changes are decoded using the quadrature transition-table
    method.
*/

#include <Wire.h>
#include <math.h>

// ---------------- PACKET CONSTANTS ----------------
const uint8_t SENSOR_SOF = 0xBB;
const uint8_t SENSOR_TYPE = 0x11;
const uint8_t SENSOR_LEN = 28;

const uint8_t STATUS_IMU_OK = 1 << 0;
const uint8_t STATUS_ENC_L_OK = 1 << 1;
const uint8_t STATUS_ENC_R_OK = 1 << 2;
const uint8_t STATUS_IR_DETECTED = 1 << 3;
const uint8_t STATUS_IR_OK = 1 << 4;
const uint8_t STATUS_MAG_OK = 1 << 5;
const uint8_t STATUS_GYRO_CAL_OK = 1 << 6;

// ---------------- PIN CONFIGURATION ----------------
const uint8_t ENC_LEFT_A = 2;
const uint8_t ENC_LEFT_B = 3;
const uint8_t ENC_RIGHT_A = 18;
const uint8_t ENC_RIGHT_B = 19;
const uint8_t IR_SENSOR_PIN = 7;
const uint8_t IR_DETECTED_LEVEL = HIGH;  // Set HIGH or LOW to match your IR module's detected state.

// ---------------- MPU9250 CONFIGURATION ----------------
const uint8_t MPU_ADDR_PRIMARY = 0x68;
const uint8_t MPU_ADDR_SECONDARY = 0x69;

// MPU9250 WHO_AM_I is 0x71 (MPU9255 variant reads 0x73). MPU6500-only boards
// (no magnetometer) read 0x70 and are also accepted here, but AK8963 init
// will simply fail to find a magnetometer on those boards.
const uint8_t MPU9250_WHOAMI = 0x71;
const uint8_t MPU9255_WHOAMI = 0x73;
const uint8_t MPU6500_WHOAMI = 0x70;

const float ACCEL_LSB_PER_G = 8192.0f;     // +/- 4 g
const float GYRO_LSB_PER_DPS = 65.5f;      // +/- 500 deg/s
const float COMPLEMENTARY_ALPHA = 0.98f;   // pitch/roll accel vs gyro blend
const uint16_t GYRO_CALIBRATION_SAMPLES = 500;
const uint8_t GYRO_CALIBRATION_DELAY_MS = 3;
const float GYRO_CALIBRATION_MAX_ABS_DPS = 8.0f;

// Adjust these after calibration. Leave at zero/one for first bring-up.
const float GYRO_BIAS_X_DPS = 0.0f;
const float GYRO_BIAS_Y_DPS = 0.0f;
const float GYRO_BIAS_Z_DPS = 0.0f;
const float YAW_OFFSET_DEG = 0.0f;
const float PITCH_OFFSET_DEG = 0.0f;
const float ROLL_OFFSET_DEG = 0.0f;

// Axis direction helpers. Change these if sensor_check_cli shows reversed signs.
const float GYRO_X_SIGN = 1.0f;
const float GYRO_Y_SIGN = 1.0f;
const float GYRO_Z_SIGN = 1.0f;

// ---------------- AK8963 MAGNETOMETER CONFIGURATION ----------------
// Accessed directly on the main I2C bus once the MPU9250's bypass mux is
// enabled (INT_PIN_CFG BYPASS_EN bit) -- no I2C-master passthrough needed.
const uint8_t AK8963_ADDR = 0x0C;
const float MAG_UT_PER_LSB = 0.15f;  // 16-bit output mode, from AK8963 datasheet

// Hard-iron / soft-iron calibration. Leave bias at 0 and scale at 1 for first
// bring-up, then run a figure-8 rotation calibration and fill these in:
//   biasX/Y/Z = (max+min)/2 per axis (raw uT, before scale) over a full rotation
//   scaleX/Y/Z = avgRadius / axisRadius, normalized so the average scale is 1
const float MAG_BIAS_X_UT = 0.0f;
const float MAG_BIAS_Y_UT = 0.0f;
const float MAG_BIAS_Z_UT = 0.0f;
const float MAG_SCALE_X = 1.0f;
const float MAG_SCALE_Y = 1.0f;
const float MAG_SCALE_Z = 1.0f;

// Local magnetic declination (true north minus magnetic north), in degrees.
// Set this so yaw reads true heading instead of magnetic heading. Leave at
// 0 if you only care about a consistent heading reference, not true north.
const float MAG_DECLINATION_DEG = 0.0f;

// How strongly yaw trusts the gyro short-term vs. the magnetometer long-term.
// Same idea as COMPLEMENTARY_ALPHA for pitch/roll, but tuned separately since
// magnetometer readings are noisier and more prone to local interference.
const float COMPLEMENTARY_ALPHA_YAW = 0.98f;

// Some mounting orientations put the compass axes at 90/180/270 degrees
// relative to the chassis forward axis. Adjust after checking with
// sensor_check_cli against a known heading.
const float MAG_MOUNTING_OFFSET_DEG = 0.0f;

// ---------------- SERIAL / RATE ----------------
const unsigned long SERIAL_BAUD = 115200;
const unsigned long SENSOR_INTERVAL_MS = 20;  // 50 Hz
const unsigned long IMU_FRESH_TIMEOUT_MS = 500;
const unsigned long IMU_RETRY_INTERVAL_MS = 1000;
const unsigned long IMU_STALE_RESTART_MS = 1500;

uint8_t sensorSeq = 0;
unsigned long lastSensorSendMs = 0;

// ---------------- MPU9250 REGISTERS ----------------
const uint8_t REG_SMPLRT_DIV = 0x19;
const uint8_t REG_CONFIG = 0x1A;
const uint8_t REG_GYRO_CONFIG = 0x1B;
const uint8_t REG_ACCEL_CONFIG = 0x1C;
const uint8_t REG_ACCEL_XOUT_H = 0x3B;
const uint8_t REG_GYRO_XOUT_H = 0x43;
const uint8_t REG_INT_PIN_CFG = 0x37;
const uint8_t REG_USER_CTRL = 0x6A;
const uint8_t REG_PWR_MGMT_1 = 0x6B;
const uint8_t REG_PWR_MGMT_2 = 0x6C;
const uint8_t REG_WHO_AM_I = 0x75;

// ---------------- AK8963 REGISTERS (magnetometer) ----------------
const uint8_t AK8963_REG_WIA = 0x00;    // should read 0x48
const uint8_t AK8963_REG_ST1 = 0x02;    // status1, bit0 = data ready
const uint8_t AK8963_REG_HXL = 0x03;    // start of 6 data bytes, little-endian
const uint8_t AK8963_REG_ST2 = 0x09;    // status2, must be read to latch/release data; bit3 = overflow
const uint8_t AK8963_REG_CNTL1 = 0x0A;
const uint8_t AK8963_REG_ASAX = 0x10;   // start of 3 factory sensitivity adjustment bytes
const uint8_t AK8963_WIA_VALUE = 0x48;

// ---------------- ENCODERS ----------------
volatile long leftEncoderTicks = 0;
volatile long rightEncoderTicks = 0;
volatile uint8_t leftLastEncoded = 0;
volatile uint8_t rightLastEncoded = 0;

const bool LEFT_ENCODER_REVERSED = false;
const bool RIGHT_ENCODER_REVERSED = false;

// ---------------- IMU STATE ----------------
uint8_t mpuAddress = MPU_ADDR_PRIMARY;
bool mpuStarted = false;
bool imuAnglesInitialized = false;
bool gyroBiasCalibrated = false;

float gyroAutoBiasX_DPS = 0.0f;
float gyroAutoBiasY_DPS = 0.0f;
float gyroAutoBiasZ_DPS = 0.0f;
float yawDeg = YAW_OFFSET_DEG;
float pitchDeg = 0.0f;
float rollDeg = 0.0f;
unsigned long lastImuUpdateMs = 0;
unsigned long lastImuRetryMs = 0;
unsigned long lastGyroUpdateUs = 0;

// ---------------- MAGNETOMETER STATE ----------------
bool magAvailable = false;                 // AK8963 detected and configured
float magSensAdjX = 1.0f;                  // factory ASA sensitivity adjustment
float magSensAdjY = 1.0f;
float magSensAdjZ = 1.0f;
unsigned long lastMagUpdateMs = 0;

// ---------------- SETUP / LOOP ----------------
void setup() {
  Serial.begin(SERIAL_BAUD);
  initEncoders();
  initIrSensor();
  Serial.println(F("Sensor Arduino booting. Starting MPU9250 init..."));
  initImu();
  Serial.println(F("Sensor Arduino v2 ready. MPU9250 packets: SOF 0xBB TYPE 0x11."));
}

void loop() {
  updateImu();
  sendSensorPacketAtRate();
}

// ---------------- INIT ----------------
void initEncoders() {
  pinMode(ENC_LEFT_A, INPUT_PULLUP);
  pinMode(ENC_LEFT_B, INPUT_PULLUP);
  pinMode(ENC_RIGHT_A, INPUT_PULLUP);
  pinMode(ENC_RIGHT_B, INPUT_PULLUP);

  leftLastEncoded = readEncoderState(ENC_LEFT_A, ENC_LEFT_B);
  rightLastEncoded = readEncoderState(ENC_RIGHT_A, ENC_RIGHT_B);

  attachInterrupt(digitalPinToInterrupt(ENC_LEFT_A), leftEncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_LEFT_B), leftEncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_RIGHT_A), rightEncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_RIGHT_B), rightEncoderISR, CHANGE);
}

void initIrSensor() {
  pinMode(IR_SENSOR_PIN, INPUT_PULLUP);
}

void initImu() {
  Wire.begin();
  Wire.setClock(100000);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);
#endif
  delay(100);
  tryStartImu();
}

bool tryStartImu() {
  lastImuRetryMs = millis();
  mpuStarted = false;
  imuAnglesInitialized = false;
  lastImuUpdateMs = 0;
  lastGyroUpdateUs = micros();

  if (!detectMpu()) {
    return false;
  }
  if (!configureMpu()) {
    return false;
  }

  magAvailable = initMagnetometer();
  if (magAvailable) {
    Serial.println(F("AK8963 magnetometer detected and configured."));
  } else {
    Serial.println(F("AK8963 magnetometer not found; yaw will free-integrate from gyro only."));
  }

  if (!gyroBiasCalibrated) {
    Serial.println(F("Keep rover still: calibrating MPU9250 gyro bias..."));
    gyroBiasCalibrated = calibrateGyroBias();
    if (gyroBiasCalibrated) {
      Serial.print(F("Gyro bias dps X/Y/Z: "));
      Serial.print(gyroAutoBiasX_DPS, 4);
      Serial.print(F(" "));
      Serial.print(gyroAutoBiasY_DPS, 4);
      Serial.print(F(" "));
      Serial.println(gyroAutoBiasZ_DPS, 4);
    } else {
      Serial.println(F("Gyro bias calibration skipped; keep rover still and reset sensor Arduino."));
    }
  }

  mpuStarted = true;
  return true;
}

bool detectMpu() {
  uint8_t who = 0;
  if (readByte(MPU_ADDR_PRIMARY, REG_WHO_AM_I, &who) && isMpuWhoAmI(who)) {
    mpuAddress = MPU_ADDR_PRIMARY;
    return true;
  }
  if (readByte(MPU_ADDR_SECONDARY, REG_WHO_AM_I, &who) && isMpuWhoAmI(who)) {
    mpuAddress = MPU_ADDR_SECONDARY;
    return true;
  }
  return false;
}

bool isMpuWhoAmI(uint8_t who) {
  return who == MPU9250_WHOAMI || who == MPU9255_WHOAMI || who == MPU6500_WHOAMI;
}

bool configureMpu() {
  bool ok = true;
  ok = ok && writeByte(mpuAddress, REG_PWR_MGMT_1, 0x80);  // reset
  delay(100);
  ok = ok && writeByte(mpuAddress, REG_PWR_MGMT_1, 0x01);  // PLL clock
  delay(10);
  ok = ok && writeByte(mpuAddress, REG_PWR_MGMT_2, 0x00);
  ok = ok && writeByte(mpuAddress, REG_CONFIG, 0x03);       // gyro DLPF ~41 Hz
  ok = ok && writeByte(mpuAddress, REG_SMPLRT_DIV, 0x04);   // 200 Hz internal sample
  ok = ok && writeByte(mpuAddress, REG_GYRO_CONFIG, 0x08);  // +/- 500 dps
  ok = ok && writeByte(mpuAddress, REG_ACCEL_CONFIG, 0x08); // +/- 4 g
  ok = ok && writeByte(mpuAddress, REG_USER_CTRL, 0x00);
  delay(10);
  // Enable I2C bypass so the AK8963 magnetometer becomes directly visible
  // on the main I2C bus at 0x0C.
  ok = ok && writeByte(mpuAddress, REG_INT_PIN_CFG, 0x02);
  delay(10);
  return ok;
}

// ---------------- AK8963 MAGNETOMETER ----------------
bool initMagnetometer() {
  uint8_t wia = 0;
  if (!readByte(AK8963_ADDR, AK8963_REG_WIA, &wia) || wia != AK8963_WIA_VALUE) {
    return false;
  }

  if (!writeByte(AK8963_ADDR, AK8963_REG_CNTL1, 0x00)) {
    return false;
  }
  delay(10);

  if (!writeByte(AK8963_ADDR, AK8963_REG_CNTL1, 0x0F)) {
    return false;
  }
  delay(10);

  uint8_t asa[3];
  if (!readBytes(AK8963_ADDR, AK8963_REG_ASAX, asa, 3)) {
    return false;
  }
  magSensAdjX = ((float)(asa[0] - 128) * 0.5f / 128.0f) + 1.0f;
  magSensAdjY = ((float)(asa[1] - 128) * 0.5f / 128.0f) + 1.0f;
  magSensAdjZ = ((float)(asa[2] - 128) * 0.5f / 128.0f) + 1.0f;

  if (!writeByte(AK8963_ADDR, AK8963_REG_CNTL1, 0x00)) {
    return false;
  }
  delay(10);

  // 0x16 = 16-bit output + continuous measurement mode 2, 100 Hz.
  if (!writeByte(AK8963_ADDR, AK8963_REG_CNTL1, 0x16)) {
    return false;
  }
  delay(10);
  return true;
}

bool readMagSample(float& mx, float& my, float& mz) {
  uint8_t st1 = 0;
  if (!readByte(AK8963_ADDR, AK8963_REG_ST1, &st1) || (st1 & 0x01) == 0) {
    return false;
  }

  // Read HXL..HZH plus ST2 together; ST2 releases the next AK8963 sample.
  uint8_t raw[7];
  if (!readBytes(AK8963_ADDR, AK8963_REG_HXL, raw, 7)) {
    return false;
  }

  uint8_t st2 = raw[6];
  if (st2 & 0x08) {
    return false;
  }

  int16_t rawMx = makeInt16LE(raw[0], raw[1]);
  int16_t rawMy = makeInt16LE(raw[2], raw[3]);
  int16_t rawMz = makeInt16LE(raw[4], raw[5]);

  float calMx = (float)rawMx * magSensAdjX * MAG_UT_PER_LSB;
  float calMy = (float)rawMy * magSensAdjY * MAG_UT_PER_LSB;
  float calMz = (float)rawMz * magSensAdjZ * MAG_UT_PER_LSB;

  mx = (calMx - MAG_BIAS_X_UT) * MAG_SCALE_X;
  my = (calMy - MAG_BIAS_Y_UT) * MAG_SCALE_Y;
  mz = (calMz - MAG_BIAS_Z_UT) * MAG_SCALE_Z;
  return true;
}

float computeTiltCompensatedHeadingDeg(float mx, float my, float mz, float rollDegLocal, float pitchDegLocal) {
  // AK8963 X/Y axes are rotated relative to the MPU accel/gyro axes.
  float mxBody = my;
  float myBody = mx;

  float rollRad = rollDegLocal * PI / 180.0f;
  float pitchRad = pitchDegLocal * PI / 180.0f;

  float cosRoll = cos(rollRad);
  float sinRoll = sin(rollRad);
  float cosPitch = cos(pitchRad);
  float sinPitch = sin(pitchRad);

  float mxComp = mxBody * cosPitch + mz * sinPitch;
  float myComp = mxBody * sinRoll * sinPitch + myBody * cosRoll - mz * sinRoll * cosPitch;

  float headingDeg = atan2(myComp, mxComp) * 180.0f / PI;
  headingDeg += MAG_DECLINATION_DEG + MAG_MOUNTING_OFFSET_DEG;
  while (headingDeg < 0.0f) {
    headingDeg += 360.0f;
  }
  while (headingDeg >= 360.0f) {
    headingDeg -= 360.0f;
  }
  return headingDeg;
}

// ---------------- ENCODER ISRs ----------------
void leftEncoderISR() {
  updateLeftEncoder();
}

void rightEncoderISR() {
  updateRightEncoder();
}

void updateLeftEncoder() {
  uint8_t encoded = readEncoderState(ENC_LEFT_A, ENC_LEFT_B);
  uint8_t transition = (leftLastEncoded << 2) | encoded;
  int8_t delta = quadratureDelta(transition);
  if (LEFT_ENCODER_REVERSED) {
    delta = -delta;
  }
  leftEncoderTicks += delta;
  leftLastEncoded = encoded;
}

void updateRightEncoder() {
  uint8_t encoded = readEncoderState(ENC_RIGHT_A, ENC_RIGHT_B);
  uint8_t transition = (rightLastEncoded << 2) | encoded;
  int8_t delta = quadratureDelta(transition);
  if (RIGHT_ENCODER_REVERSED) {
    delta = -delta;
  }
  rightEncoderTicks += delta;
  rightLastEncoded = encoded;
}

uint8_t readEncoderState(uint8_t pinA, uint8_t pinB) {
  uint8_t msb = digitalRead(pinA) == HIGH ? 1 : 0;
  uint8_t lsb = digitalRead(pinB) == HIGH ? 1 : 0;
  return (msb << 1) | lsb;
}

int8_t quadratureDelta(uint8_t transition) {
  switch (transition) {
    case 0b1101:
    case 0b0100:
    case 0b0010:
    case 0b1011:
      return 1;

    case 0b1110:
    case 0b0111:
    case 0b0001:
    case 0b1000:
      return -1;

    default:
      return 0;
  }
}

// ---------------- IMU ----------------
void updateImu() {
  unsigned long now = millis();

  if (!mpuStarted) {
    if (timeReached(now, lastImuRetryMs + IMU_RETRY_INTERVAL_MS)) {
      tryStartImu();
    }
    return;
  }

  float ax = 0.0f;
  float ay = 0.0f;
  float az = 0.0f;
  float gx = 0.0f;
  float gy = 0.0f;
  float gz = 0.0f;
  if (readMpuSample(ax, ay, az, gx, gy, gz)) {
    float mx = 0.0f;
    float my = 0.0f;
    float mz = 0.0f;
    bool haveMag = false;
    if (magAvailable && readMagSample(mx, my, mz)) {
      haveMag = true;
      lastMagUpdateMs = now;
    }
    updateAngles(ax, ay, az, gx, gy, gz, mx, my, mz, haveMag);
    lastImuUpdateMs = now;
  }

  if ((lastImuUpdateMs == 0 && timeReached(now, lastImuRetryMs + IMU_STALE_RESTART_MS)) ||
      (lastImuUpdateMs > 0 && timeReached(now, lastImuUpdateMs + IMU_STALE_RESTART_MS))) {
    tryStartImu();
  }
}

bool readMpuSample(float& ax, float& ay, float& az, float& gx, float& gy, float& gz) {
  uint8_t raw[14];
  if (!readBytes(mpuAddress, REG_ACCEL_XOUT_H, raw, 14)) {
    return false;
  }

  int16_t rawAx = makeInt16BE(raw[0], raw[1]);
  int16_t rawAy = makeInt16BE(raw[2], raw[3]);
  int16_t rawAz = makeInt16BE(raw[4], raw[5]);
  int16_t rawGx = makeInt16BE(raw[8], raw[9]);
  int16_t rawGy = makeInt16BE(raw[10], raw[11]);
  int16_t rawGz = makeInt16BE(raw[12], raw[13]);

  ax = (float)rawAx / ACCEL_LSB_PER_G;
  ay = (float)rawAy / ACCEL_LSB_PER_G;
  az = (float)rawAz / ACCEL_LSB_PER_G;
  gx = GYRO_X_SIGN * ((float)rawGx / GYRO_LSB_PER_DPS) - GYRO_BIAS_X_DPS - gyroAutoBiasX_DPS;
  gy = GYRO_Y_SIGN * ((float)rawGy / GYRO_LSB_PER_DPS) - GYRO_BIAS_Y_DPS - gyroAutoBiasY_DPS;
  gz = GYRO_Z_SIGN * ((float)rawGz / GYRO_LSB_PER_DPS) - GYRO_BIAS_Z_DPS - gyroAutoBiasZ_DPS;
  return true;
}

bool readRawGyroDps(float& gx, float& gy, float& gz) {
  uint8_t raw[6];
  if (!readBytes(mpuAddress, REG_GYRO_XOUT_H, raw, 6)) {
    return false;
  }

  int16_t rawGx = makeInt16BE(raw[0], raw[1]);
  int16_t rawGy = makeInt16BE(raw[2], raw[3]);
  int16_t rawGz = makeInt16BE(raw[4], raw[5]);

  gx = GYRO_X_SIGN * ((float)rawGx / GYRO_LSB_PER_DPS);
  gy = GYRO_Y_SIGN * ((float)rawGy / GYRO_LSB_PER_DPS);
  gz = GYRO_Z_SIGN * ((float)rawGz / GYRO_LSB_PER_DPS);
  return true;
}

bool calibrateGyroBias() {
  double sumX = 0.0;
  double sumY = 0.0;
  double sumZ = 0.0;
  uint16_t goodSamples = 0;

  delay(300);
  for (uint16_t i = 0; i < GYRO_CALIBRATION_SAMPLES; i++) {
    float gx = 0.0f;
    float gy = 0.0f;
    float gz = 0.0f;
    if (readRawGyroDps(gx, gy, gz)) {
      sumX += gx;
      sumY += gy;
      sumZ += gz;
      goodSamples++;
    }
    delay(GYRO_CALIBRATION_DELAY_MS);
  }

  if (goodSamples < GYRO_CALIBRATION_SAMPLES / 2) {
    return false;
  }

  float biasX = (float)(sumX / goodSamples) - GYRO_BIAS_X_DPS;
  float biasY = (float)(sumY / goodSamples) - GYRO_BIAS_Y_DPS;
  float biasZ = (float)(sumZ / goodSamples) - GYRO_BIAS_Z_DPS;
  if (fabs(biasX) > GYRO_CALIBRATION_MAX_ABS_DPS ||
      fabs(biasY) > GYRO_CALIBRATION_MAX_ABS_DPS ||
      fabs(biasZ) > GYRO_CALIBRATION_MAX_ABS_DPS) {
    return false;
  }

  gyroAutoBiasX_DPS = biasX;
  gyroAutoBiasY_DPS = biasY;
  gyroAutoBiasZ_DPS = biasZ;
  return true;
}

void updateAngles(float ax, float ay, float az, float gx, float gy, float gz,
                  float mx, float my, float mz, bool haveMag) {
  unsigned long nowUs = micros();
  float dt = (float)(nowUs - lastGyroUpdateUs) / 1000000.0f;
  if (lastGyroUpdateUs == 0 || dt <= 0.0f || dt > 0.25f) {
    dt = 0.02f;
  }
  lastGyroUpdateUs = nowUs;

  float rollAccel = atan2(ay, az) * 180.0f / PI + ROLL_OFFSET_DEG;
  float pitchAccel = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0f / PI + PITCH_OFFSET_DEG;

  if (!imuAnglesInitialized) {
    rollDeg = rollAccel;
    pitchDeg = pitchAccel;
    imuAnglesInitialized = true;
  } else {
    rollDeg = COMPLEMENTARY_ALPHA * (rollDeg + gx * dt) + (1.0f - COMPLEMENTARY_ALPHA) * rollAccel;
    pitchDeg = COMPLEMENTARY_ALPHA * (pitchDeg + gy * dt) + (1.0f - COMPLEMENTARY_ALPHA) * pitchAccel;
  }

  float yawGyro = wrap180(yawDeg + gz * dt);

  if (haveMag) {
    float yawMagAbs = computeTiltCompensatedHeadingDeg(mx, my, mz, rollDeg, pitchDeg);
    float yawMagSigned = wrap180(yawMagAbs > 180.0f ? yawMagAbs - 360.0f : yawMagAbs);
    float error = wrap180(yawMagSigned - yawGyro);
    yawDeg = wrap180(yawGyro + (1.0f - COMPLEMENTARY_ALPHA_YAW) * error);
  } else {
    yawDeg = yawGyro;
  }
}

// ---------------- SENSOR PACKET ----------------
void sendSensorPacketAtRate() {
  unsigned long now = millis();
  if (!timeReached(now, lastSensorSendMs + SENSOR_INTERVAL_MS)) {
    return;
  }
  lastSensorSendMs = now;
  sendSensorPacket(now);
}

void sendSensorPacket(unsigned long timestampMs) {
  long leftTicks;
  long rightTicks;

  noInterrupts();
  leftTicks = leftEncoderTicks;
  rightTicks = rightEncoderTicks;
  interrupts();

  uint8_t packet[SENSOR_LEN];
  packet[0] = SENSOR_SOF;
  packet[1] = SENSOR_TYPE;
  packet[2] = sensorSeq++;
  putInt32(packet, 3, leftTicks);
  putInt32(packet, 7, rightTicks);
  putInt16(packet, 11, scaledAngle(yawDeg));
  putInt16(packet, 13, scaledAngle(pitchDeg));
  putInt16(packet, 15, scaledAngle(rollDeg));
  putUint32(packet, 17, timestampMs);
  packet[21] = 0;
  packet[22] = 0;
  packet[23] = 0;
  packet[24] = statusFlags();
  packet[25] = 0;
  packet[26] = 0;
  packet[27] = crc8(packet + 1, 26);

  Serial.write(packet, SENSOR_LEN);
}

uint8_t statusFlags() {
  uint8_t flags = STATUS_ENC_L_OK | STATUS_ENC_R_OK | STATUS_IR_OK;
  unsigned long now = millis();
  bool imuFresh = mpuStarted && lastImuUpdateMs > 0 && (now - lastImuUpdateMs < IMU_FRESH_TIMEOUT_MS);
  if (imuFresh) {
    flags |= STATUS_IMU_OK;
  }
  if (gyroBiasCalibrated) {
    flags |= STATUS_GYRO_CAL_OK;
  }
  bool magFresh = magAvailable && lastMagUpdateMs > 0 && (now - lastMagUpdateMs < IMU_FRESH_TIMEOUT_MS);
  if (magFresh) {
    flags |= STATUS_MAG_OK;
  }
  if (irDetected()) {
    flags |= STATUS_IR_DETECTED;
  }
  return flags;
}

bool irDetected() {
  return digitalRead(IR_SENSOR_PIN) == IR_DETECTED_LEVEL;
}

// ---------------- I2C / MATH HELPERS ----------------
bool writeByte(uint8_t address, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readByte(uint8_t address, uint8_t reg, uint8_t* value) {
  return readBytes(address, reg, value, 1);
}

bool readBytes(uint8_t address, uint8_t reg, uint8_t* data, uint8_t len) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  uint8_t received = Wire.requestFrom(address, len);
  if (received != len) {
    while (Wire.available()) {
      Wire.read();
    }
    return false;
  }

  for (uint8_t i = 0; i < len; i++) {
    data[i] = Wire.read();
  }
  return true;
}

int16_t makeInt16BE(uint8_t highByte, uint8_t lowByte) {
  return (int16_t)(((uint16_t)highByte << 8) | lowByte);
}

int16_t makeInt16LE(uint8_t lowByte, uint8_t highByte) {
  return (int16_t)(((uint16_t)highByte << 8) | lowByte);
}

float wrap180(float angleDeg) {
  while (angleDeg > 180.0f) {
    angleDeg -= 360.0f;
  }
  while (angleDeg <= -180.0f) {
    angleDeg += 360.0f;
  }
  return angleDeg;
}

int16_t scaledAngle(float angleDeg) {
  float raw = angleDeg * 16.0f;
  long scaled = (long)(raw >= 0.0f ? raw + 0.5f : raw - 0.5f);
  if (scaled > 32767) {
    scaled = 32767;
  } else if (scaled < -32768) {
    scaled = -32768;
  }
  return (int16_t)scaled;
}

void putInt16(uint8_t* packet, uint8_t index, int16_t value) {
  packet[index] = (uint8_t)((value >> 8) & 0xFF);
  packet[index + 1] = (uint8_t)(value & 0xFF);
}

void putUint16(uint8_t* packet, uint8_t index, uint16_t value) {
  packet[index] = (uint8_t)((value >> 8) & 0xFF);
  packet[index + 1] = (uint8_t)(value & 0xFF);
}

void putInt32(uint8_t* packet, uint8_t index, long value) {
  uint32_t raw = (uint32_t)value;
  packet[index] = (uint8_t)((raw >> 24) & 0xFF);
  packet[index + 1] = (uint8_t)((raw >> 16) & 0xFF);
  packet[index + 2] = (uint8_t)((raw >> 8) & 0xFF);
  packet[index + 3] = (uint8_t)(raw & 0xFF);
}

void putUint32(uint8_t* packet, uint8_t index, unsigned long value) {
  packet[index] = (uint8_t)((value >> 24) & 0xFF);
  packet[index + 1] = (uint8_t)((value >> 16) & 0xFF);
  packet[index + 2] = (uint8_t)((value >> 8) & 0xFF);
  packet[index + 3] = (uint8_t)(value & 0xFF);
}

uint8_t crc8(const uint8_t* data, uint8_t len) {
  uint8_t crc = 0;
  for (uint8_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; bit++) {
      if (crc & 0x80) {
        crc = (crc << 1) ^ 0x07;
      } else {
        crc <<= 1;
      }
    }
  }
  return crc;
}

bool timeReached(unsigned long now, unsigned long target) {
  return (long)(now - target) >= 0;
}
