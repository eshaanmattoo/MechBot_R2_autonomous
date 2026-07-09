/*
  COMMAND MEGA - dual Arduino rover stack
  ---------------------------------------
  Role:
    Jetson -> Mega binary command packets.
    Mega controls left/right motors, four flipper servos, and five extra servos.

  Command packet, 10 bytes:
    [0] SOF 0xAA
    [1] TYPE: 0x01 DRIVE, 0x02 SERVO_RAW, 0x03 STOPALL, 0x04 PING
    [2] L_PWM 0-255
    [3] L_DIR: 0 STOP, 1 FWD, 2 REV
    [4] R_PWM 0-255
    [5] R_DIR: 0 STOP, 1 FWD, 2 REV
    [6] SERVO id: 0 FL, 1 FR, 2 BL, 3 BR, 4 S1, 5 S2, 6 S3, 7 S4, 8 S5
    [7] ANGLE 0-180
    [8] SEQ 0-255
    [9] CRC8 over bytes 1-8

  ACK packet, 5 bytes:
    [0] SOF 0xAC
    [1] echoed TYPE
    [2] echoed SEQ
    [3] status: 0 OK, 1 CRC, 2 BAD_TYPE, 3 BAD_DIR, 4 BAD_SERVO
    [4] CRC8 over bytes 1-3
*/

#include <Servo.h>

// ---------------- PACKET CONSTANTS ----------------
const uint8_t CMD_SOF = 0xAA;
const uint8_t ACK_SOF = 0xAC;
const uint8_t CMD_LEN = 10;
const uint8_t ACK_LEN = 5;

const uint8_t TYPE_DRIVE = 0x01;
const uint8_t TYPE_SERVO_RAW = 0x02;
const uint8_t TYPE_STOPALL = 0x03;
const uint8_t TYPE_PING = 0x04;

const uint8_t DIR_STOP = 0x00;
const uint8_t DIR_FWD = 0x01;
const uint8_t DIR_REV = 0x02;

const uint8_t ACK_OK = 0;
const uint8_t ACK_CRC_ERROR = 1;
const uint8_t ACK_BAD_TYPE = 2;
const uint8_t ACK_BAD_DIR = 3;
const uint8_t ACK_BAD_SERVO = 4;

// ---------------- PIN CONFIGURATION ----------------
const int M1_PWM = 6;
const int M1_DIR = 4;

const int M2_PWM = 5;
const int M2_DIR = 13;

const uint8_t DIR_FORWARD_LEVEL = HIGH;
const uint8_t DIR_REVERSE_LEVEL = LOW;

// If one side visibly starts first, this controls the last tiny ordering bias
// in the two analogWrite() calls. Your latest test showed the right side
// leading, so the default is left-first.
const bool WRITE_LEFT_PWM_FIRST = true;

// Stop PWM briefly before reversing either side. This avoids direction/PWM
// overlap inside the motor driver and makes command transitions less twitchy.
const unsigned int DIR_CHANGE_SETTLE_US = 200;

enum ServoIndex { FL = 0, FR = 1, BL = 2, BR = 3, S1 = 4, S2 = 5, S3 = 6, S4 = 7, S5 = 8, SERVO_COUNT = 9 };
const char* servoNames[SERVO_COUNT] = { "FL", "FR", "BL", "BR", "S1", "S2", "S3", "S4", "S5" };

uint8_t servoPins[SERVO_COUNT] = {
  /* FL */ 10,
  /* FR */ 11,
  /* BL */ 3,
  /* BR */ 9,
  /* S1 */ A0,
  /* S2 */ A1,
  /* S3 */ A2,/*has been removed*/
  /* S4 */ A3,
  /* S5 */ A5
};

// Startup pose, order: FL, FR, BL, BR, S1, S2, S3, S4, S5.
// Keep current and target identical so a serial-open reset does not first
// command the flippers through another pose.
int servoCurrent[SERVO_COUNT] = { 0, 175, 180, 0, 82, 2, 180, 86, 90 };
int servoTarget[SERVO_COUNT] = { 0, 175, 180, 0, 82, 2, 180, 86, 90 };
int servoMin[SERVO_COUNT] = { 0, 0, 0, 0, 0, 0, 0, 30, 0 };
int servoMax[SERVO_COUNT] = { 180, 180, 180, 180, 180, 180, 180, 160, 180 };

const uint8_t SERVO_STEP_DEG = 1;
const unsigned long SERVO_STEP_INTERVAL_MS = 20;
unsigned long servoLastStepMs[SERVO_COUNT] = { 0, 0, 0, 0, 0, 0, 0, 0, 0 };
Servo roverServos[SERVO_COUNT];

// ---------------- SERIAL / WATCHDOG ----------------
const unsigned long SERIAL_BAUD = 115200;
const unsigned long DRIVE_WATCHDOG_MS = 150;
const unsigned long PACKET_TIMEOUT_MS = 30;

uint8_t packetBuffer[CMD_LEN];
uint8_t packetIndex = 0;
bool packetActive = false;
unsigned long packetLastByteMs = 0;

unsigned long lastDrivePacketMs = 0;
bool motorsRunning = false;

struct MotorState {
  uint8_t pwm;
  uint8_t dir;
};

MotorState leftMotor = { 0, DIR_STOP };
MotorState rightMotor = { 0, DIR_STOP };

// ---------------- SETUP / LOOP ----------------
void setup() {
  Serial.begin(SERIAL_BAUD);
  initMotors();
  initServos();

  Serial.println(F("Command Mega ready. Binary packets: SOF 0xAA, ACK 0xAC."));
}

void loop() {
  readCommandPackets();
  updateDriveWatchdog();
  updateSmoothServos();
}

// ---------------- INIT ----------------
void initMotors() {
  pinMode(M1_PWM, OUTPUT);
  pinMode(M1_DIR, OUTPUT);
  pinMode(M2_PWM, OUTPUT);
  pinMode(M2_DIR, OUTPUT);
  stopAllMotors();
}

void initServos() {
  for (uint8_t i = 0; i < SERVO_COUNT; i++) {
    roverServos[i].attach(servoPins[i]);
    roverServos[i].write(servoCurrent[i]);
  }
}

// ---------------- PACKET INPUT ----------------
void readCommandPackets() {
  while (Serial.available() > 0) {
    unsigned long now = millis();
    if (packetActive && timeReached(now, packetLastByteMs + PACKET_TIMEOUT_MS)) {
      packetActive = false;
      packetIndex = 0;
    }

    uint8_t byteIn = Serial.read();

    if (!packetActive) {
      if (byteIn == CMD_SOF) {
        packetActive = true;
        packetIndex = 0;
        packetBuffer[packetIndex++] = byteIn;
        packetLastByteMs = now;
      }
      continue;
    }

    packetLastByteMs = now;
    packetBuffer[packetIndex++] = byteIn;
    if (packetIndex >= CMD_LEN) {
      processPacket(packetBuffer);
      packetActive = false;
      packetIndex = 0;
    }
  }
}

void processPacket(const uint8_t* packet) {
  uint8_t packetType = packet[1];
  uint8_t seq = packet[8];
  uint8_t expectedCrc = crc8(packet + 1, 8);
  if (expectedCrc != packet[9]) {
    stopAllMotors();
    sendAck(packetType, seq, ACK_CRC_ERROR);
    return;
  }

  if (packetType == TYPE_DRIVE) {
    handleDrivePacket(packet);
  } else if (packetType == TYPE_SERVO_RAW) {
    handleServoPacket(packet);
  } else if (packetType == TYPE_STOPALL) {
    stopAllMotors();
    sendAck(packetType, seq, ACK_OK);
  } else if (packetType == TYPE_PING) {
    sendAck(packetType, seq, ACK_OK);
  } else {
    sendAck(packetType, seq, ACK_BAD_TYPE);
  }
}

void handleDrivePacket(const uint8_t* packet) {
  uint8_t leftPwm = packet[2];
  uint8_t leftDir = packet[3];
  uint8_t rightPwm = packet[4];
  uint8_t rightDir = packet[5];
  uint8_t seq = packet[8];

  if (!validDir(leftDir) || !validDir(rightDir)) {
    sendAck(TYPE_DRIVE, seq, ACK_BAD_DIR);
    return;
  }

  applyDrive(leftPwm, leftDir, rightPwm, rightDir);
  lastDrivePacketMs = millis();
  sendAck(TYPE_DRIVE, seq, ACK_OK);
}

void handleServoPacket(const uint8_t* packet) {
  uint8_t servoId = packet[6];
  uint8_t angle = packet[7];
  uint8_t seq = packet[8];

  if (servoId >= SERVO_COUNT || angle > 180) {
    sendAck(TYPE_SERVO_RAW, seq, ACK_BAD_SERVO);
    return;
  }

  servoTarget[servoId] = constrain(angle, servoMin[servoId], servoMax[servoId]);
  sendAck(TYPE_SERVO_RAW, seq, ACK_OK);
}

// ---------------- MOTORS ----------------
void applyDrive(uint8_t leftPwm, uint8_t leftDir, uint8_t rightPwm, uint8_t rightDir) {
  bool leftStop = leftPwm == 0 || leftDir == DIR_STOP;
  bool rightStop = rightPwm == 0 || rightDir == DIR_STOP;

  uint8_t leftLevel = dirToLevel(leftDir);
  uint8_t rightLevel = dirToLevel(rightDir);
  uint8_t nextLeftPwm = leftStop ? 0 : leftPwm;
  uint8_t nextRightPwm = rightStop ? 0 : rightPwm;

  bool leftDirectionChange = !leftStop && leftMotor.dir != DIR_STOP && leftMotor.dir != leftDir;
  bool rightDirectionChange = !rightStop && rightMotor.dir != DIR_STOP && rightMotor.dir != rightDir;
  bool anyDirectionChange = leftDirectionChange || rightDirectionChange;
  bool anyStarting = (!leftStop && leftMotor.pwm == 0) || (!rightStop && rightMotor.pwm == 0);

  if (anyDirectionChange) {
    writeMotorPwms(0, 0);
    delayMicroseconds(DIR_CHANGE_SETTLE_US);
  }

  if (!leftStop) {
    digitalWrite(M1_DIR, leftLevel);
  }
  if (!rightStop) {
    digitalWrite(M2_DIR, rightLevel);
  }

  if (anyDirectionChange || anyStarting) {
    delayMicroseconds(DIR_CHANGE_SETTLE_US);
  }

  writeMotorPwms(nextLeftPwm, nextRightPwm);

  leftMotor.pwm = nextLeftPwm;
  leftMotor.dir = leftStop ? DIR_STOP : leftDir;
  rightMotor.pwm = nextRightPwm;
  rightMotor.dir = rightStop ? DIR_STOP : rightDir;
  motorsRunning = leftMotor.pwm > 0 || rightMotor.pwm > 0;
}

void stopAllMotors() {
  writeMotorPwms(0, 0);

  leftMotor.pwm = 0;
  leftMotor.dir = DIR_STOP;
  rightMotor.pwm = 0;
  rightMotor.dir = DIR_STOP;
  motorsRunning = false;
}

void updateDriveWatchdog() {
  if (motorsRunning && (millis() - lastDrivePacketMs > DRIVE_WATCHDOG_MS)) {
    stopAllMotors();
  }
}

void writeMotorPwms(uint8_t leftPwm, uint8_t rightPwm) {
  if (WRITE_LEFT_PWM_FIRST) {
    analogWrite(M1_PWM, leftPwm);
    analogWrite(M2_PWM, rightPwm);
  } else {
    analogWrite(M2_PWM, rightPwm);
    analogWrite(M1_PWM, leftPwm);
  }
}

uint8_t dirToLevel(uint8_t dir) {
  if (dir == DIR_REV) {
    return DIR_REVERSE_LEVEL;
  }
  return DIR_FORWARD_LEVEL;
}

bool validDir(uint8_t dir) {
  return dir == DIR_STOP || dir == DIR_FWD || dir == DIR_REV;
}

// ---------------- SERVOS ----------------
void updateSmoothServos() {
  unsigned long now = millis();
  for (uint8_t i = 0; i < SERVO_COUNT; i++) {
    if (servoCurrent[i] == servoTarget[i] ||
        !timeReached(now, servoLastStepMs[i] + SERVO_STEP_INTERVAL_MS)) {
      continue;
    }

    if (servoCurrent[i] < servoTarget[i]) {
      servoCurrent[i] = min(servoCurrent[i] + SERVO_STEP_DEG, servoTarget[i]);
    } else {
      servoCurrent[i] = max(servoCurrent[i] - SERVO_STEP_DEG, servoTarget[i]);
    }

    roverServos[i].write(servoCurrent[i]);
    servoLastStepMs[i] = now;
  }
}

// ---------------- ACK / CRC ----------------
void sendAck(uint8_t packetType, uint8_t seq, uint8_t status) {
  uint8_t ack[ACK_LEN];
  ack[0] = ACK_SOF;
  ack[1] = packetType;
  ack[2] = seq;
  ack[3] = status;
  ack[4] = crc8(ack + 1, 3);
  Serial.write(ack, ACK_LEN);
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
