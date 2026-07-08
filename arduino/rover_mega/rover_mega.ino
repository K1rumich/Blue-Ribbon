#include <SoftwareWire.h>

#define SDA_PIN A2
#define SCL_PIN A3
SoftwareWire myWire(SDA_PIN, SCL_PIN);

// PCA9685 driver
#define PCA9685_ADDRESS 0x40

// NOTE: SERVO_MAX=3000
#define SERVO_MIN 100
#define SERVO_MAX 3000

// -------------------- WHEEL STEERING SERVOS (known) --------------------
uint8_t frontLeftServo   = 3;
uint8_t frontRightServo  = 1;
uint8_t middleLeftServo  = 0;
uint8_t middleRightServo = 4;
uint8_t backLeftServo    = 2;
uint8_t backRightServo   = 5;

// -------------------- ARM: 6 JOINT SERVOS --------------------
// PCA9685 has ONLY 16
uint8_t joint1Servo = 15;
uint8_t joint2Servo = 7;
uint8_t joint3Servo = 8;
uint8_t joint4Servo = 9;
uint8_t joint5Servo = 10;
uint8_t joint6Servo = 11;

const uint8_t JOINT_COUNT = 6;
uint8_t jointChannel[JOINT_COUNT] = { joint1Servo, joint2Servo, joint3Servo, joint4Servo, joint5Servo, joint6Servo };

int jointAngle[JOINT_COUNT] = { 90, 90, 90, 90, 90, 90 };

int jointMin[JOINT_COUNT]   = { 0, 0, 0, 0, 0, 0 };
int jointMax[JOINT_COUNT]   = { 180, 180, 180, 180, 180, 180 };

// Hold-to-move, release-to-stop
bool jointActive[JOINT_COUNT] = { false, false, false, false, false, false };

bool jointHeld[JOINT_COUNT]   = { false, false, false, false, false, false };

int  jointDir[JOINT_COUNT]    = { -1, -1, -1, -1, -1, -1 };

const uint16_t JOINT_STEP_MS = 15;
uint32_t jointLastMs[JOINT_COUNT] = {0,0,0,0,0,0};

// Set to true if the rover drives backward when software commands "forward".
#define FORWARD_INVERTED false

// Time for steering knuckles to physically reach their target angle before driving.
const uint16_t STEERING_SETTLE_MS = 400;

// -------------------- MOTOR DRIVER PINS --------------------
const int M1_D0 = 13, M1_D1 = 12, M1_D2 = 11, M1_D3 = 10;
const int M2_D0 = 9,  M2_D1 = 8,  M2_D2 = 7,  M2_D3 = 6;
const int M3_D0 = 4,  M3_D1 = 5,  M3_D2 = 45, M3_D3 = 44;

// -------------------- DRIVE COMMANDS --------------------
#define FORWARD      'D'
#define BACKWARD     'U'
#define STOP_FWD     'u'
#define STOP_BWD     'd'
#define ROTATE_RIGHT 'R'
#define STOP_RIGHT   'r'
#define ROTATE_LEFT  'L'
#define STOP_LEFT    'l'

// -------------------- ARM BUTTON COMMANDS (Bluetooth app) --------------------
#define J1_PRESS   'A'
#define J1_RELEASE 'a'
#define J2_PRESS   'G'
#define J2_RELEASE 'g'
#define J3_PRESS   'H'
#define J3_RELEASE 'h'
#define J4_PRESS   'X'
#define J4_RELEASE 'x'
#define J5_PRESS   'Y'
#define J5_RELEASE 'y'
#define J6_PRESS   'B'
#define J6_RELEASE 'b'

// Optional: live remap from Serial Monitor (USB):
// Send:  c <jointIndex 1..6> <pcaChannel 0..15>
// Example: c 1 12
void setJointChannel(uint8_t jointIndex, uint8_t channel);

// -------------------- ROTATION FLAGS --------------------
bool rotating_right = false;
bool rotating_left  = false;

// -------------------- FUNCTION PROTOTYPES --------------------
void writeServo(uint8_t channel, uint8_t angle);
void setAllServos(uint8_t angle);
void rotateServosInward();
void rotateServosNeutral();

void executeCommand(char command);
void executeAiCommand(const String &command);
void handleSerialRemap(const String &line);
void stopDrive();
void startPivotTurn(bool turnLeft);
void startStraightDrive();
void controlMotors(int pwm, bool forward);
void rotateRight();
void rotateLeft();

void jointPress(uint8_t i);
void jointRelease(uint8_t i);
void updateJoints();

void setup() {
  Serial.begin(115200);   // Orange Pi AI commands @ 115200 baud
  Serial2.begin(9600);    // Bluetooth module @ 9600 baud

  pinMode(M1_D0, OUTPUT); pinMode(M1_D1, OUTPUT); pinMode(M1_D2, OUTPUT); pinMode(M1_D3, OUTPUT);
  pinMode(M2_D0, OUTPUT); pinMode(M2_D1, OUTPUT); pinMode(M2_D2, OUTPUT); pinMode(M2_D3, OUTPUT);
  pinMode(M3_D0, OUTPUT); pinMode(M3_D1, OUTPUT); pinMode(M3_D2, OUTPUT); pinMode(M3_D3, OUTPUT);

  myWire.begin();

  // Setup PCA9685
  myWire.beginTransmission(PCA9685_ADDRESS);
  myWire.write(0x00); // MODE1
  myWire.write(0x20); // Auto-increment enabled
  myWire.endTransmission();

  // Set PWM frequency to ~50 Hz (20ms period)
  myWire.beginTransmission(PCA9685_ADDRESS);
  myWire.write(0xFE); // PRE_SCALE register
  myWire.write(121);  // ~50Hz for 25MHz osc (common value; adjust if needed)
  myWire.endTransmission();

  delay(10);

  // Wheels to neutral
  setAllServos(90);

  // Joints to starting angles
  for (uint8_t i = 0; i < JOINT_COUNT; i++) {
    if (jointChannel[i] <= 15) writeServo(jointChannel[i], jointAngle[i]);
  }
}

void loop() {
  // Bluetooth commands (robust: eat all available chars)
  while (Serial2.available()) {
    char command = Serial2.read();

    // ignore common junk characters
    if (command == '\n' || command == '\r' || command == ' ') continue;

    Serial.print("BT Received: '");
    Serial.print(command);
    Serial.print("' code=");
    Serial.println((int)(uint8_t)command);

    executeCommand(command);
  }

  // Orange Pi AI commands + optional USB Serial remap on main Serial port
  while (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();

    if (line.length() == 0) continue;

    if (line.charAt(0) == 'c') {
      handleSerialRemap(line);
    } else {
      Serial.print("AI Received: ");
      Serial.println(line);
      executeAiCommand(line);
    }
  }

  // Keep rotating if flag is set
  if (rotating_right) {
    rotateRight();
  } else if (rotating_left) {
    rotateLeft();
  }

  // Update arm joints (non-blocking)
  updateJoints();
}

void executeAiCommand(const String &command) {
  if (command == "GOTO_1") {
    Serial.println("AI: GOTO_1 — stop, pivot steering inward, then rotate left");
    startPivotTurn(true);
    return;
  }

  if (command == "GOTO_3") {
    Serial.println("AI: GOTO_3 — stop, pivot steering inward, then rotate right");
    startPivotTurn(false);
    return;
  }

  if (command == "GOTO_2") {
    Serial.println("AI: GOTO_2 — stop, align wheels straight, drive forward");
    startStraightDrive();
    return;
  }

  if (command == "HOME") {
    Serial.println("AI: HOME — neutral steering, stop all drive motors");
    stopDrive();
    rotateServosNeutral();
    return;
  }

  Serial.print("AI: Unknown command: ");
  Serial.println(command);
}

void handleSerialRemap(const String &line) {
  int j  = 0;
  int ch = 0;

  if (sscanf(line.c_str(), "c %d %d", &j, &ch) == 2) {
    if (j >= 1 && j <= 6 && ch >= 0 && ch <= 15) {
      setJointChannel((uint8_t)(j - 1), (uint8_t)ch);
    } else {
      Serial.println("Bad remap. Use: c <joint 1..6> <channel 0..15>");
    }
  } else {
    Serial.println("Bad remap. Use: c <joint 1..6> <channel 0..15>");
  }
}

void executeCommand(char command) {
  switch (command) {
    // Drive
    case FORWARD:
      Serial.println("Moving forward");
      controlMotors(255, true);
      break;
    case STOP_FWD:
      Serial.println("Stop forward");
      controlMotors(0, true);
      break;
    case BACKWARD:
      Serial.println("Moving backward");
      controlMotors(255, false);
      break;
    case STOP_BWD:
      Serial.println("Stop backward");
      controlMotors(0, false);
      break;

    // Rotate in place (with steering servos inward)
    case ROTATE_RIGHT:
      Serial.println("Rotating right...");
      startPivotTurn(false);
      break;
    case STOP_RIGHT:
      Serial.println("Stop rotate right...");
      stopDrive();
      rotateServosNeutral();
      break;

    case ROTATE_LEFT:
      Serial.println("Rotating left...");
      startPivotTurn(true);
      break;
    case STOP_LEFT:
      Serial.println("Stop rotate left...");
      stopDrive();
      rotateServosNeutral();
      break;

    // Arm joints: press/release pairs
    case J1_PRESS:   jointPress(0); break;
    case J1_RELEASE: jointRelease(0); break;

    case J2_PRESS:   jointPress(1); break;
    case J2_RELEASE: jointRelease(1); break;

    case J3_PRESS:   jointPress(2); break;
    case J3_RELEASE: jointRelease(2); break;

    case J4_PRESS:   jointPress(3); break;
    case J4_RELEASE: jointRelease(3); break;

    case J5_PRESS:   jointPress(4); break;
    case J5_RELEASE: jointRelease(4); break;

    case J6_PRESS:   jointPress(5); break;
    case J6_RELEASE: jointRelease(5); break;

    default:
      // Serial.println("Unknown command");
      break;
  }
}

void controlMotors(int pwm, bool forward) {
  if (FORWARD_INVERTED) {
    forward = !forward;
  }

  if (forward) {
    analogWrite(M1_D0, pwm); analogWrite(M1_D1, LOW);
    analogWrite(M1_D2, pwm); analogWrite(M1_D3, LOW);
    analogWrite(M2_D0, pwm); analogWrite(M2_D1, LOW);
    analogWrite(M2_D2, pwm); analogWrite(M2_D3, LOW);
    analogWrite(M3_D1, pwm); analogWrite(M3_D0, LOW);
    analogWrite(M3_D3, pwm); analogWrite(M3_D2, LOW);
  } else {
    analogWrite(M1_D0, LOW); analogWrite(M1_D1, pwm);
    analogWrite(M1_D2, LOW); analogWrite(M1_D3, pwm);
    analogWrite(M2_D0, LOW); analogWrite(M2_D1, pwm);
    analogWrite(M2_D2, LOW); analogWrite(M2_D3, pwm);
    analogWrite(M3_D1, LOW); analogWrite(M3_D0, pwm);
    analogWrite(M3_D3, LOW); analogWrite(M3_D2, pwm);
  }
}

void stopDrive() {
  rotating_right = false;
  rotating_left = false;
  controlMotors(0, true);
}

void startPivotTurn(bool turnLeft) {
  // 1) Kill all drive motors so wheels are not fighting the servo pivot.
  stopDrive();
  // 2) Pivot every steering knuckle inward before any tank-style spin.
  rotateServosInward();
  delay(STEERING_SETTLE_MS);
  // 3) Now it is safe to spin opposite sides.
  if (turnLeft) {
    rotating_right = false;
    rotating_left = true;
  } else {
    rotating_left = false;
    rotating_right = true;
  }
}

void startStraightDrive() {
  // 1) Stop any in-progress pivot turn.
  stopDrive();
  // 2) Return all steering servos to straight ahead.
  rotateServosNeutral();
  delay(STEERING_SETTLE_MS);
  // 3) Drive all wheels in the same direction.
  controlMotors(255, true);
}

void rotateRight() {
  analogWrite(M1_D0, 255); analogWrite(M1_D1, LOW);     // Right front
  analogWrite(M1_D2, LOW); analogWrite(M1_D3, 255);     // Left front
  analogWrite(M2_D0, 255); analogWrite(M2_D1, LOW);     // Right middle
  analogWrite(M2_D2, LOW); analogWrite(M2_D3, 255);     // Left middle
  analogWrite(M3_D0, LOW); analogWrite(M3_D1, 225);     // Right rear
  analogWrite(M3_D2, 225); analogWrite(M3_D3, LOW);     // Left rear
}

void rotateLeft() {
  analogWrite(M1_D0, LOW); analogWrite(M1_D1, 225);     // Right front
  analogWrite(M1_D2, 225); analogWrite(M1_D3, LOW);     // Left front
  analogWrite(M2_D0, LOW); analogWrite(M2_D1, 225);     // Right middle
  analogWrite(M2_D2, 225); analogWrite(M2_D3, LOW);     // Left middle
  analogWrite(M3_D0, 225); analogWrite(M3_D1, LOW);     // Right rear
  analogWrite(M3_D2, LOW); analogWrite(M3_D3, 225);     // Left rear
}

void writeServo(uint8_t channel, uint8_t angle) {
  if (channel > 15) return; // Safety: PCA9685 channels are 0..15

  uint16_t pulse = map(angle, 0, 180, SERVO_MIN, SERVO_MAX);
  uint8_t reg = 0x06 + 4 * channel;

  myWire.beginTransmission(PCA9685_ADDRESS);
  myWire.write(reg);
  myWire.write(0);               // LED_ON_L
  myWire.write(0);               // LED_ON_H
  myWire.write(pulse & 0xFF);    // LED_OFF_L
  myWire.write(pulse >> 8);      // LED_OFF_H
  myWire.endTransmission();
}

void setAllServos(uint8_t angle) {
  writeServo(frontLeftServo, angle);
  writeServo(frontRightServo, angle);
  writeServo(middleLeftServo, angle);
  writeServo(middleRightServo, angle);
  writeServo(backLeftServo, angle);
  writeServo(backRightServo, angle);
}

void rotateServosInward() {
  writeServo(frontLeftServo, 120);
  writeServo(frontRightServo, 120);
  writeServo(backLeftServo, 60);
  writeServo(backRightServo, 60);
}

void rotateServosNeutral() {
  setAllServos(90);
}

// -------------------- ARM JOINT CONTROL --------------------
void jointPress(uint8_t i) {
  if (i >= JOINT_COUNT) return;

  // FIX: toggle direction ONLY once when the press starts (prevents Bluetooth repeat spam)
  if (!jointHeld[i]) {
    jointDir[i] = -jointDir[i];
    jointHeld[i] = true;
  }

  jointActive[i] = true;
}

void jointRelease(uint8_t i) {
  if (i >= JOINT_COUNT) return;
  jointActive[i] = false;
  jointHeld[i] = false;
}

void updateJoints() {
  uint32_t now = millis();
  for (uint8_t i = 0; i < JOINT_COUNT; i++) {
    if (!jointActive[i]) continue;
    if (now - jointLastMs[i] < JOINT_STEP_MS) continue;
    jointLastMs[i] = now;

    int next = jointAngle[i] + jointDir[i];

    // clamp
    if (next < jointMin[i]) next = jointMin[i];
    if (next > jointMax[i]) next = jointMax[i];

    jointAngle[i] = next;
    writeServo(jointChannel[i], (uint8_t)jointAngle[i]);
  }
}

// -------------------- LIVE CHANNEL REMAP (USB SERIAL) --------------------
void setJointChannel(uint8_t jointIndex, uint8_t channel) {
  if (jointIndex >= JOINT_COUNT || channel > 15) return;
  jointChannel[jointIndex] = channel;

  Serial.print("Joint ");
  Serial.print(jointIndex + 1);
  Serial.print(" mapped to PCA9685 channel ");
  Serial.println(channel);

  writeServo(jointChannel[jointIndex], (uint8_t)jointAngle[jointIndex]);
}
