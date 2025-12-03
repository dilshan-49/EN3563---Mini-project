#include <Arduino.h>
#include <Servo.h>
#include <math.h>

// --- ROBOT DIMENSIONS ---
const float BASE_HEIGHT = 90.0;      // L1: Height from ground to shoulder
const float SHOULDER_LENGTH = 105.0; // L2: Shoulder to elbow distance
const float ELBOW_LENGTH = 145.0;    // L3: Elbow to wrist distance
const float WRIST_LENGTH = 150.0;    // L4: Wrist to gripper tip

// --- SERVO CALIBRATION ---
const int CAL_BASE     = 5;
const int CAL_SHOULDER = 10;
const int CAL_ELBOW    = 0;
const int CAL_WRIST    = -10;

const int GRIP_OPEN = 80;
const int GRIP_CLOSE = 110;
const int GRIPPER_SETTLE_MS = 700;

const float SAFE_SHOULDER = 120.0f;
const float SAFE_ELBOW    = 90.0f;
const float SAFE_WRIST    = 120.0f;

// --- SERVO PINS ---
const int SERVO_BASE     = 3;
const int SERVO_SHOULDER = 5;
const int SERVO_ELBOW    = 6;
const int SERVO_WRIST    = 10;
const int SERVO_GRIPPER  = 9;

Servo baseServo, shoulderServo, elbowServo, wristServo, gripperServo;

// Current joint angles
float currentBase = 90, currentShoulder = 120, currentElbow = 90, currentWrist = 120;

// Function prototypes
void moveArmJoints(float targetShoulder, float targetElbow, float targetWrist);
void moveArmJointsTrapezoid(float targetShoulder, float targetElbow, float targetWrist, float vmaxDeg, float amaxDeg);
void rotateBaseTrapezoid(float targetBase, float vmaxDeg, float amaxDeg);
void rotateBase(float targetBase);
void solveInverseKinematics(float r, float theta, float z, float &shoulder, float &elbow, float &wrist);
void openGripper(int settleMs = GRIPPER_SETTLE_MS);
void closeGripper(int settleMs = GRIPPER_SETTLE_MS);
void liftArmToSafeTransport(float vmaxDeg = 45.0f, float amaxDeg = 120.0f);
bool parseCylindricalInput(const String &input, float &r, float &theta, float &z);

void setup() {
  Serial.begin(9600);
  baseServo.attach(SERVO_BASE);
  shoulderServo.attach(SERVO_SHOULDER);
  elbowServo.attach(SERVO_ELBOW);
  wristServo.attach(SERVO_WRIST);
  gripperServo.attach(SERVO_GRIPPER);

  // Initialize Home
  openGripper();
  rotateBase(90);
  moveArmJoints(90, 90, 90);
  
  Serial.println("=== IK TEST MODE ===");
  Serial.println();
  
  // Test IK with your values
  Serial.println("=== Testing IK with R=350, Z=50 ===");
  float testRadius = 350;
  float testAngle = 90.0;
  float testHeight = 50;
  float testShoulder, testElbow, testWrist;
  
  solveInverseKinematics(testRadius, testAngle, testHeight, testShoulder, testElbow, testWrist);
  
  Serial.println();
  Serial.println("=== Available Commands ===");
  Serial.println("  1 - Execute Task 1 (Pick and Place)");
  Serial.println("  H - Home position");
  Serial.println("==========================");
}

void loop() {
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    input.toUpperCase();
    
    if (input.length() == 0) return;
    
    char command = input.charAt(0);
    
    if (command == '1') {
      // Task 1: Pick and Place
      Serial.println("\n=== TASK 1: Pick and Place ===");
      
      // Ask for pick position as cylindrical coordinates
      Serial.println("\n--- Step 1: Enter Pick Position (Cylindrical Coordinates) ---");
      Serial.println("Format: R,Theta,Z (e.g., 350,60,50)");
      
      // Wait for input
      while (Serial.available() == 0) {
        delay(10);
      }
      
      String pick_input = Serial.readStringUntil('\n');
      pick_input.trim();
      
      float pickR, pickTheta, pickZ;
      if (parseCylindricalInput(pick_input, pickR, pickTheta, pickZ)) {
        Serial.print("\nPick Position: R="); Serial.print(pickR);
        Serial.print(", Theta="); Serial.print(pickTheta);
        Serial.print(", Z="); Serial.println(pickZ);

        Serial.println("\n--- Step 2: Enter Release Position (Cylindrical Coordinates) ---");
        Serial.println("Format: R,Theta,Z (e.g., 300,120,50)");

        while (Serial.available() == 0) {
          delay(10);
        }

        String release_input = Serial.readStringUntil('\n');
        release_input.trim();

        float releaseR, releaseTheta, releaseZ;
        if (parseCylindricalInput(release_input, releaseR, releaseTheta, releaseZ)) {
          Serial.print("\nRelease Position: R="); Serial.print(releaseR);
          Serial.print(", Theta="); Serial.print(releaseTheta);
          Serial.print(", Z="); Serial.println(releaseZ);

          float pickShoulder, pickElbow, pickWrist;
          float releaseShoulder, releaseElbow, releaseWrist;

          solveInverseKinematics(pickR, pickTheta, pickZ, pickShoulder, pickElbow, pickWrist);
          solveInverseKinematics(releaseR, releaseTheta, releaseZ, releaseShoulder, releaseElbow, releaseWrist);

          Serial.println("\n--- Step 3: Execute pick ---");
          Serial.println("Moving base (trapezoid)...");
          rotateBaseTrapezoid(pickTheta, 60.0, 180.0);
          delay(500);

          Serial.println("Moving arm to pick position (trapezoid)...");
          moveArmJointsTrapezoid(pickShoulder, pickElbow, pickWrist, 50.0, 150.0);
          delay(500);

          Serial.println("Grabbing object...");
          closeGripper();

          Serial.println("Securing payload, lifting...");
          liftArmToSafeTransport();
          delay(300);

          Serial.println("\n--- Step 4: Re-centering payload ---");
          rotateBase(90);
          delay(500);

          Serial.println("\n--- Step 5: Move to release position ---");
          Serial.println("Moving base to release position (trapezoid)...");
          rotateBaseTrapezoid(releaseTheta, 60.0, 180.0);
          delay(500);

          Serial.println("Moving arm to release position (trapezoid)...");
          moveArmJointsTrapezoid(releaseShoulder, releaseElbow, releaseWrist, 50.0, 150.0);
          delay(500);

          Serial.println("Releasing object...");
          openGripper();

          Serial.println("\n--- Step 6: Returning to home ---");
          moveArmJoints(90, 90, 90);
          delay(500);
          rotateBase(90);
          delay(500);

          Serial.println("\n=== TASK 1 COMPLETE ===\n");
        } else {
          Serial.println("Invalid release format! Task aborted.");
        }
      } else {
        Serial.println("Invalid pick format! Task aborted.");
      }
      
    } else if (command == 'H') {
      // Home position
      Serial.println("\nReturning to home position...");
      rotateBase(90);
      moveArmJoints(90, 90, 90);
      openGripper();
      Serial.println("Home position reached!");
      
    } else {
      Serial.println("Unknown command!");
      Serial.println("Available commands:");
      Serial.println("  1 - Execute Task 1 (Pick and Place)");
      Serial.println("  H - Home position");
    }
  }
}

// Gripper helpers keep sequencing consistent
void openGripper(int settleMs) {
  gripperServo.write(GRIP_OPEN);
  delay(settleMs);
}

void closeGripper(int settleMs) {
  gripperServo.write(GRIP_CLOSE);
  delay(settleMs);
}

void liftArmToSafeTransport(float vmaxDeg, float amaxDeg) {
  moveArmJointsTrapezoid(SAFE_SHOULDER, SAFE_ELBOW, SAFE_WRIST, vmaxDeg, amaxDeg);
}

// Smooth movement for Base only
void rotateBase(float targetBase) {
  int steps = 30; // Number of small steps
  int stepDelay = 30; // Delay between steps in ms
  
  float increment = (targetBase - currentBase) / steps;
  
  for (int i = 1; i <= steps; i++) {
    float intermediateAngle = currentBase + (increment * i);
    baseServo.write(constrain(intermediateAngle + CAL_BASE, 0, 180));
    delay(stepDelay);
  }
  
  // Ensure final position is exact
  baseServo.write(constrain(targetBase + CAL_BASE, 0, 180));
  currentBase = targetBase;
}

// Smooth movement for Shoulder, Elbow, and Wrist (no Base)
void moveArmJoints(float targetShoulder, float targetElbow, float targetWrist) {
  int steps = 30; // Number of small steps (Higher = Smoother/Slower)
  int stepDelay = 30; // Delay between steps in ms
  
  float shoulderIncrement = (targetShoulder - currentShoulder) / steps;
  float elbowIncrement = (targetElbow - currentElbow) / steps;
  float wristIncrement = (targetWrist - currentWrist) / steps;
  
  for (int i = 1; i <= steps; i++) {
    // Calculate intermediate positions
    float intermediateShoulder = currentShoulder + (shoulderIncrement * i);
    float intermediateElbow = currentElbow + (elbowIncrement * i);
    float intermediateWrist = currentWrist + (wristIncrement * i);

    // Write to servos simultaneously
    shoulderServo.write(constrain(intermediateShoulder + CAL_SHOULDER, 0, 180));
    elbowServo.write(constrain(intermediateElbow + CAL_ELBOW, 0, 180));
    wristServo.write(constrain(intermediateWrist + CAL_WRIST, 0, 180));
    
    delay(stepDelay); // Wait between steps
  }
  
  // Ensure final position is exact
  shoulderServo.write(constrain(targetShoulder + CAL_SHOULDER, 0, 180));
  elbowServo.write(constrain(targetElbow + CAL_ELBOW, 0, 180));
  wristServo.write(constrain(targetWrist + CAL_WRIST, 0, 180));

  // Update global current positions
  currentShoulder = targetShoulder;
  currentElbow = targetElbow;
  currentWrist = targetWrist;
}

// Trapezoidal velocity profile helper: generates synchronized joint positions
// vmaxDeg: max velocity in deg/s, amaxDeg: max acceleration in deg/s^2
void moveArmJointsTrapezoid(float targetShoulder, float targetElbow, float targetWrist, float vmaxDeg, float amaxDeg) {
  float dS = targetShoulder - currentShoulder;
  float dE = targetElbow - currentElbow;
  float dW = targetWrist - currentWrist;

  float absS = fabs(dS), absE = fabs(dE), absW = fabs(dW);
  float dMax = max(absS, max(absE, absW));
  if (dMax < 1e-3) return;

  // Trapezoid timing (synchronized on longest move)
  float tAccel = vmaxDeg / amaxDeg; // time to accel to vmax
  float dAccel = 0.5f * amaxDeg * tAccel * tAccel; // distance during accel
  float dCruise = dMax - 2.0f * dAccel;
  float tCruise = 0.0f;
  if (dCruise < 0.0f) {
    // Triangular profile: reduce peak velocity
    tAccel = sqrt(dMax / amaxDeg);
    tCruise = 0.0f;
  } else {
    tCruise = dCruise / vmaxDeg;
  }
  float totalTime = 2.0f * tAccel + tCruise;

  // Discretize at 10ms tick for smoother motion
  const float dt = 0.01f;
  int steps = max(1, (int)ceil(totalTime / dt));

  for (int i = 1; i <= steps; ++i) {
    float t = i * dt;
    if (t > totalTime) t = totalTime;

    // Scalar progress for the longest axis (0..dMax) using trapezoid
    float s;
    if (t <= tAccel) {
      s = 0.5f * amaxDeg * t * t; // accel
    } else if (t <= (tAccel + tCruise)) {
      float v = (dCruise < 0.0f) ? amaxDeg * tAccel : vmaxDeg;
      s = dAccel + v * (t - tAccel); // cruise
    } else {
      // Deceleration phase
      float tDec = t - (tAccel + tCruise);
      float vPeak = (dCruise < 0.0f) ? amaxDeg * tAccel : vmaxDeg;
      float dCruiseTotal = (dCruise < 0.0f) ? 0.0f : dCruise;
      s = dAccel + dCruiseTotal + vPeak * tDec - 0.5f * amaxDeg * tDec * tDec;
      if (s > dMax) s = dMax;
    }

    // Normalize progress 0..1
    float u = s / dMax;

    // Interpolate each joint proportionally to its own delta
    float sh = currentShoulder + dS * u;
    float el = currentElbow + dE * u;
    float wr = currentWrist + dW * u;

    shoulderServo.write(constrain(sh + CAL_SHOULDER, 0, 180));
    elbowServo.write(constrain(el + CAL_ELBOW, 0, 180));
    wristServo.write(constrain(wr + CAL_WRIST, 0, 180));

    delay((int)(dt * 1000));
  }

  // Final exact position
  shoulderServo.write(constrain(targetShoulder + CAL_SHOULDER, 0, 180));
  elbowServo.write(constrain(targetElbow + CAL_ELBOW, 0, 180));
  wristServo.write(constrain(targetWrist + CAL_WRIST, 0, 180));

  currentShoulder = targetShoulder;
  currentElbow = targetElbow;
  currentWrist = targetWrist;
}

void rotateBaseTrapezoid(float targetBase, float vmaxDeg, float amaxDeg) {
  float dB = targetBase - currentBase;
  float absB = fabs(dB);
  if (absB < 1e-3) return;

  float tAccel = vmaxDeg / amaxDeg;
  float dAccel = 0.5f * amaxDeg * tAccel * tAccel;
  float dCruise = absB - 2.0f * dAccel;
  float tCruise = 0.0f;
  if (dCruise < 0.0f) {
    tAccel = sqrt(absB / amaxDeg);
    tCruise = 0.0f;
  } else {
    tCruise = dCruise / vmaxDeg;
  }
  float totalTime = 2.0f * tAccel + tCruise;

  const float dt = 0.01f;
  int steps = max(1, (int)ceil(totalTime / dt));
  float sign = (dB >= 0) ? 1.0f : -1.0f;

  for (int i = 1; i <= steps; ++i) {
    float t = i * dt;
    if (t > totalTime) t = totalTime;
    float s;
    if (t <= tAccel) {
      s = 0.5f * amaxDeg * t * t;
    } else if (t <= (tAccel + tCruise)) {
      float v = (dCruise < 0.0f) ? amaxDeg * tAccel : vmaxDeg;
      s = dAccel + v * (t - tAccel);
    } else {
      // Deceleration phase
      float tDec = t - (tAccel + tCruise);
      float vPeak = (dCruise < 0.0f) ? amaxDeg * tAccel : vmaxDeg;
      float dCruiseTotal = (dCruise < 0.0f) ? 0.0f : dCruise;
      s = dAccel + dCruiseTotal + vPeak * tDec - 0.5f * amaxDeg * tDec * tDec;
      if (s > absB) s = absB;
    }
    float angle = currentBase + sign * s;
    baseServo.write(constrain(angle + CAL_BASE, 0, 180));
    delay((int)(dt * 1000));
  }

  baseServo.write(constrain(targetBase + CAL_BASE, 0, 180));
  currentBase = targetBase;
}

bool parseCylindricalInput(const String &input, float &r, float &theta, float &z) {
  int comma1 = input.indexOf(',');
  int comma2 = input.indexOf(',', comma1 + 1);
  if (comma1 <= 0 || comma2 <= comma1 + 1) {
    return false;
  }

  r = input.substring(0, comma1).toFloat();
  theta = input.substring(comma1 + 1, comma2).toFloat();
  z = input.substring(comma2 + 1).toFloat();
  return true;
}

// Inverse Kinematics: Calculate joint angles from cylindrical coordinates
// Input: r (radial distance), theta (base angle in degrees), z (height)
// Output: shoulder (shoulder angle), elbow (elbow angle), wrist (wrist angle)
void solveInverseKinematics(float r, float theta, float z, float &shoulder, float &elbow, float &wrist) {
  // Compute wrist center by subtracting the end-effector length along radial axis
  float px = r - WRIST_LENGTH;          // horizontal distance to wrist center
  float pz = z - BASE_HEIGHT;           // vertical distance from shoulder pivot

  // Link lengths
  const float L2 = SHOULDER_LENGTH;     // shoulder link
  const float L3 = ELBOW_LENGTH;        // elbow link

  // Distance from shoulder to wrist center
  float d = sqrt(px * px + pz * pz);

  // Reachability check and clamping
  float minReach = fabs(L2 - L3);
  float maxReach = L2 + L3;
  bool reachable = (d >= minReach && d <= maxReach);
  if (!reachable) {
    // Clamp d to the feasible range to avoid NaNs from acos
    d = constrain(d, minReach + 1e-3f, maxReach - 1e-3f);
  }

  // Law of cosines for elbow angle (elbow flexion)
  float cosElbow = (d*d - L2*L2 - L3*L3) / (2.0f * L2 * L3);
  cosElbow = constrain(cosElbow, -1.0f, 1.0f);
  float elbowRad = acos(cosElbow);

  // Shoulder angle using geometry: shoulder = atan2(pz, px) - acos((L2^2 + d^2 - L3^2)/(2 L2 d))
  float cosShoulderOffset = (L2*L2 + d*d - L3*L3) / (2.0f * L2 * d);
  cosShoulderOffset = constrain(cosShoulderOffset, -1.0f, 1.0f);
  float shoulderRad = atan2(pz, px) - acos(cosShoulderOffset);

  // Wrist angle to keep end-effector horizontal (0 orientation)
  float wristRad = -(shoulderRad + elbowRad);

  // Convert to degrees for servo targets
  shoulder = shoulderRad * (180.0f / PI);
  elbow    = elbowRad    * (180.0f / PI);
  wrist    = wristRad    * (180.0f / PI);

  // Debug output
  Serial.println("--- IK Calculation Details ---");
  Serial.print("Input: r="); Serial.print(r);
  Serial.print(" theta="); Serial.print(theta);
  Serial.print(" z="); Serial.println(z);
  Serial.println();
  Serial.print("Wrist center:");
  Serial.print("  px="); Serial.print(px);
  Serial.print("  pz="); Serial.print(pz);
  Serial.print("  d="); Serial.println(d);
  Serial.print("Reachable: "); Serial.println(reachable ? "yes" : "no (clamped)");
  Serial.println();
  Serial.println("Output angles:");
  Serial.print("  shoulder = "); Serial.print(shoulder); Serial.println("°");
  Serial.print("  elbow    = "); Serial.print(elbow); Serial.println("°");
  Serial.print("  wrist    = "); Serial.print(wrist); Serial.println("°");
  Serial.println("------------------------------");
}
