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
const int GRIP_CLOSE = 90;

// --- SERVO PINS ---
const int SERVO_BASE     = 3;
const int SERVO_SHOULDER = 5;
const int SERVO_ELBOW    = 6;
const int SERVO_WRIST    = 10;
const int SERVO_GRIPPER  = 9;

Servo baseServo, shoulderServo, elbowServo, wristServo, gripperServo;

// Current joint angles
float currentBase = 90, currentShoulder = 120, currentElbow = 90, currentWrist = 120;

// --- VELOCITY PROFILE SETTINGS ---
const float MAX_VELOCITY = 2.0;      // degrees per step (max speed)
const float ACCELERATION = 0.15;     // degrees per step^2 (acceleration rate)
const float DECELERATION = 0.15;     // degrees per step^2 (deceleration rate)

// Trajectory waypoint structure
struct Waypoint {
  float base;
  float shoulder;
  float elbow;
  float wrist;
  int speed;  // 1=slow, 2=normal, 3=fast
};

// Function prototypes
void moveArmJoints(float targetShoulder, float targetElbow, float targetWrist);
void moveArmJointsWithProfile(float targetShoulder, float targetElbow, float targetWrist, int speedProfile);
void rotateBase(float targetBase);
void rotateBaseWithProfile(float targetBase, int speedProfile);
void executeTrajectory(Waypoint waypoints[], int numWaypoints);
float trapezoidalProfile(float currentPos, float targetPos, float &velocity, int step, int totalSteps);
void solveInverseKinematics(float r, float theta, float z, float &shoulder, float &elbow, float &wrist);

void setup() {
  Serial.begin(9600);
  baseServo.attach(SERVO_BASE);
  shoulderServo.attach(SERVO_SHOULDER);
  elbowServo.attach(SERVO_ELBOW);
  wristServo.attach(SERVO_WRIST);
  gripperServo.attach(SERVO_GRIPPER);

  // Initialize Home
  gripperServo.write(GRIP_OPEN); // Open gripper initially
  delay(500);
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
      
      int comma1 = pick_input.indexOf(',');
      int comma2 = pick_input.indexOf(',', comma1 + 1);
      
      if (comma1 > 0 && comma2 > 0) {
        float pickR = pick_input.substring(0, comma1).toFloat();
        float pickTheta = pick_input.substring(comma1 + 1, comma2).toFloat();
        float pickZ = pick_input.substring(comma2 + 1).toFloat();
        
        Serial.print("\nPick Position: R="); Serial.print(pickR);
        Serial.print(", Theta="); Serial.print(pickTheta);
        Serial.print(", Z="); Serial.println(pickZ);
        
        // Calculate IK for pick position
        float pickShoulder, pickElbow, pickWrist;
        solveInverseKinematics(pickR, pickTheta, pickZ, pickShoulder, pickElbow, pickWrist);
        
        // Move to pick position with slow, precise motion
        Serial.println("Moving base...");
        rotateBaseWithProfile(pickTheta, 1); // Slow speed for precision
        delay(300);
        
        Serial.println("Moving arm to pick position...");
        moveArmJointsWithProfile(pickShoulder, pickElbow, pickWrist, 1); // Slow speed
        delay(300);
        
        // Grab the box
        Serial.println("Grabbing object...");
        gripperServo.write(GRIP_CLOSE); // Close gripper
        delay(1000);
        
        // Move back to initial position
        Serial.println("\n--- Step 2: Lifting and returning to initial ---");
        moveArmJointsWithProfile(120, 90, 120, 2); // Normal speed
        delay(300);
        rotateBaseWithProfile(90, 2); // Normal speed
        delay(300);
        
        // Ask for release position
        Serial.println("\n--- Step 3: Enter Release Position (Cylindrical Coordinates) ---");
        Serial.println("Format: R,Theta,Z (e.g., 300,120,50)");
        
        // Wait for input
        while (Serial.available() == 0) {
          delay(10);
        }
        
        String release_input = Serial.readStringUntil('\n');
        release_input.trim();
        
        comma1 = release_input.indexOf(',');
        comma2 = release_input.indexOf(',', comma1 + 1);
        
        if (comma1 > 0 && comma2 > 0) {
          float releaseR = release_input.substring(0, comma1).toFloat();
          float releaseTheta = release_input.substring(comma1 + 1, comma2).toFloat();
          float releaseZ = release_input.substring(comma2 + 1).toFloat();
          
          Serial.print("\nRelease Position: R="); Serial.print(releaseR);
          Serial.print(", Theta="); Serial.print(releaseTheta);
          Serial.print(", Z="); Serial.println(releaseZ);
          
          // Calculate IK for release position
          float releaseShoulder, releaseElbow, releaseWrist;
          solveInverseKinematics(releaseR, releaseTheta, releaseZ, releaseShoulder, releaseElbow, releaseWrist);
          
          // Move to release position with normal speed
          Serial.println("Moving base to release position...");
          rotateBaseWithProfile(releaseTheta, 2); // Normal speed
          delay(300);
          
          Serial.println("Moving arm to release position...");
          moveArmJointsWithProfile(releaseShoulder, releaseElbow, releaseWrist, 1); // Slow for precision
          delay(300);
          
          // Release the box
          Serial.println("Releasing object...");
          gripperServo.write(GRIP_OPEN); // Open gripper
          delay(1000);
          
          // Return to home with fast speed
          Serial.println("\n--- Step 4: Returning to home ---");
          moveArmJointsWithProfile(90, 90, 90, 3); // Fast speed
          delay(300);
          rotateBaseWithProfile(90, 3); // Fast speed
          delay(300);
          
          Serial.println("\n=== TASK 1 COMPLETE ===\n");
        } else {
          Serial.println("Invalid format! Task aborted.");
        }
      } else {
        Serial.println("Invalid format! Task aborted.");
      }
      
    } else if (command == 'H') {
      // Home position
      Serial.println("\nReturning to home position...");
      rotateBase(90);
      moveArmJoints(90, 90, 90);
      gripperServo.write(GRIP_OPEN); // Open gripper
      Serial.println("Home position reached!");
      
    } else {
      Serial.println("Unknown command!");
      Serial.println("Available commands:");
      Serial.println("  1 - Execute Task 1 (Pick and Place)");
      Serial.println("  H - Home position");
    }
  }
}

// Smooth movement for Base only (legacy - uses default profile)
void rotateBase(float targetBase) {
  rotateBaseWithProfile(targetBase, 2); // Use normal speed profile
}

// Base rotation with velocity profile
void rotateBaseWithProfile(float targetBase, int speedProfile) {
  float distance = abs(targetBase - currentBase);
  if (distance < 0.5) return; // Skip tiny movements
  
  int totalSteps = (int)(distance / 0.5) + 20; // Dynamic step calculation
  int stepDelay = (speedProfile == 1) ? 60 : (speedProfile == 3) ? 30 : 45;
  
  float velocity = 0.0;
  float position = currentBase;
  
  for (int i = 0; i < totalSteps; i++) {
    position = trapezoidalProfile(position, targetBase, velocity, i, totalSteps);
    baseServo.write(constrain(position + CAL_BASE, 0, 180));
    delay(stepDelay);
    
    // Check if reached target
    if (abs(position - targetBase) < 0.1) break;
  }
  
  // Ensure final position is exact
  baseServo.write(constrain(targetBase + CAL_BASE, 0, 180));
  currentBase = targetBase;
}

// Smooth movement for Shoulder, Elbow, and Wrist (legacy - uses default profile)
void moveArmJoints(float targetShoulder, float targetElbow, float targetWrist) {
  moveArmJointsWithProfile(targetShoulder, targetElbow, targetWrist, 2); // Normal speed
}

// Arm joints movement with velocity profile and coordinated motion
void moveArmJointsWithProfile(float targetShoulder, float targetElbow, float targetWrist, int speedProfile) {
  // Calculate distances for each joint
  float shoulderDist = abs(targetShoulder - currentShoulder);
  float elbowDist = abs(targetElbow - currentElbow);
  float wristDist = abs(targetWrist - currentWrist);
  
  // Find maximum distance to coordinate motion
  float maxDist = max(shoulderDist, max(elbowDist, wristDist));
  if (maxDist < 0.5) return; // Skip tiny movements
  
  int totalSteps = (int)(maxDist / 0.5) + 20; // Dynamic step calculation
  int stepDelay = (speedProfile == 1) ? 60 : (speedProfile == 3) ? 30 : 45;
  
  // Individual velocities for coordinated motion
  float shoulderVel = 0.0, elbowVel = 0.0, wristVel = 0.0;
  float shoulderPos = currentShoulder;
  float elbowPos = currentElbow;
  float wristPos = currentWrist;
  
  for (int i = 0; i < totalSteps; i++) {
    // Update positions with trapezoidal velocity profile
    shoulderPos = trapezoidalProfile(shoulderPos, targetShoulder, shoulderVel, i, totalSteps);
    elbowPos = trapezoidalProfile(elbowPos, targetElbow, elbowVel, i, totalSteps);
    wristPos = trapezoidalProfile(wristPos, targetWrist, wristVel, i, totalSteps);
    
    // Write to servos simultaneously
    shoulderServo.write(constrain(shoulderPos + CAL_SHOULDER, 0, 180));
    elbowServo.write(constrain(elbowPos + CAL_ELBOW, 0, 180));
    wristServo.write(constrain(wristPos + CAL_WRIST, 0, 180));
    
    delay(stepDelay);
    
    // Check if all joints reached target
    if (abs(shoulderPos - targetShoulder) < 0.1 && 
        abs(elbowPos - targetElbow) < 0.1 && 
        abs(wristPos - targetWrist) < 0.1) break;
  }
  
  // Ensure final positions are exact
  shoulderServo.write(constrain(targetShoulder + CAL_SHOULDER, 0, 180));
  elbowServo.write(constrain(targetElbow + CAL_ELBOW, 0, 180));
  wristServo.write(constrain(targetWrist + CAL_WRIST, 0, 180));

  // Update global current positions
  currentShoulder = targetShoulder;
  currentElbow = targetElbow;
  currentWrist = targetWrist;
}

// Trapezoidal velocity profile calculation
// Phase 1: Acceleration - velocity increases from 0 to MAX_VELOCITY
// Phase 2: Constant velocity - maintains MAX_VELOCITY
// Phase 3: Deceleration - velocity decreases from MAX_VELOCITY to 0
float trapezoidalProfile(float currentPos, float targetPos, float &velocity, int step, int totalSteps) {
  float totalDistance = targetPos - currentPos;
  float remainingDist = abs(totalDistance);
  
  if (remainingDist < 0.1) {
    velocity = 0;
    return targetPos; // Already at target
  }
  
  int direction = (totalDistance > 0) ? 1 : -1;
  
  // Define the three phases of trapezoidal profile
  // Phase durations: 30% acceleration, 40% constant, 30% deceleration
  int accelSteps = totalSteps * 0.3;
  int constantSteps = totalSteps * 0.4;
  int decelSteps = totalSteps - accelSteps - constantSteps;
  
  // PHASE 1: ACCELERATION (0 to accelSteps)
  if (step < accelSteps) {
    // Gradually increase velocity using quadratic ramp
    float accelProgress = (float)step / (float)accelSteps;
    velocity = (MAX_VELOCITY * accelProgress) * direction;
  }
  // PHASE 2: CONSTANT VELOCITY (accelSteps to accelSteps+constantSteps)
  else if (step < (accelSteps + constantSteps)) {
    // Maintain maximum velocity
    velocity = MAX_VELOCITY * direction;
  }
  // PHASE 3: DECELERATION (last decelSteps)
  else {
    // Gradually decrease velocity using quadratic ramp
    int decelStep = step - (accelSteps + constantSteps);
    float decelProgress = 1.0 - ((float)decelStep / (float)decelSteps);
    velocity = (MAX_VELOCITY * decelProgress) * direction;
    
    // Ensure minimum velocity to prevent stalling
    if (abs(velocity) < 0.15) velocity = 0.15 * direction;
  }
  
  // Calculate next position based on current velocity
  float nextPos = currentPos + velocity;
  
  // Prevent overshoot - clamp to target position
  if ((direction > 0 && nextPos > targetPos) || (direction < 0 && nextPos < targetPos)) {
    nextPos = targetPos;
    velocity = 0;
  }
  
  return nextPos;
}

// Execute a trajectory with multiple waypoints
void executeTrajectory(Waypoint waypoints[], int numWaypoints) {
  Serial.println("\n=== Executing Trajectory ===");
  Serial.print("Waypoints: "); Serial.println(numWaypoints);
  
  for (int i = 0; i < numWaypoints; i++) {
    Serial.print("\nWaypoint "); Serial.print(i + 1); Serial.print("/"); Serial.println(numWaypoints);
    
    // Move base
    if (abs(waypoints[i].base - currentBase) > 1.0) {
      Serial.println("  Rotating base...");
      rotateBaseWithProfile(waypoints[i].base, waypoints[i].speed);
    }
    
    // Move arm joints
    Serial.println("  Moving arm...");
    moveArmJointsWithProfile(waypoints[i].shoulder, waypoints[i].elbow, waypoints[i].wrist, waypoints[i].speed);
    
    delay(200); // Brief pause at each waypoint
  }
  
  Serial.println("\n=== Trajectory Complete ===");
}

// Inverse Kinematics: Calculate joint angles from cylindrical coordinates
// Input: r (radial distance), theta (base angle in degrees), z (height)
// Output: shoulder (shoulder angle), elbow (elbow angle), wrist (wrist angle)
void solveInverseKinematics(float r, float theta, float z, float &shoulder, float &elbow, float &wrist) {
  float horizontalReach = r - WRIST_LENGTH; // Adjust for gripper length
  float verticalDiff = BASE_HEIGHT - z; // Adjust for base height
  float elbowLink = ELBOW_LENGTH; // Elbow link length
  float shoulderLink = SHOULDER_LENGTH; // Shoulder link length
  
  // Calculate intermediate value K using the formula: K = (a² + b² + d² - c²) / 2
  float K = (horizontalReach*horizontalReach + elbowLink*elbowLink + verticalDiff*verticalDiff - shoulderLink*shoulderLink) / 2.0;
  
  // Calculate angle Y = arcsin(K / b*√(a² + d²)) - arctan(d/a)
  float sqrtTerm = sqrt(horizontalReach*horizontalReach + verticalDiff*verticalDiff);
  float arcsinComponent = asin(K / (elbowLink * sqrtTerm));
  float arctanComponent = atan2(verticalDiff, horizontalReach);
  
  float angleY = arcsinComponent - arctanComponent; // Y in radians
  
  // Calculate angle X = atan2(b*cos(Y) - d, a - b*sin(Y))
  // This gives us shoulder angle
  float angleX = atan2(elbowLink * cos(angleY) - verticalDiff, horizontalReach - elbowLink * sin(angleY));
  shoulder = angleX * (180.0 / PI); // Convert to degrees
  
  // Calculate elbow angle (angleY converted to degrees)
  angleY = angleY * (180.0 / PI);
  elbow = 90 + shoulder - angleY;
  
  // Calculate wrist angle to keep gripper horizontal
  wrist = angleY;
  
  // Debug output
  Serial.println("--- IK Calculation Details ---");
  Serial.print("Input: r="); Serial.print(r);
  Serial.print(" theta="); Serial.print(theta);
  Serial.print(" z="); Serial.println(z);
  Serial.println();
  Serial.print("Intermediate values:");
  Serial.print("  horizontalReach="); Serial.print(horizontalReach);
  Serial.print("  verticalDiff="); Serial.print(verticalDiff);
  Serial.print("  K="); Serial.println(K);
  Serial.println();
  Serial.println("Output angles:");
  Serial.print("  angleY = "); Serial.print(angleY); Serial.println("°");
  Serial.print("  shoulder = "); Serial.print(shoulder); Serial.println("° (Shoulder)");
  Serial.print("  elbow    = "); Serial.print(elbow); Serial.println("° (Elbow)");
  Serial.print("  wrist    = "); Serial.print(wrist); Serial.println("° (Wrist)");
  Serial.println("------------------------------");
}