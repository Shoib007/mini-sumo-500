#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>
#include <ArduinoJson.h>

// PWM frequency and resolution for motor control
#define PWM_FREQ 5000
#define PWM_RES 8

bool debug = true;           // Set to true for debugging
#define TURN_SPEED 60        // Speed for turning
#define SEARCH_SPEED 30      // Speed for searching
#define TURN_DELAY 100       // Delay for turning in milliseconds
#define BACK_SPEED 180       // Speed for moving backward
int SEARCH_RANGE = 800;     // Range to search for opponent in mm
int turnDirection = 0;       // 0: left, 1: right
int LEFT_MOTOR_SPEED = 255;  // Max speed 255
int RIGHT_MOTOR_SPEED = 255; // Max speed 255
bool isRushing = true;
unsigned long rushLimit = 500; // Time limit for rushing (ms)
bool isRunning = false;         // Set to false to stop the robot

// TB6612 motor driver pins
int AIN1 = 14;  // GPIO5
int AIN2 = 15; // GPIO14
int PWMA = 16; // TX2 Pin
// STBY is directly connected to VCC (3.3V) to always enable the motor driver
int BIN1 = 12; // GPIO33
int BIN2 = 27; // GPIO25
int PWMB = 17; // RX2 Pin

// IR sensor pin
int IR_FRONT = 33; // Front IR GPIO33 (FR)
int IR_BACK = 34; // Back IR GPIO34
int FIR_val;
int BIR_val;

// RF Remote pins
#define RF_ON_PIN 4        // Pin for RF remote control (same as IR remote pin for simplicity)
#define RF_OFF_PIN 25      // Pin for RF remote control (not used in this code, but can be added for future functionality)
#define ROBOT_STATUS_LED 5 // LED to indicate robot status (on/off)

// VL53L0X Pins
#define VL53L0X_SDA 21
#define VL53L0X_SCL 22
#define VL53L0X_XSHUT1 19 // For Left ToF sensor
#define VL53L0X_XSHUT2 13 // For Front Left ToF sensor
#define VL53L0X_XSHUT4 26 // For Front Right ToF sensor
#define VL53L0X_XSHUT3 18 // For Right ToF sensor

VL53L0X FLToF;
VL53L0X FRToF;
VL53L0X LToF;
VL53L0X RToF;

unsigned long lastIRCheckTime = 0;
const int IR_CHECK_INTERVAL = 5;     // Check IR sensors every 5ms (200Hz)
int edgeAvoidanceSpeed = BACK_SPEED; // Default edge avoidance speed
int edgeAvoidanceTime = 400;         // Increased avoidance time (ms)


// Non-blocking timing variables
unsigned long lastEdgeAvoidTime = 0;
unsigned long lastTurnTime = 0;
bool isAvoidingEdge = false;



struct ToFResult
{
  bool inRange;    // True if any sensor is in range
  bool FL_inRange; // True if front left sensor is in range
  bool FR_inRange; // True if front right sensor is in range
  bool L_inRange;  // True if left sensor is in range
  bool R_inRange;  // True if right sensor is in range

  uint16_t FL; // Distance from front left sensor
  uint16_t FR; // Distance from front right sensor
  uint16_t L;  // Distance from left sensor
  uint16_t R;  // Distance from right sensor
};


ToFResult tof;


// Initialize ToF sensors
void initSensor(VL53L0X &sensor, uint8_t address, int xshutPin)
{
  // Assumes other XSHUTs are held LOW before calling this function.
  digitalWrite(xshutPin, HIGH); // bring this sensor out of reset
  delay(50);                    // allow boot
  Serial.print("Initializing sensor at xshut pin ");
  Serial.println(xshutPin);

  // Attempt init with a timeout to avoid blocking forever
  unsigned long start = millis();
  bool ok = false;
  while (millis() - start < 1000)
  { // 1 second timeout
    if (sensor.init())
    { // many VL53L0X libs return bool; if yours doesn't, this still calls init once
      ok = true;
      break;
    }
    delay(50);
  }

  if (!ok)
  {
    Serial.print("ERROR: sensor.init() timed out at xshut pin ");
    Serial.println(xshutPin);
    return;
  }

  Serial.print("Initialized Sensor at xshut pin ");
  Serial.println(xshutPin);
  sensor.setAddress(address);
  sensor.startContinuous();
  delay(20); // allow continuous mode to start
}



ToFResult checkToFSensors(uint16_t rangeLimit)
{
  ToFResult result;

  result.FL = FLToF.readRangeContinuousMillimeters();
  result.FR = FRToF.readRangeContinuousMillimeters();
  result.L = LToF.readRangeContinuousMillimeters();
  result.R = RToF.readRangeContinuousMillimeters();

  result.FL_inRange = result.FL <= rangeLimit;
  result.FR_inRange = result.FR <= rangeLimit;
  result.L_inRange = result.L <= rangeLimit;
  result.R_inRange = result.R <= rangeLimit;

  result.inRange = (result.FL_inRange || result.FR_inRange || result.L_inRange || result.R_inRange);
  delay(10); // Small delay to prevent overwhelming the sensors, can be adjusted based on performance needs
  return result;
}



// Function for Motor A
void motorA(int speed) {
  if (speed > 0)
  {
    digitalWrite(AIN1, 1);
    digitalWrite(AIN2, 0);
    ledcWrite(PWMA, speed);
  }
  else if (speed < 0)
  {
    digitalWrite(AIN1, 0);
    digitalWrite(AIN2, 1);
    ledcWrite(PWMA, -speed);
  }
  else
  {
    digitalWrite(AIN1, 0);
    digitalWrite(AIN2, 0);
    ledcWrite(PWMA, 0);
  }
}



// Function for Motor B
void motorB(int speed) {
  if (speed > 0)
  {
    digitalWrite(BIN1, 0);
    digitalWrite(BIN2, 1);
    ledcWrite(PWMB, speed);
  }
  else if (speed < 0)
  {
    digitalWrite(BIN1, 1);
    digitalWrite(BIN2, 0);
    ledcWrite(PWMB, -speed);
  }
  else
  {
    digitalWrite(BIN1, 0);
    digitalWrite(BIN2, 0);
    ledcWrite(PWMB, 0);
  }
}



// Motor Control Function
void motorControl(int leftMotorSpeed, int rightMotorSpeed) {
  motorA(rightMotorSpeed);
  motorB(leftMotorSpeed);
}



void attackTarget(const ToFResult &tof)
{
  if (tof.FL_inRange || tof.FR_inRange)
  {
    motorControl(LEFT_MOTOR_SPEED, RIGHT_MOTOR_SPEED);
  }
  else if (tof.L_inRange && tof.R_inRange)
  {
    // opponent centered — go straight
    motorControl(LEFT_MOTOR_SPEED, RIGHT_MOTOR_SPEED);
    Serial.println("Attacking target - centered");
  }
  else if (tof.L_inRange)
  {
    if(tof.L <= 85) {
      motorControl(-255, 255);
    }else {
      // opponent on left: turn in place left to reacquire
      turnDirection = 0;
      motorControl(-TURN_SPEED, TURN_SPEED);
      Serial.println("Attacking target - turning left");
    }
  }
  else if (tof.R_inRange)
  {
    if (tof.R <= 60){
      motorControl(255,-255);
    }else{
    // opponent on right: turn in place right to reacquire
    turnDirection = 1;
    motorControl(TURN_SPEED, -TURN_SPEED);
    Serial.println("Attacking target - turning right");
    }
  }
}



// function to avoid the edges
void avoidEdge() {
  // Fast IR sampling - check IR sensors more frequently than other sensors
  if (millis() - lastIRCheckTime < IR_CHECK_INTERVAL && !isAvoidingEdge)
  {
    return; // Skip if we checked recently and aren't in avoidance mode
  }
  lastIRCheckTime = millis();

  // Read all IR sensors
  FIR_val = digitalRead(IR_FRONT);
  BIR_val = digitalRead(IR_BACK);

  // Record previous state for transition detection
  bool wasAvoiding = isAvoidingEdge;

  // Edge avoidance in progress
  if (isAvoidingEdge)
  {
    // Use dynamic timing based on severity
    unsigned long avoidanceTime = (FIR_val == LOW) ? edgeAvoidanceTime * 1.5 : edgeAvoidanceTime;

    if (millis() - lastEdgeAvoidTime >= avoidanceTime)
    {
      isAvoidingEdge = false;
      motorControl(0, 0); // Brief stop before next action

      // Always turn toward center after edge avoidance
      // If front sensors detected edge, pick opposite of last turn direction
      if (FIR_val == LOW )
      {
        turnDirection = !turnDirection; // Switch directions
      }
    }

    // Continue checking sensors during avoidance for adaptive response
    if (FIR_val == LOW)
    {
      // Still on/near edge during avoidance - extend the avoidance time
      lastEdgeAvoidTime = millis() - (avoidanceTime / 2); // Reset halfway through
    }
    return; // Continue current avoidance maneuver
  }

  // All sensors on black (safe)
  if (FIR_val == HIGH && BIR_val == HIGH) {
    return;
  }

  // Start edge avoidance maneuver
  isAvoidingEdge = true;
  lastEdgeAvoidTime = millis();

  // Edge detection with dynamic speed - more aggressive reversal when more sensors detect edge
  int reversePower = BACK_SPEED;
  if (FIR_val == LOW) {
    // front sensor is on white - critical situation!
    reversePower = BACK_SPEED + 50; // More aggressive backup
    motorControl(-reversePower, -reversePower);
    if (debug)
      Serial.println("CRITICAL: Both front sensors detect edge!");
    return;
  }

  // Back sensor on white
  if (BIR_val == LOW)
  {
    // If back sensor is on white and front sensors are on black, move forward
    if (FIR_val == HIGH)
    {
      motorControl(LEFT_MOTOR_SPEED, RIGHT_MOTOR_SPEED);
      if (debug)
        Serial.println("Edge detected on BACK only - moving forward");
    }
    else
    {
      // Some front sensor also detects white - emergency stop and reverse direction
      motorControl(-reversePower, -reversePower);
      if (debug)
        Serial.println("Edge detected on BACK and FRONT - emergency reverse");
    }
    return;
  }
}



void searchOpponent() {
  // Rotate in place to search for opponent
  if (turnDirection == 0)
  {
    // Turn left
    motorControl(-TURN_SPEED, TURN_SPEED);
  }
  else
  {
    // Turn right
    motorControl(TURN_SPEED, -TURN_SPEED);
  }
}



void setup() {
  Serial.begin(115200);

  Wire.begin(VL53L0X_SDA, VL53L0X_SCL); // Initialize I2C for VL53L0X sensors
  Wire.setClock(100000);                // Reduce to 100kHz for better noise immunity with thin traces

  // set motor driver pins as output
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);

  // set IR sensor pins as input
  pinMode(IR_FRONT, INPUT);
  pinMode(IR_BACK, INPUT);

  // RF remote pins (same as IR for simplicity)
  pinMode(RF_ON_PIN, INPUT_PULLDOWN);
  pinMode(RF_OFF_PIN, INPUT_PULLDOWN);
  // Robot status LED pin
  pinMode(ROBOT_STATUS_LED, OUTPUT);

  // --- Ensure all VL53L0X XSHUT lines are held LOW first (reset all sensors) ---
  pinMode(VL53L0X_XSHUT1, OUTPUT);
  pinMode(VL53L0X_XSHUT2, OUTPUT);
  pinMode(VL53L0X_XSHUT4, OUTPUT);
  pinMode(VL53L0X_XSHUT3, OUTPUT);

  digitalWrite(VL53L0X_XSHUT1, LOW);
  digitalWrite(VL53L0X_XSHUT2, LOW);
  digitalWrite(VL53L0X_XSHUT4, LOW);
  digitalWrite(VL53L0X_XSHUT3, LOW);
  delay(20); // all sensors in reset

  // Initialize each sensor
  initSensor(LToF, 0x31, VL53L0X_XSHUT1);
  initSensor(FLToF, 0x30, VL53L0X_XSHUT2);
  initSensor(RToF, 0x33, VL53L0X_XSHUT3);
  initSensor(FRToF, 0x34, VL53L0X_XSHUT4);
  delay(100); // Allow sensors to stabilize

  ledcAttachChannel(PWMA, PWM_FREQ, PWM_RES, 0);
  ledcAttachChannel(PWMB, PWM_FREQ, PWM_RES, 1);

  delay(100); // wait for motor driver to initialize

  motorControl(0, 0); // stop motors initially

  delay(1000); // wait for a second
}



void loop() {

  if (digitalRead(RF_ON_PIN) == HIGH)
    isRunning = true; // Start the robot if RF ON signal is received
  if (digitalRead(RF_OFF_PIN) == HIGH)
    isRunning = false;                                    // Stop the robot if RF OFF signal is received
  digitalWrite(ROBOT_STATUS_LED, isRunning ? HIGH : LOW); // Update status LED based on running state

  if (!isRunning) {
    motorControl(0, 0); // Stop the motors
    return;             // Exit the loop if robot is not running
  }

  static unsigned long startRushing = millis();

  // PRIORITY 1: Edge avoidance (always check first)
  avoidEdge();

  // If we're avoiding edge, don't do anything else
  if (isAvoidingEdge)
  {
    return;
  }

  // PRIORITY 2: Attack or search (only if not avoiding edge)
  tof = checkToFSensors(SEARCH_RANGE);

  if (tof.inRange) {
    // Check edge sensors one more time before aggressive attack moves
    // This double-check helps prevent missing the edge when chasing opponents
    FIR_val = digitalRead(IR_FRONT);
    if (FIR_val == LOW ) {
      avoidEdge(); // Re-run edge avoidance if we detect an edge
      return;
    }

    attackTarget(tof); // Only attack if edge is clear
  }
  else {
    // rush for 500ms using millis() and make rush = false
    // use rushLimit variable
    // this should be asyncronous so that it does'nt block other function
    if (isRushing)
    {
      if (millis() - startRushing < rushLimit)
      {
        motorControl(LEFT_MOTOR_SPEED, RIGHT_MOTOR_SPEED);
      }
      else
      {
        isRushing = false; // Stop rushing after the limit
      }
    }
    else
    {
      searchOpponent();
    }
  }
}



// Motor test function for debugging

// void loop() {
//   motorControl(255, 255);
//   delay(1000);
// }



// Test loop to verify ToF sensor readings

// void loop() {
//   // test Tof sensors by printing values to serial
//   tof = checkToFSensors(100); // Check with a range limit of 100mm
//   Serial.printf("FL: %d mm, \tFR: %d mm, \tL: %d mm, \tR: %d mm", tof.FL, tof.FR, tof.L, tof.R);
//   Serial.println();
//   delay(200); // Print everfry 200ms
// }


// Test the RF Remote functionality
// void loop() {
//   Serial.println("Waiting for RF remote input...");
//   Serial.printf("RF_ON_PIN state: %d, RF_OFF_PIN state: %d\n", digitalRead(RF_ON_PIN), digitalRead(RF_OFF_PIN));
//   Serial.println();
// }

