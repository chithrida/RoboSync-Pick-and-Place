
#include <Arduino.h>
#include <Servo.h>

// =====================================
// ROBOSYNC - STM32 NUCLEO C031C6
// =====================================

// Pin configuration
#define SENSOR_PIN D2
#define ESTOP_PIN  D3
#define ACK_PIN    D4
#define JAM_PIN    D5
#define SERVO_PIN  D12

// Motor definitions
#define CONVEYOR 0
#define X_AXIS   1
#define Y_AXIS   2

const uint8_t STEP_PIN[3] = {D6, D8, D10};
const uint8_t DIR_PIN[3]  = {D7, D9, D11};

// Movement settings
const long CONV_STEPS = 1500;
const long PICK_X = 800;
const long DEST_X = 3000;
const long Y_DOWN = 600;

// Servo angles
const int GRIP_OPEN = 90;
const int GRIP_CLOSED = 30;

// Motor speed
const unsigned int STEP_DELAY_US = 1000;

// Fault definitions
enum Fault {
  NO_FAULT,
  EMERGENCY_STOP,
  MOTOR_TIMEOUT,
  SERVO_INTERLOCK
};

volatile Fault faultCode = NO_FAULT;
volatile bool faultLatched = false;

// Position tracking
long position[3] = {0, 0, 0};

// Servo
Servo grip;

// Object event queue
const byte QUEUE_SIZE = 8;
volatile unsigned long eventQueue[QUEUE_SIZE];
volatile byte queueHead = 0;
volatile byte queueTail = 0;
volatile unsigned long droppedEvents = 0;

// Statistics
unsigned long transferCount = 0;
unsigned long lastSupervisor = 0;

// =====================================
// SENSOR INTERRUPT
// =====================================

void sensorISR() {

  static unsigned long lastEvent = 0;

  unsigned long now = micros();

  if (now - lastEvent < 200000UL)
    return;

  lastEvent = now;

  byte next = (queueHead + 1) % QUEUE_SIZE;

  if (next == queueTail) {
    droppedEvents++;
    return;
  }

  eventQueue[queueHead] = now;
  queueHead = next;
}

// =====================================
// EMERGENCY STOP INTERRUPT
// =====================================

void emergencyISR() {

  faultCode = EMERGENCY_STOP;
  faultLatched = true;
}

// =====================================
// FAULT FUNCTION
// =====================================

void raiseFault(Fault f) {

  faultCode = f;
  faultLatched = true;
}

// =====================================
// SUPERVISOR
// =====================================

void supervisor() {

  if (millis() - lastSupervisor < 2000)
    return;

  lastSupervisor = millis();

  byte depth = (queueHead + QUEUE_SIZE - queueTail)
               % QUEUE_SIZE;

  Serial.print("[SUP] Queue: ");
  Serial.print(depth);

  Serial.print(" Dropped: ");
  Serial.println(droppedEvents);
}

// =====================================
// STEPPER MOTOR MOVEMENT
// =====================================

bool moveMotor(byte motor, long target,
               unsigned long timeoutMs) {

  digitalWrite(DIR_PIN[motor],
               target > position[motor] ? HIGH : LOW);

  unsigned long startTime = millis();

  while (position[motor] != target) {

    if (faultLatched)
      return false;

    if (motor == X_AXIS &&
        digitalRead(JAM_PIN) == LOW) {

      // Simulated X-axis jam
      delayMicroseconds(STEP_DELAY_US);
      supervisor();

    } else {

      digitalWrite(STEP_PIN[motor], HIGH);
      delayMicroseconds(5);
      digitalWrite(STEP_PIN[motor], LOW);

      if (target > position[motor])
        position[motor]++;
      else
        position[motor]--;
    }

    if (millis() - startTime > timeoutMs) {

      raiseFault(MOTOR_TIMEOUT);
      return false;
    }

    supervisor();
  }

  return true;
}

// =====================================
// SERVO INTERLOCK
// =====================================

bool servoMove(int angle, long x, long y) {

  if (position[X_AXIS] != x ||
      position[Y_AXIS] != y) {

    raiseFault(SERVO_INTERLOCK);
    return false;
  }

  if (faultLatched)
    return false;

  grip.write(angle);

  unsigned long start = millis();

  while (millis() - start < 300) {

    if (faultLatched)
      return false;

    delay(5);
  }

  return true;
}

// =====================================
// PICK AND PLACE SEQUENCE
// =====================================

bool runCycle() {

  Serial.println("Starting pick and place cycle");

  // Step 1: Conveyor movement
  Serial.println("Conveyor moving");

  if (!moveMotor(CONVEYOR,
      position[CONVEYOR] + CONV_STEPS, 10000))
    return false;

  // Step 2: Move X axis to pickup
  Serial.println("Moving X axis to pickup");

  if (!moveMotor(X_AXIS, PICK_X, 10000))
    return false;

  // Step 3: Move Y axis down
  Serial.println("Moving Y axis down");

  if (!moveMotor(Y_AXIS, Y_DOWN, 10000))
    return false;

  // Step 4: Close gripper
  Serial.println("Gripper closing");

  if (!servoMove(GRIP_CLOSED, PICK_X, Y_DOWN))
    return false;

  // Step 5: Lift object
  Serial.println("Lifting object");

  if (!moveMotor(Y_AXIS, 0, 10000))
    return false;

  // Step 6: Move to destination
  Serial.println("Moving to destination");

  if (!moveMotor(X_AXIS, DEST_X, 10000))
    return false;

  // Step 7: Lower object
  if (!moveMotor(Y_AXIS, Y_DOWN, 10000))
    return false;

  // Step 8: Open gripper
  Serial.println("Releasing object");

  if (!servoMove(GRIP_OPEN, DEST_X, Y_DOWN))
    return false;

  // Step 9: Lift gripper
  if (!moveMotor(Y_AXIS, 0, 10000))
    return false;

  // Step 10: Return home
  Serial.println("Returning home");

  if (!moveMotor(X_AXIS, 0, 10000))
    return false;

  Serial.println("Pick and place completed");

  return true;
}

// =====================================
// FAULT RECOVERY
// =====================================

void safeState() {

  // Stop all motors by setting their targets
  Serial.print("FAULT DETECTED: ");
  Serial.println((int)faultCode);

  Serial.println("Waiting for ACK button");

  digitalWrite(LED_BUILTIN, HIGH);

  while (digitalRead(ACK_PIN) == HIGH) {

    delay(100);

    if (digitalRead(LED_BUILTIN) == HIGH)
      digitalWrite(LED_BUILTIN, LOW);
    else
      digitalWrite(LED_BUILTIN, HIGH);
  }

  delay(50);

  // Clear pending events
  noInterrupts();
  queueTail = queueHead;
  interrupts();

  // Reset fault
  faultLatched = false;
  faultCode = NO_FAULT;

  digitalWrite(LED_BUILTIN, LOW);

  // Return to home position
  bool ok = moveMotor(Y_AXIS, 0, 10000)
         && moveMotor(X_AXIS, 0, 10000);

  grip.write(GRIP_OPEN);

  if (ok)
    Serial.println("Recovered, back to IDLE");
  else {
    Serial.println("Recovery failed");
    raiseFault(MOTOR_TIMEOUT);
  }
}

// =====================================
// SETUP
// =====================================

void setup() {

  Serial.begin(115200);

  delay(1000);

  Serial.println();
  Serial.println("================================");
  Serial.println(" ROBOSYNC PICK AND PLACE SYSTEM");
  Serial.println(" STM32 NUCLEO C031C6");
  Serial.println("================================");

  pinMode(LED_BUILTIN, OUTPUT);

  // Motor pins
  for (int i = 0; i < 3; i++) {

    pinMode(STEP_PIN[i], OUTPUT);
    pinMode(DIR_PIN[i], OUTPUT);

    digitalWrite(STEP_PIN[i], LOW);
    digitalWrite(DIR_PIN[i], LOW);
  }

  // Input pins
  pinMode(SENSOR_PIN, INPUT_PULLUP);
  pinMode(ESTOP_PIN, INPUT_PULLUP);
  pinMode(ACK_PIN, INPUT_PULLUP);
  pinMode(JAM_PIN, INPUT_PULLUP);

  // Servo initialization
  grip.attach(SERVO_PIN);
  grip.write(GRIP_OPEN);

  // Interrupts
  attachInterrupt(
    digitalPinToInterrupt(SENSOR_PIN),
    sensorISR,
    FALLING
  );

  attachInterrupt(
    digitalPinToInterrupt(ESTOP_PIN),
    emergencyISR,
    FALLING
  );

  Serial.println("All components initialized");
  Serial.println("Servo gripper opened");
  Serial.println("RoboSync ready");
  Serial.println("Press SENSOR button to start");
}

// =====================================
// MAIN LOOP
// =====================================

void loop() {

  // Check fault
  if (faultLatched) {

    safeState();
    return;
  }

  // No pending object
  if (queueTail == queueHead) {

    supervisor();
    delay(5);
    return;
  }

  // Read next event
  unsigned long eventTime = eventQueue[queueTail];

  queueTail = (queueTail + 1) % QUEUE_SIZE;

  unsigned long startTime = micros();

  Serial.print("Object detected. Latency: ");

  Serial.print(startTime - eventTime);

  Serial.println(" us");

  // Execute cycle
  if (!runCycle())
    return;

  if (faultLatched)
    return;

  unsigned long cycleTime =
      (micros() - startTime) / 1000;

  transferCount++;

  Serial.println("-----------------------------");

  Serial.print("TRANSFER #");
  Serial.println(transferCount);

  Serial.print("Cycle time: ");
  Serial.print(cycleTime);
  Serial.println(" ms");

  Serial.println("System ready for next object");

  Serial.println("-----------------------------");
}
