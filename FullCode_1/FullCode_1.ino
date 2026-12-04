
#include <Arduino.h>

// ================= HARDWARE =================

// L298N
#define ENA 33
#define IN1 18
#define IN2 17

// Encoder
#define ENC_A 32
#define ENC_B 34

// Change to -1 if motor direction and encoder
// feedback direction do not agree.
const int MOTOR_SIGN = 1;
const int ENCODER_SIGN = -1;

// ================= CONFIGURATION =================

const float CPR = 450.0;       // Counts per output revolution
const float CONTROL_DT = 0.01; // 10 ms

const int MAX_PWM = 255;
const int DEADBAND = 3;

// Initial PID gains.
// These require tuning on your actual motor.
float Kp = 1.0;
float Ki = 0.005;
float Kd = 0.05;

// ================= ENCODER =================

volatile long encoderCount = 0;


void IRAM_ATTR readEncoder() {
  if (digitalRead(ENC_A) == digitalRead(ENC_B)) {
    encoderCount--;
  } else {
    encoderCount++;
  }
}


long getPosition() {
  noInterrupts();
  long p = encoderCount;
  interrupts();
  return p;
}

// ================= PID =================

float integral = 0;
float previousPosition = 0;

long targetCounts = 0;
float targetAngle = 0;

int motorPWM = 0;

unsigned long lastControl = 0;
unsigned long lastPrint = 0;

// ================= MOTOR =================

void stopMotor() {
  analogWrite(ENA, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  motorPWM = 0;
}

void driveMotor(int command) {

  command = constrain(command, -MAX_PWM, MAX_PWM);

  motorPWM = command;

  if (command == 0) {
    stopMotor();
    return;
  }

  if (command * MOTOR_SIGN > 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
  }

  analogWrite(ENA, abs(command));
}

// ================= SERIAL INPUT =================

void readCommand() {

  if (Serial.available()) {

    float angle = Serial.parseFloat();

    // Discard remaining characters
    while (Serial.available()) {
      Serial.read();
    }

    targetAngle = angle;

    targetCounts = lround(
      targetAngle * CPR / 360.0
    );

    integral = 0;

    Serial.print("# Target angle: ");
    Serial.print(targetAngle);
    Serial.println(" degrees");

    Serial.print("# Target counts: ");
    Serial.println(targetCounts);
  }
}

// ================= SETUP =================

void setup() {

  Serial.begin(115200);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT);

  attachInterrupt(
    digitalPinToInterrupt(ENC_A),
    readEncoder,
    CHANGE
  );

  stopMotor();

  previousPosition = getPosition();
  lastControl = millis();

  Serial.println("# PID Position Controller Ready");
  Serial.println("# Enter target angle in degrees.");
  Serial.println("# Example: 90, -45, 180");
  Serial.println("# time_ms,target_deg,actual_deg,error_deg,pwm");
}

// ================= MAIN LOOP =================

void loop() {

  readCommand();

  unsigned long now = millis();

  if (now - lastControl >= 10) {

    lastControl += 10;

    float position = getPosition();

    // Convert encoder counts to degrees
    float actualAngle = position * 360.0 / CPR;

    float error = targetCounts - position;

    // Derivative on measurement
    float velocity =
      (position - previousPosition) / CONTROL_DT;

    previousPosition = position;

    // Stop inside position tolerance
    if (abs(error) <= DEADBAND) {

      integral = 0;
      stopMotor();

    } else {

      float candidateIntegral =
        integral + error * CONTROL_DT;

      float P = Kp * error;
      float I = Ki * candidateIntegral;
      float D = -Kd * velocity;

      float output = P + I + D;

      // Anti-windup
      if (abs(output) < MAX_PWM) {
        integral = candidateIntegral;
      }

      output = P + Ki * integral + D;

      output = constrain(
        output,
        -MAX_PWM,
        MAX_PWM
      );

      driveMotor((int)output);
    }

    // CSV telemetry
    if (now - lastPrint >= 100) {

      lastPrint = now;

      Serial.print(now);
      Serial.print(",");
      Serial.print(targetAngle);
      Serial.print(",");
      Serial.print(actualAngle, 2);
      Serial.print(",");
      Serial.print(error * 360.0 / CPR, 2);
      Serial.print(",");
      Serial.println(motorPWM);
    }
  }
}
