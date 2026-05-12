// ====================================================
//  LINE FOLLOWER ROBOT — 11 VIPERS
//  ESP32 + LF04 4-Channel IR Sensor + ZK-5AD Driver
//  PID Control Algorithm
// ====================================================

// ====== PIN DEFINITIONS ======
#define LINE_O1 34
#define LINE_O2 35
#define LINE_O3 32
#define LINE_O4 33

#define MOTOR_D0 2
#define MOTOR_D1 4
#define MOTOR_D2 17
#define MOTOR_D3 22

// ====== PID SETTINGS ======
float Kp = 45;
float Kd = 35;
float Ki = 0;

int baseSpeed = 120;
int maxSpeed  = 180;

float error = 0, lastError = 0;
float P = 0, I = 0, D = 0, PID_value = 0;

// ====================================================
void setup() {
  Serial.begin(115200);

  pinMode(LINE_O1, INPUT);
  pinMode(LINE_O2, INPUT);
  pinMode(LINE_O3, INPUT);
  pinMode(LINE_O4, INPUT);

  pinMode(MOTOR_D0, OUTPUT);
  pinMode(MOTOR_D1, OUTPUT);
  pinMode(MOTOR_D2, OUTPUT);
  pinMode(MOTOR_D3, OUTPUT);
}

// ====================================================
void loop() {
  calculateError();

  if (error == 404) {
    // Line lost — soft recovery using last known direction
    if (lastError > 0)
      motorControl(baseSpeed, -40);
    else
      motorControl(-40, baseSpeed);

  } else {
    P = error;
    D = error - lastError;
    PID_value = (Kp * P) + (Ki * I) + (Kd * D);
    lastError = error;

    int leftMotorSpeed  = baseSpeed + PID_value;
    int rightMotorSpeed = baseSpeed - PID_value;
    motorControl(leftMotorSpeed, rightMotorSpeed);
  }

  delay(1);
}

// ====================================================
void calculateError() {
  bool s1 = digitalRead(LINE_O1) == LOW;
  bool s2 = digitalRead(LINE_O2) == LOW;
  bool s3 = digitalRead(LINE_O3) == LOW;
  bool s4 = digitalRead(LINE_O4) == LOW;

  // Soft weighted error — grows gradually: 0, ±0.5, ±1, ±2
  if      (s2 && s3)           error =  0;
  else if (s2)                  error = -0.5;
  else if (s3)                  error =  0.5;
  else if (s1 && s2)            error = -1.0;
  else if (s3 && s4)            error =  1.0;
  else if (s1)                  error = -2.0;
  else if (s4)                  error =  2.0;
  else if (!s1&&!s2&&!s3&&!s4) error =  404; // Line lost
}

// ====================================================
void motorControl(int leftSpeed, int rightSpeed) {
  // Clamp speeds — lower bound is -60 to avoid hard wheel lock
  leftSpeed  = constrain(leftSpeed,  -60, maxSpeed);
  rightSpeed = constrain(rightSpeed, -60, maxSpeed);

  // Left motor
  if (leftSpeed >= 0) {
    analogWrite(MOTOR_D2, leftSpeed);
    analogWrite(MOTOR_D3, 0);
  } else {
    analogWrite(MOTOR_D2, 0);
    analogWrite(MOTOR_D3, abs(leftSpeed));
  }

  // Right motor
  if (rightSpeed >= 0) {
    analogWrite(MOTOR_D0, 0);
    analogWrite(MOTOR_D1, rightSpeed);
  } else {
    analogWrite(MOTOR_D0, abs(rightSpeed));
    analogWrite(MOTOR_D1, 0);
  }
}