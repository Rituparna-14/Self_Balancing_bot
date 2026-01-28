#include <Wire.h>
#include <MPU6050.h>

MPU6050 mpu;

// --- MPU raw data ---
int16_t ax, ay, az, gx, gy, gz;

// --- Offsets (replace with your calibration values) ---
long ax_offset = 521, ay_offset = 1524, az_offset = -33161;
long gx_offset = -154, gy_offset = 229, gz_offset = 40;

// --- Angle calculation ---
float accAngle, gyroRate, currentAngle;
float previousAngle = 0;
float elapsedTime;
unsigned long prevTime;

// --- Complementary filter constant ---
float alpha = 0.98;

// --- PID variables ---
float Kp = 20.437;    // Proportional gain
float Ki = 1.152;    // Integral gain
float Kd = 0.689;     // Derivative gain
float pidOutput, error, lastError, integral = 0;

// --- Target angle ---
float desiredAngle = 0.07; // keep bot vertical

// --- Motor control pins (L298N) ---
#define IN1 10
#define IN2 9
#define IN3 8
#define IN4 7
#define ENA 11
#define ENB 6

void setup() {
  Serial.begin(115200);
  Wire.begin();
  mpu.initialize();

  if (!mpu.testConnection()) {
    Serial.println("MPU6050 connection failed!");
    while (1);
  }
  Serial.println("MPU6050 connected successfully!");

  // Motor setup
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);

  // Timer
  prevTime = millis();
}

void loop() {
  unsigned long currentTime = millis();
  elapsedTime = (currentTime - prevTime) / 1000.0; // seconds
  prevTime = currentTime;

  // --- Get raw sensor data ---
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  // --- Apply calibration offsets ---
  ax -= ax_offset;
  ay -= ay_offset;
  az -= az_offset;
  gx -= gx_offset;
  gy -= gy_offset;
  gz -= gz_offset;

  // --- Calculate angles ---
  accAngle = atan2(ax, az) * 180 / PI;     // from accelerometer
  gyroRate = gy / 131.0;                   // from gyroscope (deg/s)

  // --- Complementary Filter ---
  currentAngle = alpha * (previousAngle + gyroRate * elapsedTime) + (1 - alpha) * accAngle;
  previousAngle = currentAngle;

  // --- PID Controller ---
  error = currentAngle - desiredAngle;
  integral += error * elapsedTime;
  float derivative = (error - lastError) / elapsedTime;
  pidOutput = Kp * error + Ki * integral + Kd * derivative;
  lastError = error;

  // --- Motor control ---
  int motorSpeed = constrain(abs(pidOutput), 0,200 );

  if (currentAngle > desiredAngle) {
    moveForward(motorSpeed);
  } else if (currentAngle < desiredAngle) {
    moveBackward(motorSpeed);
  } else {
    stopMotors();
  }

  // --- Debug output ---
  Serial.print("Angle: "); Serial.print(currentAngle);
  Serial.print(" | PID: "); Serial.println(pidOutput);
}

// --- Motor Functions ---
void moveForward(int speed) {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, speed);
  analogWrite(ENB, speed);
}

void moveBackward(int speed) {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  analogWrite(ENA, speed);
  analogWrite(ENB, speed);
}

void stopMotors() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}