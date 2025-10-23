#include <Arduino.h>

const int IR_ENABLE = 20;
const int IR_PINS[] = {/*14, 13, 12, 11, 48, 47, 21, 19,*/ 4, 5, 8, 7, 15, 16, 17, 18};
const int NUM_SENSORS = 8;

// Motor Control Pins (Same as previous)
const int ENA = 41;
const int ENB = 36;
const int IN2 = 40;
const int IN1 = 39;
const int IN4 = 38;
const int IN3 = 37; // PID Constants (Tune these)

double Kp = 1;
double Ki = 0;
double Kd = 0;

double lastRight = 0;
double lastLeft = 0;
double baseSpeed = 100; // 0-255
double maxSpeedDiff = 50;
int SENSOR_WEIGHTS[] = {-4, -3, -2, -1, 1, 2, 3, 4};
// Line Following Variables
int sensorValues[NUM_SENSORS];
int position = 0;
int lastError =0 ;
int integral = 0;

void setMotorSpeed(double left, double right);
void driveMotors(double adjestment);
void pidControl(double error);
void readSensors();
double getError();
//void handleSerialCommands();
//void printSensorData();

void setup()
{
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(IR_ENABLE, OUTPUT);
  digitalWrite(IR_ENABLE, HIGH);
  for (int i = 0; i < NUM_SENSORS; i++)
  {
    pinMode(IR_PINS[i], INPUT);
  }
  Serial.begin(115200);
  setMotorSpeed(0, 0);
  delay(1000);
}

void loop()
{
  readSensors();
  pidControl(getError());
  // handleSerialCommands();
  // printSensorData();
  delay(15);
}

// ──────────────────────────────────────────────────
//  Core Functions
// ──────────────────────────────────────────────────

double getError()
{
  int position = 0;
  int activeSensors = 0;

  // Calculate weighted position
  for (int i = 0; i < NUM_SENSORS; i++)
  {
    if (sensorValues[i])
    {
      position += SENSOR_WEIGHTS[i];
      activeSensors++;
    }
  }

  return position / float(activeSensors);
}

/*void handleSerialCommands()
{
  if (Serial.available())
  {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();

    if (cmd.startsWith("kp"))
    {
      Kp = cmd.substring(2).toFloat();
    }
    if (cmd.startsWith("kd"))
    {
      Kd = cmd.substring(2).toFloat();
    }
    if (cmd.startsWith("ki"))
    {
      Ki = cmd.substring(2).toFloat();
    }
    if (cmd.startsWith("ms"))
    {
      maxSpeedDiff = cmd.substring(2).toFloat();
    }
    if (cmd.startsWith("bs"))
    {
      baseSpeed = cmd.substring(2).toFloat();
    }
    // Add more commands as needed
  }
}*/
void setMotorSpeed(double left, double right)
{
  // Left Motor (IN1/IN2)
  digitalWrite(IN2, left > 0 ? HIGH : LOW);
  digitalWrite(IN1, left > 0 ? LOW : HIGH);

  // Right Motor (IN3/IN4)
  digitalWrite(IN3, right > 0 ? HIGH : LOW);
  digitalWrite(IN4, right > 0 ? LOW : HIGH);

  // Set PWM speeds
  analogWrite(ENA, abs(left));
  analogWrite(ENB, abs(right));
}
void driveMotors(double adjustment)
{
  double leftSpeed = baseSpeed + adjustment * baseSpeed;
  double rightSpeed = baseSpeed - adjustment * baseSpeed;
  // Apply speed constraints
  leftSpeed = constrain(leftSpeed,
                        lastLeft - maxSpeedDiff,
                        lastLeft + maxSpeedDiff);
  rightSpeed = constrain(rightSpeed,
                         lastRight - maxSpeedDiff,
                         lastRight + maxSpeedDiff);

  leftSpeed = constrain(leftSpeed, 0,100 );
  rightSpeed = constrain(rightSpeed, 0, 100);

  // Apply smooth acceleration
  setMotorSpeed(leftSpeed, rightSpeed);
  lastLeft = leftSpeed;
  lastRight = rightSpeed;
}

void pidControl(double error)
{
  integral += error;
  double derivative = error - lastError;
    driveMotors(Kp * error + Ki * integral + Kd * derivative);

  lastError = error;
}

void readSensors()
{
  for (int i = 0; i < NUM_SENSORS; i++)
  {
    sensorValues[i] = !digitalRead(IR_PINS[i]);
  }
}

/* int getLinePosition()
{
  int pos = 0;
  for (int i = 0; i < NUM_SENSORS; i++)
  {
    pos += sensorValues[i] * SENSOR_WEIGHTS[i];
  }
  return pos;
}