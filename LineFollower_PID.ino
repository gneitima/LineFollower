// =====================================================
// 3 Sensor PID Line Following Robot
// Lafvin Nano + L298N + TCRT5000
// =====================================================

// ---------------- SENSOR PINS ----------------
#define SENSOR_LEFT    2
#define SENSOR_CENTER  3
#define SENSOR_RIGHT   4

// ---------------- MOTOR PINS -----------------

// Left Motor
#define ENA 5
#define IN1 6
#define IN2 7

// Right Motor
#define ENB 9
#define IN3 11 //10
#define IN4 10 //11

  // For the Competition robot motors
  // Left  motor starts turning at 130
  // Right motor starts turning at 85

  // For my redbot motors
  // Left  motor starts turning at 85
  // Right motor starts turning at 115

  // My redbot driving two motors that we bought:
  // Left: 125
  // Right: 110
  // Left: 125
  // Right: 110

  // Left: 135
  // Right: 70

  // Left: 120
  // Right: 120



// =====================================================
// PID VARIABLES
// =====================================================

// PID tuning values
// Start here and tune later
float Kp = 35.0;
float Ki = 0.0;
float Kd = 18.0;

// PID tracking variables
float error = 0;
float previousError = 0;
float integral = 0;
float derivative = 0;
float correction = 0;

// =====================================================
// SPEED SETTINGS
// =====================================================

//int baseSpeed = 80; //140;
//int maxSpeed = 110; //255;
int baseSpeed = 140; //140;
int maxSpeed = 255; //255;

// Recovery turn speed
//int searchSpeed = 70; //120;
int searchSpeed = 120;

// Track last known direction
int lastError = 0;

int lastLeftMotorSpeed = 0;
int lastRightMotorSpeed = 0;

//int motorSpeedMaxLimit = 255;
//int motorSpeedMinLimit = 0;
int motorSpeedMaxLimit = 255;
int motorSpeedMinLimit = 0;

int debugLeftMotorSpeed = motorSpeedMinLimit;
int debugRightMotorSpeed = motorSpeedMinLimit;

//int debugOutputCount = 0;

//#define DEBUG_MOTOR_SPEEDS 1

// =====================================================
// SETUP
// =====================================================

void setup() 
{
  Serial.begin(115200);

  // Sensor pins
  pinMode(SENSOR_LEFT, INPUT);
  pinMode(SENSOR_CENTER, INPUT);
  pinMode(SENSOR_RIGHT, INPUT);

  // Motor pins
  // Left Motor
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  // Right Motor
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  stopMotors();

  debugLeftMotorSpeed = motorSpeedMinLimit;
  debugRightMotorSpeed = motorSpeedMinLimit;

  Serial.println("PID Line Follower Starting...");
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop() 
{
  // Read sensors
  int leftSensor   = digitalRead(SENSOR_LEFT);
  int centerSensor = digitalRead(SENSOR_CENTER);
  int rightSensor  = digitalRead(SENSOR_RIGHT);

#ifdef DEBUG_MOTOR_SPEEDS
  // Code for debugging motor speeds
  ++debugLeftMotorSpeed;
  ++debugRightMotorSpeed;

  if(debugLeftMotorSpeed > motorSpeedMaxLimit)
  {
    debugLeftMotorSpeed = motorSpeedMinLimit;
  }

  if(debugRightMotorSpeed > motorSpeedMaxLimit)
  {
    debugRightMotorSpeed = motorSpeedMinLimit;
  }

  // Move motors
  setMotorSpeed(debugLeftMotorSpeed, debugRightMotorSpeed);

  debugMotorOutput(debugLeftMotorSpeed, debugRightMotorSpeed);

  delay(150);

  return;
#endif


  // =====================================================
  // SENSOR LOGIC
  // LOW = BLACK LINE DETECTED
  // =====================================================

  // Determine line position error

  // Perfect center
  if (centerSensor == LOW &&
      leftSensor == HIGH &&
      rightSensor == HIGH) 
  {
    error = 0;
  }

  // Slight left
  else if (leftSensor == LOW &&
           centerSensor == LOW) 
  {
    error = -1;
  }

  // Hard left
  else if (leftSensor == LOW &&
           centerSensor == HIGH) 
  {
    error = -2;
  }

  // Slight right
  else if (rightSensor == LOW &&
           centerSensor == LOW) 
  {
    error = 1;
  }

  // Hard right
  else if (rightSensor == LOW &&
           centerSensor == HIGH) 
  {
    error = 2;
  }

  // All sensors on line
  else if (leftSensor == LOW &&
           centerSensor == LOW &&
           rightSensor == LOW)
  {
    error = 0;
  }
  // Line lost
  else 
  {
    // Use last known direction
    if (lastError < 0) 
    {
      searchLeft();
    }
    else 
    {
      searchRight();
    }

    debugOutput(leftSensor, centerSensor, rightSensor);

    return;
  }

  // =====================================================
  // PID CALCULATION
  // =====================================================

  integral += error;

  derivative = error - previousError;

  correction = (Kp * error) +
               (Ki * integral) +
               (Kd * derivative);

  previousError = error;
  lastError = error;

  // =====================================================
  // MOTOR SPEED CALCULATION
  // =====================================================

  int leftMotorSpeed  = baseSpeed + correction;
  int rightMotorSpeed = baseSpeed - correction;

  // Constrain speeds
  leftMotorSpeed = constrain(leftMotorSpeed, 0, maxSpeed);
  rightMotorSpeed = constrain(rightMotorSpeed, 0, maxSpeed);

  // Move motors
  setMotorSpeed(leftMotorSpeed, rightMotorSpeed);

  // =====================================================
  // SERIAL DEBUG
  // =====================================================

  debugOutput(leftSensor, centerSensor, rightSensor);

  delay(10);
}

// =====================================================
// MOTOR FUNCTIONS
// =====================================================

void setMotorSpeed(int leftSpeed, int rightSpeed) 
{
  // LEFT MOTOR FORWARD
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  // RIGHT MOTOR FORWARD
  digitalWrite(IN4, LOW);
  // Right MOTOR Reverse (for testing)
//  digitalWrite(IN3, LOW);
//  digitalWrite(IN4, HIGH);

  // Do max speed momentarily to try to overcome resistance in the motors before setting the actual speed
  if((lastLeftMotorSpeed == 0) && (lastRightMotorSpeed == 0) &&
     (leftSpeed > 0) && (rightSpeed > 0))
  {
    analogWrite(ENA, motorSpeedMaxLimit);
    analogWrite(ENB, motorSpeedMaxLimit);
    delay(20);
  }

  analogWrite(ENA, leftSpeed);
  analogWrite(ENB, rightSpeed);

  lastLeftMotorSpeed = leftSpeed;
  lastRightMotorSpeed = rightSpeed;

}

void stopMotors() 
{
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

// =====================================================
// LINE RECOVERY
// =====================================================

void searchLeft() 
{
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  analogWrite(ENA, searchSpeed);
  analogWrite(ENB, searchSpeed);
}

void searchRight() 
{
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  analogWrite(ENA, searchSpeed);
  analogWrite(ENB, searchSpeed);
}

// =====================================================
// SERIAL DEBUG OUTPUT
// =====================================================

void debugOutput(int leftSensor,
                 int centerSensor,
                 int rightSensor) 
{
  Serial.print("L:");
  Serial.print(leftSensor);

  Serial.print(" C:");
  Serial.print(centerSensor);

  Serial.print(" R:");
  Serial.print(rightSensor);

  Serial.print(" | Error:");
  Serial.print(error);

  Serial.print(" | Correction:");
  Serial.print(correction);

  Serial.print(" | LastError:");
  Serial.print(lastError);

  Serial.println();
}

void debugMotorOutput(int leftMotor,
                      int rightMotor) 
{
  Serial.print("LM:");
  Serial.print(leftMotor);

  Serial.print(" RM:");
  Serial.print(rightMotor);

  Serial.println();
}

