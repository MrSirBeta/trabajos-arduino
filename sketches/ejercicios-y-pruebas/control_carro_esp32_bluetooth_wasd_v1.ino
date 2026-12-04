#include <BluetoothSerial.h>

BluetoothSerial SerialBT;

int enableRightMotor = 22;
int rightMotorPin1 = 16;
int rightMotorPin2 = 17;

int enableLeftMotor = 23;
int leftMotorPin1 = 18;
int leftMotorPin2 = 19;

#define MAX_MOTOR_SPEED 255
const int PWMFreq = 1000;
const int PWMResolution = 8;

void rotateMotor(int rightMotorSpeed, int leftMotorSpeed) {
  digitalWrite(rightMotorPin1, rightMotorSpeed > 0);
  digitalWrite(rightMotorPin2, rightMotorSpeed < 0);
  digitalWrite(leftMotorPin1, leftMotorSpeed > 0);
  digitalWrite(leftMotorPin2, leftMotorSpeed < 0);
  ledcWrite(0, abs(rightMotorSpeed));
  ledcWrite(1, abs(leftMotorSpeed));
}

void setUpPinModes() {
  pinMode(rightMotorPin1, OUTPUT);
  pinMode(rightMotorPin2, OUTPUT);
  pinMode(leftMotorPin1, OUTPUT);
  pinMode(leftMotorPin2, OUTPUT);
  ledcSetup(0, PWMFreq, PWMResolution);
  ledcAttachPin(enableRightMotor, 0);
  ledcSetup(1, PWMFreq, PWMResolution);
  ledcAttachPin(enableLeftMotor, 1);
  ledcWrite(0, 0);
  ledcWrite(1, 0);
}

void setup() {
  Serial.begin(115200);
  SerialBT.begin("ESP32Car");  // Nombre del dispositivo Bluetooth clásico
  setUpPinModes();
}

void loop() {
  if (SerialBT.available()) {
    char cmd = SerialBT.read();

    int rightMotorSpeed = 0;
    int leftMotorSpeed = 0;

    switch (cmd) {
      case 'W':
      case 'w':
        rightMotorSpeed = MAX_MOTOR_SPEED;
        leftMotorSpeed = MAX_MOTOR_SPEED;
        break;
      case 'S':
      case 's':
        rightMotorSpeed = -MAX_MOTOR_SPEED;
        leftMotorSpeed = -MAX_MOTOR_SPEED;
        break;
      case 'A':
      case 'a':
        rightMotorSpeed = MAX_MOTOR_SPEED;
        leftMotorSpeed = -MAX_MOTOR_SPEED;
        break;
      case 'D':
      case 'd':
        rightMotorSpeed = -MAX_MOTOR_SPEED;
        leftMotorSpeed = MAX_MOTOR_SPEED;
        break;
      default:
        rightMotorSpeed = 0;
        leftMotorSpeed = 0;
        break;
    }
    rotateMotor(rightMotorSpeed, leftMotorSpeed);
  }
}
