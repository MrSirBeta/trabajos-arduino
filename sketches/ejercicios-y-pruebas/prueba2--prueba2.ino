#include <BluetoothSerial.h>

BluetoothSerial SerialBT;

// Pines de motor derecho
int enableRightMotor = 22;
int rightMotorPin1 = 5;
int rightMotorPin2 = 4;

// Pines de motor izquierdo
int enableLeftMotor = 23;
int leftMotorPin1 = 18;
int leftMotorPin2 = 19;

// PWM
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
  SerialBT.begin("MyBluetoothCar");
  setUpPinModes();
}

void loop() {
  if (SerialBT.available()) {
    int cmd = SerialBT.read();

    int rightMotorSpeed = 0;
    int leftMotorSpeed = 0;

    // Aquí interpretas el valor recibido
    // Por ejemplo, si tu app manda códigos:
    // 1 = adelante
    // 2 = atrás
    // 3 = girar izquierda
    // 4 = girar derecha
    // 0 = detener
    switch(cmd) {
      case 1:  // adelante
        rightMotorSpeed = MAX_MOTOR_SPEED;
        leftMotorSpeed = MAX_MOTOR_SPEED;
        break;
      case 2:  // atrás
        rightMotorSpeed = -MAX_MOTOR_SPEED;
        leftMotorSpeed = -MAX_MOTOR_SPEED;
        break;
      case 3:  // izquierda
        rightMotorSpeed = MAX_MOTOR_SPEED;
        leftMotorSpeed = -MAX_MOTOR_SPEED;
        break;
      case 4:  // derecha
        rightMotorSpeed = -MAX_MOTOR_SPEED;
        leftMotorSpeed = MAX_MOTOR_SPEED;
        break;
      case 0:  // detener
      default:
        rightMotorSpeed = 0;
        leftMotorSpeed = 0;
        break;
    }

    rotateMotor(rightMotorSpeed, leftMotorSpeed);
  }
}

