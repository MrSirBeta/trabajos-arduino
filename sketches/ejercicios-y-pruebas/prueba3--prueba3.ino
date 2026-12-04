#include <BluetoothSerial.h>

BluetoothSerial SerialBT;

// Pines de motor derecho
int enableRightMotor = 22;
int rightMotorPin1 = 2;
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
  Serial.println("Bluetooth iniciado. Esperando comandos...");
}

void loop() {
  if (SerialBT.available()) {
    char cmd = SerialBT.read();  // Leer carácter recibido

    int rightMotorSpeed = 0;
    int leftMotorSpeed = 0;

    switch(cmd) {
      case 'w':  // adelante
        rightMotorSpeed = MAX_MOTOR_SPEED;
        leftMotorSpeed = MAX_MOTOR_SPEED;
        Serial.println("Adelante");
        break;
      case 's':  // atrás
        rightMotorSpeed = -MAX_MOTOR_SPEED;
        leftMotorSpeed = -MAX_MOTOR_SPEED;
        Serial.println("Atrás");
        break;
      case 'f':  // frenar/parar
        rightMotorSpeed = 0;
        leftMotorSpeed = 0;
        Serial.println("Parar");
        break;
      default:
        // Opcional: ignorar otros caracteres o detener motores
        rightMotorSpeed = 0;
        leftMotorSpeed = 0;
        Serial.print("Comando desconocido: ");
        Serial.println(cmd);
        break;
    }

    rotateMotor(rightMotorSpeed, leftMotorSpeed);
  }
}
