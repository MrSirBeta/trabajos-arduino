#include <BluetoothSerial.h>

BluetoothSerial SerialBT;

#define LED_INDICATOR 2   // LED interno para estado conexión
#define LED_CONTROL 33    // LED controlado con comandos E y F

// Pines motor derecho
int enableRightMotor = 22;
int rightMotorPin1 = 16;
int rightMotorPin2 = 17;

// Pines motor izquierdo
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

  pinMode(LED_INDICATOR, OUTPUT);
  pinMode(LED_CONTROL, OUTPUT);
  digitalWrite(LED_CONTROL, LOW);
  digitalWrite(LED_INDICATOR, LOW);
}

void setup() {
  Serial.begin(115200);
  SerialBT.begin("MyBluetoothCar");
  setUpPinModes();
  Serial.println("Dispositivo iniciado. Esperando conexión...");
}

void loop() {
  // LED indicador de conexión Bluetooth
  if (SerialBT.hasClient()) {
    digitalWrite(LED_INDICATOR, HIGH);
  } else {
    digitalWrite(LED_INDICATOR, LOW);
  }

  if (SerialBT.available()) {
    int cmd = SerialBT.read();

    int rightMotorSpeed = 0;
    int leftMotorSpeed = 0;

    switch (cmd) {
      // Control motores con números
      case 1: // adelante
        rightMotorSpeed = MAX_MOTOR_SPEED;
        leftMotorSpeed = MAX_MOTOR_SPEED;
        break;
      case 2: // atrás
        rightMotorSpeed = -MAX_MOTOR_SPEED;
        leftMotorSpeed = -MAX_MOTOR_SPEED;
        break;
      case 3: // izquierda
        rightMotorSpeed = MAX_MOTOR_SPEED;
        leftMotorSpeed = -MAX_MOTOR_SPEED;
        break;
      case 4: // derecha
        rightMotorSpeed = -MAX_MOTOR_SPEED;
        leftMotorSpeed = MAX_MOTOR_SPEED;
        break;
      case 0: // detener
        rightMotorSpeed = 0;
        leftMotorSpeed = 0;
        break;

      // Control LED externo con letras ASCII
      case 'E':
      case 'e':
        digitalWrite(LED_CONTROL, HIGH);
        Serial.println("LED externo encendido");
        break;
      case 'F':
      case 'f':
        digitalWrite(LED_CONTROL, LOW);
        Serial.println("LED externo apagado");
        break;

      default:
        rightMotorSpeed = 0;
        leftMotorSpeed = 0;
        break;
    }

    rotateMotor(rightMotorSpeed, leftMotorSpeed);
  }
}
