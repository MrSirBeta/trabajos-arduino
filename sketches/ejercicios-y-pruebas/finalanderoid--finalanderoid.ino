#include <BluetoothSerial.h>

BluetoothSerial SerialBT;

const String device_name = "ESP32-BT-Car";

// Pines motor derecho
const int enableRightMotor = 22;
const int rightMotorPin1 = 2;
const int rightMotorPin2 = 4;

// Pines motor izquierdo
const int enableLeftMotor = 23;
const int leftMotorPin1 = 18;
const int leftMotorPin2 = 19;

// LED indicador
const int ledPin = 33;

// Parámetros PWM
#define MAX_MOTOR_SPEED 255
const int PWMFreq = 1000;
const int PWMResolution = 8;

void rotateMotor(int rightMotorSpeed, int leftMotorSpeed) {
  digitalWrite(rightMotorPin1, rightMotorSpeed > 0);
  digitalWrite(rightMotorPin2, rightMotorSpeed < 0);
  digitalWrite(leftMotorPin1, leftMotorSpeed > 0);
  digitalWrite(leftMotorPin2, leftMotorSpeed < 0);

  ledcWrite(enableRightMotor, abs(rightMotorSpeed));
  ledcWrite(enableLeftMotor, abs(leftMotorSpeed));
}

void setUpPinModes() {
  pinMode(rightMotorPin1, OUTPUT);
  pinMode(rightMotorPin2, OUTPUT);
  pinMode(leftMotorPin1, OUTPUT);
  pinMode(leftMotorPin2, OUTPUT);
  pinMode(ledPin, OUTPUT);

  ledcAttach(enableRightMotor, PWMFreq, PWMResolution);
  ledcAttach(enableLeftMotor, PWMFreq, PWMResolution);

  ledcWrite(enableRightMotor, 0);
  ledcWrite(enableLeftMotor, 0);

  digitalWrite(ledPin, LOW);
}

void setup() {
  Serial.begin(115200);

  #if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
    #error Bluetooth is not enabled! Please enable it in menuconfig.
  #endif

  SerialBT.begin("ESP32 BT Car");
  Serial.printf("Dispositivo \"%s\" listo para emparejar.\n", device_name.c_str());

  setUpPinModes();
}

void loop() {
  if (SerialBT.available()) {
    char cmd = SerialBT.read();

    int rightMotorSpeed = 0;
    int leftMotorSpeed = 0;

    digitalWrite(ledPin, HIGH);

    switch (cmd) {
      case 'F': case 'f':  // adelante
        rightMotorSpeed = MAX_MOTOR_SPEED;
        leftMotorSpeed = MAX_MOTOR_SPEED;
        Serial.println("Adelante");
        break;
      case 'B': case 'b':  // atrás
        rightMotorSpeed = -MAX_MOTOR_SPEED;
        leftMotorSpeed = -MAX_MOTOR_SPEED;
        Serial.println("Atrás");
        break;
      case 'L': case 'l':  // izquierda
        rightMotorSpeed = MAX_MOTOR_SPEED;
        leftMotorSpeed = -MAX_MOTOR_SPEED;
        Serial.println("Izquierda");
        break;
      case 'R': case 'r':  // derecha
        rightMotorSpeed = -MAX_MOTOR_SPEED;
        leftMotorSpeed = MAX_MOTOR_SPEED;
        Serial.println("Derecha");
        break;
      case 'S': case 's':  // frenar/parar
        rightMotorSpeed = 0;
        leftMotorSpeed = 0;
        Serial.println("Parar");
        break;
      default:
        Serial.print("Comando desconocido: ");
        Serial.println(cmd);
        break;
    }

    rotateMotor(rightMotorSpeed, leftMotorSpeed);

    delay(100);
    digitalWrite(ledPin, LOW);
  }
}
