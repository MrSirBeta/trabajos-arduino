#include <BluetoothSerial.h>

BluetoothSerial SerialBT;

const String device_name = "ESP32 BT Car";

// Pines motor derecho
const int enableRightMotor = 22;
const int rightMotorPin1 = 2;
const int rightMotorPin2 = 4;

// Pines motor izquierdo
const int enableLeftMotor = 23;
const int leftMotorPin1 = 18;
const int leftMotorPin2 = 19;

// LED
const int ledPin = 33;

// Encoder
const int encoderPin = 26;
const int pulsosPorRevolucion = 20;
const float diametroRueda = 6.6; // cm
const float distanciaPorPulso = (PI * diametroRueda) / pulsosPorRevolucion;

volatile long pulsos = 0;
unsigned long tiempoUltimoEnvio = 0;

void IRAM_ATTR contarPulsos() {
  pulsos++;
}

void setup() {
  Serial.begin(115200);
  SerialBT.begin(device_name);
  Serial.println("Bluetooth listo");

  pinMode(rightMotorPin1, OUTPUT);
  pinMode(rightMotorPin2, OUTPUT);
  pinMode(leftMotorPin1, OUTPUT);
  pinMode(leftMotorPin2, OUTPUT);
  pinMode(enableRightMotor, OUTPUT);
  pinMode(enableLeftMotor, OUTPUT);
  pinMode(ledPin, OUTPUT);
  pinMode(encoderPin, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(encoderPin), contarPulsos, RISING);

  analogWrite(enableRightMotor, 0);
  analogWrite(enableLeftMotor, 0);
}

void rotateMotor(int rightSpeed, int leftSpeed) {
  // Motor derecho
  digitalWrite(rightMotorPin1, rightSpeed > 0);
  digitalWrite(rightMotorPin2, rightSpeed < 0);
  analogWrite(enableRightMotor, abs(rightSpeed));

  // Motor izquierdo
  digitalWrite(leftMotorPin1, leftSpeed > 0);
  digitalWrite(leftMotorPin2, leftSpeed < 0);
  analogWrite(enableLeftMotor, abs(leftSpeed));
}

String inputString = "";
bool stringComplete = false;

void loop() {
  while (SerialBT.available()) {
    char inChar = (char)SerialBT.read();
    if (inChar == '\n') {
      stringComplete = true;
      break;
    } else {
      inputString += inChar;
    }
  }

  if (stringComplete) {
    char cmd = inputString.charAt(0);
    int speed = constrain(inputString.substring(1).toInt(), 0, 255);

    int rightSpeed = 0;
    int leftSpeed = 0;

    switch (cmd) {
      case 'w': rightSpeed = speed; leftSpeed = speed; break;
      case 's': rightSpeed = -speed; leftSpeed = -speed; break;
      case 'a': rightSpeed = speed; leftSpeed = 0; break;
      case 'd': rightSpeed = 0; leftSpeed = speed; break;
      case 'f': rightSpeed = 0; leftSpeed = 0; break;
    }

    rotateMotor(rightSpeed, leftSpeed);
    inputString = "";
    stringComplete = false;
  }

  // Enviar distancia cada 500 ms
  if (millis() - tiempoUltimoEnvio >= 500) {
    noInterrupts();
    long p = pulsos;
    pulsos = 0;
    interrupts();
    float distancia = p * distanciaPorPulso;
    SerialBT.printf("D%.2f\n", distancia); // D para identificar mensaje de distancia
    tiempoUltimoEnvio = millis();
  }
}
