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

// LED indicador
const int ledPin = 33;

// Pines encoders
const int encoderIzqPin = 26;
const int encoderDerPin = 27;

volatile long pulsosIzq = 0;
volatile long pulsosDer = 0;

// Parámetros rueda y encoder
const float Diametro_Rueda = 22.0; // cm
const int PulsosPorRevolucion = 20;
const float DistanciaPorPulso = (3.1416 * Diametro_Rueda) / PulsosPorRevolucion;

// Variables para control y timing
unsigned long tiempoUltimoEnvio = 0;
const unsigned long intervaloEnvio = 500; // ms

void IRAM_ATTR contarPulsoIzq() {
  pulsosIzq++;
}

void IRAM_ATTR contarPulsoDer() {
  pulsosDer++;
}

void setup() {
  Serial.begin(115200);

  #if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
    #error Bluetooth no habilitado! Activalo en menuconfig.
  #endif

  SerialBT.begin(device_name);
  Serial.printf("Dispositivo \"%s\" listo para emparejar.\n", device_name.c_str());

  // Configurar pines motores
  pinMode(rightMotorPin1, OUTPUT);
  pinMode(rightMotorPin2, OUTPUT);
  pinMode(leftMotorPin1, OUTPUT);
  pinMode(leftMotorPin2, OUTPUT);
  pinMode(enableRightMotor, OUTPUT);
  pinMode(enableLeftMotor, OUTPUT);
  pinMode(ledPin, OUTPUT);

  analogWrite(enableRightMotor, 0);
  analogWrite(enableLeftMotor, 0);
  digitalWrite(ledPin, LOW);

  // Configurar encoders
  pinMode(encoderIzqPin, INPUT_PULLUP);
  pinMode(encoderDerPin, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(encoderIzqPin), contarPulsoIzq, RISING);
  attachInterrupt(digitalPinToInterrupt(encoderDerPin), contarPulsoDer, RISING);
}

void rotateMotor(int rightMotorSpeed, int leftMotorSpeed) {
  // Motor derecho
  if (rightMotorSpeed > 0) {
    digitalWrite(rightMotorPin1, HIGH);
    digitalWrite(rightMotorPin2, LOW);
  } else if (rightMotorSpeed < 0) {
    digitalWrite(rightMotorPin1, LOW);
    digitalWrite(rightMotorPin2, HIGH);
  } else {
    digitalWrite(rightMotorPin1, LOW);
    digitalWrite(rightMotorPin2, LOW);
  }
  analogWrite(enableRightMotor, abs(rightMotorSpeed));

  // Motor izquierdo
  if (leftMotorSpeed > 0) {
    digitalWrite(leftMotorPin1, HIGH);
    digitalWrite(leftMotorPin2, LOW);
  } else if (leftMotorSpeed < 0) {
    digitalWrite(leftMotorPin1, LOW);
    digitalWrite(leftMotorPin2, HIGH);
  } else {
    digitalWrite(leftMotorPin1, LOW);
    digitalWrite(leftMotorPin2, LOW);
  }
  analogWrite(enableLeftMotor, abs(leftMotorSpeed));
}

// Variables para comando
String inputString = "";
bool stringComplete = false;

void loop() {
  // Leer comando Bluetooth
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
    processCommand(inputString);
    inputString = "";
    stringComplete = false;
  }

  // Enviar distancia cada intervalo
  if (millis() - tiempoUltimoEnvio > intervaloEnvio) {
    noInterrupts();
    long pIzq = pulsosIzq;
    long pDer = pulsosDer;
    pulsosIzq = 0;
    pulsosDer = 0;
    interrupts();

    float distIzq = pIzq * DistanciaPorPulso;
    float distDer = pDer * DistanciaPorPulso;

    // Formato para MATLAB: DL=DistanciaIzq DR=DistanciaDer
    SerialBT.printf("DL%.2fDR%.2f\n", distIzq, distDer);

    tiempoUltimoEnvio = millis();
  }
}

void processCommand(String cmd) {
  if (cmd.length() < 2) {
    Serial.println("Comando muy corto");
    return;
  }

  char action = cmd.charAt(0);
  int speed = cmd.substring(1).toInt();
  speed = constrain(speed, 0, 255);

  int rightMotorSpeed = 0;
  int leftMotorSpeed = 0;

  digitalWrite(ledPin, HIGH);

  switch (action) {
    case 'w': // adelante
      rightMotorSpeed = speed;
      leftMotorSpeed = speed;
      Serial.println("Adelante");
      break;
    case 's': // atrás
      rightMotorSpeed = -speed;
      leftMotorSpeed = -speed;
      Serial.println("Atrás");
      break;
    case 'a': // giro izquierda (solo motor derecho)
      rightMotorSpeed = speed;
      leftMotorSpeed = 0;
      Serial.println("Giro izquierda");
      break;
    case 'd': // giro derecha (solo motor izquierdo)
      rightMotorSpeed = 0;
      leftMotorSpeed = speed;
      Serial.println("Giro derecha");
      break;
    case 'f': // frenar
      rightMotorSpeed = 0;
      leftMotorSpeed = 0;
      Serial.println("Frenar");
      break;
    default:
      Serial.print("Comando desconocido: ");
      Serial.println(action);
      break;
  }

  rotateMotor(rightMotorSpeed, leftMotorSpeed);
  delay(100);
  digitalWrite(ledPin, LOW);
}
