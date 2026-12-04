#include <BluetoothSerial.h>

BluetoothSerial SerialBT;
const String device_name = "ESP32 BT Car";

// Pines motores
const int enableRightMotor = 22;
const int rightMotorPin1 = 2;
const int rightMotorPin2 = 4;
const int enableLeftMotor = 23;
const int leftMotorPin1 = 18;
const int leftMotorPin2 = 19;

// Pines LED y encoders
const int ledPin = 33;
const int encoderIzqPin = 26;
const int encoderDerPin = 27;

// Variables de pulsos
volatile long pulsosIzq = 0; // contador de pulsos
volatile long pulsosDer = 0;
long prevPulsosIzq = 0;
long prevPulsosDer = 0;

// Parámetros físicos
const float Diametro_Rueda = 6.5; // cm
const int PulsosPorRevolucion = 20;
const float DistanciaPorPulso = ((3.1416 * Diametro_Rueda) / PulsosPorRevolucion) / 2.0; //es porque el encoder es de cuadratura, por tanto duplica los pulsos


// Control de tiempo
unsigned long tiempoUltimoEnvio = 0;
const unsigned long intervaloEnvio = 500; // toma la medida cada 0.5 milisegundos

// Variables para debounce
volatile unsigned long lastPulseTimeIzq = 0;
volatile unsigned long lastPulseTimeDer = 0;
const unsigned long debounceDelay = 3; // milisegundos, mitiga el ruido del encoder

void IRAM_ATTR contarPulsoIzq() {
  unsigned long now = millis();
  if (now - lastPulseTimeIzq > debounceDelay) {
    pulsosIzq++;
    lastPulseTimeIzq = now;
  }
}

void IRAM_ATTR contarPulsoDer() {
  unsigned long now = millis();
  if (now - lastPulseTimeDer > debounceDelay) {
    pulsosDer++;
    lastPulseTimeDer = now;
  }
}

void setup() {
  Serial.begin(115200);  // serial, con el que conecta con matlab
  SerialBT.begin(device_name);  // se activa el bluetooth

  // Motores
  pinMode(rightMotorPin1, OUTPUT); pinMode(rightMotorPin2, OUTPUT);
  pinMode(leftMotorPin1, OUTPUT); pinMode(leftMotorPin2, OUTPUT);
  pinMode(enableRightMotor, OUTPUT); pinMode(enableLeftMotor, OUTPUT);
  pinMode(ledPin, OUTPUT);
  digitalWrite(ledPin, LOW);

  // Encoders
  pinMode(encoderIzqPin, INPUT_PULLUP);
  pinMode(encoderDerPin, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(encoderIzqPin), contarPulsoIzq, RISING);
  attachInterrupt(digitalPinToInterrupt(encoderDerPin), contarPulsoDer, RISING);
}

// Movimiento
void rotateMotor(int rightMotorSpeed, int leftMotorSpeed) {
  // Motor derecho
  digitalWrite(rightMotorPin1, rightMotorSpeed > 0);
  digitalWrite(rightMotorPin2, rightMotorSpeed < 0);
  analogWrite(enableRightMotor, abs(rightMotorSpeed));

  // Motor izquierdo
  digitalWrite(leftMotorPin1, leftMotorSpeed > 0);
  digitalWrite(leftMotorPin2, leftMotorSpeed < 0);
  analogWrite(enableLeftMotor, abs(leftMotorSpeed));
}

// Bluetooth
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
    processCommand(inputString);
    inputString = "";
    stringComplete = false;
  }

  if (millis() - tiempoUltimoEnvio > intervaloEnvio) {
    noInterrupts();
    long currIzq = pulsosIzq;
    long currDer = pulsosDer;
    interrupts(); // interrumpe los void anteriores (interrumpe contadores iz der)

    long deltaIzq = currIzq - prevPulsosIzq; //calcula la diferencia de los pulsos
    long deltaDer = currDer - prevPulsosDer;

    float distIzq = currIzq * DistanciaPorPulso; // calcula la distancia acumulada
    float distDer = currDer * DistanciaPorPulso;

    float velAngularIzq = (deltaIzq * 1000.0 / intervaloEnvio) / PulsosPorRevolucion; // calcula la velocidad angular
    float velAngularDer = (deltaDer * 1000.0 / intervaloEnvio) / PulsosPorRevolucion;

    SerialBT.printf("PL%ldCL%ldDL%.2fWL%.2fPR%ldCR%ldDR%.2fWR%.2f\n", // envia a matlab los siguientes datos
      prevPulsosIzq, currIzq, distIzq, velAngularIzq,
      prevPulsosDer, currDer, distDer, velAngularDer);

    prevPulsosIzq = currIzq;
    prevPulsosDer = currDer;

    tiempoUltimoEnvio = millis();
  }
}

// Procesar comandos de movimiento
void processCommand(String cmd) {
  if (cmd.length() < 2) return;

  char action = cmd.charAt(0);
  int speed = cmd.substring(1).toInt();
  speed = constrain(speed, 0, 255);
  int rightMotorSpeed = 0, leftMotorSpeed = 0;

  digitalWrite(ledPin, HIGH);

  switch (action) {
    case 'w': rightMotorSpeed = speed; leftMotorSpeed = speed; break;
    case 's': rightMotorSpeed = -speed; leftMotorSpeed = -speed; break;
    case 'a': rightMotorSpeed = speed; leftMotorSpeed = 0; break;
    case 'd': rightMotorSpeed = 0; leftMotorSpeed = speed; break;
    case 'f': rightMotorSpeed = 0; leftMotorSpeed = 0; break;
    default: break;
  }

  rotateMotor(rightMotorSpeed, leftMotorSpeed);
  delay(100);
  digitalWrite(ledPin, LOW);
}
