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

void setup() {
  Serial.begin(115200);

  #if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
    #error Bluetooth is not enabled! Please enable it in menuconfig.
  #endif

  SerialBT.begin(device_name);
  Serial.printf("Dispositivo \"%s\" listo para emparejar.\n", device_name.c_str());

  setUpPinModes();
}

void setUpPinModes() {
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
}

void rotateMotor(int rightMotorSpeed, int leftMotorSpeed) {
  // Control motor derecho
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

  // Control motor izquierdo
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

// Variables para recibir comando completo
String inputString = "";
bool stringComplete = false;

void loop() {
  // Leer datos bluetooth hasta '\n'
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
}

void processCommand(String cmd) {
  if (cmd.length() < 2) {
    Serial.println("Comando demasiado corto");
    return;
  }

  char action = cmd.charAt(0);
  int speed = cmd.substring(1).toInt();
  speed = constrain(speed, 0, 255);

  int rightMotorSpeed = 0;
  int leftMotorSpeed = 0;

  digitalWrite(ledPin, HIGH);

  switch (action) {
    case 'w':  // ambos motores adelante (avanzar)
      rightMotorSpeed = speed;
      leftMotorSpeed = speed;
      Serial.println("Adelante");
      break;
    case 's':  // ambos motores atrás (retroceder)
      rightMotorSpeed = -speed;
      leftMotorSpeed = -speed;
      Serial.println("Atrás");
      break;
    case 'a':  // solo motor derecho adelante (giro a la izquierda)
      rightMotorSpeed = speed;
      leftMotorSpeed = 0;
      Serial.println("Giro izquierda (motor derecho)");
      break;
    case 'd':  // solo motor izquierdo adelante (giro a la derecha)
      rightMotorSpeed = 0;
      leftMotorSpeed = speed;
      Serial.println("Giro derecha (motor izquierdo)");
      break;
    case 'f':  // frenar/parar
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


