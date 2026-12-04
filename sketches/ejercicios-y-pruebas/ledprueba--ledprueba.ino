#include "BluetoothSerial.h"

BluetoothSerial SerialBT;

// Cambia este pin si el LED de tu placa no es el 2
const int LED_PIN = 2;

void setup() {
  // Serial por USB para debug
  Serial.begin(115200);
  delay(1000);
  Serial.println("Arrancando ESP32 TEST BT...");

  // Iniciar Bluetooth clásico con el mismo nombre que usas en MATLAB
  if (!SerialBT.begin("RobotMPU6050")) {
    Serial.println("ERROR: Bluetooth NO se pudo iniciar");
  } else {
    Serial.println("Bluetooth iniciado OK (RobotMPU6050)");
  }

  // LED para ver si el loop corre
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
}

void loop() {
  // Parpadeo: 500 ms ON, 500 ms OFF
  digitalWrite(LED_PIN, HIGH);
  delay(500);
  digitalWrite(LED_PIN, LOW);
  delay(500);

  // Enviar texto por Bluetooth
  SerialBT.println("Hola desde ESP32 (TEST BT)");
}
