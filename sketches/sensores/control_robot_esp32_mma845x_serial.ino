//========================================================
//  ESP32 + MMA845x (sin librería) + L298N + MATLAB GUI
//========================================================
//  - Lee aceleraciones (X,Y,Z) directamente por I2C.
//  - Envía ax,ay,az por Serial en formato CSV.
//  - Recibe comandos "VEL,vIzq,vDer" desde MATLAB.
//  - Controla motores mediante L298N.
//========================================================

#include <Wire.h>

//--------------------------------------------------------
// 1) Dirección y registros del MMA845x
//--------------------------------------------------------
#define MMA845x_ADDR       0x1C  // Dirección I2C por defecto
#define REG_WHO_AM_I       0x0D
#define REG_CTRL_REG1      0x2A
#define REG_OUT_X_MSB      0x01
#define REG_XYZ_DATA_CFG   0x0E

//--------------------------------------------------------
// 2) Pines del L298N (idéntico a tu configuración)
//--------------------------------------------------------
const int pinENA_izquierdo  = 5;
const int pinIN1_izquierdo  = 18;
const int pinIN2_izquierdo  = 19;
const int pinENB_derecho    = 17;
const int pinIN3_derecho    = 16;
const int pinIN4_derecho    = 4;

const int frecuenciaPWM      = 20000;
const int resolucionPWM_bits = 8;

//--------------------------------------------------------
unsigned long tPrevio = 0;
const unsigned long periodoMuestreo_ms = 100;

// Buffer para comando serial
const int TAM_MAX_LINEA = 64;
char bufferLinea[TAM_MAX_LINEA];
int indiceLinea = 0;

//--------------------------------------------------------
// 3) SETUP
//--------------------------------------------------------
void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22); // SDA=21, SCL=22 (ESP32)

  // Inicializar sensor
  inicializarMMA845x();

  // Inicializar motores
  inicializarMotores();

  Serial.println("ESP32 + MMA845x listo.");
}

//--------------------------------------------------------
// 4) LOOP
//--------------------------------------------------------
void loop() {
  unsigned long tAhora = millis();

  // Enviar datos cada 100 ms
  if (tAhora - tPrevio >= periodoMuestreo_ms) {
    tPrevio = tAhora;
    float ax, ay, az;
    leerAceleracion(ax, ay, az);
    Serial.print(ax, 3); Serial.print(",");
    Serial.print(ay, 3); Serial.print(",");
    Serial.println(az, 3);
  }

  // Revisar comandos desde MATLAB
  procesarComandosSerial();
}

//--------------------------------------------------------
// 5) Inicializar MMA845x
//--------------------------------------------------------
void inicializarMMA845x() {
  Wire.beginTransmission(MMA845x_ADDR);
  Wire.write(REG_CTRL_REG1);
  Wire.write(0x00); // Modo standby
  Wire.endTransmission();

  // Configurar rango ±2g
  Wire.beginTransmission(MMA845x_ADDR);
  Wire.write(REG_XYZ_DATA_CFG);
  Wire.write(0x00);
  Wire.endTransmission();

  // Activar sensor
  Wire.beginTransmission(MMA845x_ADDR);
  Wire.write(REG_CTRL_REG1);
  Wire.write(0x01); // Modo activo
  Wire.endTransmission();

  delay(100);

  // Comprobar identidad
  Wire.beginTransmission(MMA845x_ADDR);
  Wire.write(REG_WHO_AM_I);
  Wire.endTransmission(false);
  Wire.requestFrom(MMA845x_ADDR, (uint8_t)1);
  uint8_t who = Wire.read();
  if (who == 0x1A || who == 0x2A || who == 0x3A) {
    Serial.println("MMA845x detectado correctamente.");
  } else {
    Serial.print("Error: WHO_AM_I = 0x");
    Serial.println(who, HEX);
  }
}

//--------------------------------------------------------
// 6) Leer aceleraciones crudas y convertir a 'g'
//--------------------------------------------------------
void leerAceleracion(float &ax, float &ay, float &az) {
  Wire.beginTransmission(MMA845x_ADDR);
  Wire.write(REG_OUT_X_MSB);
  Wire.endTransmission(false);
  Wire.requestFrom(MMA845x_ADDR, (uint8_t)6);

  int16_t x = ((Wire.read() << 8) | Wire.read()) >> 2;
  int16_t y = ((Wire.read() << 8) | Wire.read()) >> 2;
  int16_t z = ((Wire.read() << 8) | Wire.read()) >> 2;

  // Conversión: 14 bits → ±2g = 4096 counts/g
  ax = (float)x / 4096.0;
  ay = (float)y / 4096.0;
  az = (float)z / 4096.0;
}

//--------------------------------------------------------
// 7) Inicialización de motores y PWM
//--------------------------------------------------------
void inicializarMotores() {
  pinMode(pinIN1_izquierdo, OUTPUT);
  pinMode(pinIN2_izquierdo, OUTPUT);
  pinMode(pinIN3_derecho, OUTPUT);
  pinMode(pinIN4_derecho, OUTPUT);

  ledcAttach(pinENA_izquierdo, frecuenciaPWM, resolucionPWM_bits);
  ledcAttach(pinENB_derecho, frecuenciaPWM, resolucionPWM_bits);

  ledcWrite(pinENA_izquierdo, 0);
  ledcWrite(pinENB_derecho, 0);
}

//--------------------------------------------------------
// 8) Aplicar velocidades a motores
//--------------------------------------------------------
void aplicarVelocidadMotores(int vIzq, int vDer) {
  vIzq = constrain(vIzq, -255, 255);
  vDer = constrain(vDer, -255, 255);

  // Motor izquierdo
  if (vIzq > 0) {
    digitalWrite(pinIN1_izquierdo, HIGH);
    digitalWrite(pinIN2_izquierdo, LOW);
  } else if (vIzq < 0) {
    digitalWrite(pinIN1_izquierdo, LOW);
    digitalWrite(pinIN2_izquierdo, HIGH);
  } else {
    digitalWrite(pinIN1_izquierdo, LOW);
    digitalWrite(pinIN2_izquierdo, LOW);
  }

  // Motor derecho
  if (vDer > 0) {
    digitalWrite(pinIN3_derecho, HIGH);
    digitalWrite(pinIN4_derecho, LOW);
  } else if (vDer < 0) {
    digitalWrite(pinIN3_derecho, LOW);
    digitalWrite(pinIN4_derecho, HIGH);
  } else {
    digitalWrite(pinIN3_derecho, LOW);
    digitalWrite(pinIN4_derecho, LOW);
  }

  ledcWrite(pinENA_izquierdo, abs(vIzq));
  ledcWrite(pinENB_derecho, abs(vDer));
}

//--------------------------------------------------------
// 9) Procesar comandos serial (idéntico al original)
//--------------------------------------------------------
void procesarComandosSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == '\n') {
      bufferLinea[indiceLinea] = '\0';
      interpretarComando(bufferLinea);
      indiceLinea = 0;
    } else if (c != '\r') {
      if (indiceLinea < TAM_MAX_LINEA - 1) bufferLinea[indiceLinea++] = c;
      else indiceLinea = 0;
    }
  }
}

//--------------------------------------------------------
// 10) Interpretar comando tipo "VEL,vIzq,vDer"
//--------------------------------------------------------
void interpretarComando(char* linea) {
  char copia[TAM_MAX_LINEA];
  strncpy(copia, linea, TAM_MAX_LINEA);
  copia[TAM_MAX_LINEA - 1] = '\0';

  char* token = strtok(copia, ",");
  if (token == NULL) return;

  if (strcmp(token, "VEL") == 0) {
    int vIzq = atoi(strtok(NULL, ","));
    int vDer = atoi(strtok(NULL, ","));
    aplicarVelocidadMotores(vIzq, vDer);
  }
}
