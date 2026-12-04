#include <Wire.h>
#include <math.h>
#include "BluetoothSerial.h"

//--------------------------------------------------------
// 0) MODO DEPURACIÓN
//--------------------------------------------------------
#define DEBUG_SERIE 0   // PONER 1 PARA VER MENSAJES POR MONITOR SERIE

//--------------------------------------------------------
// 0b) OBJETO BLUETOOTH
//--------------------------------------------------------
BluetoothSerial SerialBT;

// Flujo que usa MATLAB (Bluetooth)
#define MAT_STREAM SerialBT
// Flujo de depuración opcional (USB)
#define DBG_STREAM Serial

//--------------------------------------------------------
// 1) CONFIGURACIÓN DEL MPU6050
//--------------------------------------------------------
const uint8_t MPU6050_ADDR        = 0x68;
const uint8_t MPU6050_PWR_MGMT1   = 0x6B;
const uint8_t MPU6050_SMPLRT_DIV  = 0x19;
const uint8_t MPU6050_CONFIG      = 0x1A;
const uint8_t MPU6050_GYRO_CONFIG = 0x1B;
const uint8_t MPU6050_ACCEL_CONFIG= 0x1C;
const uint8_t MPU6050_INT_ENABLE  = 0x38;

//--------------------------------------------------------
// Ganancia y filtro para yaw (giroscopio)
//--------------------------------------------------------
const float YAW_GAIN        = 4.0f;   // ≈ 4 vueltas físicas -> 1 vuelta en MATLAB
const float YAW_MIN_DEG     = 0.0f;   // umbral mínimo de cambio (en grados)
const int   PWM_DIFF_TURN   = 40;     // diferencia mínima de PWM para considerar "giro"


const uint8_t MPU6050_ACCEL_XOUT_H = 0x3B;

int16_t ax_raw, ay_raw, az_raw;
int16_t gx_raw, gy_raw, gz_raw;

float ax_g, ay_g, az_g;
float gx_dps, gy_dps, gz_dps;
float temp_C = 0.0;

const float ACCEL_SENS_2G = 16384.0;
const float GYRO_SENS_250 = 131.0;

//--------------------------------------------------------
// 2) CALIBRACIÓN DEL MPU6050
//--------------------------------------------------------
float ax_offset = 0, ay_offset = 0, az_offset = 0;
float gx_offset = 0, gy_offset = 0, gz_offset = 0;

const int NUM_MUESTRAS_CALIBRACION = 500;

//--------------------------------------------------------
// 3) PROMEDIO MÓVIL GIROSCOPIO
//--------------------------------------------------------
const int N_PROMEDIO = 5;
float buffer_gx[N_PROMEDIO];
float buffer_gy[N_PROMEDIO];
float buffer_gz[N_PROMEDIO];

int   indiceBuffer       = 0;
int   numMuestrasLlenas  = 0;

//--------------------------------------------------------
// 4) TIEMPO DE MUESTREO (IMU / CONTROL RUTA)
//--------------------------------------------------------
unsigned long tiempoAnteriorMuestreo = 0;
const unsigned long periodoMuestreo_ms = 100; // 10 Hz para IMU y control de ruta

//--------------------------------------------------------
// 5) PINES Y PWM PARA L298N (MOTORES)
//--------------------------------------------------------

// Motor izquierdo conectado al lado A del L298N
const int pinENA_izquierdo  = 5;   // ENA (entrada PWM para motor izquierdo)
const int pinIN1_izquierdo  = 18;  // IN1
const int pinIN2_izquierdo  = 19;  // IN2

// Motor derecho conectado al lado B del L298N
const int pinENB_derecho    = 14;  // ENB (entrada PWM para motor derecho)
const int pinIN3_derecho    = 13;  // IN3
const int pinIN4_derecho    = 12;  // IN4

// PWM ESP32 (API core 3.x: ledcAttach(pin, freq, resol))
const int frecuenciaPWM      = 20000; // 20 kHz
const int resolucionPWM_bits = 8;     // 0-255

// Velocidades actuales (PWM) para estimar velocidad lineal
int velocidad_izquierda_actual = 0;
int velocidad_derecha_actual   = 0;

// Factor empírico de conversión PWM → velocidad (m/s aprox. en el modelo)
float factorVelLineal = 0.003f;

//--------------------------------------------------------
// 6) BUFFER SERIAL PARA COMANDOS (Bluetooth)
//--------------------------------------------------------
const int TAM_MAX_LINEA = 512;     // suficiente para líneas largas X=...
char bufferLinea[TAM_MAX_LINEA];
int  indiceLinea = 0;

//--------------------------------------------------------
// 7) ESTADO DEL ROBOT (POSE) Y RUTA
//--------------------------------------------------------
float posX   = 0.0f;  // metros
float posY   = 0.0f;  // metros
float yawRad = 0.0f;  // radianes

// Ruta (waypoints) usada por el control de ruta
const int MAX_WAYPOINTS = 5000;
float rutaX[MAX_WAYPOINTS];
float rutaY[MAX_WAYPOINTS];
int   numWaypoints           = 0;
int   numWaypointsEsperados  = 0;
int   indiceWaypointActual   = 0;
bool  rutaRecibiendo         = false;
bool  rutaSiguiendo          = false;

// Parámetros de seguimiento de ruta
const float UMBRAL_DISTANCIA  = 0.02f;           // 2 cm
const float Kp_angulo         = 2.0f;            // ganancia proporcional (si lo usáramos)
const int   PWM_BASE          = 180;             // PWM base para avanzar
const float ANG_TOL_GRADOS    = 5.0f;            // tolerancia angular
const float ANG_TOL_RAD       = ANG_TOL_GRADOS * PI / 180.0f;
const int   PWM_TURN          = 160;             // PWM para giro sobre el eje

//--------------------------------------------------------
// 7b) MODO PROFESOR - TRAJECTORIA POR BLOQUES
//--------------------------------------------------------
float Ts_tray = 0.005f;       // tiempo de muestreo recibido con CMD:SET_TS
int   N_total_tray = 0;       // opcional, si se desea llevar la cuenta

enum BlockMode_t { BLOCK_NONE, BLOCK_SET_TS, BLOCK_TRAY };
BlockMode_t blockMode = BLOCK_NONE;

// Variables temporales para TRAY_BLOQUE
int  tempOffset = 0;
int  tempCount  = 0;

//--------------------------------------------------------
// 8) CONFIGURACIÓN INICIAL
//--------------------------------------------------------
void setup()
{
  // Serial USB para ver mensajes
  DBG_STREAM.begin(115200);
  DBG_STREAM.println("Arrancando ESP32...");

  // Intentar encender Bluetooth
  if (!SerialBT.begin("RobotMPU6050")) {
    DBG_STREAM.println("ERROR: Bluetooth NO se pudo iniciar");
  } else {
    DBG_STREAM.println("Bluetooth iniciado OK (RobotMPU6050)");
  }

  Wire.begin();
  delay(1000);

  inicializarMPU6050();
  calibrarMPU6050();
  inicializarMotores();

  DBG_STREAM.println("Setup completo.");
}

//--------------------------------------------------------
// 9) BUCLE PRINCIPAL
//--------------------------------------------------------
void loop()
{
  unsigned long tiempoActual = millis();

  // Lectura IMU + actualización de pose + envío de datos + control de ruta
  if (tiempoActual - tiempoAnteriorMuestreo >= periodoMuestreo_ms) {
    unsigned long dt_ms = tiempoActual - tiempoAnteriorMuestreo;
    tiempoAnteriorMuestreo = tiempoActual;
    float dt = dt_ms / 1000.0f;

    leerMPU6050();
    aplicarPromedioMovilGiroscopio();
    actualizarPose(dt);      // usa gz_dps y PWM actuales
    enviarDatosCSV();        // IMU + pose

    // Control de ruta (si está activa) con la ruta cargada
    actualizarControlRuta();
  }

  // Procesar comandos entrantes desde MATLAB (vía Bluetooth)
  procesarComandosSerial();
}

//--------------------------------------------------------
// FUNCIONES MPU6050
//--------------------------------------------------------
void inicializarMPU6050()
{
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_PWR_MGMT1);
  Wire.write(0x00);
  Wire.endTransmission();
  delay(100);

  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_SMPLRT_DIV);
  Wire.write(0x07); // ~125 Hz
  Wire.endTransmission();

  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_CONFIG);
  Wire.write(0x03); // DLPF ~44Hz
  Wire.endTransmission();

  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_GYRO_CONFIG);
  Wire.write(0x00);
  Wire.endTransmission();

  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_ACCEL_CONFIG);
  Wire.write(0x00);
  Wire.endTransmission();

  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_INT_ENABLE);
  Wire.write(0x01);
  Wire.endTransmission();

  delay(100);
}

void leerMPU6050()
{
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_ACCEL_XOUT_H);
  Wire.endTransmission(false);

  Wire.requestFrom(MPU6050_ADDR, (uint8_t)14, (uint8_t)true);

  ax_raw = (Wire.read() << 8) | Wire.read();
  ay_raw = (Wire.read() << 8) | Wire.read();
  az_raw = (Wire.read() << 8) | Wire.read();
  int16_t temp_raw = (Wire.read() << 8) | Wire.read();
  gx_raw = (Wire.read() << 8) | Wire.read();
  gy_raw = (Wire.read() << 8) | Wire.read();
  gz_raw = (Wire.read() << 8) | Wire.read();

  ax_g = (ax_raw / ACCEL_SENS_2G) - ax_offset;
  ay_g = (ay_raw / ACCEL_SENS_2G) - ay_offset;
  az_g = (az_raw / ACCEL_SENS_2G) - az_offset;

  gx_dps = (gx_raw / GYRO_SENS_250) - gx_offset;
  gy_dps = (gy_raw / GYRO_SENS_250) - gy_offset;
  gz_dps = (gz_raw / GYRO_SENS_250) - gz_offset;

  temp_C = (temp_raw / 340.0f) + 36.53f;
}

void calibrarMPU6050()
{
  long suma_ax = 0, suma_ay = 0, suma_az = 0;
  long suma_gx = 0, suma_gy = 0, suma_gz = 0;

  if (DEBUG_SERIE) {
    DBG_STREAM.println("Calibrando MPU6050... Mantener el sensor quieto...");
  }

  for (int i = 0; i < NUM_MUESTRAS_CALIBRACION; i++) {
    leerMPU6050();

    suma_ax += ax_raw;
    suma_ay += ay_raw;
    suma_az += az_raw;

    suma_gx += gx_raw;
    suma_gy += gy_raw;
    suma_gz += gz_raw;

    delay(5);
  }

  float prom_ax = (float)suma_ax / NUM_MUESTRAS_CALIBRACION;
  float prom_ay = (float)suma_ay / NUM_MUESTRAS_CALIBRACION;
  float prom_az = (float)suma_az / NUM_MUESTRAS_CALIBRACION;

  float prom_gx = (float)suma_gx / NUM_MUESTRAS_CALIBRACION;
  float prom_gy = (float)suma_gy / NUM_MUESTRAS_CALIBRACION;
  float prom_gz = (float)suma_gz / NUM_MUESTRAS_CALIBRACION;

  ax_offset = prom_ax / ACCEL_SENS_2G;
  ay_offset = prom_ay / ACCEL_SENS_2G;
  az_offset = (prom_az / ACCEL_SENS_2G) - 1.0f; // en reposo ~1g

  gx_offset = prom_gx / GYRO_SENS_250;
  gy_offset = prom_gy / GYRO_SENS_250;
  gz_offset = prom_gz / GYRO_SENS_250;

  if (DEBUG_SERIE) {
    DBG_STREAM.println("Calibración completa.");
  }
}

//--------------------------------------------------------
// 10) PROMEDIO MÓVIL GIROSCOPIO
//--------------------------------------------------------
void aplicarPromedioMovilGiroscopio()
{
  buffer_gx[indiceBuffer] = gx_dps;
  buffer_gy[indiceBuffer] = gy_dps;
  buffer_gz[indiceBuffer] = gz_dps;

  indiceBuffer++;
  if (indiceBuffer >= N_PROMEDIO) {
    indiceBuffer = 0;
  }

  if (numMuestrasLlenas < N_PROMEDIO) {
    numMuestrasLlenas++;
  }

  float suma_gx = 0, suma_gy = 0, suma_gz = 0;
  for (int i = 0; i < numMuestrasLlenas; i++) {
    suma_gx += buffer_gx[i];
    suma_gy += buffer_gy[i];
    suma_gz += buffer_gz[i];
  }

  if (numMuestrasLlenas > 0) {
    gx_dps = suma_gx / numMuestrasLlenas;
    gy_dps = suma_gy / numMuestrasLlenas;
    gz_dps = suma_gz / numMuestrasLlenas;
  }
}

//--------------------------------------------------------
// 11) ACTUALIZAR POSE DEL ROBOT
//--------------------------------------------------------
//--------------------------------------------------------
// 11) ACTUALIZAR POSE DEL ROBOT
//--------------------------------------------------------
//--------------------------------------------------------
// 11) ACTUALIZAR POSE DEL ROBOT
//    - Solo integra yaw cuando el robot realmente está girando
//      (motores con signos opuestos o diferencia grande de PWM)
//    - Aplica una ganancia YAW_GAIN para compensar que en la práctica
//      el yaw del MPU "se queda corto" frente al giro real.
//--------------------------------------------------------
void actualizarPose(float dt)
{
  // Velocidad lineal aproximada por PWM (esto se mantiene igual)
  float v_lineal = factorVelLineal *
                   (velocidad_izquierda_actual + velocidad_derecha_actual) / 2.0f;

  // ¿El robot está girando?
  bool estaGirando = false;

  // Giro puro: motores con signos opuestos (ej. 160,-160)
  if (velocidad_izquierda_actual * velocidad_derecha_actual < 0) {
    estaGirando = true;
  }
  // O bien diferencia de velocidades suficientemente grande
  else if (abs(velocidad_izquierda_actual - velocidad_derecha_actual) > PWM_DIFF_TURN) {
    estaGirando = true;
  }

  // Solo integramos yaw si realmente está girando
  if (estaGirando) {
    // Aplicar ganancia para "amplificar" el giro real
    float w_deg = gz_dps * YAW_GAIN;

    // Filtro pequeñito para no integrar ruido ultra pequeño
    if (fabs(w_deg) > YAW_MIN_DEG) {
      float w_rad = w_deg * (PI / 180.0f);
      yawRad += w_rad * dt;

      // Normalizar yaw a [-pi, pi]
      if (yawRad > PI) {
        yawRad -= 2.0f * PI;
      } else if (yawRad < -PI) {
        yawRad += 2.0f * PI;
      }
    }
  }
  // Si NO está girando, mantenemos yaw constante
  // (así no aparece el "serrucho" cuando vas solo adelante/atrás)

  // Actualizar posición usando el yaw actual
  posX += v_lineal * cosf(yawRad) * dt;
  posY += v_lineal * sinf(yawRad) * dt;
}




//--------------------------------------------------------
// 12) ENVÍO DATOS A MATLAB (CSV)
// ax,ay,az,gx,gy,gz,temp,posX,posY,yaw
//--------------------------------------------------------
void enviarDatosCSV()
{
  if (!DEBUG_SERIE) {
    MAT_STREAM.print(ax_g, 4);   MAT_STREAM.print(',');
    MAT_STREAM.print(ay_g, 4);   MAT_STREAM.print(',');
    MAT_STREAM.print(az_g, 4);   MAT_STREAM.print(',');
    MAT_STREAM.print(gx_dps, 4); MAT_STREAM.print(',');
    MAT_STREAM.print(gy_dps, 4); MAT_STREAM.print(',');
    MAT_STREAM.print(gz_dps, 4); MAT_STREAM.print(',');
    MAT_STREAM.print(temp_C, 2); MAT_STREAM.print(',');
    MAT_STREAM.print(posX, 4);   MAT_STREAM.print(',');
    MAT_STREAM.print(posY, 4);   MAT_STREAM.print(',');
    MAT_STREAM.println(yawRad, 4);
  } else {
    DBG_STREAM.print("AX(g): "); DBG_STREAM.print(ax_g, 4);
    DBG_STREAM.print(" AY(g): "); DBG_STREAM.print(ay_g, 4);
    DBG_STREAM.print(" AZ(g): "); DBG_STREAM.print(az_g, 4);
    DBG_STREAM.print(" | GX(dps): "); DBG_STREAM.print(gx_dps, 4);
    DBG_STREAM.print(" GY(dps): "); DBG_STREAM.print(gy_dps, 4);
    DBG_STREAM.print(" GZ(dps): "); DBG_STREAM.print(gz_dps, 4);
    DBG_STREAM.print(" Temp(C): "); DBG_STREAM.print(temp_C, 2);
    DBG_STREAM.print(" | X: "); DBG_STREAM.print(posX, 4);
    DBG_STREAM.print(" Y: "); DBG_STREAM.print(posY, 4);
    DBG_STREAM.print(" Yaw(rad): "); DBG_STREAM.println(yawRad, 4);
  }
}

//--------------------------------------------------------
// 13) INICIALIZACIÓN DE MOTORES Y PWM (L298N)
//--------------------------------------------------------
void inicializarMotores()
{
  pinMode(pinIN1_izquierdo, OUTPUT);
  pinMode(pinIN2_izquierdo, OUTPUT);
  pinMode(pinIN3_derecho,   OUTPUT);
  pinMode(pinIN4_derecho,   OUTPUT);

  ledcAttach(pinENA_izquierdo, frecuenciaPWM, resolucionPWM_bits);
  ledcAttach(pinENB_derecho,   frecuenciaPWM, resolucionPWM_bits);

  ledcWrite(pinENA_izquierdo, 0);
  ledcWrite(pinENB_derecho,   0);

  digitalWrite(pinIN1_izquierdo, LOW);
  digitalWrite(pinIN2_izquierdo, LOW);
  digitalWrite(pinIN3_derecho,   LOW);
  digitalWrite(pinIN4_derecho,   LOW);

  velocidad_izquierda_actual = 0;
  velocidad_derecha_actual   = 0;
}

//--------------------------------------------------------
// 14) APLICAR VELOCIDADES A LOS MOTORES (-255..255)
//--------------------------------------------------------
void aplicarVelocidadMotores(int velocidad_izquierda, int velocidad_derecha)
{
  if (velocidad_izquierda > 255)  velocidad_izquierda = 255;
  if (velocidad_izquierda < -255) velocidad_izquierda = -255;
  if (velocidad_derecha > 255)    velocidad_derecha   = 255;
  if (velocidad_derecha < -255)   velocidad_derecha   = -255;

  velocidad_izquierda_actual = velocidad_izquierda;
  velocidad_derecha_actual   = velocidad_derecha;

  if (velocidad_izquierda > 0) {
    digitalWrite(pinIN1_izquierdo, HIGH);
    digitalWrite(pinIN2_izquierdo, LOW);
  } else if (velocidad_izquierda < 0) {
    digitalWrite(pinIN1_izquierdo, LOW);
    digitalWrite(pinIN2_izquierdo, HIGH);
  } else {
    digitalWrite(pinIN1_izquierdo, LOW);
    digitalWrite(pinIN2_izquierdo, LOW);
  }

  if (velocidad_derecha > 0) {
    digitalWrite(pinIN3_derecho, HIGH);
    digitalWrite(pinIN4_derecho, LOW);
  } else if (velocidad_derecha < 0) {
    digitalWrite(pinIN3_derecho, LOW);
    digitalWrite(pinIN4_derecho, HIGH);
  } else {
    digitalWrite(pinIN3_derecho, LOW);
    digitalWrite(pinIN4_derecho, LOW);
  }

  int pwm_izq = abs(velocidad_izquierda);
  int pwm_der = abs(velocidad_derecha);

  ledcWrite(pinENA_izquierdo, pwm_izq);
  ledcWrite(pinENB_derecho,   pwm_der);
}

//--------------------------------------------------------
// 15) PROCESAR COMANDOS SERIALES (Bluetooth)
//--------------------------------------------------------
void interpretarLineaComando(char* linea);  // declaración adelantada
void interpretarBloqueCMD(char* linea);     // declaración adelantada

void procesarComandosSerial()
{
  while (MAT_STREAM.available() > 0) {
    char c = MAT_STREAM.read();

    if (c == '\n') {
      bufferLinea[indiceLinea] = '\0';
      if (DEBUG_SERIE) {
        DBG_STREAM.print("Linea RX: ");
        DBG_STREAM.println(bufferLinea);
      }
      interpretarLineaComando(bufferLinea);
      indiceLinea = 0;
    } else if (c != '\r') {
      if (indiceLinea < (TAM_MAX_LINEA - 1)) {
        bufferLinea[indiceLinea++] = c;
      } else {
        indiceLinea = 0; // overflow: reset
      }
    }
  }
}

//--------------------------------------------------------
// 16) INTERPRETACIÓN COMANDOS
//--------------------------------------------------------
void parseCSVFloatsIntoArray(char* str, float* dest, int offset, int maxCount)
{
  int idx = 0;
  char* token = strtok(str, ",");
  while (token != NULL && idx < maxCount) {
    dest[offset + idx] = atof(token);
    idx++;
    token = strtok(NULL, ",");
  }
}

void interpretarBloqueCMD(char* linea)
{
  if (strncmp(linea, "CMD:", 4) == 0) {
    if (strcmp(linea, "CMD:SET_TS") == 0) {
      blockMode = BLOCK_SET_TS;
      if (DEBUG_SERIE) DBG_STREAM.println("CMD:SET_TS recibido.");
    }
    else if (strcmp(linea, "CMD:TRAY_BLOQUE") == 0) {
      blockMode = BLOCK_TRAY;
      tempOffset = 0;
      tempCount  = 0;
      if (DEBUG_SERIE) DBG_STREAM.println("CMD:TRAY_BLOQUE recibido.");
    }
    else if (strcmp(linea, "CMD:START") == 0) {
      if (numWaypoints > 0) {
        rutaRecibiendo       = false;
        rutaSiguiendo        = true;
        indiceWaypointActual = 0;
        if (DEBUG_SERIE) {
          DBG_STREAM.print("CMD:START -> numWaypoints=");
          DBG_STREAM.println(numWaypoints);
        }
      }
    }
    else if (strcmp(linea, "CMD:PAUSE") == 0) {
      rutaSiguiendo = false;
      aplicarVelocidadMotores(0,0);
      if (DEBUG_SERIE) DBG_STREAM.println("CMD:PAUSE");
    }
    else if (strcmp(linea, "CMD:STOP") == 0 ||
             strcmp(linea, "CMD:ABORT") == 0) {
      rutaSiguiendo = false;
      aplicarVelocidadMotores(0,0);
      if (DEBUG_SERIE) DBG_STREAM.println("CMD:STOP/ABORT");
    }
    else if (strcmp(linea, "CMD:HOME") == 0) {
      rutaSiguiendo = false;
      aplicarVelocidadMotores(0,0);
      posX = 0.0f;
      posY = 0.0f;
      yawRad = 0.0f;
      if (DEBUG_SERIE) DBG_STREAM.println("CMD:HOME -> pose reseteada.");
    }
    return;
  }

  if (strcmp(linea, "END") == 0) {
    if (blockMode == BLOCK_SET_TS) {
      if (DEBUG_SERIE) {
        DBG_STREAM.print("SET_TS finalizado. Ts_tray=");
        DBG_STREAM.println(Ts_tray, 6);
      }
      blockMode = BLOCK_NONE;
    }
    else if (blockMode == BLOCK_TRAY) {
      int endIndex = tempOffset + tempCount;
      if (endIndex > numWaypoints) {
        numWaypoints = endIndex;
      }
      if (DEBUG_SERIE) {
        DBG_STREAM.print("TRAY_BLOQUE finalizado. numWaypoints=");
        DBG_STREAM.println(numWaypoints);
      }
      blockMode = BLOCK_NONE;
    }
    return;
  }

  if (blockMode == BLOCK_SET_TS) {
    if (strncmp(linea, "TS=", 3) == 0) {
      Ts_tray = atof(linea + 3);
    }
    return;
  }

  if (blockMode == BLOCK_TRAY) {
    if (strncmp(linea, "OFFSET=", 7) == 0) {
      tempOffset = atoi(linea + 7);
      if (tempOffset < 0) tempOffset = 0;
      if (tempOffset >= MAX_WAYPOINTS) tempOffset = MAX_WAYPOINTS - 1;
    }
    else if (strncmp(linea, "COUNT=", 6) == 0) {
      tempCount = atoi(linea + 6);
      if (tempOffset + tempCount > MAX_WAYPOINTS) {
        tempCount = MAX_WAYPOINTS - tempOffset;
      }
    }
    else if (strncmp(linea, "X=", 2) == 0) {
      char* data = linea + 2;
      parseCSVFloatsIntoArray(data, rutaX, tempOffset, tempCount);
    }
    else if (strncmp(linea, "Y=", 2) == 0) {
      char* data = linea + 2;
      parseCSVFloatsIntoArray(data, rutaY, tempOffset, tempCount);
    }
    return;
  }
}

void interpretarLineaComando(char* linea)
{
  // Si estamos en modo bloque o la línea empieza por CMD: o es END,
  // lo manejamos en interpretarBloqueCMD
  if (blockMode != BLOCK_NONE ||
      strncmp(linea, "CMD:", 4) == 0 ||
      strcmp(linea, "END") == 0) {
    interpretarBloqueCMD(linea);
    return;
  }

  char copia[TAM_MAX_LINEA];
  strncpy(copia, linea, TAM_MAX_LINEA);
  copia[TAM_MAX_LINEA - 1] = '\0';

  if (DEBUG_SERIE) {
    DBG_STREAM.print("Comando recibido (modo clasico): ");
    DBG_STREAM.println(copia);
  }

  const char* delimitador = ",";
  char* token = strtok(copia, delimitador);
  if (token == NULL) return;

  // --- Comando VEL,vIzq,vDer ---
  if (strcmp(token, "VEL") == 0) {
    char* tokIzq = strtok(NULL, delimitador);
    char* tokDer = strtok(NULL, delimitador);
    if (tokIzq == NULL || tokDer == NULL) return;

    int vIzq = atoi(tokIzq);
    int vDer = atoi(tokDer);

    // Cualquier comando manual cancela seguimiento de ruta
    rutaSiguiendo = false;
    aplicarVelocidadMotores(vIzq, vDer);

    if (DEBUG_SERIE) {
      DBG_STREAM.print("Aplicando VEL -> Izq: ");
      DBG_STREAM.print(vIzq);
      DBG_STREAM.print(" Der: ");
      DBG_STREAM.println(vDer);
    }
  }
  // --- Comando PATH_START,N ---
  else if (strcmp(token, "PATH_START") == 0) {
    char* tokN = strtok(NULL, delimitador);
    if (tokN == NULL) return;

    int N = atoi(tokN);
    if (N < 1) return;

    numWaypointsEsperados = (N > MAX_WAYPOINTS) ? MAX_WAYPOINTS : N;
    numWaypoints          = 0;
    indiceWaypointActual  = 0;
    rutaRecibiendo        = true;
    rutaSiguiendo         = false;

    if (DEBUG_SERIE) {
      DBG_STREAM.print("PATH_START, esperando ");
      DBG_STREAM.print(numWaypointsEsperados);
      DBG_STREAM.println(" waypoints.");
    }
  }
  // --- Comando WP,x,y ---
  else if (strcmp(token, "WP") == 0) {
    if (!rutaRecibiendo) return;

    char* tokX = strtok(NULL, delimitador);
    char* tokY = strtok(NULL, delimitador);
    if (tokX == NULL || tokY == NULL) return;

    if (numWaypoints < numWaypointsEsperados && numWaypoints < MAX_WAYPOINTS) {
      rutaX[numWaypoints] = atof(tokX);
      rutaY[numWaypoints] = atof(tokY);
      numWaypoints++;

      if (DEBUG_SERIE) {
        DBG_STREAM.print("Waypoint ");
        DBG_STREAM.print(numWaypoints);
        DBG_STREAM.print(": (");
        DBG_STREAM.print(rutaX[numWaypoints-1], 4);
        DBG_STREAM.print(", ");
        DBG_STREAM.print(rutaY[numWaypoints-1], 4);
        DBG_STREAM.println(")");
      }

      // 🔥 AUTO-START OBLIGATORIO AL RECIBIR EL ÚLTIMO WAYPOINT 🔥
      if (numWaypoints >= numWaypointsEsperados) {
        rutaRecibiendo       = false;
        rutaSiguiendo        = true;
        indiceWaypointActual = 0;

        if (DEBUG_SERIE) {
          DBG_STREAM.print("AUTO-START ruta con ");
          DBG_STREAM.print(numWaypoints);
          DBG_STREAM.println(" waypoints.");
        }
      }
    }
  }
  // --- Comando PATH_GO (sigue existiendo, pero ya no es imprescindible) ---
  else if (strcmp(token, "PATH_GO") == 0) {
    if (numWaypoints > 0) {
      rutaRecibiendo       = false;
      rutaSiguiendo        = true;
      indiceWaypointActual = 0;

      if (DEBUG_SERIE) {
        DBG_STREAM.print("PATH_GO -> iniciando seguimiento de ruta con ");
        DBG_STREAM.print(numWaypoints);
        DBG_STREAM.println(" puntos.");
      }
    }
  }
  else {
    if (DEBUG_SERIE) {
      DBG_STREAM.print("Comando desconocido: ");
      DBG_STREAM.println(token);
    }
  }
}


//--------------------------------------------------------
// 17) CONTROL DE SEGUIMIENTO DE RUTA (GIRO LUEGO AVANCE)
//--------------------------------------------------------
void actualizarControlRuta()
{
  if (!rutaSiguiendo || numWaypoints == 0) {
    return;
  }

  if (indiceWaypointActual >= numWaypoints) {
    aplicarVelocidadMotores(0, 0);
    rutaSiguiendo = false;

    if (DEBUG_SERIE) {
      DBG_STREAM.println("Ruta completada (sin mas waypoints).");
    }
    return;
  }

  float x_ref = rutaX[indiceWaypointActual];
  float y_ref = rutaY[indiceWaypointActual];

  float dx = x_ref - posX;
  float dy = y_ref - posY;
  float dist = sqrtf(dx*dx + dy*dy);

  if (dist < UMBRAL_DISTANCIA) {
    if (DEBUG_SERIE) {
      DBG_STREAM.print("Waypoint alcanzado idx=");
      DBG_STREAM.print(indiceWaypointActual);
      DBG_STREAM.print(" dist=");
      DBG_STREAM.println(dist, 4);
    }
    indiceWaypointActual++;
    aplicarVelocidadMotores(0,0);
    return;
  }

  float thetaRef = atan2f(dy, dx);
  float errorAng = thetaRef - yawRad;

  while (errorAng > PI)  errorAng -= 2.0f * PI;
  while (errorAng < -PI) errorAng += 2.0f * PI;

  float errorDeg = errorAng * 180.0f / PI;

  if (fabs(errorAng) > ANG_TOL_RAD) {
    int vIzq, vDer;
    if (errorAng > 0) {
      vIzq = PWM_TURN;
      vDer = -PWM_TURN;
    } else {
      vIzq = -PWM_TURN;
      vDer = PWM_TURN;
    }
    aplicarVelocidadMotores(vIzq, vDer);

    if (DEBUG_SERIE) {
      DBG_STREAM.print("Girando -> idx=");
      DBG_STREAM.print(indiceWaypointActual);
      DBG_STREAM.print(" errAng(deg)=");
      DBG_STREAM.println(errorDeg, 1);
    }
    return;
  }

  aplicarVelocidadMotores(PWM_BASE, PWM_BASE);

  if (DEBUG_SERIE) {
    DBG_STREAM.print("Avanzando -> idx=");
    DBG_STREAM.print(indiceWaypointActual);
    DBG_STREAM.print(" dist=");
    DBG_STREAM.println(dist, 4);
  }
}

