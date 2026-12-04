#include <Wire.h>
#include <math.h>
#include "BluetoothSerial.h"

//--------------------------------------------------------
// 0) MODO DEPURACIÓN
//--------------------------------------------------------
#define DEBUG_SERIE 0   // pon 1 si quieres ver mensajes por Serial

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
// 4) TIEMPO DE MUESTREO (BUCLE PRINCIPAL)
//--------------------------------------------------------
unsigned long tiempoAnteriorMuestreo = 0;
const unsigned long periodoMuestreo_ms = 100; // 10 Hz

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
const int TAM_MAX_LINEA = 512;  // aumentado para manejar líneas X=... largas
char bufferLinea[TAM_MAX_LINEA];
int  indiceLinea = 0;

//--------------------------------------------------------
// 7) ESTADO DEL ROBOT (POSE), RUTA (WAYPOINTS) Y TRAYECTORIA (MUESTRAS)
//--------------------------------------------------------
float posX   = 0.0f;  // metros
float posY   = 0.0f;  // metros
float yawRad = 0.0f;  // radianes

// Ruta (waypoints) enviada desde MATLAB (modo original PATH_START/WP/PATH_GO)
const int MAX_WAYPOINTS = 100;
float rutaX[MAX_WAYPOINTS];
float rutaY[MAX_WAYPOINTS];
int   numWaypoints           = 0;
int   numWaypointsEsperados  = 0;
int   indiceWaypointActual   = 0;
bool  rutaRecibiendo         = false;
bool  rutaSiguiendo          = false;

// Parámetros de seguimiento de ruta (waypoints)
const float UMBRAL_DISTANCIA  = 0.02f; // 2 cm
const float Kp_angulo         = 2.0f;  // ganancia proporcional en ángulo
const int   PWM_BASE          = 150;   // PWM base para avanzar

// ---- Trayectoria muestra a muestra (Visualizador de pasos) ----
const int MAX_MUESTRAS_TRAY = 4000;
float trayX[MAX_MUESTRAS_TRAY];
float trayY[MAX_MUESTRAS_TRAY];
int   trayN             = 0;      // número total de muestras cargadas
int   trayIndiceActual  = 0;      // índice actual de ejecución
bool  trayEnEjecucion   = false;
bool  trayPausada       = false;
float ts_tray           = 0.005f; // Ts recibido (s)
unsigned long tiempoUltimoPasoTray = 0;

// Estado de parseo de comandos CMD:...
enum CmdMode { CMD_NONE, CMD_SET_TS, CMD_TRAY_BLOQUE };
CmdMode cmdMode = CMD_NONE;

// Variables temporales para TRAY_BLOQUE
int  trayOffsetPendiente = 0;
int  trayCountPendiente  = 0;
bool trayTieneOffset     = false;
bool trayTieneCount      = false;
bool trayTieneX          = false;
bool trayTieneY          = false;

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

  // Lectura IMU + actualización de pose + envío de datos + control
  if (tiempoActual - tiempoAnteriorMuestreo >= periodoMuestreo_ms) {
    unsigned long dt_ms = tiempoActual - tiempoAnteriorMuestreo;
    tiempoAnteriorMuestreo = tiempoActual;
    float dt = dt_ms / 1000.0f;

    leerMPU6050();
    aplicarPromedioMovilGiroscopio();
    actualizarPose(dt);      // usa gz_dps y PWM actuales
    enviarDatosCSV();        // ax..temp,posX,posY,yawRad

    // Control de ruta (waypoints) si está activo y NO estamos en modo trayectoria
    if (!trayEnEjecucion) {
      actualizarControlRuta();
    }

    // Control de trayectoria muestra a muestra (Visualizador de pasos)
    actualizarControlTrayMuestras();
  }

  // Procesar comandos entrantes desde MATLAB (vía Bluetooth)
  procesarComandosSerial();
}

//--------------------------------------------------------
// FUNCIONES MPU6050
//--------------------------------------------------------
void inicializarMPU6050()
{
  // Quitar modo sleep
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_PWR_MGMT1);
  Wire.write(0x00);
  Wire.endTransmission();
  delay(100);

  // Sample Rate
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_SMPLRT_DIV);
  Wire.write(0x07); // ~125 Hz
  Wire.endTransmission();

  // Filtros
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_CONFIG);
  Wire.write(0x03); // DLPF ~44Hz
  Wire.endTransmission();

  // Rango giroscopio ±250 °/s
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_GYRO_CONFIG);
  Wire.write(0x00);
  Wire.endTransmission();

  // Rango acelerómetro ±2g
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_ACCEL_CONFIG);
  Wire.write(0x00);
  Wire.endTransmission();

  // Interrupción (opcional)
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

  // Convertir a unidades físicas
  ax_g = (ax_raw / ACCEL_SENS_2G) - ax_offset;
  ay_g = (ay_raw / ACCEL_SENS_2G) - ay_offset;
  az_g = (az_raw / ACCEL_SENS_2G) - az_offset;

  gx_dps = (gx_raw / GYRO_SENS_250) - gx_offset;
  gy_dps = (gy_raw / GYRO_SENS_250) - gy_offset;
  gz_dps = (gz_raw / GYRO_SENS_250) - gz_offset;

  // Temperatura aproximada en °C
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
void actualizarPose(float dt)
{
  // Velocidad lineal aproximada por PWM
  float v_lineal = factorVelLineal *
                   (velocidad_izquierda_actual + velocidad_derecha_actual) / 2.0f;
  // Velocidad angular a partir de gz (°/s → rad/s)
  float w_yaw = gz_dps * (PI / 180.0f);

  yawRad += w_yaw * dt;

  // normalizar yaw a [-pi, pi]
  if (yawRad > PI) {
    yawRad -= 2.0f * PI;
  } else if (yawRad < -PI) {
    yawRad += 2.0f * PI;
  }

  posX += v_lineal * cosf(yawRad) * dt;
  posY += v_lineal * sinf(yawRad) * dt;
}

//--------------------------------------------------------
// 12) ENVÍO DATOS A MATLAB (CSV)
// ax,ay,az,gx,gy,gz,temp,posX,posY,yawRad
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

  // PWM en ENA y ENB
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

  // Motor izquierdo (lado A L298N)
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

  // Motor derecho (lado B L298N)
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
void procesarComandosSerial()
{
  while (MAT_STREAM.available() > 0) {
    char c = MAT_STREAM.read();

    if (c == '\n') {
      bufferLinea[indiceLinea] = '\0';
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
void interpretarLineaComando(char* linea)
{
  // Eliminar espacios iniciales y finales simples
  while (*linea == ' ' || *linea == '\t') linea++;
  int len = strlen(linea);
  while (len > 0 && (linea[len-1] == ' ' || linea[len-1] == '\t')) {
    linea[len-1] = '\0';
    len--;
  }

  if (len == 0) return;

  // --- Comandos tipo CMD:... (Visualizador de pasos) ---
  if (strncmp(linea, "CMD:", 4) == 0) {

    if (strcmp(linea, "CMD:SET_TS") == 0) {
      cmdMode = CMD_SET_TS;
      if (DEBUG_SERIE) DBG_STREAM.println("CMD:SET_TS recibido.");
      return;
    }
    else if (strcmp(linea, "CMD:TRAY_BLOQUE") == 0) {
      cmdMode            = CMD_TRAY_BLOQUE;
      trayTieneOffset    = false;
      trayTieneCount     = false;
      trayTieneX         = false;
      trayTieneY         = false;
      if (DEBUG_SERIE) DBG_STREAM.println("CMD:TRAY_BLOQUE recibido.");
      return;
    }
    else if (strcmp(linea, "CMD:START") == 0) {
      // Iniciar ejecución de trayectoria muestra a muestra
      if (trayN > 0) {
        trayEnEjecucion  = true;
        trayPausada      = false;
        trayIndiceActual = 0;
        tiempoUltimoPasoTray = 0;
        rutaSiguiendo    = false; // desactiva modo waypoints
        if (DEBUG_SERIE) {
          DBG_STREAM.print("CMD:START -> trayN=");
          DBG_STREAM.println(trayN);
        }
      }
      return;
    }
    else if (strcmp(linea, "CMD:STOP") == 0) {
      trayEnEjecucion = false;
      trayPausada     = false;
      aplicarVelocidadMotores(0,0);
      if (DEBUG_SERIE) DBG_STREAM.println("CMD:STOP -> motores en 0.");
      return;
    }
    else if (strcmp(linea, "CMD:PAUSE") == 0) {
      trayPausada = true;
      aplicarVelocidadMotores(0,0);
      if (DEBUG_SERIE) DBG_STREAM.println("CMD:PAUSE.");
      return;
    }
    else if (strcmp(linea, "CMD:ABORT") == 0) {
      trayEnEjecucion = false;
      trayPausada     = false;
      trayN           = 0;
      aplicarVelocidadMotores(0,0);
      if (DEBUG_SERIE) DBG_STREAM.println("CMD:ABORT -> trayectoria borrada.");
      return;
    }
    else if (strcmp(linea, "CMD:HOME") == 0) {
      posX = 0.0f;
      posY = 0.0f;
      yawRad = 0.0f;
      if (DEBUG_SERIE) DBG_STREAM.println("CMD:HOME -> pose puesta en (0,0,0).");
      return;
    }

    if (DEBUG_SERIE) {
      DBG_STREAM.print("Comando CMD: desconocido -> ");
      DBG_STREAM.println(linea);
    }
    return;
  }

  // --- Si estamos en modo CMD_SET_TS ---
  if (cmdMode == CMD_SET_TS) {
    if (strncmp(linea, "TS=", 3) == 0) {
      float nuevoTs = atof(linea + 3);
      if (nuevoTs > 0.0f) {
        ts_tray = nuevoTs;
        if (DEBUG_SERIE) {
          DBG_STREAM.print("TS actualizado a ");
          DBG_STREAM.println(ts_tray, 6);
        }
      }
      return;
    } else if (strcmp(linea, "END") == 0) {
      cmdMode = CMD_NONE;
      if (DEBUG_SERIE) DBG_STREAM.println("END SET_TS.");
      return;
    } else {
      return;
    }
  }

  // --- Si estamos en modo CMD_TRAY_BLOQUE ---
  if (cmdMode == CMD_TRAY_BLOQUE) {
    if (strncmp(linea, "OFFSET=", 7) == 0) {
      trayOffsetPendiente = atoi(linea + 7);
      trayTieneOffset = true;
      return;
    }
    else if (strncmp(linea, "COUNT=", 6) == 0) {
      trayCountPendiente = atoi(linea + 6);
      trayTieneCount = true;
      return;
    }
    else if (strncmp(linea, "X=", 2) == 0) {
      char copia[TAM_MAX_LINEA];
      strncpy(copia, linea + 2, TAM_MAX_LINEA);
      copia[TAM_MAX_LINEA-1] = '\0';

      float xTemp[256];
      int   nx = 0;

      char* token = strtok(copia, ",");
      while (token != NULL && nx < 256) {
        xTemp[nx++] = atof(token);
        token = strtok(NULL, ",");
      }

      if (trayTieneOffset && trayTieneCount) {
        int countReal = trayCountPendiente;
        if (countReal > nx) countReal = nx;
        if (countReal < 0)  countReal = 0;

        for (int i = 0; i < countReal; i++) {
          int idx = trayOffsetPendiente + i;
          if (idx >= 0 && idx < MAX_MUESTRAS_TRAY) {
            trayX[idx] = xTemp[i];
          }
        }
        if (trayOffsetPendiente + countReal > trayN) {
          trayN = trayOffsetPendiente + countReal;
        }
      }

      trayTieneX = true;
      return;
    }
    else if (strncmp(linea, "Y=", 2) == 0) {
      char copia[TAM_MAX_LINEA];
      strncpy(copia, linea + 2, TAM_MAX_LINEA);
      copia[TAM_MAX_LINEA-1] = '\0';

      float yTemp[256];
      int   ny = 0;

      char* token = strtok(copia, ",");
      while (token != NULL && ny < 256) {
        yTemp[ny++] = atof(token);
        token = strtok(NULL, ",");
      }

      if (trayTieneOffset && trayTieneCount) {
        int countReal = trayCountPendiente;
        if (countReal > ny) countReal = ny;
        if (countReal < 0)  countReal = 0;

        for (int i = 0; i < countReal; i++) {
          int idx = trayOffsetPendiente + i;
          if (idx >= 0 && idx < MAX_MUESTRAS_TRAY) {
            trayY[idx] = yTemp[i];
          }
        }
        if (trayOffsetPendiente + countReal > trayN) {
          trayN = trayOffsetPendiente + countReal;
        }
      }

      trayTieneY = true;
      return;
    }
    else if (strcmp(linea, "END") == 0) {
      cmdMode = CMD_NONE;
      if (DEBUG_SERIE) {
        DBG_STREAM.print("END TRAY_BLOQUE. trayN=");
        DBG_STREAM.println(trayN);
      }
      return;
    }
    else {
      return;
    }
  }

  // --- Comandos clásicos VEL / PATH_START / WP / PATH_GO ---
  char copia[TAM_MAX_LINEA];
  strncpy(copia, linea, TAM_MAX_LINEA);
  copia[TAM_MAX_LINEA - 1] = '\0';

  if (DEBUG_SERIE) {
    DBG_STREAM.print("Comando recibido: ");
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

    rutaSiguiendo   = false;  // interrumpe ruta si se manda comando manual
    trayEnEjecucion = false;  // también detener modo muestra a muestra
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

    trayEnEjecucion       = false; // desactiva modo muestra a muestra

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
    }

    // Si ya recibimos todos los waypoints esperados,
    // empezamos automáticamente la ruta (aunque PATH_GO no llegue)
    if (numWaypoints >= numWaypointsEsperados) {
      rutaRecibiendo        = false;
      rutaSiguiendo         = true;
      indiceWaypointActual  = 0;
      trayEnEjecucion       = false;

      if (DEBUG_SERIE) {
        DBG_STREAM.println("Todos los waypoints recibidos -> iniciando ruta automáticamente.");
      }
    }
  }
  // --- Comando PATH_GO ---
  else if (strcmp(token, "PATH_GO") == 0) {
    if (numWaypoints > 0) {
      rutaRecibiendo      = false;
      rutaSiguiendo       = true;
      indiceWaypointActual= 0;

      trayEnEjecucion     = false; // desactiva modo muestra a muestra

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
// 17) CONTROL SENCILLO DE SEGUIMIENTO DE RUTA (WAYPOINTS)
//--------------------------------------------------------
void actualizarControlRuta()
{
  if (!rutaSiguiendo || numWaypoints == 0) {
    return;
  }

  if (indiceWaypointActual >= numWaypoints) {
    // Ruta finalizada
    aplicarVelocidadMotores(0, 0);
    rutaSiguiendo = false;

    if (DEBUG_SERIE) {
      DBG_STREAM.println("Ruta (waypoints) completada.");
    }
    return;
  }

  float x_ref = rutaX[indiceWaypointActual];
  float y_ref = rutaY[indiceWaypointActual];

  float dx = x_ref - posX;
  float dy = y_ref - posY;
  float dist = sqrtf(dx*dx + dy*dy);

  // Si ya estamos cerca, pasar al siguiente waypoint
  if (dist < UMBRAL_DISTANCIA) {
    indiceWaypointActual++;
    return;
  }

  // Ángulo deseado hacia el waypoint
  float thetaRef = atan2f(dy, dx);
  float errorAng = thetaRef - yawRad;

  // Normalizar error angular a [-pi, pi]
  while (errorAng > PI)  errorAng -= 2.0f * PI;
  while (errorAng < -PI) errorAng += 2.0f * PI;

  // Control proporcional en ángulo: ajusta diferencia entre ruedas
  float pwm_turn = Kp_angulo * errorAng * (float)PWM_BASE / PI;
  if (pwm_turn > PWM_BASE)  pwm_turn = PWM_BASE;
  if (pwm_turn < -PWM_BASE) pwm_turn = -PWM_BASE;

  int vIzq = (int)(PWM_BASE - pwm_turn);
  int vDer = (int)(PWM_BASE + pwm_turn);

  aplicarVelocidadMotores(vIzq, vDer);
}

//--------------------------------------------------------
// 18) CONTROL TRAYECTORIA MUESTRA A MUESTRA (Visualizador de pasos)
//--------------------------------------------------------
void actualizarControlTrayMuestras()
{
  if (!trayEnEjecucion || trayPausada || trayN <= 0) {
    return;
  }

  if (trayIndiceActual >= trayN) {
    // Trayectoria completada
    aplicarVelocidadMotores(0, 0);
    trayEnEjecucion = false;
    if (DEBUG_SERIE) DBG_STREAM.println("Trayectoria (muestras) completada.");
    return;
  }

  unsigned long ahora = millis();

  if (tiempoUltimoPasoTray == 0) {
    tiempoUltimoPasoTray = ahora;
  }

  float Ts_ms = ts_tray * 1000.0f;
  if (Ts_ms < 1.0f) Ts_ms = 1.0f; // límite mínimo

  // Solo avanzamos al siguiente punto cuando ha pasado al menos Ts
  if ((float)(ahora - tiempoUltimoPasoTray) < Ts_ms) {
    return;
  }

  tiempoUltimoPasoTray = ahora;

  // Punto objetivo
  float x_ref = trayX[trayIndiceActual];
  float y_ref = trayY[trayIndiceActual];

  float dx = x_ref - posX;
  float dy = y_ref - posY;

  float thetaRef = atan2f(dy, dx);
  float errorAng = thetaRef - yawRad;

  // Normalizar error angular a [-pi, pi]
  while (errorAng > PI)  errorAng -= 2.0f * PI;
  while (errorAng < -PI) errorAng += 2.0f * PI;

  float pwm_turn = Kp_angulo * errorAng * (float)PWM_BASE / PI;
  if (pwm_turn > PWM_BASE)  pwm_turn = PWM_BASE;
  if (pwm_turn < -PWM_BASE) pwm_turn = -PWM_BASE;

  int vIzq = (int)(PWM_BASE - pwm_turn);
  int vDer = (int)(PWM_BASE + pwm_turn);

  aplicarVelocidadMotores(vIzq, vDer);

  trayIndiceActual++;
}

