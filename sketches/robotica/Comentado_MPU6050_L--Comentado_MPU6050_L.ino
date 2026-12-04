#include <Wire.h>               // Librería para usar el bus I2C (para el MPU6050)
#include <math.h>               // Librería de funciones matemáticas (sin, cos, atan2, etc.)
#include "BluetoothSerial.h"    // Librería para usar Bluetooth en el ESP32

//--------------------------------------------------------
// 0) MODO DEPURACIÓN
//--------------------------------------------------------
// Esta constante permite decidir si queremos imprimir mensajes de depuración
// por el puerto serie USB (para verlos en el monitor serie de Arduino).
// Si está en 1, se imprimen mensajes debug por Serial (DBG_STREAM).
// Si está en 0, se dedica al envío de datos hacia MATLAB por Bluetooth.
#define DEBUG_SERIE 0   // Cambiar a 1 si quieres ver mensajes por monitor serie

//--------------------------------------------------------
// 0b) OBJETO BLUETOOTH
//--------------------------------------------------------
// Creamos un objeto de tipo BluetoothSerial para manejar la comunicación.
// Lo llamamos "SerialBT".
BluetoothSerial SerialBT;

// Para simplificar, definimos alias (como "apodos") a los flujos de comunicación.
// MAT_STREAM será el flujo por el que MATLAB manda/recibe datos (Bluetooth).
#define MAT_STREAM SerialBT
// DBG_STREAM será el flujo para depuración (USB).
#define DBG_STREAM Serial

//--------------------------------------------------------
// 1) CONFIGURACIÓN DEL MPU6050
//--------------------------------------------------------
// El MPU6050 está conectado por I2C. Necesitamos su dirección y algunos registros.

const uint8_t MPU6050_ADDR        = 0x68; // Dirección I2C por defecto del MPU6050
const uint8_t MPU6050_PWR_MGMT1   = 0x6B; // Registro para gestionar energía (sleep, etc.)
const uint8_t MPU6050_SMPLRT_DIV  = 0x19; // Registro divisor de frecuencia de muestreo
const uint8_t MPU6050_CONFIG      = 0x1A; // Registro de configuración (filtro digital, etc.)
const uint8_t MPU6050_GYRO_CONFIG = 0x1B; // Registro para configurar rango del giroscopio
const uint8_t MPU6050_ACCEL_CONFIG= 0x1C; // Registro para configurar rango del acelerómetro
const uint8_t MPU6050_INT_ENABLE  = 0x38; // Registro para habilitar interrupciones

//--------------------------------------------------------
// Ganancia y filtro para yaw (giroscopio)
//--------------------------------------------------------
// Cuando el MPU6050 mide la velocidad angular en Z (gz_dps), la integramos
// para obtener el ángulo yaw. En la práctica, el sensor puede medir menos
// de lo que realmente se gira, por eso se usa una ganancia YAW_GAIN.
// YAW_MIN_DEG es un umbral para ignorar cambios muy pequeños (ruido).
const float YAW_GAIN        = 4.0f;   // Multiplicador para gz_dps (4 vueltas reales ≈ 1 vuelta calculada)
const float YAW_MIN_DEG     = 0.0f;   // Cambios de yaw menores a esto en deg/s no se integran
const int   PWM_DIFF_TURN   = 40;     // Diferencia mínima de PWM entre ruedas para considerar que está girando

// Registro del primer dato de aceleración (ACCEL_XOUT_H)
const uint8_t MPU6050_ACCEL_XOUT_H = 0x3B;

// Variables para almacenar los valores crudos (raw) de la IMU, tal como los envía el sensor.
int16_t ax_raw, ay_raw, az_raw;   // Aceleraciones crudas (entero de 16 bits con signo)
int16_t gx_raw, gy_raw, gz_raw;   // Giros crudos (entero 16 bits con signo)

// Variables para almacenar los valores ya convertidos a unidades físicas.
float ax_g, ay_g, az_g;           // Aceleraciones en "g" (1g ~ 9.81 m/s^2)
float gx_dps, gy_dps, gz_dps;     // Velocidades angulares en grados/segundo
float temp_C = 0.0;               // Temperatura en grados Celsius

// Constantes de sensibilidad (sacadas del datasheet del MPU6050).
const float ACCEL_SENS_2G = 16384.0; // LSB por g para el modo ±2g
const float GYRO_SENS_250 = 131.0;   // LSB por (°/s) para el modo ±250°/s

//--------------------------------------------------------
// 2) CALIBRACIÓN DEL MPU6050
//--------------------------------------------------------
// Para que el sensor dé lecturas correctas, calculamos offsets cuando el sensor está quieto.

float ax_offset = 0, ay_offset = 0, az_offset = 0; // Desplazamientos (bias) de aceleración
float gx_offset = 0, gy_offset = 0, gz_offset = 0; // Desplazamientos (bias) de giro

const int NUM_MUESTRAS_CALIBRACION = 500; // Número de muestras usadas para calcular el offset

//--------------------------------------------------------
// 3) PROMEDIO MÓVIL GIROSCOPIO
//--------------------------------------------------------
// Para suavizar el ruido del giroscopio, aplicamos un filtro de promedio móvil.

const int N_PROMEDIO = 5;     // Tamaño de la ventana del promedio
float buffer_gx[N_PROMEDIO];  // Buffer para almacenar últimas lecturas de gx_dps
float buffer_gy[N_PROMEDIO];  // Buffer para gy_dps
float buffer_gz[N_PROMEDIO];  // Buffer para gz_dps

int   indiceBuffer       = 0; // Índice del buffer circular (posición donde escribir)
int   numMuestrasLlenas  = 0; // Cuántas posiciones del buffer están ya llenas (al inicio va creciendo)

//--------------------------------------------------------
// 4) TIEMPO DE MUESTREO (IMU / CONTROL RUTA)
//--------------------------------------------------------
// Queremos que la lectura del sensor y el control del robot se ejecuten
// cada cierto tiempo fijo (periodoMuestreo_ms). Usamos millis() para ello.

unsigned long tiempoAnteriorMuestreo = 0;          // Tiempo de la última iteración
const unsigned long periodoMuestreo_ms = 100;      // 100 ms -> 10 Hz (10 veces por segundo)

//--------------------------------------------------------
// 5) PINES Y PWM PARA L298N (MOTORES)
//--------------------------------------------------------
// El L298N controla dos motores DC: izquierdo y derecho.
// Cada motor tiene pines de dirección (IN1, IN2, ...) y un pin de PWM (ENA, ENB).

// Motor izquierdo: se conecta al lado A del L298N
const int pinENA_izquierdo  = 5;   // Pin ENA -> controla la potencia (PWM) del motor izquierdo
const int pinIN1_izquierdo  = 18;  // Pin IN1 -> controla dirección
const int pinIN2_izquierdo  = 19;  // Pin IN2 -> controla dirección

// Motor derecho: se conecta al lado B del L298N
const int pinENB_derecho    = 14;  // Pin ENB -> PWM para motor derecho
const int pinIN3_derecho    = 13;  // Pin IN3 -> dirección
const int pinIN4_derecho    = 12;  // Pin IN4 -> dirección

// Configuración de PWM para el ESP32.
// ledcAttach permite usar hardware PWM con frecuencia y resolución configurables.
const int frecuenciaPWM      = 20000; // Frecuencia de PWM = 20 kHz (no audible para humanos)
const int resolucionPWM_bits = 8;     // Resolución de 8 bits: valores de 0 a 255

// Velocidades actuales (en "unidades PWM") de cada motor.
// Las usamos tanto para mandar PWM como para estimar la velocidad lineal del robot.
int velocidad_izquierda_actual = 0;   // Entre -255 y 255
int velocidad_derecha_actual   = 0;   // Entre -255 y 255

// Este factor convierte un valor de PWM medio en una velocidad lineal aproximada en m/s.
// Es un valor heurístico / empírico, no exacto.
float factorVelLineal = 0.003f;

//--------------------------------------------------------
// 6) BUFFER SERIAL PARA COMANDOS (Bluetooth)
//--------------------------------------------------------
// Aquí acumularemos caracteres que vienen por Bluetooth hasta que llegue '\n' (fin de línea).

const int TAM_MAX_LINEA = 512;     // Tamaño máximo de una línea de comando.
char bufferLinea[TAM_MAX_LINEA];   // Array donde se guardan los caracteres.
int  indiceLinea = 0;              // Índice de la próxima posición libre en bufferLinea.

//--------------------------------------------------------
// 7) ESTADO DEL ROBOT (POSE) Y RUTA
//--------------------------------------------------------
// El robot se mueve en un plano 2D (como un "mapa visto desde arriba").
// Usamos posX, posY, yawRad para representar su pose.

float posX   = 0.0f;  // Posición X en metros
float posY   = 0.0f;  // Posición Y en metros
float yawRad = 0.0f;  // Ángulo yaw (rotación alrededor del eje Z) en radianes

// Para seguir una ruta, guardamos una lista de waypoints (puntos objetivo).
const int MAX_WAYPOINTS = 5000;   // Número máximo de puntos de ruta que podemos almacenar.
float rutaX[MAX_WAYPOINTS];       // Coordenadas X de los waypoints.
float rutaY[MAX_WAYPOINTS];       // Coordenadas Y de los waypoints.
int   numWaypoints           = 0; // Cuántos waypoints tenemos actualmente almacenados.
int   numWaypointsEsperados  = 0; // Cuántos esperamos recibir (según PATH_START,N).
int   indiceWaypointActual   = 0; // Índice del waypoint que estamos persiguiendo ahora.
bool  rutaRecibiendo         = false; // true si estamos recibiendo puntos "WP" en este momento.
bool  rutaSiguiendo          = false; // true si el robot está actualmente siguiendo la ruta.

// Parámetros para la lógica de seguimiento de ruta.
const float UMBRAL_DISTANCIA  = 0.02f;           // Si el robot está a menos de 2 cm del waypoint, se considera alcanzado.
const float Kp_angulo         = 2.0f;            // Ganancia proporcional (no se usa de forma directa aquí).
const int   PWM_BASE          = 180;             // PWM usado para avanzar recto hacia el waypoint.
const float ANG_TOL_GRADOS    = 5.0f;            // Tolerancia angular permitida (en grados).
const float ANG_TOL_RAD       = ANG_TOL_GRADOS * PI / 180.0f; // Tolerancia angular en radianes.
const int   PWM_TURN          = 160;             // PWM para girar sobre el eje (ruedas en sentidos opuestos).

//--------------------------------------------------------
// 7b) MODO PROFESOR - TRAJECTORIA POR BLOQUES
//--------------------------------------------------------
// Además de los waypoints simples, podemos recibir una trayectoria mucho
// más detallada (muchos puntos) por bloques, usando el protocolo
// CMD:SET_TS, CMD:TRAY_BLOQUE, etc.

float Ts_tray = 0.005f;       // Tiempo de muestreo de la trayectoria (desde MATLAB via CMD:SET_TS).
int   N_total_tray = 0;       // (opcional) para llevar la cuenta, no usado directamente.


// Definimos un "enum": BlockMode_t indica qué tipo de bloque estamos leyendo, si alguno.
enum BlockMode_t { BLOCK_NONE, BLOCK_SET_TS, BLOCK_TRAY };
BlockMode_t blockMode = BLOCK_NONE;   // Al inicio no estamos en ningún modo especial.

// Variables temporales para manejar los bloques TRAY_BLOQUE.
int  tempOffset = 0;          // Desde qué índice se van a escribir los puntos en rutaX/rutaY.
int  tempCount  = 0;          // Cuántos puntos se van a escribir en este bloque.

//--------------------------------------------------------
// 8) CONFIGURACIÓN INICIAL (setup)
//--------------------------------------------------------
// Esta función se ejecuta UNA VEZ al arrancar el ESP32.
void setup()
{
  // Iniciamos el puerto serie USB para depuración (por ejemplo 115200 baudios).
  DBG_STREAM.begin(115200);
  DBG_STREAM.println("Arrancando ESP32...");

  // Inicializamos el Bluetooth con el nombre "RobotMPU6050".
  // Este nombre debe coincidir con lo que buscará MATLAB.
  if (!SerialBT.begin("RobotMPU6050")) {
    // Si hay error, mostramos un mensaje por el puerto de depuración.
    DBG_STREAM.println("ERROR: Bluetooth NO se pudo iniciar");
  } else {
    DBG_STREAM.println("Bluetooth iniciado OK (RobotMPU6050)");
  }

  // Iniciamos el bus I2C, necesario para hablar con el MPU6050.
  Wire.begin();
  delay(1000);  // Esperamos 1 segundo para asegurar que el sensor está listo.

  // Inicializamos el MPU6050 (configuramos registros).
  inicializarMPU6050();
  // Realizamos una calibración inicial (sensor quieto) para obtener offsets.
  calibrarMPU6050();
  // Configuramos los pines de los motores y el PWM.
  inicializarMotores();

  DBG_STREAM.println("Setup completo.");
}

//--------------------------------------------------------
// 9) BUCLE PRINCIPAL (loop)
//--------------------------------------------------------
// Esta función se ejecuta una y otra vez en un bucle infinito.
// Aquí decidimos cada cuánto leer el sensor, mandar datos a MATLAB,
// actualizar la pose del robot y ejecutar el control de ruta.
void loop()
{
  // millis() devuelve el número de milisegundos desde que se encendió el ESP32.
  unsigned long tiempoActual = millis();

  // --- Bloque que se ejecuta cada "periodoMuestreo_ms" milisegundos ---
  if (tiempoActual - tiempoAnteriorMuestreo >= periodoMuestreo_ms) {
    // Calculamos cuánto tiempo ha pasado desde la última vez que entramos aquí.
    unsigned long dt_ms = tiempoActual - tiempoAnteriorMuestreo;
    // Actualizamos el "tiempoAnteriorMuestreo" para la próxima vez.
    tiempoAnteriorMuestreo = tiempoActual;
    // Convertimos dt de milisegundos a segundos (float).
    float dt = dt_ms / 1000.0f;

    // 1) Leemos la IMU (acelerómetro, giroscopio y temperatura).
    leerMPU6050();
    // 2) Aplicamos un filtro de promedio móvil a las lecturas del giroscopio.
    aplicarPromedioMovilGiroscopio();
    // 3) Calculamos la nueva pose del robot usando el yaw (integrado) y los PWM actuales.
    actualizarPose(dt);
    // 4) Enviamos los datos a MATLAB en formato CSV.
    enviarDatosCSV();
    // 5) Ejecutamos el control de seguimiento de ruta (si hay ruta activa).
    actualizarControlRuta();
  }

  // Independientemente del paso de muestreo, revisamos si han llegado nuevos
  // comandos por Bluetooth. Esto se hace tan rápido como el micro pueda.
  procesarComandosSerial();
}

//--------------------------------------------------------
// FUNCIONES MPU6050: inicialización, lectura y calibración
//--------------------------------------------------------
void inicializarMPU6050()
{
  // Quitamos el MPU6050 del modo "sleep" poniendo a 0 el registro PWR_MGMT1.
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_PWR_MGMT1);
  Wire.write(0x00);           // 0x00 -> reloj interno, sin sleep
  Wire.endTransmission();
  delay(100);                 // Pequeña espera

  // Configuramos el divisor de frecuencia de muestreo.
  // SMPLRT_DIV = 7 -> fs = 1kHz/(1+7) = 125 Hz (aprox).
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_SMPLRT_DIV);
  Wire.write(0x07);
  Wire.endTransmission();

  // Configuramos el filtro digital (DLPF).
  // CONFIG = 3 -> ~44 Hz de ancho de banda para el giroscopio.
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_CONFIG);
  Wire.write(0x03);
  Wire.endTransmission();

  // Configuramos el giroscopio a rango ±250°/s (0x00).
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_GYRO_CONFIG);
  Wire.write(0x00);
  Wire.endTransmission();

  // Configuramos el acelerómetro a rango ±2g (0x00).
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_ACCEL_CONFIG);
  Wire.write(0x00);
  Wire.endTransmission();

  // Habilitamos interrupciones (aunque en este código no usamos el pin de INT directamente).
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_INT_ENABLE);
  Wire.write(0x01);
  Wire.endTransmission();

  delay(100);   // Esperamos un poco
}

void leerMPU6050()
{
  // Iniciamos una transmisión al MPU6050:
  // Escribimos la dirección del primer registro que queremos leer (ACCEL_XOUT_H).
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_ACCEL_XOUT_H);
  // endTransmission(false) = repetimos START sin soltar el bus (lectura combinada).
  Wire.endTransmission(false);

  // Solicitamos 14 bytes:
  //  ax (2) + ay (2) + az (2) + temp (2) + gx (2) + gy (2) + gz (2) = 14 bytes.
  Wire.requestFrom(MPU6050_ADDR, (uint8_t)14, (uint8_t)true);

  // Leemos datos crudos de aceleración.
  ax_raw = (Wire.read() << 8) | Wire.read();  // Alto, luego bajo
  ay_raw = (Wire.read() << 8) | Wire.read();
  az_raw = (Wire.read() << 8) | Wire.read();

  // Lectura de temperatura cruda.
  int16_t temp_raw = (Wire.read() << 8) | Wire.read();

  // Lectura de giroscopio crudo.
  gx_raw = (Wire.read() << 8) | Wire.read();
  gy_raw = (Wire.read() << 8) | Wire.read();
  gz_raw = (Wire.read() << 8) | Wire.read();

  // Convertimos los valores crudos de aceleración en "g", restando los offsets.
  ax_g = (ax_raw / ACCEL_SENS_2G) - ax_offset;
  ay_g = (ay_raw / ACCEL_SENS_2G) - ay_offset;
  az_g = (az_raw / ACCEL_SENS_2G) - az_offset;

  // Convertimos los valores crudos del giroscopio en deg/s, restando los offsets.
  gx_dps = (gx_raw / GYRO_SENS_250) - gx_offset;
  gy_dps = (gy_raw / GYRO_SENS_250) - gy_offset;
  gz_dps = (gz_raw / GYRO_SENS_250) - gz_offset;

  // La fórmula de temperatura viene del datasheet del MPU6050.
  temp_C = (temp_raw / 340.0f) + 36.53f;
}

void calibrarMPU6050()
{
  // En esta función tomamos varias lecturas del sensor en reposo
  // y calculamos los promedios para definir offsets.
  long suma_ax = 0, suma_ay = 0, suma_az = 0;
  long suma_gx = 0, suma_gy = 0, suma_gz = 0;

  if (DEBUG_SERIE) {
    DBG_STREAM.println("Calibrando MPU6050... Mantener el sensor quieto...");
  }

  for (int i = 0; i < NUM_MUESTRAS_CALIBRACION; i++) {
    // Leemos la IMU.
    leerMPU6050();

    // Sumamos las lecturas crudas.
    suma_ax += ax_raw;
    suma_ay += ay_raw;
    suma_az += az_raw;

    suma_gx += gx_raw;
    suma_gy += gy_raw;
    suma_gz += gz_raw;

    delay(5);  // Pequeña pausa entre lecturas.
  }

  // Calculamos el promedio de cada valor crudo.
  float prom_ax = (float)suma_ax / NUM_MUESTRAS_CALIBRACION;
  float prom_ay = (float)suma_ay / NUM_MUESTRAS_CALIBRACION;
  float prom_az = (float)suma_az / NUM_MUESTRAS_CALIBRACION;

  float prom_gx = (float)suma_gx / NUM_MUESTRAS_CALIBRACION;
  float prom_gy = (float)suma_gy / NUM_MUESTRAS_CALIBRACION;
  float prom_gz = (float)suma_gz / NUM_MUESTRAS_CALIBRACION;

  // Convertimos esos promedios en unidades físicas para obtener los offsets.
  ax_offset = prom_ax / ACCEL_SENS_2G;
  ay_offset = prom_ay / ACCEL_SENS_2G;
  // Para az_offset, esperamos que en reposo la lectura equivalga a 1g hacia arriba.
  az_offset = (prom_az / ACCEL_SENS_2G) - 1.0f;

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
// Esta función implementa un filtro de promedio móvil simple
// sobre las últimas N lecturas de gx_dps, gy_dps, gz_dps.
void aplicarPromedioMovilGiroscopio()
{
  // Guardamos las últimas lecturas en el buffer circular.
  buffer_gx[indiceBuffer] = gx_dps;
  buffer_gy[indiceBuffer] = gy_dps;
  buffer_gz[indiceBuffer] = gz_dps;

  // Avanzamos el índice. Cuando llega al final, vuelve a 0.
  indiceBuffer++;
  if (indiceBuffer >= N_PROMEDIO) {
    indiceBuffer = 0;
  }

  // Aumentamos el número de muestras usadas, hasta llegar a N_PROMEDIO.
  if (numMuestrasLlenas < N_PROMEDIO) {
    numMuestrasLlenas++;
  }

  // Sumamos los valores almacenados en el buffer.
  float suma_gx = 0, suma_gy = 0, suma_gz = 0;
  for (int i = 0; i < numMuestrasLlenas; i++) {
    suma_gx += buffer_gx[i];
    suma_gy += buffer_gy[i];
    suma_gz += buffer_gz[i];
  }

  // Calculamos el promedio y lo guardamos de nuevo en gx_dps, gy_dps, gz_dps.
  if (numMuestrasLlenas > 0) {
    gx_dps = suma_gx / numMuestrasLlenas;
    gy_dps = suma_gy / numMuestrasLlenas;
    gz_dps = suma_gz / numMuestrasLlenas;
  }
}

//--------------------------------------------------------
// 11) ACTUALIZAR POSE DEL ROBOT
//--------------------------------------------------------
// Esta función se encarga de actualizar la posición (posX,posY)
// y la orientación (yawRad) del robot en función de:
// - La velocidad angular medida (gz_dps).
// - Las velocidades actuales de las ruedas (PWM).
// - El delta de tiempo dt (en segundos).
void actualizarPose(float dt)
{
  // Primero calculamos una velocidad lineal aproximada.
  // Tomamos el promedio de las dos ruedas: (izquierda + derecha)/2.
  float v_lineal = factorVelLineal *
                   (velocidad_izquierda_actual + velocidad_derecha_actual) / 2.0f;

  // Determinamos si el robot está girando o no.
  bool estaGirando = false;

  // Caso 1: una rueda adelante y otra atrás -> giro puro sobre el eje.
  if (velocidad_izquierda_actual * velocidad_derecha_actual < 0) {
    estaGirando = true;
  }
  // Caso 2: hay una diferencia grande de PWM entre ruedas.
  else if (abs(velocidad_izquierda_actual - velocidad_derecha_actual) > PWM_DIFF_TURN) {
    estaGirando = true;
  }

  // Solo vamos a integrar yaw si realmente está girando.
  if (estaGirando) {
    // Multiplicamos la velocidad angular en Z por la ganancia YAW_GAIN.
    float w_deg = gz_dps * YAW_GAIN;   // w_deg = deg/s "amplificados"

    // Ignoramos cambios muy pequeños (para no integrar ruido).
    if (fabs(w_deg) > YAW_MIN_DEG) {
      // Convertimos de deg/s a rad/s.
      float w_rad = w_deg * (PI / 180.0f);
      // Integramos: yaw = yaw + w * dt.
      yawRad += w_rad * dt;

      // Normalizamos yaw al rango [-pi, pi]
      if (yawRad > PI) {
        yawRad -= 2.0f * PI;
      } else if (yawRad < -PI) {
        yawRad += 2.0f * PI;
      }
    }
  }
  // Si no está girando, no cambiamos yawRad (queda constante).

  // Actualizamos posición en X y Y usando un modelo muy sencillo:
  // posX_new = posX_old + v * cos(yaw) * dt
  // posY_new = posY_old + v * sin(yaw) * dt
  posX += v_lineal * cosf(yawRad) * dt;
  posY += v_lineal * sinf(yawRad) * dt;
}

//--------------------------------------------------------
// 12) ENVÍO DATOS A MATLAB (CSV)
//--------------------------------------------------------
// Esta función envía los datos al PC en formato CSV (valores separados por comas).
// Si DEBUG_SERIE=0 se envía por Bluetooth (MAT_STREAM).
// Si DEBUG_SERIE=1 se muestran por el monitor serie USB (DBG_STREAM).
void enviarDatosCSV()
{
  if (!DEBUG_SERIE) {
    // Modo normal: enviamos por Bluetooth.
    MAT_STREAM.print(ax_g, 4);   MAT_STREAM.print(',');
    MAT_STREAM.print(ay_g, 4);   MAT_STREAM.print(',');
    MAT_STREAM.print(az_g, 4);   MAT_STREAM.print(',');
    MAT_STREAM.print(gx_dps, 4); MAT_STREAM.print(',');
    MAT_STREAM.print(gy_dps, 4); MAT_STREAM.print(',');
    MAT_STREAM.print(gz_dps, 4); MAT_STREAM.print(',');
    MAT_STREAM.print(temp_C, 2); MAT_STREAM.print(',');
    MAT_STREAM.print(posX, 4);   MAT_STREAM.print(',');
    MAT_STREAM.print(posY, 4);   MAT_STREAM.print(',');
    MAT_STREAM.println(yawRad, 4); // println añade '\n' al final.
  } else {
    // Modo depuración por USB.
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
  // Configuramos los pines de dirección como salidas digitales.
  pinMode(pinIN1_izquierdo, OUTPUT);
  pinMode(pinIN2_izquierdo, OUTPUT);
  pinMode(pinIN3_derecho,   OUTPUT);
  pinMode(pinIN4_derecho,   OUTPUT);

  // Configuramos los pines ENA y ENB para usar PWM por hardware (ledcAttach).
  ledcAttach(pinENA_izquierdo, frecuenciaPWM, resolucionPWM_bits);
  ledcAttach(pinENB_derecho,   frecuenciaPWM, resolucionPWM_bits);

  // Al inicio los PWM son 0, es decir, motores apagados.
  ledcWrite(pinENA_izquierdo, 0);
  ledcWrite(pinENB_derecho,   0);

  // También ponemos las señales de dirección en LOW (quieto).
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
// Esta función recibe dos velocidades en el rango [-255,255]:
//   velocidad_izquierda, velocidad_derecha,
// decide el sentido (adelante/atrás) y escribe el PWM correspondiente.
void aplicarVelocidadMotores(int velocidad_izquierda, int velocidad_derecha)
{
  // Limitamos las velocidades al rango permitido.
  if (velocidad_izquierda > 255)  velocidad_izquierda = 255;
  if (velocidad_izquierda < -255) velocidad_izquierda = -255;
  if (velocidad_derecha > 255)    velocidad_derecha   = 255;
  if (velocidad_derecha < -255)   velocidad_derecha   = -255;

  // Guardamos las velocidades actuales (se usan luego para odometría).
  velocidad_izquierda_actual = velocidad_izquierda;
  velocidad_derecha_actual   = velocidad_derecha;

  // Motor izquierdo: decidimos dirección según el signo.
  if (velocidad_izquierda > 0) {
    // Adelante: IN1=HIGH, IN2=LOW
    digitalWrite(pinIN1_izquierdo, HIGH);
    digitalWrite(pinIN2_izquierdo, LOW);
  } else if (velocidad_izquierda < 0) {
    // Atrás: IN1=LOW, IN2=HIGH
    digitalWrite(pinIN1_izquierdo, LOW);
    digitalWrite(pinIN2_izquierdo, HIGH);
  } else {
    // Velocidad cero: ambas señales en LOW -> motor frenado
    digitalWrite(pinIN1_izquierdo, LOW);
    digitalWrite(pinIN2_izquierdo, LOW);
  }

  // Motor derecho: igual idea, pero con IN3,IN4.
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

  // Los canales de PWM solo aceptan valores positivos (0..255),
  // así que usamos el valor absoluto de las velocidades.
  int pwm_izq = abs(velocidad_izquierda);
  int pwm_der = abs(velocidad_derecha);

  // Escribimos esos valores en los canales PWM correspondientes a ENA y ENB.
  ledcWrite(pinENA_izquierdo, pwm_izq);
  ledcWrite(pinENB_derecho,   pwm_der);
}

//--------------------------------------------------------
// 15) PROCESAR COMANDOS SERIALES (Bluetooth)
//--------------------------------------------------------
// Aquí hacemos un "parser" simple de línea:
// Vamos leyendo caracteres mientras haya datos disponibles.
// Cuando encontramos '\n', terminamos la línea y la interpretamos.

void interpretarLineaComando(char* linea);  // Prototipo de función (se define más abajo)
void interpretarBloqueCMD(char* linea);     // Prototipo

void procesarComandosSerial()
{
  // Mientras haya datos disponibles en el flujo MAT_STREAM (Bluetooth)...
  while (MAT_STREAM.available() > 0) {
    // Leemos un carácter.
    char c = MAT_STREAM.read();

    if (c == '\n') {
      // Llegó fin de línea: cerramos el string con '\0'.
      bufferLinea[indiceLinea] = '\0';

      if (DEBUG_SERIE) {
        DBG_STREAM.print("Linea RX: ");
        DBG_STREAM.println(bufferLinea);
      }

      // Interpretamos la línea completa.
      interpretarLineaComando(bufferLinea);

      // Reseteamos el índice para la próxima línea.
      indiceLinea = 0;
    } else if (c != '\r') {
      // Si el carácter no es '\n' ni '\r', lo añadimos al buffer si hay espacio.
      if (indiceLinea < (TAM_MAX_LINEA - 1)) {
        bufferLinea[indiceLinea++] = c;
      } else {
        // Si se sobrepasa el tamaño máximo, reseteamos (evitamos overflow).
        indiceLinea = 0;
      }
    }
  }
}

//--------------------------------------------------------
// 16) INTERPRETACIÓN COMANDOS
//--------------------------------------------------------
// Esta función auxiliar recibe un string con números separados por comas
// y los guarda en un array de floats (dest) a partir de un offset.
void parseCSVFloatsIntoArray(char* str, float* dest, int offset, int maxCount)
{
  int idx = 0;
  // strtok divide el string usando "," como separador.
  char* token = strtok(str, ",");
  while (token != NULL && idx < maxCount) {
    // atof convierte el token (cadena) a número float.
    dest[offset + idx] = atof(token);
    idx++;
    token = strtok(NULL, ",");
  }
}

// Esta función se encarga de interpretar líneas relacionadas con comandos "por bloques":
// - CMD:SET_TS
// - CMD:TRAY_BLOQUE
// - END
// - y otras CMD:...
void interpretarBloqueCMD(char* linea)
{
  // Si la línea comienza con "CMD:", es un comando de control.
  if (strncmp(linea, "CMD:", 4) == 0) {
    // CMD:SET_TS -> el siguiente bloque de líneas contendrá TS=...
    if (strcmp(linea, "CMD:SET_TS") == 0) {
      blockMode = BLOCK_SET_TS;
      if (DEBUG_SERIE) DBG_STREAM.println("CMD:SET_TS recibido.");
    }
    // CMD:TRAY_BLOQUE -> el siguiente bloque tendrá OFFSET, COUNT, X=..., Y=...
    else if (strcmp(linea, "CMD:TRAY_BLOQUE") == 0) {
      blockMode = BLOCK_TRAY;
      tempOffset = 0;
      tempCount  = 0;
      if (DEBUG_SERIE) DBG_STREAM.println("CMD:TRAY_BLOQUE recibido.");
    }
    // CMD:START -> indica que se debe empezar a seguir la ruta (ya cargada).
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
    // CMD:PAUSE -> pausa el seguimiento, motores a 0, pero NO borra la ruta.
    else if (strcmp(linea, "CMD:PAUSE") == 0) {
      rutaSiguiendo = false;
      aplicarVelocidadMotores(0,0);
      if (DEBUG_SERIE) DBG_STREAM.println("CMD:PAUSE");
    }
    // CMD:STOP o CMD:ABORT -> detiene totalmente la ruta y los motores.
    else if (strcmp(linea, "CMD:STOP") == 0 ||
             strcmp(linea, "CMD:ABORT") == 0) {
      rutaSiguiendo = false;
      aplicarVelocidadMotores(0,0);
      if (DEBUG_SERIE) DBG_STREAM.println("CMD:STOP/ABORT");
    }
    // CMD:HOME -> resetea la pose a (0,0,0) y detiene el robot.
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

  // Si la línea es "END", significa que se acaba el bloque de SET_TS o TRAY_BLOQUE.
  if (strcmp(linea, "END") == 0) {
    if (blockMode == BLOCK_SET_TS) {
      // El bloque de SET_TS ha terminado.
      if (DEBUG_SERIE) {
        DBG_STREAM.print("SET_TS finalizado. Ts_tray=");
        DBG_STREAM.println(Ts_tray, 6);
      }
      blockMode = BLOCK_NONE;
    }
    else if (blockMode == BLOCK_TRAY) {
      // El bloque de trayectoria ha terminado.
      // Actualizamos numWaypoints según el último índice escrito.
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

  // Si estamos en modo BLOCK_SET_TS, esperamos líneas tipo "TS=..."
  if (blockMode == BLOCK_SET_TS) {
    if (strncmp(linea, "TS=", 3) == 0) {
      // Leemos el número flotante detrás de "TS=".
      Ts_tray = atof(linea + 3);
    }
    return;
  }

  // Si estamos en modo BLOCK_TRAY, interpretamos OFFSET, COUNT, X=..., Y=...
  if (blockMode == BLOCK_TRAY) {
    if (strncmp(linea, "OFFSET=", 7) == 0) {
      tempOffset = atoi(linea + 7);
      // Nos aseguramos de que el offset está dentro de los límites.
      if (tempOffset < 0) tempOffset = 0;
      if (tempOffset >= MAX_WAYPOINTS) tempOffset = MAX_WAYPOINTS - 1;
    }
    else if (strncmp(linea, "COUNT=", 6) == 0) {
      tempCount = atoi(linea + 6);
      // Nos aseguramos de no pasarnos del final del array.
      if (tempOffset + tempCount > MAX_WAYPOINTS) {
        tempCount = MAX_WAYPOINTS - tempOffset;
      }
    }
    else if (strncmp(linea, "X=", 2) == 0) {
      // Línea con las X: "X=x0,x1,x2,..."
      char* data = linea + 2;  // Saltamos "X="
      parseCSVFloatsIntoArray(data, rutaX, tempOffset, tempCount);
    }
    else if (strncmp(linea, "Y=", 2) == 0) {
      // Línea con las Y: "Y=y0,y1,y2,..."
      char* data = linea + 2;  // Saltamos "Y="
      parseCSVFloatsIntoArray(data, rutaY, tempOffset, tempCount);
    }
    return;
  }
}

// Esta función interpreta líneas "clásicas" de comandos que no son parte
// de un bloque especial (por ejemplo VEL, PATH_START, WP, PATH_GO).
void interpretarLineaComando(char* linea)
{
  // Si estamos en modo bloque (SET_TS o TRAY) o la línea empieza por CMD:
  // o es END, delegamos en interpretarBloqueCMD.
  if (blockMode != BLOCK_NONE ||
      strncmp(linea, "CMD:", 4) == 0 ||
      strcmp(linea, "END") == 0) {
    interpretarBloqueCMD(linea);
    return;
  }

  // Creamos una copia de la línea, porque strtok modifica la cadena original.
  char copia[TAM_MAX_LINEA];
  strncpy(copia, linea, TAM_MAX_LINEA);
  copia[TAM_MAX_LINEA - 1] = '\0';

  if (DEBUG_SERIE) {
    DBG_STREAM.print("Comando recibido (modo clasico): ");
    DBG_STREAM.println(copia);
  }

  const char* delimitador = ",";
  // strtok devuelve el primer token (antes de la primera coma).
  char* token = strtok(copia, delimitador);
  if (token == NULL) return;

  // --- Comando VEL,vIzq,vDer ---
  if (strcmp(token, "VEL") == 0) {
    // Primer parámetro: velocidad izquierda (vIzq).
    char* tokIzq = strtok(NULL, delimitador);
    // Segundo parámetro: velocidad derecha (vDer).
    char* tokDer = strtok(NULL, delimitador);
    if (tokIzq == NULL || tokDer == NULL) return;

    // Convertimos a enteros.
    int vIzq = atoi(tokIzq);
    int vDer = atoi(tokDer);

    // Cualquier comando manual cancela el seguimiento automático de ruta.
    rutaSiguiendo = false;

    // Aplicamos las velocidades a los motores.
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
    // Leemos N (número de waypoints que llegarán).
    char* tokN = strtok(NULL, delimitador);
    if (tokN == NULL) return;

    int N = atoi(tokN);
    if (N < 1) return;

    // Limitamos N a MAX_WAYPOINTS.
    numWaypointsEsperados = (N > MAX_WAYPOINTS) ? MAX_WAYPOINTS : N;
    numWaypoints          = 0;      // Reiniciamos contador actual
    indiceWaypointActual  = 0;      // Empezaremos por el primer waypoint
    rutaRecibiendo        = true;   // Ahora esperamos recibir WP,x,y
    rutaSiguiendo         = false;  // Aún no seguimos la ruta

    if (DEBUG_SERIE) {
      DBG_STREAM.print("PATH_START, esperando ");
      DBG_STREAM.print(numWaypointsEsperados);
      DBG_STREAM.println(" waypoints.");
    }
  }
  // --- Comando WP,x,y ---
  else if (strcmp(token, "WP") == 0) {
    // Sólo aceptamos waypoints si estamos en modo "recibiendo ruta".
    if (!rutaRecibiendo) return;

    // Leemos las coordenadas X, Y del waypoint.
    char* tokX = strtok(NULL, delimitador);
    char* tokY = strtok(NULL, delimitador);
    if (tokX == NULL || tokY == NULL) return;

    // Sólo guardamos el waypoint si aún no hemos llegado al número esperado
    // y si no hemos llenado la capacidad máxima.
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

      // Si hemos recibido ya todos los waypoints esperados, AUTO-START:
      if (numWaypoints >= numWaypointsEsperados) {
        rutaRecibiendo       = false; // Ya no esperamos más WP
        rutaSiguiendo        = true;  // Empezamos a seguir la ruta
        indiceWaypointActual = 0;     // Empezamos por el primer punto

        if (DEBUG_SERIE) {
          DBG_STREAM.print("AUTO-START ruta con ");
          DBG_STREAM.print(numWaypoints);
          DBG_STREAM.println(" waypoints.");
        }
      }
    }
  }
  // --- Comando PATH_GO ---
  else if (strcmp(token, "PATH_GO") == 0) {
    // Modo clásico: si ya teníamos waypoints, podemos iniciar el seguimiento.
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
    // Si no es ninguno de los anteriores, es comando desconocido (para debug).
    if (DEBUG_SERIE) {
      DBG_STREAM.print("Comando desconocido: ");
      DBG_STREAM.println(token);
    }
  }
}

//--------------------------------------------------------
// 17) CONTROL DE SEGUIMIENTO DE RUTA (GIRO LUEGO AVANCE)
//--------------------------------------------------------
// Esta función se encarga de hacer que el robot siga los waypoints uno a uno.
// La lógica es:
// 1) Si ya terminamos todos los waypoints, paramos.
// 2) Si estamos lejos del waypoint actual, calculamos:
//    - error de distancia
//    - error de ángulo
// 3) Si el ángulo de error es grande, giramos sobre el eje.
// 4) Si está dentro de la tolerancia angular, avanzamos recto hacia el punto.
void actualizarControlRuta()
{
  // Si NO estamos en modo "rutaSiguiendo" o no hay waypoints, no hacemos nada.
  if (!rutaSiguiendo || numWaypoints == 0) {
    return;
  }

  // Si ya pasamos el último waypoint (índice >= numWaypoints),
  // consideramos que la ruta está terminada.
  if (indiceWaypointActual >= numWaypoints) {
    aplicarVelocidadMotores(0, 0);  // Paramos los motores.
    rutaSiguiendo = false;          // Ya no seguimos ruta.

    if (DEBUG_SERIE) {
      DBG_STREAM.println("Ruta completada (sin mas waypoints).");
    }
    return;
  }

  // Obtenemos el waypoint actual (Xref, Yref).
  float x_ref = rutaX[indiceWaypointActual];
  float y_ref = rutaY[indiceWaypointActual];

  // Calculamos el vector que va desde la posición actual al waypoint.
  float dx = x_ref - posX;
  float dy = y_ref - posY;
  // Distancia al waypoint actual.
  float dist = sqrtf(dx*dx + dy*dy);

  // Si la distancia es menor que el UMBRAL_DISTANCIA, consideramos
  // que el waypoint ha sido alcanzado.
  if (dist < UMBRAL_DISTANCIA) {
    if (DEBUG_SERIE) {
      DBG_STREAM.print("Waypoint alcanzado idx=");
      DBG_STREAM.print(indiceWaypointActual);
      DBG_STREAM.print(" dist=");
      DBG_STREAM.println(dist, 4);
    }
    // Pasamos al siguiente waypoint.
    indiceWaypointActual++;
    // Paramos momentáneamente los motores.
    aplicarVelocidadMotores(0,0);
    return;
  }

  // Calculamos el ángulo que une nuestra posición con el waypoint.
  float thetaRef = atan2f(dy, dx);
  // Error de ángulo = ángulo deseado - ángulo actual.
  float errorAng = thetaRef - yawRad;

  // Normalizamos el error de ángulo al rango [-pi, pi].
  while (errorAng > PI)  errorAng -= 2.0f * PI;
  while (errorAng < -PI) errorAng += 2.0f * PI;

  // Solo para debug: error en grados.
  float errorDeg = errorAng * 180.0f / PI;

  // Si el error angular es mayor que la tolerancia, giramos sobre el eje.
  if (fabs(errorAng) > ANG_TOL_RAD) {
    int vIzq, vDer;
    if (errorAng > 0) {
      // Debemos girar hacia el sentido positivo (izquierda).
      vIzq = PWM_TURN;
      vDer = -PWM_TURN;
    } else {
      // Debemos girar hacia la derecha.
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
    // Mientras corregimos el ángulo, no avanzamos.
    return;
  }

  // Si el ángulo ya está dentro de la tolerancia, avanzamos recto.
  aplicarVelocidadMotores(PWM_BASE, PWM_BASE);

  if (DEBUG_SERIE) {
    DBG_STREAM.print("Avanzando -> idx=");
    DBG_STREAM.print(indiceWaypointActual);
    DBG_STREAM.print(" dist=");
    DBG_STREAM.println(dist, 4);
  }
}
