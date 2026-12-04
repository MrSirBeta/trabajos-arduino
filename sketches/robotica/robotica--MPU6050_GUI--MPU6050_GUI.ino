//========================================================
//  ESP32 + MPU6050 + L298N
//========================================================
//  ¿Cabezones qué hace este programa?
//  - Lee un sensor MPU6050 (acelerómetro + giroscopio) por I2C.
//  - Filtra y calibra esos datos para tener lecturas más "limpias".
//  - Envía los datos al PC en formato CSV, para MATLAB.
//  - Recibe comandos por Serial del estilo: VEL,vIzq,vDer
//    y actúa sobre un puente H L298N para mover dos motores DC.
//
//  *Tengan presente lo siguiente:  
//  - Los datos del MPU6050 dan información del movimiento del robot.
//  - Los comandos VEL vienen de la GUI en MATLAB que ya tenemos.
//  - El L298N recibe PWM y señales de dirección desde el ESP32.
//======================================================================

#include <Wire.h>  // Librería para usar el bus I2C (conectar MPU6050)

 //--------------------------------------------------------
// 0) MODO DEPURACIÓN
//--------------------------------------------------------
// Si "DEBUG_SERIE" lo dejamos en 0, solo se envían las líneas CSV limpias para MATLAB.
#define DEBUG_SERIE 0


//--------------------------------------------------------
// 1) CONFIGURACIÓN DEL MPU6050
//--------------------------------------------------------
// Aquí definimos direcciones y registros del sensor según el datasheet.
// Creamos las variables que continen cada dirección

const uint8_t MPU6050_ADDR      = 0x68;  // Dirección I2C por defecto (AD0 a GND)
const uint8_t MPU6050_PWR_MGMT1 = 0x6B;
const uint8_t MPU6050_SMPLRT_DIV= 0x19;
const uint8_t MPU6050_CONFIG    = 0x1A;
const uint8_t MPU6050_GYRO_CONFIG=0x1B;
const uint8_t MPU6050_ACCEL_CONFIG=0x1C;
const uint8_t MPU6050_INT_ENABLE = 0x38;

// Registros base para lecturas
const uint8_t MPU6050_ACCEL_XOUT_H = 0x3B;

// Variables para las lecturas crudas (raw) del acelerómetro y giroscopio
int16_t ax_raw, ay_raw, az_raw;
int16_t gx_raw, gy_raw, gz_raw;

// Variables para lecturas convertidas a unidades físicas
float ax_g, ay_g, az_g;      // en múltiplos de g
float gx_dps, gy_dps, gz_dps; // en grados por segundo

// Constantes de escala (según configuración de ±2g y ±250 °/s)
const float ACCEL_SENS_2G = 16384.0;  // LSB/g
const float GYRO_SENS_250 = 131.0;    // LSB/(°/s)


//--------------------------------------------------------
// 2) CALIBRACIÓN DEL MPU6050
//--------------------------------------------------------
// Aquí definimos variables para guardar offsets (desplazamientos) de
// acelerómetro y giroscopio, que medimos en reposo para "centrar" el sensor.

// Por simplicidad, asumimos que el sensor se calibra manteniéndolo quieto
// durante cierto tiempo al inicio.
float ax_offset = 0, ay_offset = 0, az_offset = 0;
float gx_offset = 0, gy_offset = 0, gz_offset = 0;

// Número de muestras para calibración
const int NUM_MUESTRAS_CALIBRACION = 500;


//--------------------------------------------------------
// 3) FILTROS / PROMEDIO MÓVIL
//--------------------------------------------------------
// Para estabilizar un poco la señal, podemos usar un promedio móvil simple.
//
// Vamos a mantener un pequeño buffer circular de N muestras y
// promediar para obtener valores más suaves.

const int N_PROMEDIO = 5;  // Tamaño de ventana para promedio móvil

// Buffers para giroscopio (gx, gy, gz)
float buffer_gx[N_PROMEDIO];
float buffer_gy[N_PROMEDIO];
float buffer_gz[N_PROMEDIO];

// Índice actual en el buffer
int indiceBuffer = 0;

// Contador para saber cuántos valores válidos llevamos (al inicio no está lleno)
int numMuestrasLlenas = 0;


//--------------------------------------------------------
// 4) CONTROL DE TIEMPO PARA ENVÍO DE DATOS
//--------------------------------------------------------
// No queremos mandar datos a lo loco en cada loop, sino a una frecuencia fija.
// Aquí usamos millis() para mandar datos cada cierto periodo.

unsigned long tiempoAnteriorMuestreo = 0;
const unsigned long periodoMuestreo_ms = 100; // 10 Hz (10 lecturas por segundo)


//--------------------------------------------------------
// 5) CONSTANTES Y VARIABLES PARA L298N (MOTORES)
//--------------------------------------------------------
// Aquí definimos los pines del ESP32 que irán conectados al L298N.
// Ajusten esto según cómo los tengan conectados en su ESP32.

// Motor izquierdo conectado al lado A del L298N
const int pinENA_izquierdo  = 5;   // ENA (entrada PWM para motor izquierdo)
const int pinIN1_izquierdo  = 18;  // IN1
const int pinIN2_izquierdo  = 19;  // IN2

// Motor derecho conectado al lado B del L298N
const int pinENB_derecho    = 14;  // ENB (entrada PWM para motor derecho)
const int pinIN3_derecho    = 13;  // IN3
const int pinIN4_derecho    = 12;   // IN4

//--- PWM con LEDC (ESP32) ---
// Configuración del PWM del ESP32 con ledc (tiene múltiples canales)
const int canalPWM_izquierdo = 0;       // Canal PWM para ENA
const int canalPWM_derecho   = 1;       // Canal PWM para ENB
const int frecuenciaPWM      = 20000;   // 20 kHz (para que no se oiga ruido)
const int resolucionPWM_bits = 8;       // 8 bits → valores de 0 a 255


//--------------------------------------------------------
// 6) VARIABLES AUXILIARES PARA PROCESO SERIAL
//--------------------------------------------------------
// Vamos a usar un pequeño buffer para ir leyendo caracteres
// hasta encontrar un '\n' (fin de línea) y luego procesar el comando.

// Tamaño máximo de la línea de comando
const int TAM_MAX_LINEA = 64;
char bufferLinea[TAM_MAX_LINEA];
int indiceLinea = 0;


//--------------------------------------------------------
// 7) CONFIGURACIÓN INICIAL
//--------------------------------------------------------

void setup()
{
  // Iniciamos Serial a 115200 para comunicarnos con MATLAB y para depuración
  Serial.begin(115200);

  // Iniciamos I2C para hablar con el MPU6050
  Wire.begin(); // Usa los pines por defecto del ESP32: SDA=21, SCL=22

  // Pequeña pausa para que todo esté listo
  delay(1000);

  // Inicializar MPU6050
  inicializarMPU6050();

  // Calibrar MPU6050 (asumiendo que el sensor está quieto)
  calibrarMPU6050();

  // Inicializar pines y PWM para L298N
  inicializarMotores();

  // Mensaje inicial
  if (DEBUG_SERIE) {
    Serial.println("ESP32 listo: MPU6050 calibrado y motores inicializados.");
    Serial.println("Esperando comandos tipo: VEL,vIzq,vDer");
  }
}


//--------------------------------------------------------
// 8) BUCLE PRINCIPAL
//--------------------------------------------------------
// En el loop solo vamos a:
//  1. Leer el MPU6050, filtrar y enviar datos cada periodoMuestreo_ms.
//  2. Revisar si llegaron comandos por Serial y, en caso afirmativo,
//     aplicar velocidades a los motores.

void loop()
{
  // 1) Leer y enviar datos del MPU6050 cada cierto tiempo
  unsigned long tiempoActual = millis();
  if (tiempoActual - tiempoAnteriorMuestreo >= periodoMuestreo_ms) {
    tiempoAnteriorMuestreo = tiempoActual;

    // Leer sensor
    leerMPU6050();

    // Aplicar promedio móvil a las lecturas del giroscopio
    aplicarPromedioMovilGiroscopio();

    // Enviar datos al PC (MATLAB) en formato CSV
    enviarDatosCSV();
  }

  // 2) Escuchar y procesar comandos entrantes por Serial
  procesarComandosSerial();
}


//--------------------------------------------------------
// FUNCIONES PARA MPU6050
//--------------------------------------------------------

// Inicializar el MPU6050 según datasheet
void inicializarMPU6050()
{
  // "Despertar" el MPU6050 (quita modo sleep)
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_PWR_MGMT1);
  Wire.write(0x00); // Pone todo en ON, reloj interno
  Wire.endTransmission();
  delay(100);

  // Configurar la frecuencia de muestreo (Sample Rate Divider)
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_SMPLRT_DIV);
  Wire.write(0x07); // Sample Rate = GyroRate / (1 + 7) = 1kHz/(1+7)=125Hz aprox
  Wire.endTransmission();

  // Configurar filtros (CONFIG)
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_CONFIG);
  Wire.write(0x03); // DLPF ~44Hz
  Wire.endTransmission();

  // Configurar rango del giroscopio (±250 °/s)
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_GYRO_CONFIG);
  Wire.write(0x00); // ±250°/s
  Wire.endTransmission();

  // Configurar rango del acelerómetro (±2g)
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_ACCEL_CONFIG);
  Wire.write(0x00); // ±2g
  Wire.endTransmission();

  // Habilitar interrupciones (opcional, aquí solo por formalidad)
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_INT_ENABLE);
  Wire.write(0x01);
  Wire.endTransmission();

  delay(100);
}


// Función para leer datos crudos del sensor (acelerómetro + giroscopio)
void leerMPU6050()
{
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_ACCEL_XOUT_H);
  Wire.endTransmission(false);

  // Leer 14 bytes: AcelX, AcelY, AcelZ, Temp, GyroX, GyroY, GyroZ
  Wire.requestFrom(MPU6050_ADDR, (uint8_t)14, (uint8_t)true);

  ax_raw = (Wire.read() << 8) | Wire.read();
  ay_raw = (Wire.read() << 8) | Wire.read();
  az_raw = (Wire.read() << 8) | Wire.read();
  int16_t temp_raw = (Wire.read() << 8) | Wire.read();  // No lo usamos ahora
  gx_raw = (Wire.read() << 8) | Wire.read();
  gy_raw = (Wire.read() << 8) | Wire.read();
  gz_raw = (Wire.read() << 8) | Wire.read();

  // Convertimos a unidades físicas (g y °/s), aplicando la escala y offsets
  ax_g = (ax_raw / ACCEL_SENS_2G) - ax_offset;
  ay_g = (ay_raw / ACCEL_SENS_2G) - ay_offset;
  az_g = (az_raw / ACCEL_SENS_2G) - az_offset;

  gx_dps = (gx_raw / GYRO_SENS_250) - gx_offset;
  gy_dps = (gy_raw / GYRO_SENS_250) - gy_offset;
  gz_dps = (gz_raw / GYRO_SENS_250) - gz_offset;
}


// Calibrar el MPU6050 calculando promedios en reposo
void calibrarMPU6050()
{
  long suma_ax = 0, suma_ay = 0, suma_az = 0;
  long suma_gx = 0, suma_gy = 0, suma_gz = 0;

  if (DEBUG_SERIE) {
    Serial.println("Calibrando MPU6050... Mantener el sensor quieto...");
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

  // Calculamos el promedio en crudo
  float prom_ax = (float)suma_ax / NUM_MUESTRAS_CALIBRACION;
  float prom_ay = (float)suma_ay / NUM_MUESTRAS_CALIBRACION;
  float prom_az = (float)suma_az / NUM_MUESTRAS_CALIBRACION;

  float prom_gx = (float)suma_gx / NUM_MUESTRAS_CALIBRACION;
  float prom_gy = (float)suma_gy / NUM_MUESTRAS_CALIBRACION;
  float prom_gz = (float)suma_gz / NUM_MUESTRAS_CALIBRACION;

  // Los offsets los sacamos dividiendo por la sensibilidad
  ax_offset = prom_ax / ACCEL_SENS_2G;
  ay_offset = prom_ay / ACCEL_SENS_2G;
  // Para az, en reposo debería ser ~1g (sensor horizontal),
  // así que restamos 1g para centrar en 0.
  az_offset = (prom_az / ACCEL_SENS_2G) - 1.0;

  gx_offset = prom_gx / GYRO_SENS_250;
  gy_offset = prom_gy / GYRO_SENS_250;
  gz_offset = prom_gz / GYRO_SENS_250;

  if (DEBUG_SERIE) {
    Serial.println("Calibración completa.");
  }
}


//--------------------------------------------------------
// PROMEDIO MÓVIL PARA GIROSCOPIO
//--------------------------------------------------------

void aplicarPromedioMovilGiroscopio()
{
  // Guardamos la lectura actual en el buffer
  buffer_gx[indiceBuffer] = gx_dps;
  buffer_gy[indiceBuffer] = gy_dps;
  buffer_gz[indiceBuffer] = gz_dps;

  // Avanzamos el índice de forma circular
  indiceBuffer++;
  if (indiceBuffer >= N_PROMEDIO) {
    indiceBuffer = 0;
  }

  // Aumentamos el conteo de muestras llenas hasta N_PROMEDIO
  if (numMuestrasLlenas < N_PROMEDIO) {
    numMuestrasLlenas++;
  }

  // Calculamos el promedio de las muestras válidas
  float suma_gx = 0, suma_gy = 0, suma_gz = 0;
  for (int i = 0; i < numMuestrasLlenas; i++) {
    suma_gx += buffer_gx[i];
    suma_gy += buffer_gy[i];
    suma_gz += buffer_gz[i];
  }

  // Reemplazamos gx_dps, gy_dps, gz_dps por los promedios
  if (numMuestrasLlenas > 0) {
    gx_dps = suma_gx / numMuestrasLlenas;
    gy_dps = suma_gy / numMuestrasLlenas;
    gz_dps = suma_gz / numMuestrasLlenas;
  }
}


//--------------------------------------------------------
// ENVÍO DE DATOS EN FORMATO CSV A MATLAB
//--------------------------------------------------------
//
// Enviamos una línea con el siguiente formato:
//
//  ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps
//
// Esto facilita luego hacer "textscan" o "readmatrix" en MATLAB.

void enviarDatosCSV()
{
  // Si no queremos depurar, simplemente mandamos los datos
  // en una línea CSV limpia:
  if (!DEBUG_SERIE) {
    Serial.print(ax_g, 4);  Serial.print(',');
    Serial.print(ay_g, 4);  Serial.print(',');
    Serial.print(az_g, 4);  Serial.print(',');
    Serial.print(gx_dps, 4); Serial.print(',');
    Serial.print(gy_dps, 4); Serial.print(',');
    Serial.println(gz_dps, 4);
  } else {
    // Modo depuración: mostramos mensajes más descriptivos
    Serial.print("AX(g): "); Serial.print(ax_g, 4);
    Serial.print("  AY(g): "); Serial.print(ay_g, 4);
    Serial.print("  AZ(g): "); Serial.print(az_g, 4);
    Serial.print("  |  GX(dps): "); Serial.print(gx_dps, 4);
    Serial.print("  GY(dps): "); Serial.print(gy_dps, 4);
    Serial.print("  GZ(dps): "); Serial.println(gz_dps, 4);
  }
}


//--------------------------------------------------------
// 8b) INICIALIZACIÓN DE MOTORES Y PWM (L298N)
//--------------------------------------------------------
//
// Inicialización de los pines y canales PWM para el L298N
//
// Aquí dejamos listos los pines como salida y configuramos los canales PWM
// que usaremos para controlar la velocidad de cada motor.
//
void inicializarMotores()
{
  // Pines de dirección como salidas digitales
  pinMode(pinIN1_izquierdo, OUTPUT);
  pinMode(pinIN2_izquierdo, OUTPUT);
  pinMode(pinIN3_derecho,   OUTPUT);
  pinMode(pinIN4_derecho,   OUTPUT);

  // Configuramos PWM del ESP32 para cada motor (frecuencia y resolución).
  // IMPORTANTE (core 3.x): ahora usamos ledcAttach(pin, frecuencia, resolución)
  // en lugar de ledcSetup(...) + ledcAttachPin(...).
  ledcAttach(pinENA_izquierdo, frecuenciaPWM, resolucionPWM_bits);
  ledcAttach(pinENB_derecho,   frecuenciaPWM, resolucionPWM_bits);

  // Dejamos motores apagados al inicio
  ledcWrite(pinENA_izquierdo, 0);
  ledcWrite(pinENB_derecho,   0);

  digitalWrite(pinIN1_izquierdo, LOW);
  digitalWrite(pinIN2_izquierdo, LOW);
  digitalWrite(pinIN3_derecho,   LOW);
  digitalWrite(pinIN4_derecho,   LOW);
}


//--------------------------------------------------------
// Función que recibe velocidades de -255 a 255 y las aplica a los motores.
//
// Les explico lo siguiente:
//
// "El signo de la velocidad indica el sentido de giro del motor.
//  El valor absoluto indica qué tan rápido (el PWM).
//  Si es 0, el motor se detiene."
//
void aplicarVelocidadMotores(int velocidad_izquierda, int velocidad_derecha)
{
  // Primero, saturamos las velocidades al rango permitido.
  if (velocidad_izquierda > 255)  velocidad_izquierda = 255;
  if (velocidad_izquierda < -255) velocidad_izquierda = -255;

  if (velocidad_derecha > 255)    velocidad_derecha = 255;
  if (velocidad_derecha < -255)   velocidad_derecha = -255;

  //----- Motor IZQUIERDO -----
  if (velocidad_izquierda > 0) {
    // Adelante: IN1 = HIGH, IN2 = LOW
    digitalWrite(pinIN1_izquierdo, HIGH);
    digitalWrite(pinIN2_izquierdo, LOW);
  } else if (velocidad_izquierda < 0) {
    // Atrás: IN1 = LOW, IN2 = HIGH
    digitalWrite(pinIN1_izquierdo, LOW);
    digitalWrite(pinIN2_izquierdo, HIGH);
  } else {
    // Velocidad cero → ambos LOW (motor "frenado" o libre según L298N)
    digitalWrite(pinIN1_izquierdo, LOW);
    digitalWrite(pinIN2_izquierdo, LOW);
  }

  //----- Motor DERECHO -----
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

  // Ahora aplicamos el PWM en función del valor absoluto
  int pwm_izq = abs(velocidad_izquierda);
  int pwm_der = abs(velocidad_derecha);

  // En el core 3.x de ESP32, ledcWrite recibe el PIN, no el canal.
  ledcWrite(pinENA_izquierdo, pwm_izq);
  ledcWrite(pinENB_derecho,   pwm_der);
}


//--------------------------------------------------------
// 9) RECEPCIÓN DEL COMANDO "VEL,vIzq,vDer" POR SERIAL
//--------------------------------------------------------
//
// Esta función escucha el puerto serie y, cuando llega una línea,
// intenta interpretar el comando. El formato esperado es:
//
//   VEL,valor_izquierdo,valor_derecho
//
// Por ejemplo: "VEL,180,180" para avanzar.
//              "VEL,-160,160" para girar.
//
void procesarComandosSerial()
{
  // Leemos mientras haya datos en el buffer serie
  while (Serial.available() > 0) {
    char c = Serial.read();

    // Si encontramos fin de línea, procesamos lo acumulado
    if (c == '\n') {
      bufferLinea[indiceLinea] = '\0'; // Cerramos la cadena

      // Procesar el comando recibido en bufferLinea
      interpretarLineaComando(bufferLinea);

      // Reiniciamos el índice para la siguiente línea
      indiceLinea = 0;
    }
    else if (c != '\r') {
      // Si no es retorno de carro, ni fin de línea, acumulamos el carácter.
      if (indiceLinea < (TAM_MAX_LINEA - 1)) {
        bufferLinea[indiceLinea++] = c;
      }
      // Si se llena el buffer, lo reiniciamos para evitar desbordes.
      else {
        indiceLinea = 0;
      }
    }
  }
}


//--------------------------------------------------------
// INTERPRETACIÓN DEL COMANDO DE TEXTO
//--------------------------------------------------------
//
// Aquí "rompemos" la línea en tokens separados por comas.
// Esperamos que el primer token sea "VEL" y los dos siguientes sean
// las velocidades izquierda y derecha.
//
//  Ejemplo de línea:
//     "VEL,180,-200"
//
void interpretarLineaComando(char* linea)
{
  // Copia local para no modificar el original (por si lo necesitamos luego)
  char copia[TAM_MAX_LINEA];
  strncpy(copia, linea, TAM_MAX_LINEA);
  copia[TAM_MAX_LINEA - 1] = '\0';

  if (DEBUG_SERIE) {
    Serial.print("Comando recibido: ");
    Serial.println(copia);
  }

  // Extraemos tokens con strtok
  const char* delimitador = ",";
  char* token = strtok(copia, delimitador);

  if (token == NULL) return;

  // Primer token: debe ser "VEL"
  if (strcmp(token, "VEL") == 0) {
    // Segundo token: velocidad izquierda
    token = strtok(NULL, delimitador);
    if (token == NULL) return;
    int vIzq = atoi(token);

    // Tercer token: velocidad derecha
    token = strtok(NULL, delimitador);
    if (token == NULL) return;
    int vDer = atoi(token);

    // Aplicamos las velocidades a los motores
    aplicarVelocidadMotores(vIzq, vDer);

    if (DEBUG_SERIE) {
      Serial.print("Aplicando velocidades -> Izq: ");
      Serial.print(vIzq);
      Serial.print("  Der: ");
      Serial.println(vDer);
    }
  }
  else {
    if (DEBUG_SERIE) {
      Serial.print("Comando desconocido: ");
      Serial.println(token);
    }
  }
}
