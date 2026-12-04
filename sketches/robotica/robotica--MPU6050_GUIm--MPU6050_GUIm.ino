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

const uint8_t direccion_MPU       = 0x68;  // Dirección I2C del MPU (AD0 a GND)
const uint8_t REG_PWR_MGMT_1      = 0x6B;
const uint8_t REG_SMPLRT_DIV      = 0x19;
const uint8_t REG_CONFIG          = 0x1A;
const uint8_t REG_GYRO_CONFIG     = 0x1B;
const uint8_t REG_ACCEL_CONFIG    = 0x1C;
const uint8_t REG_ACCEL_XOUT_H    = 0x3B;
const uint8_t NUM_BYTES_MPU       = 14;    // 6 accel + 2 temp + 6 gyro

// Sensibilidades para el rango que vamos a usar
// Acelerómetro: ±2 g → 16384 cuentas por g
// Giroscopio : ±250 °/s → 131 cuentas por °/s
const float sensibilidadAcelerometro = 16384.0f;
const float sensibilidadGiroscopio   = 131.0f;

// Filtro exponencial (promedio móvil)
// y[n] = α x[n] + (1-α) y[n-1]
// Cuanto más pequeño α, más suave pero más lento responde.
const float alphaFiltro = 0.10f;


//--------------------------------------------------------
// 2) VARIABLES PARA LOS DATOS iniciales de lectura del MPU6050
//--------------------------------------------------------
// Estas son las lecturas "tal cual" vienen del chip, en enteros de 16 bits.

int16_t acel_x_inicial;
int16_t acel_y_inicial;
int16_t acel_z_inicial;

int16_t giro_x_inicial;
int16_t giro_y_inicial;
int16_t giro_z_inicial;

int16_t temperatura_inicial;


//--------------------------------------------------------
// 3) OFFSETS DE CALIBRACIÓN
//--------------------------------------------------------
// El sensor, incluso en reposo, no mide exactamente 0 (ni 1 g exactos).
// Estos offsets son para "quitarle" ese error constante (bias).

float offset_acel_x = 0.0f;
float offset_acel_y = 0.0f;
float offset_acel_z = 0.0f;

float offset_giro_x = 0.0f;
float offset_giro_y = 0.0f;
float offset_giro_z = 0.0f;


//--------------------------------------------------------
// 4) VARIABLES FILTRADAS EN UNIDADES FÍSICAS
//--------------------------------------------------------
// Aquí ya no vamos a guardar "cuentas digitales", sino:
// - aceleraciones en g
// - giros en °/s
// - temperatura en °C
// y además, ya filtradas.

float acel_x_g_filtrada      = 0.0f;
float acel_y_g_filtrada      = 0.0f;
float acel_z_g_filtrada      = 0.0f;

float giro_x_dps_filtrado    = 0.0f;
float giro_y_dps_filtrado    = 0.0f;
float giro_z_dps_filtrado    = 0.0f;

float temperatura_C_filtrada = 0.0f;

// Esta bandera nos dice si ya inicializamos el filtro con la primera lectura
bool filtrosInicializados = false;

// Control del periodo de muestreo del MPU (cada cuánto mandamos datos)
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
const int pinENB_derecho    = 17;  // ENB (entrada PWM para motor derecho)
const int pinIN3_derecho    = 16;  // IN3
const int pinIN4_derecho    = 4;   // IN4

// Configuración del PWM del ESP32 con ledc (tiene múltiples canales)
const int canalPWM_izquierdo = 0;       // Canal PWM para ENA
const int canalPWM_derecho   = 1;       // Canal PWM para ENB
const int frecuenciaPWM      = 20000;   // 20 kHz (más silencioso para los motores)
const int resolucionPWM_bits = 8;       // 8 bits → valores de 0 a 255


//--------------------------------------------------------
// 6) FUNCIONES AUXILIARES PARA EL MPU6050
//--------------------------------------------------------

// Esta función escribe un valor en uno de los registros del MPU6050.
//
// "Cada registro interno del MPU controla una cosa. Esta función
//  es como decir: 'MPU, quiero escribir en tal registro X el
//  valor Y'. Y además revisamos si el I2C nos dio algún error."

bool escribirRegistroMPU(uint8_t registro, uint8_t valor)
{
  Wire.beginTransmission(direccion_MPU); // Empezamos comunicación con el MPU
  Wire.write(registro);                 // Le decimos qué registro queremos escribir
  Wire.write(valor);                    // Le mandamos el valor que queremos guardar
  uint8_t error = Wire.endTransmission(true); // Cerramos la transmisión y liberamos el bus

#if DEBUG_SERIE
  if (error != 0) {
    Serial.print("Error I2C al escribir reg 0x");
    Serial.print(registro, HEX);
    Serial.print(" Codigo: ");
    Serial.println(error);
  }
#endif

  return (error == 0); // true si no hubo error
}

// Inicialización del MPU6050
//
// Aquí es donde "despertamos" al sensor y le decimos:
// - Despierte cabezón (quita modo sleep)
// - Usa tal frecuencia de muestreo
// - Usa tal rango de giroscopio y acelerómetro
// - Configura el filtro interno para reducir ruido
//
bool iniciarMPU()
{
  // Primero un "ping", para verificar que el sensor esta en la dirección 0x68.
  Wire.beginTransmission(direccion_MPU);
  uint8_t error = Wire.endTransmission(true);

  if (error != 0) {
#if DEBUG_SERIE
    Serial.print("MPU6050 no responde en 0x68. Error I2C = ");
    Serial.println(error);
#endif
    return false; // No hay sensor o está mal conectado
  }

  // Quitar modo sleep (PWR_MGMT_1 = 0)
  if (!escribirRegistroMPU(REG_PWR_MGMT_1, 0x00)) return false;

  // Frecuencia de muestreo: Fs = 1 kHz / (1 + SMPLRT_DIV)
  // Si SMPLRT_DIV = 7 → Fs ≈ 125 Hz
  if (!escribirRegistroMPU(REG_SMPLRT_DIV, 0x07)) return false;

  // Filtro pasa bajos digital (DLPF) en ~44 Hz (CONFIG = 3)
  if (!escribirRegistroMPU(REG_CONFIG, 0x03)) return false;

  // Rango del giroscopio ±250 °/s (GYRO_CONFIG = 0)
  if (!escribirRegistroMPU(REG_GYRO_CONFIG, 0x00)) return false;

  // Rango del acelerómetro ±2 g (ACCEL_CONFIG = 0)
  if (!escribirRegistroMPU(REG_ACCEL_CONFIG, 0x00)) return false;

  return true;
}

// Lectura de los 14 bytes de datos del MPU6050
//
// Aquí lo que hacemos es decirle al sensor:
// "A partir del registro ACCEL_XOUT_H mándame 14 bytes seguidos",
// que corresponden a aceleraciones, temperatura y giros.

bool leerMPU()
{
  // Le decimos al MPU desde qué registro queremos leer
  Wire.beginTransmission(direccion_MPU);
  Wire.write(REG_ACCEL_XOUT_H);
  uint8_t error = Wire.endTransmission(false); // false → dejamos el bus activo para leer

  if (error != 0) {
#if DEBUG_SERIE
    Serial.print("Error I2C al seleccionar registro de datos. Codigo = ");
    Serial.println(error);
#endif
    return false;
  }

  // Ahora pedimos los 14 bytes
  uint8_t bytesLeidos = Wire.requestFrom(direccion_MPU, NUM_BYTES_MPU, true);

  // Si no llegaron los 14, algo paso y descartamos
  if (bytesLeidos != NUM_BYTES_MPU) {
#if DEBUG_SERIE
    Serial.print("Lectura I2C incompleta. Bytes leidos: ");
    Serial.println(bytesLeidos);
#endif
    // Vaciamos lo que haya en el buffer por si acaso
    while (Wire.available()) {
      Wire.read();
    }
    return false;
  }

  // Reconstruimos los valores de 16 bits (el chip manda primero el byte alto)
  acel_x_inicial      = (int16_t)(Wire.read() << 8 | Wire.read());
  acel_y_inicial      = (int16_t)(Wire.read() << 8 | Wire.read());
  acel_z_inicial      = (int16_t)(Wire.read() << 8 | Wire.read());
  temperatura_inicial = (int16_t)(Wire.read() << 8 | Wire.read());
  giro_x_inicial      = (int16_t)(Wire.read() << 8 | Wire.read());
  giro_y_inicial      = (int16_t)(Wire.read() << 8 | Wire.read());
  giro_z_inicial      = (int16_t)(Wire.read() << 8 | Wire.read());

  return true;
}

// Calibración del MPU6050
//
// Esta parte es clave para tener datos más estables:
// Aquí dejen el robot quieto, y tomamos muchas muestras.
// Promediamos lo que lee el sensor, y eso lo usamos como offset.
//
// Lo ideal sería que:
// - El giroscopio en reposo debería dar ≈ 0 °/s → ese promedio es nuestro bias.
// - El acelerómetro en reposo y horizontal: Ax ≈ 0, Ay ≈ 0, Az ≈ +1 g.
//
void calibrarMPU(uint16_t numeroMuestras)
{
#if DEBUG_SERIE
  Serial.println("================================");
  Serial.println("Calibrando MPU6050...");
  Serial.println("Coloque el robot quieto en una superficie horizontal.");
  Serial.println("================================");
#endif

  long suma_acel_x = 0;
  long suma_acel_y = 0;
  long suma_acel_z = 0;

  long suma_giro_x = 0;
  long suma_giro_y = 0;
  long suma_giro_z = 0;

  for (uint16_t i = 0; i < numeroMuestras; i++) {
    if (!leerMPU()) {
      // Si una lectura falla, repetimos esa iteración
      i--;
      delay(3);
      continue;
    }

    suma_acel_x += acel_x_inicial;
    suma_acel_y += acel_y_inicial;
    suma_acel_z += acel_z_inicial;

    suma_giro_x += giro_x_inicial;
    suma_giro_y += giro_y_inicial;
    suma_giro_z += giro_z_inicial;

    delay(3); // un pequeño espacio entre muestras
  }

  // Promedios en unidades crudas
  float promedio_acel_x = (float)suma_acel_x / numeroMuestras;
  float promedio_acel_y = (float)suma_acel_y / numeroMuestras;
  float promedio_acel_z = (float)suma_acel_z / numeroMuestras;

  float promedio_giro_x = (float)suma_giro_x / numeroMuestras;
  float promedio_giro_y = (float)suma_giro_y / numeroMuestras;
  float promedio_giro_z = (float)suma_giro_z / numeroMuestras;

  // Offsets de giroscopio: lo que lee en quietud lo tomamos como "error"
  offset_giro_x = promedio_giro_x;
  offset_giro_y = promedio_giro_y;
  offset_giro_z = promedio_giro_z;

  // Offsets de acelerómetro:
  // Queremos que en reposo: Ax = 0 g, Ay = 0 g, Az = +1 g.
  offset_acel_x = promedio_acel_x;                            // lo que hay se resta para hacer 0 g
  offset_acel_y = promedio_acel_y;
  offset_acel_z = promedio_acel_z - sensibilidadAcelerometro; // restamos 1 g en crudo

#if DEBUG_SERIE
  Serial.println("Calibracion completada. Offsets inicial:");
  Serial.print("Offset gyro X: "); Serial.println(offset_giro_x);
  Serial.print("Offset gyro Y: "); Serial.println(offset_giro_y);
  Serial.print("Offset gyro Z: "); Serial.println(offset_giro_z);

  Serial.print("Offset acel X: "); Serial.println(offset_acel_x);
  Serial.print("Offset acel Y: "); Serial.println(offset_acel_y);
  Serial.print("Offset acel Z: "); Serial.println(offset_acel_z);
  Serial.println("================================");
#endif
}


//--------------------------------------------------------
// 7) LECTURA + FILTRO + ENVÍO DE DATOS DEL MPU6050
//--------------------------------------------------------
//
// Esta función hace todo el ciclo de:
// 1. Ver si ya toca una nueva muestra (según periodoMuestreo_ms).
// 2. Leer sensor en inicialmente.
// 3. Corregir con offsets (calibración).
// 4. Convertir a unidades físicas (g, °/s, °C).
// 5. Aplicar el filtro exponencial.
// 6. Enviar la línea CSV por Serial.
//
void actualizarYEnviarMPU()
{
  unsigned long tiempoActual = millis();

  // Comprobamos si ya pasó el tiempo de muestreo
  if (tiempoActual - tiempoAnteriorMuestreo < periodoMuestreo_ms) {
    return; // aún no toca
  }
  tiempoAnteriorMuestreo = tiempoActual;

  // 1) Leer el sensor
  if (!leerMPU()) {
#if DEBUG_SERIE
    Serial.println("Error al leer MPU6050, muestra descartada.");
#endif
    return;
  }

  // 2) Aplicar corrección de offsets (todavía en unidades iniciales)
  float acel_x_corregida = (float)acel_x_inicial - offset_acel_x;
  float acel_y_corregida = (float)acel_y_inicial - offset_acel_y;
  float acel_z_corregida = (float)acel_z_inicial - offset_acel_z;

  float giro_x_corregida = (float)giro_x_inicial - offset_giro_x;
  float giro_y_corregida = (float)giro_y_inicial - offset_giro_y;
  float giro_z_corregida = (float)giro_z_inicial - offset_giro_z;

  // 3) Pasar a unidades físicas
  float acel_x_g = acel_x_corregida / sensibilidadAcelerometro;
  float acel_y_g = acel_y_corregida / sensibilidadAcelerometro;
  float acel_z_g = acel_z_corregida / sensibilidadAcelerometro;

  float temperatura_C = (float)temperatura_inicial / 340.0f + 36.53f;

  float giro_x_dps = giro_x_corregida / sensibilidadGiroscopio;
  float giro_y_dps = giro_y_corregida / sensibilidadGiroscopio;
  float giro_z_dps = giro_z_corregida / sensibilidadGiroscopio;

  // 4) Filtro exponencial
  if (!filtrosInicializados) {
    // Primera vez: igualamos filtro a la lectura actual (sin suavizar todavía)
    acel_x_g_filtrada      = acel_x_g;
    acel_y_g_filtrada      = acel_y_g;
    acel_z_g_filtrada      = acel_z_g;

    giro_x_dps_filtrado    = giro_x_dps;
    giro_y_dps_filtrado    = giro_y_dps;
    giro_z_dps_filtrado    = giro_z_dps;

    temperatura_C_filtrada = temperatura_C;

    filtrosInicializados = true;
  } else {
    // y[n] = α x[n] + (1-α) y[n-1]
    acel_x_g_filtrada      = alphaFiltro * acel_x_g + (1.0f - alphaFiltro) * acel_x_g_filtrada;
    acel_y_g_filtrada      = alphaFiltro * acel_y_g + (1.0f - alphaFiltro) * acel_y_g_filtrada;
    acel_z_g_filtrada      = alphaFiltro * acel_z_g + (1.0f - alphaFiltro) * acel_z_g_filtrada;

    giro_x_dps_filtrado    = alphaFiltro * giro_x_dps + (1.0f - alphaFiltro) * giro_x_dps_filtrado;
    giro_y_dps_filtrado    = alphaFiltro * giro_y_dps + (1.0f - alphaFiltro) * giro_y_dps_filtrado;
    giro_z_dps_filtrado    = alphaFiltro * giro_z_dps + (1.0f - alphaFiltro) * giro_z_dps_filtrado;

    temperatura_C_filtrada = alphaFiltro * temperatura_C + (1.0f - alphaFiltro) * temperatura_C_filtrada;
  }

  // 5) Enviar los datos como una línea CSV
  // Formato: ax, ay, az, gx, gy, gz, temp
  Serial.print(acel_x_g_filtrada, 4);   Serial.print(',');
  Serial.print(acel_y_g_filtrada, 4);   Serial.print(',');
  Serial.print(acel_z_g_filtrada, 4);   Serial.print(',');
  Serial.print(giro_x_dps_filtrado, 4); Serial.print(',');
  Serial.print(giro_y_dps_filtrado, 4); Serial.print(',');
  Serial.print(giro_z_dps_filtrado, 4); Serial.print(',');
  Serial.println(temperatura_C_filtrada, 2);

  // Ejemplo de como MATLAB recibe líneas:
  // -0.0012,0.0321,0.9987,0.1234,-0.0567,0.0043,26.85
}


//--------------------------------------------------------
// 8) CONTROL DEL L298N (MOTORES)
//--------------------------------------------------------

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

  // Configuramos PWM del ESP32 para cada motor (frecuencia y resolución)
  ledcSetup(canalPWM_izquierdo, frecuenciaPWM, resolucionPWM_bits);
  ledcSetup(canalPWM_derecho,   frecuenciaPWM, resolucionPWM_bits);

  // Asociamos cada canal PWM a las entradas ENA y ENB del L298N
  ledcAttachPin(pinENA_izquierdo, canalPWM_izquierdo);
  ledcAttachPin(pinENB_derecho,   canalPWM_derecho);

  // Dejamos motores apagados al inicio
  ledcWrite(canalPWM_izquierdo, 0);
  ledcWrite(canalPWM_derecho,   0);

  digitalWrite(pinIN1_izquierdo, LOW);
  digitalWrite(pinIN2_izquierdo, LOW);
  digitalWrite(pinIN3_derecho,   LOW);
  digitalWrite(pinIN4_derecho,   LOW);
}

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

  ledcWrite(canalPWM_izquierdo, pwm_izq);
  ledcWrite(canalPWM_derecho,   pwm_der);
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

void leerYProcesarComandosSerial()
{
  // Si no hay datos disponibles, no hacemos nada
  if (!Serial.available()) {
    return;
  }

  // Leemos una línea completa hasta '\n'
  String linea = Serial.readStringUntil('\n');
  linea.trim();  // quitamos espacios y saltos extra

  if (linea.length() == 0) {
    return; // línea vacía, no hay nada que hacer
  }

  // Verificamos que el comando empiece por "VEL"
  if (!linea.startsWith("VEL")) {
#if DEBUG_SERIE
    Serial.print("Comando no reconocido: ");
    Serial.println(linea);
#endif
    return;
  }

  // Buscamos las comas para separar los valores
  int indiceComa1 = linea.indexOf(',');
  int indiceComa2 = linea.indexOf(',', indiceComa1 + 1);

  if (indiceComa1 < 0 || indiceComa2 < 0) {
#if DEBUG_SERIE
    Serial.print("Formato VEL invalido: ");
    Serial.println(linea);
#endif
    return;
  }

  // Extraemos las subcadenas correspondientes a las velocidades
  String textoVelIzq = linea.substring(indiceComa1 + 1, indiceComa2);
  String textoVelDer = linea.substring(indiceComa2 + 1);

  // Convertimos esas subcadenas a enteros
  int velocidad_izquierda = textoVelIzq.toInt();
  int velocidad_derecha   = textoVelDer.toInt();

  // Y llamamos a la función que realmente mueve los motores
  aplicarVelocidadMotores(velocidad_izquierda, velocidad_derecha);

#if DEBUG_SERIE
  Serial.print("Comando VEL recibido. Izq = ");
  Serial.print(velocidad_izquierda);
  Serial.print(" Der = ");
  Serial.println(velocidad_derecha);
#endif
}


//--------------------------------------------------------
// 10) SETUP DEL ESP32
//--------------------------------------------------------
//
// Esta función se ejecuta solo una vez al encender o resetear el ESP32.
// Aquí inicializamos:
// - Puerto serie
// - Bus I2C y el MPU6050
// - Calibración del sensor
// - PWM y pines del L298N
//
void setup()
{
  Serial.begin(115200);  // Baudrate debe coincidir con MATLAB
  delay(200);            // Pequeña pausa para que se estabilice

  // Inicializamos el bus I2C del ESP32 con los pines que usaremos
  Wire.begin(21, 22);    // SDA=21, SCL=22 en muchos ESP32
  Wire.setClock(400000); // I2C rápido (400 kHz)

#if DEBUG_SERIE
  Serial.println("Iniciando MPU6050...");
#endif

  // Intentamos iniciar el MPU
  if (!iniciarMPU()) {
#if DEBUG_SERIE
    Serial.println("Error al iniciar el MPU6050. Revise conexiones.");
#endif
    // Si falla, nos quedamos aquí bloqueados
    while (true) {
      delay(1000);
    }
  }

#if DEBUG_SERIE
  Serial.println("MPU6050 iniciado correctamente.");
  Serial.println("Calibrando...");
#endif

  // Calibramos con 500 muestras (unos pocos segundos)
  calibrarMPU(500);

  // Indicamos que el filtro se inicializará en la primera lectura real
  filtrosInicializados = false;

  // Inicializamos los motores (pines y PWM)
  inicializarMotores();

#if DEBUG_SERIE
  Serial.println("Motores inicializados. Listo para recibir comando VEL y enviar datos MPU.");
#endif
}


//--------------------------------------------------------
// 11) LOOP PRINCIPAL
//--------------------------------------------------------
//
// Aquí se ejecuta una y otra vez:
//  - Actualizamos y enviamos datos del MPU (cada 100 ms).
//  - Revisamos si llegó algún comando por Serial para los motores.
//
void loop()
{
  // Lectura, filtrado y envío del MPU6050
  actualizarYEnviarMPU();

  // Lectura de comandos de velocidad desde el PC a MATLAB
  leerYProcesarComandosSerial();
}
