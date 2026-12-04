// -------------------------------------------------------------
// Control de 2 motores paso a paso con ESP32 + ULN2003A
// Autor: ChatGPT (GPT-5)
// -------------------------------------------------------------

// ------------------- Motor 1 --------------------
#define M1_IN1 19
#define M1_IN2 18
#define M1_IN3 23
#define M1_IN4 22

// ------------------- Motor 2 --------------------
#define M2_IN1 14
#define M2_IN2 13
#define M2_IN3 27
#define M2_IN4 26

// Secuencia de pasos para motor unipolar 28BYJ-48 (8 pasos para suavidad)
int secuencia[8][4] = {
  {1, 0, 0, 0},
  {1, 1, 0, 0},
  {0, 1, 0, 0},
  {0, 1, 1, 0},
  {0, 0, 1, 0},
  {0, 0, 1, 1},
  {0, 0, 0, 1},
  {1, 0, 0, 1}
};

int paso_actual_1 = 0;
int paso_actual_2 = 0;

// -------------------------------------------------------------
// CONFIGURACIÓN INICIAL
// -------------------------------------------------------------
void setup() {
  Serial.begin(115200);

  // Configurar pines como salida
  pinMode(M1_IN1, OUTPUT);
  pinMode(M1_IN2, OUTPUT);
  pinMode(M1_IN3, OUTPUT);
  pinMode(M1_IN4, OUTPUT);

  pinMode(M2_IN1, OUTPUT);
  pinMode(M2_IN2, OUTPUT);
  pinMode(M2_IN3, OUTPUT);
  pinMode(M2_IN4, OUTPUT);

  Serial.println("ESP32 listo. Control de motores paso a paso.");
}

// -------------------------------------------------------------
// FUNCIÓN: mover un motor un paso (sentido y número de motor)
// sentido = 1 (horario), -1 (antihorario)
// -------------------------------------------------------------
void pasoMotor(int motor, int sentido) {
  if (motor == 1) {
    paso_actual_1 += sentido;
    if (paso_actual_1 > 7) paso_actual_1 = 0;
    if (paso_actual_1 < 0) paso_actual_1 = 7;

    digitalWrite(M1_IN1, secuencia[paso_actual_1][0]);
    digitalWrite(M1_IN2, secuencia[paso_actual_1][1]);
    digitalWrite(M1_IN3, secuencia[paso_actual_1][2]);
    digitalWrite(M1_IN4, secuencia[paso_actual_1][3]);
  }
  else if (motor == 2) {
    paso_actual_2 += sentido;
    if (paso_actual_2 > 7) paso_actual_2 = 0;
    if (paso_actual_2 < 0) paso_actual_2 = 7;

    digitalWrite(M2_IN1, secuencia[paso_actual_2][0]);
    digitalWrite(M2_IN2, secuencia[paso_actual_2][1]);
    digitalWrite(M2_IN3, secuencia[paso_actual_2][2]);
    digitalWrite(M2_IN4, secuencia[paso_actual_2][3]);
  }
}

// -------------------------------------------------------------
// BUCLE PRINCIPAL: ejemplo de movimiento
// -------------------------------------------------------------
void loop() {
  // Motor 1 horario, Motor 2 antihorario
  for (int i = 0; i < 512; i++) {  // 512 pasos ~ 1 vuelta (28BYJ-48)
    pasoMotor(1, 1);
    pasoMotor(2, -1);
    delay(3);  // Ajusta la velocidad del giro
  }

  delay(500);

  // Ambos motores giran en sentido contrario
  for (int i = 0; i < 512; i++) {
    pasoMotor(1, -1);
    pasoMotor(2, 1);
    delay(3);
  }

  delay(500);
}
