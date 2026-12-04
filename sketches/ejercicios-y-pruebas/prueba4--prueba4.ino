// Pines para el motor conectado al L298N
const int enablePin = 22;   // PWM para velocidad (ENA)
const int in1 = 2;          // Dirección 1 (IN1)
const int in2 = 4;          // Dirección 2 (IN2)

// Parámetros PWM ESP32
const int PWMFreq = 1000;       // Frecuencia PWM 1kHz
const int PWMChannel = 0;       // Canal PWM (0-15)
const int PWMResolution = 8;    // Resolución PWM (8 bits)

void setup() {
  Serial.begin(115200);
  Serial.println("Iniciando control motor con comandos w,s,f");

  // Configurar pines de dirección como salida
  pinMode(in1, OUTPUT);
  pinMode(in2, OUTPUT);

  // Configurar PWM para enablePin
  ledcSetup(PWMChannel, PWMFreq, PWMResolution);
  ledcAttachPin(enablePin, PWMChannel);

  // Motor detenido inicialmente
  detenerMotor();
}

void loop() {
  if (Serial.available()) {
    char cmd = Serial.read();

    switch (cmd) {
      case 'w':  // Adelante
        avanzarMotor();
        Serial.println("Motor adelante");
        break;

      case 's':  // Atrás
        retrocederMotor();
        Serial.println("Motor atras");
        break;

      case 'f':  // Frenar/parar
        detenerMotor();
        Serial.println("Motor detenido");
        break;

      default:
        Serial.print("Comando desconocido: ");
        Serial.println(cmd);
        break;
    }
  }
}

void avanzarMotor() {
  digitalWrite(in1, HIGH);
  digitalWrite(in2, LOW);
  ledcWrite(PWMChannel, 200);  // Ajusta velocidad (0-255)
}

void retrocederMotor() {
  digitalWrite(in1, LOW);
  digitalWrite(in2, HIGH);
  ledcWrite(PWMChannel, 200);
}

void detenerMotor() {
  digitalWrite(in1, LOW);
  digitalWrite(in2, LOW);
  ledcWrite(PWMChannel, 0);
}
