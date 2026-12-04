// Definición de pines de salida digital y PWM
int pwmPin = 3;             // Pin PWM 
int motorEnablePin = 4;     // Pin digital que controla el encendido/apagado del motor

// Variables para almacenar el estado de las salidas
int pwmValue = 0;                 // Valor del PWM (0-255)
int motorState = LOW;             // Estado del motor (encendido o apagado)

void setup() {
  Serial.begin(9600);            

  // Configurar los pines como salidas
  pinMode(pwmPin, OUTPUT);
  pinMode(motorEnablePin, OUTPUT);

  // Inicializar las salidas en bajo
  analogWrite(pwmPin, 0);         // Iniciar PWM en 0
  digitalWrite(motorEnablePin, LOW);  // Motor apagado
}

void loop() {
  // Verificar si hay al menos 2 bytes disponibles
  if (Serial.available() >= 2) {
    // Leer los dos bytes enviados desde MATLAB
    int command = Serial.read();  // Primer byte indica el comando (1 para PWM, 2 para encender/apagar motor)
    uint8_t value = Serial.read();    // Segundo byte es el valor (PWM o estado del motor)

    // Procesar el comando
    if (command == 1) {
      // Comando 1: Control de PWM
      pwmValue = value;  // Actualizar el valor de PWM
      if (motorState == HIGH) {
        analogWrite(pwmPin, pwmValue);  // Solo ajustar el PWM si el motor está encendido
      }
    } 
    else if (command == 2) {
      // Comando 2: Encender o apagar el motor
      motorState = value;  // Actualizar el estado del motor
      digitalWrite(motorEnablePin, motorState);  // Cambiar el estado del pin que controla el motor

      if (motorState == LOW) {
        // Si se apaga el motor, poner el PWM en 0 
        analogWrite(pwmPin, 0);
      } else {
        // Si se enciende el motor, aplica el valor actual de PWM
        analogWrite(pwmPin, pwmValue);
      }
    }
  }
}
