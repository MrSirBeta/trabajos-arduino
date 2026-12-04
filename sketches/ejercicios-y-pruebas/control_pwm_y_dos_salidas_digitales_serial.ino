// Definir los pines para las salidas digitales y PWM
const int pwmPin = 9;    // Pin para control PWM (ejemplo: LED o servomotor)
const int digitalPin1 = 2;  // Salida digital 1
const int digitalPin2 = 3;  // Salida digital 2

// Variables para almacenar el estado de las salidas digitales
int pwmValue = 128;     // Valor inicial de PWM
bool digitalState1 = LOW;  // Estado inicial de la salida digital 1
bool digitalState2 = LOW;  // Estado inicial de la salida digital 2

void setup() {
  // Configurar los pines como salidas
  pinMode(pwmPin, OUTPUT);
  pinMode(digitalPin1, OUTPUT);
  pinMode(digitalPin2, OUTPUT);
  
  // Inicializar la comunicación serial
  Serial.begin(9600);
}

void loop() {
  // Comprobar si hay datos disponibles en el puerto serial
  if (Serial.available() > 0) {
    // Leer el comando recibido desde MATLAB
    int command = Serial.read();  // Leer el primer byte, que es el comando
    
    // Leer el valor asociado al comando
    if (Serial.available() > 0) {
      int value = Serial.read();  // Leer el segundo byte, que es el valor

      switch (command) {
        // Control de PWM
        case 1:
          pwmValue = value;
          analogWrite(pwmPin, pwmValue);
          break;

        // Control de la salida digital 1
        case 2:
          digitalState1 = value;
          digitalWrite(digitalPin1, digitalState1);
          break;

        // Control de la salida digital 2
        case 3:
          digitalState2 = value;
          digitalWrite(digitalPin2, digitalState2);
          break;

        default:
          // Comando no reconocido
          break;
      }
    }
  }
}
