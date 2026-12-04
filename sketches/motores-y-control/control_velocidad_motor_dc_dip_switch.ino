int Data_Bits[4];
const int Pin_Data[4] = {5, 4, 3, 2};
const int Pin_Leds[4] = {8, 7, 6, 12};
const int MotorPin = 11;
const int MotorOn = 9;

int VelocidadActual = 0; 
int VelocidadNueva = 0; 
int PinesActuales = 0;

void setup() {
  for (int i = 0; i < 4; i++) {
    pinMode(Pin_Leds[i], OUTPUT);
    pinMode(Pin_Data[i], INPUT);
  }
  pinMode(MotorPin, OUTPUT);
  pinMode(MotorOn, OUTPUT);
}

void loop() {
  int PinesNuevos = 0;
  
  // Leer los valores de los pines de datos y activar los LEDs correspondientes
  for (int f = 0; f < 4; f++) {
    Data_Bits[f] = digitalRead(Pin_Data[f]);
    if (Data_Bits[f] == HIGH) {
      PinesNuevos++;
    }
    digitalWrite(Pin_Leds[f], Data_Bits[f]);
  }

  VelocidadNueva = PinesNuevos * (255/4);

  // Verificar si el número de pines HIGH ha cambiado
  if (PinesNuevos != PinesActuales) {

    if (VelocidadActual < VelocidadNueva) {
      for (int i = VelocidadActual; i <= VelocidadNueva; i++) {
        analogWrite(MotorPin, i);
        digitalWrite(MotorOn,HIGH); 
        delay(10);
      }
    } else if (VelocidadActual > VelocidadNueva) {
      for (int i = VelocidadActual; i >= VelocidadNueva; i--) {
        analogWrite(MotorPin, i);
        digitalWrite(MotorOn,HIGH); 
        delay(10);
      }
    }

    // Actualizar el último número de pines HIGH
    PinesActuales = PinesNuevos;
    VelocidadActual = VelocidadNueva;
  }

  delay(10);
}
