char Entrada; 
char Decision; 
unsigned long tiempoInicio;

int Outs_Pins[3] = {11,10,9};
double PWM; 
int Pin_Out = 0; 
int Percentage_Speed; 
char Input_Instruction; 
char Stop = 'S'; 
char Stop_Instruction = 'S'; 
char Forward_Instruction = 'F'; 
char Back_Instruction = 'B'; 

int Data_Bits[4];
const int Pin_Data[4] = {5, 4, 3, 2};
const int Pin_Leds[4] = {8, 7, 6, 12};
int VelocidadActual = 0; 
int VelocidadNueva = 0; 
int PinesActuales = 0;

void setup() 
{ 
for(int i = 0; i < 3; i++) 
{ 
pinMode(Outs_Pins[i],OUTPUT); 
} 
Serial.begin(9600); 
  for (int i = 0; i < 4; i++) {
    pinMode(Pin_Leds[i], OUTPUT);
    pinMode(Pin_Data[i], INPUT);
  }
}

void loop() 
{

Serial.println("Escoja una opción"); 
Serial.println("Escriba L para encender el motor mediante el Monitor"); 
Serial.println("Escriba M para encender el motor mediante el Dip Switch"); 
while(Serial.available() == 0){}
Entrada = Serial.read();
tiempoInicio = millis(); 

while (Entrada == 'L')
{

if (millis() - tiempoInicio <= 30000)
{
Serial.println("Ingrese la instruccion de control:"); 
while(Serial.available() == 0){} 
Input_Instruction = Serial.read(); 
Serial.println(Input_Instruction); 
//Control de Giro hacia adelante 
if(Input_Instruction == Forward_Instruction && Stop == 'S') 
{ 
Serial.println("Ingrese el % del ciclo de trabajo:"); 
while(Serial.available() == 0){}
Percentage_Speed = Serial.parseInt(); 
Serial.println(Percentage_Speed); 
PWM = (Percentage_Speed*255.0)/100.0; 
for(int i = 0; i <= PWM; i++) 
{ 
analogWrite(Outs_Pins[0],i); 
analogWrite(Outs_Pins[1],LOW); 
digitalWrite(Outs_Pins[2],HIGH); 
Stop = ' '; 
Pin_Out = 0; 
delay(50); 
} 
} 
//Detencion del motor 
else if(Input_Instruction == Stop_Instruction) 
{
Stop = 'S'; 
for(int k = PWM; k >= 0; k--) 
{ 
analogWrite(Outs_Pins[Pin_Out],k); 
delay(50); 
} 
PWM = 0; 
} 
//Control de Giro hacia Atras 
if (Input_Instruction == Back_Instruction && Stop == 'S') 
{ 
Serial.println("Ingrese el % del Ciclo de Trabajo:"); 
while(Serial.available() == 0){}
Percentage_Speed = Serial.parseInt(); 
Serial.println(Percentage_Speed); 
PWM = (Percentage_Speed*255.0)/100.0; 
for(int j = 0; j <= PWM; j++) 
{ 
analogWrite(Outs_Pins[0],LOW); 
analogWrite(Outs_Pins[1],j); 
digitalWrite(Outs_Pins[2],HIGH); 
Stop = ' '; 
Pin_Out = 1; 
delay(50); 
} 
} 
}

else {
Serial.println("¿Quiere cambiar de opcion?");
while(Serial.available() == 0){} 
Decision = Serial.read(); 
Serial.println(Decision);
if (Decision=='Y')
{
Serial.println("Escoja una opción"); 
Serial.println("Escriba L para encender el motor mediante el Monitor"); 
Serial.println("Escriba M para encender el motor mediante el Dip Switch"); 
while(Serial.available() == 0){}
Entrada = Serial.read();
tiempoInicio = millis(); 
}
else {
  tiempoInicio = millis(); 
}
}

}


PinesActuales = 0; 
VelocidadActual = 0; 

while (Entrada == 'M')

{

if (millis() - tiempoInicio <= 30000)
{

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
        analogWrite(Outs_Pins[0], i);
        digitalWrite(Outs_Pins[2],HIGH); 
        delay(30);
      }
    } else if (VelocidadActual > VelocidadNueva) {
      for (int i = VelocidadActual; i >= VelocidadNueva; i--) {
        analogWrite(Outs_Pins[0], i);
        digitalWrite(Outs_Pins[2],HIGH); 
        delay(30);
      }
    }

    // Actualizar el último número de pines HIGH
    PinesActuales = PinesNuevos;
    VelocidadActual = VelocidadNueva;
  }

  delay(10);
}

else {
Serial.println("¿Quiere cambiar de opcion?");
while(Serial.available() == 0){} 
Decision = Serial.read(); 
Serial.println(Decision);
if (Decision=='Y')
{
  Entrada='L';
  analogWrite(Outs_Pins[0], 0);
  for (int f = 0; f < 4; f++) {  
    digitalWrite(Pin_Leds[f],LOW);
  }
}
else {
  tiempoInicio = millis(); 
}
}
}


}
