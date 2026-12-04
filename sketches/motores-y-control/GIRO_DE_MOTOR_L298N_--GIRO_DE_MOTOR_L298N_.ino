// C++ code 
//Pines 10 y 11, entradas de control de giro 
//Pin 9, Enable (habilitador) del Motor 
int Outs_Pins[3] = {11,10,9};
double PWM; 
int Pin_Out = 0; 
int Percentage_Speed; 
char Input_Instruction; 
char Stop = 'S'; 
char Stop_Instruction = 'S'; 
char Forward_Instruction = 'F'; 
char Back_Instruction = 'B'; 
void setup() 
{ 
for(int i = 0; i < 3; i++) 
{ 
pinMode(Outs_Pins[i],OUTPUT); 
} 
Serial.begin(9600); 
} 
void loop() 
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
delay(100); 
} 
} 
//Detencion del motor 
else if(Input_Instruction == Stop_Instruction) 
{
Stop = 'S'; 
for(int k = PWM; k >= 0; k--) 
{ 
analogWrite(Outs_Pins[Pin_Out],k); 
delay(100); 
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
delay(100); 
} 
} 
}
