//Control de Giro y Velocidad del un Motor DC
//Pin 9 y 10, Giro Adelante y Atras
//Pin 11 habilitador para la velocidad del motor
const int Output_Array[3] = {9,10,11}; 
char Command;
int Speed = 0;

void setup()
{
  Serial.begin(9600);
  for(int i = 0; i < 3; i++)
  {
    pinMode(Output_Array[i],OUTPUT);
  }
  //Inicializamos el Motor apagado
  for(int j = 0; j < 2; j++)
  {
    digitalWrite(Output_Array[j],LOW);
  }
  digitalWrite(Output_Array[2],0); //Velocidad en 0
}

void loop()//loop es un ciclo como while
{
  if(Serial.available() > 0)
  {
   Command = Serial.read();
   switch(Command)
   {
    case 'F':
    //Leer el valor de velocidad enviado por Matlab
    while(Serial.available() == 0){}//Espera el valor de velocidad
    Speed = Serial.parseInt();//Se carga la velocidad
//Motor activado hacia adelante con la velocidad especificada
    digitalWrite(Output_Array[0],HIGH);
    digitalWrite(Output_Array[1],LOW);
    analogWrite(Output_Array[2],Speed);
    break;
   case 'B':
    //Leer el valor de velocidad enviado por Matlab
    while(Serial.available() == 0){}//Espera el valor de velocidad
    Speed = Serial.parseInt();//Se carga la velocidad
    //Motor activado hacia atras con la velocidad especificada
    digitalWrite(Output_Array[0],LOW);
    digitalWrite(Output_Array[1],HIGH);
    analogWrite(Output_Array[2],Speed);
    break;

   case 'S':
    //Detener el Motor
    for(int k = Speed; k >= 0; k=k-5)
    {
      analogWrite(Output_Array[2],k);
      delay(100);
    }

    digitalWrite(Output_Array[0],LOW);
    digitalWrite(Output_Array[1],LOW);
    analogWrite(Output_Array[2],0); 
    Speed=0;
    break;
    default:
    serial.println("comando no valido. ");
    break;

   }
  }
}
