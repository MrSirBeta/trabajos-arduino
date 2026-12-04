int Out_Pin=9;
void setup()
{
  Serial.begin(9600);
  pinMode(Out_Pin,OUTPUT);

}
void loop()
{
  if(Serial.available()>0)
  {
   int Signal_PWM=Serial.read();
    analogWrite(Out_Pin,Signal_PWM);

    char Command=serial.read();//leer el comando enviado desde matlab
  }
    if(Command=='1')
  {
    digitalWrite(Pin_Out,HIGH);//Activar Pin_Out
  }
  else if(Command=='0')
  {
    digitalWrite(Pin_Out,LOW);//Desactivar Pin_Out
  }
}






