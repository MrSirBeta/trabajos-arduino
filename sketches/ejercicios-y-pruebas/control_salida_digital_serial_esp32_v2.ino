int Pin_Out=23;//GPIO ESP32
void setup()
{
  serial.begin(9600);
  pinMode(Pin_Out,OUTPUT);

}
void loop()
{
  if(serial.available()>0)
  {
    char Command=serial.read();//leer el comando enviado desde matlab
    if(Command=='1')
  {
    digitalWrite(Pin_Out,HIGH);//Activar Pin_Out
  }
  else if(Command=='0')
  {
    digitalWrite(Pin_Out,LOW);//Desactivar Pin_Out
  }
  }
}
