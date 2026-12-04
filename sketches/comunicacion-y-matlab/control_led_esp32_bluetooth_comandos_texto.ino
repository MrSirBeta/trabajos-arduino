#include "BluetoothSerial.h"
BluetoothSerial Serial_BT;
const int Output_Pin=33; //GPIO DEL esp32

void setup()
{
  Serial.begin(115200);
  Serial_BT.begin("TARS_0: esp32");
  pinMode(Output_Pin,OUTPUT);
  digitalWrite(Output_Pin,LOW);

}
void loop()
{
  if(Serial_BT.available())
  {
    String Comando_Input=Serial_BT.readStringUntil('\n');
    Comando_Input.trim(); //esto limpia los espacios y/o saltos de linea
    if(Comando_Input=="Activar_Output")
    {
      digitalWrite(Output_Pin,HIGH);
      Serial_BT.println("Led Activado");

    }
    else if(Comando_Input=="Desactivar_Output")
    {
      digitalWrite(Output_Pin,LOW);
      Serial_BT.println("Led Desactivado");

    }
  }
}
