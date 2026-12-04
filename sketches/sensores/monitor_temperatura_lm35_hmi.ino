// Pin de conexion analógo LM35
const int Sensor_LM35=A0;

float Temperatura=0; // Variable de almacenamiento de temperatura en °C

void setup(){ 
  Serial.begin(9600);
}

void loop()
{
  int Lectura_Analoga=analogRead(Sensor_LM35);
  // Realizamos la conversion a grados celsius
  Temperatura=(Lectura_Analoga*5.0*100.0)/1024.0;
  // Transmision del dato de temperatura por el puerto serial
  Serial.println(Temperaruta);
  delay(1000); leemos cada segundo
  
}
