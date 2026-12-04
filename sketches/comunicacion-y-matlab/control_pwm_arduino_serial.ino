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
  }
}
