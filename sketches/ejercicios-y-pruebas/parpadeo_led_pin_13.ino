void setup() {
  pinMode(13,OUTPUT);   // pin 13 como salida 

}
void loop(){
  digitalWrite(13,HIGH);
  delay(2000);
  digitalWrite(13,LOW);
  delay(2000);
}
