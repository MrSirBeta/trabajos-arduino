#include <ESP32Servo.h>
Servo myservo;
const int Servo = 14;
const int pinPot = 34;
const float alpha = 0.15;
const float L = 10;  // longitud del brazo (cm o m, según tu escala)
float anguloFiltrado = 0.0;


unsigned long tiempoEstable = 0;
float anguloPrevio = 0.0;
const unsigned long tiempoEspera = 3000; // 3 segundos
const float umbral = 0.01;  // variación mínima para considerar que se movió (radianes)

bool puntoEnviado = false;

void setup() {
  Serial.begin(115200);
  myservo.attach(Servo);
  analogSetAttenuation(ADC_11db);
}

void loop() {
  int lecturaADC = analogRead(pinPot);
  float angulo = (((float)lecturaADC / 4095.0) * (PI) - PI)*(-1);
  anguloFiltrado = alpha * angulo + (1.0 - alpha) * anguloFiltrado;
  //int anguloFiltrado2 = map(lecturaADC,0,4095,0,180);
  float anguloFiltrado2 = angulo*(180/PI);
  int angulo_entero = round(anguloFiltrado2);
  
  myservo.write(angulo_entero);
  Serial.println(angulo_entero);
  delay(15);


  // Verificar si el ángulo está estable
  if (fabs(anguloFiltrado - anguloPrevio) < umbral) {
    if (millis() - tiempoEstable > tiempoEspera && !puntoEnviado) {
      float x = L * cos(anguloFiltrado);
      float y = L * sin(anguloFiltrado);

      Serial.print(x, 4);
      Serial.print(",");
      Serial.println(y, 4);

      puntoEnviado = true; // ya enviamos un punto
    }
  } else {
    tiempoEstable = millis(); // se movió el potenciómetro, reinicia el conteo
    puntoEnviado = false;
  }

  anguloPrevio = anguloFiltrado;
  delay(20);
}
