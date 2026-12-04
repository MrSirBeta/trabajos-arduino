#include <LiquidCrystal_I2C.h>
#include <Wire.h>
//Crear el objeto lcd  dirección  0x27 y 16 columnas x 2 filas
LiquidCrystal_I2C lcd(0x27,16,2);

void setup()
{
  lcd.init(); //Inicis LCD
  lcd.backlight();  // Print a message to the LCD.
  Serial.begin(9600);
  lcd.clear(); //Limpia pantalla
  lcd.setCursor(0,0); //Inicia en la primera fila y primer columna
  lcd.print("Esperando Texto"); //Imprime

}

void loop()
{
  //verificamos si hay datos recibidos desde Matlab
  if(Serial.available()>0)
  {
    lcd.clear(); //limpia la pantalla antes de mostrar la nueva linea
    
    //lee la linea recibida
    String receivedText=Serial.readStringUntil('\n'); //Leer cadena hasta que haya cambio de fila
    int Chars_Totales=receivedText.length(); //Lee la cantidad de elemento de la fila

    //imprimir las linea recibida en el LCD, activando el desplazamiento 
    if(Chars_Totales<=16)
    {
      // si la linea es corta, imprimirla en la primera fila
      lcd.setCursor(0,0); //Posiciona el texto a imprimir en la primera fila y columna
      lcd.print(receivedText); //Imprime el texto
      
    }
    else
    {
      //si la linea es larga, dividir en dos partes para imprimirlas en las dos lineas del LCD
      String Line_1=receivedText.substring(0,16); //Crea una cadena de 16 elementos (la mitad)
      String Line_2=receivedText.substring(16,Chars_Totales); //Crea una cadena con los elementos restantes
      lcd.print(Line_1); //Imprime primera cadena
      lcd.print(0,1); //Posiciona impresion en la primera columna y segunda fila
      lcd.print(Line_2); //Imprime segunda cadena en la posicion anterior

    }
    //Tiempo para leer la linea antes de pasar a la siguiente 
    delay(2000);




  }
}
