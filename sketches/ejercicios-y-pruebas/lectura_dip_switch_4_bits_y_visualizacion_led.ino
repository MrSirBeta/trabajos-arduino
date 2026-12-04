// C++ code
//
int Data_Bits[4];
const int Pin_Data[4] = {9,8,7,6};
const int Pin_Leds[4] = {2,3,4,5};
const int Push_Button = 10;
int State_Button = 0;

void setup()
{
 for (int i = 0; i < 4; i ++)
 {
 pinMode(Pin_Leds[i], OUTPUT);
 pinMode(Pin_Data[i],INPUT);
 }
pinMode(Push_Button, INPUT);
}
void loop()
{
State_Button = digitalRead(Push_Button);
if (State_Button == HIGH)
{
 for (int f = 0; f < 4; f++)
 {
 Data_Bits[f] = digitalRead(Pin_Data[f]);
 }
 for (int j = 0; j < 4; j++)
 {
 digitalWrite(Pin_Leds[j],Data_Bits[j]);
 }
}
else
{
 for (int h = 0; h < 4; h++)
 {
 digitalWrite(Pin_Leds[h],LOW);
 }
}
}
