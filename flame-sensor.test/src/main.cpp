#include <Arduino.h>
#include <wpi-32u4-lib.h>

const int FLAME_PIN = A11;  // connect flame sensor to pin A11


void setup() 
{
  Serial.begin(115200);
  pinMode(FLAME_PIN, INPUT);
}

void loop()
{

  int flameSignal = analogRead(FLAME_PIN);
  Serial.println((String)"flame sensor reading: " + flameSignal);
  delay(50);
}