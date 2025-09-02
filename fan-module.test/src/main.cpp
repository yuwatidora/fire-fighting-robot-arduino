#include <Arduino.h>
#include <wpi-32u4-lib.h>

const int FAN_PIN = 20;     // fan module pin INB is connected to Romi board pin 20
const int FAN_SPEED = 255;  // fan speed can be between 0 to 255
const int FLAME_PIN = A11;  // connect flame sensor to pin A11

Romi32U4ButtonA buttonA;
enum ROBOT_STATE{ROBOT_IDLE, ROBOT_ACTIVE};

// initializes robot state
ROBOT_STATE robotState = ROBOT_IDLE;

void setup() 
{
  Serial.begin(115200);
  pinMode(FAN_PIN, OUTPUT);
  pinMode(FLAME_PIN, INPUT);
}

void loop()
{
  // goes into the if condition when button A is pressed
  if(buttonA.getSingleDebouncedPress()) {
    // the fan will toggle between on and off, when 
    switch (robotState) {
      case ROBOT_IDLE:
        analogWrite(FAN_PIN, FAN_SPEED);
        Serial.println("Fan is turned on.");
        robotState = ROBOT_ACTIVE;
        break;

      case ROBOT_ACTIVE:
        analogWrite(FAN_PIN, 0);
        Serial.println("Fan is turned off.");
        robotState = ROBOT_IDLE;
        break;
    }
  }

  int flameSignal = analogRead(FLAME_PIN);
  Serial.println((String)"flame sensor reading: "+flameSignal);
  delay(50);
}