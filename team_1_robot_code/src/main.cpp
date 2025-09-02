/*
* Final Project: Fire Fighting Robot
*/
#include <Arduino.h>
#include <wpi-32u4-lib.h>
#include <IRdecoder.h>
#include <ir_codes.h>
#include <Rangefinder.h>
#include <Rangefinder2.h>
#include <Chassis.h>
// include this header file to use the servo library
#include <servo32u4.h>

Servo32U4 servo;

// Declare variables to hold the limits for the servo
// TODO: You could fine tune these to find the numbers that
//       correspond to the servo pointing exactly down/up
#define SERVO_DOWN 1000
#define SERVO_UP 2000

// Sets up the IR receiver/decoder object
const uint8_t IR_DETECTOR_PIN = 1;
IRDecoder decoder(IR_DETECTOR_PIN);
Rangefinder rangefinder(11, 4); // create instance of sonar echo pin 11, trigger pin 4
Rangefinder2 rangefinder2(3,2);

// Sets up Flame Sensor Pin
const int FLAME_PIN = A11;  // connect flame sensor to pin A11

// sets up the fan pins
const int FAN_PIN = 20;     // fan module pin INB is connected to Romi board pin 20
const int FAN_SPEED = 255;  // fan speed can be between 0 to 255


Chassis chassis(7.2, 1440, 14.9); // Declares a chassis object with nominal dimensions
const int LED_PIN_EX1 = 12;
const int LED_PIN_EX2 = 18; // shown as pin A0 on the Romi board
float baseSpeed = 8; // Defines the speed of the robot
float frontDistance = -1; // Records the rangefinder frontDistance from obstacles (in cm)
float distance2 = -1;
float warnDistance = 15; // The warning distance (could be adjusted)
float dangDistance = 1; // The danger distance (could be adjusted)
int intersectionCount = 0;
// boolean isGoingToHouseFromDept = false;
// boolean isGoingToHospitalFromHouse = false;
// boolean isGoingToHouseFromHospital = false;

boolean isRobotWait = false;


boolean flame_found = false;

//count turns
int countTurns = 0;


void setLED(int pin, bool value)
{
  Serial.println("setLED()");
  digitalWrite(pin, value);
}
void readSonar(){ //read ultrasonic range sensor
  frontDistance = rangefinder.getDistance(); //distance in cm
  distance2 = rangefinder2.getDistance();
}


enum ROBOT_STATE {ROBOT_IDLE, ROBOT_AVOID, ROBOT_WALL_FOLLOWING,
ROBOT_HOUSE, FLAME_FOUND, ROBOT_RESCUE, ROBOT_HOSPITAL, ROBOT_DELIVER, ROBOT_WAIT, ROBOT_HOSPITAL_HOUSE, ROBOT_TO_HOUSE_FROM_GATE, ROBOT_LINING, ROBOT_TEST};
ROBOT_STATE robotState = ROBOT_IDLE;


// idle() stops the motors
void idle(void)
{
  Serial.println("idle()");
  setLED(LED_PIN_EX1, LOW);
  setLED(LED_PIN_EX2, LOW);
  chassis.idle();
  //set state to idle
  robotState = ROBOT_IDLE;
  Serial.println("/idle()");
}
/*
* This is the standard setup function that is called when the board is rebooted
* It is used to initialize anything that needs to be done once.
*/
void setup()
{
  // This will initialize the Serial at a baud rate of 115200 for prints
  // Be sure to set your Serial Monitor appropriately
  Serial.begin(115200);
  chassis.init();
  // TODO2: Adjust the values as you found fit in Lab02
  chassis.setMotorPIDcoeffs(5, 0.5);
  pinMode(LED_PIN_EX1, OUTPUT);
  pinMode(LED_PIN_EX2, OUTPUT);
  idle(); // make sure the robot is stopped upon startup
  decoder.init(); // Initializes the IR decoder
  rangefinder.init(); // Initializes the rangefinder
  rangefinder2.init();
  // setting up the flame pin
  pinMode(FLAME_PIN, INPUT);

  // setting up the fan pin
  pinMode(FAN_PIN, OUTPUT);

  // setting up the servo
  // Call attach() to set up the servo
  servo.attach();
  servo.setMinMaxMicroseconds(SERVO_DOWN, SERVO_UP);
  Serial.println("/setup()");
}

/*
* function to check if flame is found
*/
void check(void){
  int flame = analogRead(FLAME_PIN);
  // adjust the number based on experiment

  // print out the flame value
 // Serial.println((String)"flame sensor reading: "+ flame);
  delay(50);

  if(flame < 100){
    flame_found = true;
  }
  else{
    flame_found = false;
    //Serial.println(flame_found);
    
  }
  //return flame_found;
}



// (1) the process stays in the while loop repeatedly if the motion is NOT
//completed
// or if the rangefinder readings are further than the warnDistance
// (2) if the rangefinder readings < the warnDistance, change the robot state
// ROBOT_AVOID and exit the while loop
// hint: you would want to call readSonar();

// we have to decide if we are using this fucntion or not
void waitUntilDoneOrBlocked()
{
    bool completed = chassis.checkMotionComplete();
    while(!completed)
    {
      completed = chassis.checkMotionComplete();
      check();
      if(flame_found){
        completed = true;
        robotState = FLAME_FOUND;
      }
    }
}
// TODO6: Call waitUntilDoneOrBlocked after driveFor
void driveUntilBlocked(float dist, float speed) // A helper function to drive a set
//distance
{
  Serial.println("drive()");
  chassis.driveFor(dist,speed);
  waitUntilDoneOrBlocked();
}
// TODO7: Call waitUntilDoneOrBlocked after turnFor
void turnUntilBlocked(float ang, float speed) // A helper function to turn a set angle
{
  Serial.println("turning");
  chassis.turnFor(ang,speed);
  waitUntilDoneOrBlocked();
}

void handleIntersection(void)
{
  Serial.println("Intersection!");
  
  // TODO, Section IV.4 step4: add a line to drive forward to center the robot
  // chassis.driveFor(8,10);
  //robotState = ROBOT_DRIVE_FOR;
  if(!isRobotWait){
      intersectionCount++;
      Serial.println(intersectionCount);
      idle();
      delay(1000);
      if(intersectionCount == 1 || intersectionCount == 2){
        robotState = ROBOT_HOUSE;
      }
      if(intersectionCount >= 3 && intersectionCount <= 5){
        robotState = ROBOT_HOSPITAL_HOUSE;
      }
      if(intersectionCount == 6){
        robotState = ROBOT_DELIVER;
      }
      if(intersectionCount > 6 && intersectionCount <=9){
        robotState = ROBOT_HOSPITAL;
      }
  }
  else{
    robotState = ROBOT_WAIT;
  }

}

void handleLineFollowing(float baseSpeed)
{
  // TODO, Section IV.3 step5: Add line following control
  int16_t leftADC = analogRead(LEFT_LINE_SENSE);
  int16_t rightADC = analogRead(RIGHT_LINE_SENSE);
  int diff = rightADC - leftADC;
  Serial.println("leftADC: " + String(leftADC));
  Serial.println("rightADC: " + String(rightADC));
  float turnEffort = diff*0.1;
  chassis.setTwist(baseSpeed,turnEffort);
  if(leftADC < 300 && rightADC < 300){

    handleIntersection();

  }
}

void insideHouse(void){
    driveUntilBlocked(4, 10);
    turnUntilBlocked(-89,35);
    driveUntilBlocked(60, 9);
    check();
    boolean flame_check = flame_found;
    if(!flame_check){
      robotState = ROBOT_WAIT;
    }
}


/**
 * go to house, check for flame 
*/
void goingToHouseFromDept(void){
  Serial.println("goingToHouseFromDept()");
  if(intersectionCount == 0){
    driveUntilBlocked(33, 20);
    turnUntilBlocked(88,25);
    driveUntilBlocked(42,20);
    turnUntilBlocked(88,25);
    driveUntilBlocked(5,20);
    Serial.println("calling line following robotState");
    robotState = ROBOT_LINING;
  }
  if(intersectionCount == 1){
    driveUntilBlocked(8, 10);
    delay(1000);
    turnUntilBlocked(-92, 25);
    robotState = ROBOT_LINING;
  }
  if(intersectionCount == 2){
    insideHouse();
  }
}


/**
 * Run the fan and call new check flame
*/
void runFan(void){
  check();
  while(flame_found){
    idle();
    driveUntilBlocked(6, 20);
    Serial.println("run fan");
    analogWrite(FAN_PIN, FAN_SPEED);
    delay(4000);
    check();
    //idle();
  }
  analogWrite(FAN_PIN, 0);
  delay(2000);
  robotState = ROBOT_RESCUE;
}
/**
 * robot wait at gate [go to gate, stay idle, wait for boolean to turn true(boolean will ) ]
*/
void gate(void){


    // idle();
    if(!isRobotWait){
      driveUntilBlocked(-60, 15);
      turnUntilBlocked(89, 25);
      driveUntilBlocked(-10, 15);
      isRobotWait = true;
      robotState = ROBOT_LINING;
    }
    else{
      idle();
      delay(9000);
      Serial.println("finish waiting");
      isRobotWait = false;
      robotState = ROBOT_TO_HOUSE_FROM_GATE;
    }
}

/*
* Rescue people 
*/
void rescue(void){
  // does all the rescue stuff
  // we can use the servo to pick up the victim
  // it's now going up and down
  // but we have to hardcode the rescue area code
  readSonar();
  Serial.println(frontDistance);
  driveUntilBlocked(16, 20);
  turnUntilBlocked(-90, 25);
  servo.writeMicroseconds(SERVO_UP);
  delay(2000);
  driveUntilBlocked(16, 20);
  //servo.writeMicroseconds(SERVO_UP);
  delay(2000);
  servo.writeMicroseconds(SERVO_DOWN);
  delay(2000);
  driveUntilBlocked(-24,20);
  turnUntilBlocked(-88, 25);
  //check if rescue was successful
  Serial.println(frontDistance);

  driveUntilBlocked(61, 20);
  turnUntilBlocked(90, 25);
  driveUntilBlocked(5, 15);
  idle();
  robotState = ROBOT_HOSPITAL_HOUSE;
}
/**
 * going to hospital from house
*/
void goingToHospitalFromHouse(void){

  robotState = ROBOT_LINING;

  if(intersectionCount == 3){
    driveUntilBlocked(3, 10);
    robotState = ROBOT_LINING;
    
  }
  else if(intersectionCount == 4 || intersectionCount == 5){

    driveUntilBlocked(8, 20);
    turnUntilBlocked(-90, 25);
    robotState = ROBOT_LINING;
   

  }
  else if(intersectionCount == 6){
    
    robotState = ROBOT_DELIVER;
  }
  

}
/**
 * put people in hosiptal
*/
void deliverPatients(void){
  //move forward
  driveUntilBlocked(5, 20);
  //servo down
  servo.writeMicroseconds(SERVO_UP);
  delay(2000);
  // back up
  
  //turn 180
  turnUntilBlocked(180, 25);
  //drive forward
  driveUntilBlocked(22, 20);

  //turn
  turnUntilBlocked(90, 25);
  //drive forward minimal
  //idle();
  robotState = ROBOT_HOSPITAL;
}
/**
 * go back to house from hospital
*/
void goingToHouseFromHospital(void){

  robotState = ROBOT_LINING;
  if(intersectionCount == 7){
    driveUntilBlocked(8, 10);
    turnUntilBlocked(90, 25);

    robotState = ROBOT_LINING;

  }
  if(intersectionCount == 8){
    driveUntilBlocked(4, 20);
    robotState = ROBOT_LINING;
  }
  if(intersectionCount == 9){
    intersectionCount = 2;
    insideHouse();
  }
}


void goingToHouseFromGate(void){
  insideHouse();
}


void handleMotionComplete(void)
{
  idle();
}
// Handles a key press on the IR remote
void handleKeyPress(int16_t keyPress)
{
    Serial.println("Key: " + String(keyPress));
    if(keyPress == ENTER_SAVE)
    {idle();} // Set up the emergency stop button
    switch(robotState)
    {
      case ROBOT_IDLE:
        // TODO9: If NUM_1 is pressed, change robot state to ROBOT_WANDER
        if(keyPress == NUM_2){
          robotState = ROBOT_HOUSE;
        }
        break;
      default:
      break;
    }
}

/*
* The main loop for the program. The loop function is repeatedly called
* after setup() is complete.
*/
void loop()
{
  // Checks for a key press on the remote
  int16_t keyPress = decoder.getKeyCode();
  if(keyPress >= 0) handleKeyPress(keyPress);
  // A basic state machine
  switch(robotState)
  {
  case ROBOT_HOUSE:
   goingToHouseFromDept();
    //handleLineFollowing(15);
    //check();
    //runFan();
    //rescue();
    break;
  case ROBOT_LINING:
   
    handleLineFollowing(17);
    break;
  case FLAME_FOUND:
    runFan();
    break;
  case ROBOT_WAIT:
    gate();
    break;
  case ROBOT_TO_HOUSE_FROM_GATE:
    goingToHouseFromGate();
    break;
  case ROBOT_RESCUE:
    rescue();
    break;
  case ROBOT_HOSPITAL_HOUSE:
    goingToHospitalFromHouse();
    
    break;
  case ROBOT_DELIVER:
    deliverPatients();
    break;
  case ROBOT_HOSPITAL: //go from hospital to house
    goingToHouseFromHospital();
    break;
  case ROBOT_TEST:

    driveUntilBlocked(60, 10);
    turnUntilBlocked(88, 20);
    turnUntilBlocked(88, 20);
    driveUntilBlocked(60, 10);
    turnUntilBlocked(88, 20);
    turnUntilBlocked(88, 20);

    break;

  default:
    break;
  }
}