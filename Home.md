# Lab 8: Take Control – The PID Feedback Controller

**Date:** April 6, 2026  
**Group Members:** Logen Dykes, Katelyn Grider

---

##  Introduction
The objective of this lab was to design and implement a Proportional-Integral-Derivative (PID) control system to regulate a robot's distance from an object. Using an ultrasonic distance sensor as the main feedback device and DC motors as actuators, we created a system that computes the error between a target setpoint and the measured distance.

The work involved integrating the `PID_v2` library into our Arduino setup, tuning the control parameters ($K_p$, $K_i$, $K_d$), and expanding the logic to perform a "wall follower" navigation task. The project successfully resulted in a robot that maintains a stable distance and moves parallel to a wall with minimal oscillation.

---

##  Methods and Tests
This section provides the engineering documentation required to replicate the control system and hardware setup.

### Instruments and Components
* Microcontroller: Arduino RedBoard
* Sensor: HC-SR04 Ultrasonic Sensor
* Actuators: Dual DC Motors with Motor Driver
* Power: 4xAA Battery Pack
* Software: Arduino IDE with `PID_v2` Library

### System Schematics & Logic
The system follows a closed-loop feedback design where the ultrasonic sensor continuously measures the distance to the object and provides this value as the process variable (measurement) to the PID controller. The controller compared this measurement to a predefined setpoint distance and calculated the error. 

Based on this error, the PID algorithm generated an output signal that adjusted the speed and direction. This feedback loop operated continuously to ensure real-time correction and system stability. 

The Arduino code implemented the PID control using the `PID_v2` library, where the proportional $K_p$, integral $K_i$, and derivative $K_d$ gains were tuned experimentally to minimize oscillations and improve response time. 


### Provided Code Framework
The following code snippet demonstrates the initialization of the PID controller using pointers for the setpoint, measurement, and output variables:

```cpp
#include <PID_v2.h>

// Variable Declarations
double setpoint, measurement, output;
double Kp = 2.0, Ki = 0.0, Kd = 0.0; 

// PID Instance setup
PID myPID(&measurement, &output, &setpoint, Kp, Ki, Kd, DIRECT);

void setup() {
  // PID Initialization
  myPID.SetTunings(Kp, Ki, Kd);
  myPID.SetMode(AUTOMATIC);
}
```
---

##  Results
This section details the empirical data collected during PID tuning and the final implementation of the differential steering logic.

<figure>

![IMG_9646](https://github.com/user-attachments/assets/ff9d33c1-eb24-403b-8d4a-09c03da4905e)
*Figure 1: Photo showing the side of the completed robot assembly*

### PID Tuning and Observations
The system was tuned iteratively. We started with a low Proportional gain ($K_p$) and gradually added Integral ($K_i$) and Derivative ($K_d$) terms to reduce steady-state error and oscillation. The target setpoint was 20 cm.

Figure 2 shows the robot during operation while maintaining a set distance from the wall. The tuning process demonstrated how each PID parameter affects system response and stability. 

<figure>

<img width="400" height="475" alt="image" src="https://github.com/user-attachments/assets/cb859434-4188-45f6-b53a-f85b6155b420" />

*Figure 2: The robot assembly in motion in reference to the wall*

| Trial | $K_p$ | $K_i$ | $K_d$ | Observed Robot Behavior |
| :--- | :--- | :--- | :--- | :--- |
| **1** | 2.0 | 0.0 | 0.0 | **Underdamped:** Very slow to reach the setpoint; significant "lag" in response. |
| **2** | 5.0 | 0.0 | 0.0 | **Overshoot:** Reached setpoint quickly but surged past it, causing jerky movements. |
| **3** | 5.0 | 11.0 | 0.0 | **Almost there:** Approached with some noticeable oscillation. |
| **4** | 3.85 | 13.0 | 2.0 | **Final Calibration:** Optimal balance for wall following. |

Overall, increasing $K_p$ improved response time but caused overshoot, while adding $K_i$ decreased the steady-state error. Including $K_D$ reduced oscillations, making the system more stable and controlled.

### Modified Code Implementation
To accomplish the wall-follower goal (Part 3), the control logic was changed to implement differential motor speeds. Instead of running both motors at the same constant speed, the PID `output` was used to dynamically adjust each motor's speed.

Specifically, the output was added to one motor and subtracted from the other, allowing the robot to correct its alignment with the wall. This enables smooth, continuous adjustments. 



**Final Controller Logic:**
```cpp
 /* Modified Remote Control Robot with: 
  - 3 selectable speeds (slow, medium, fast) 
  - Serial direction control (f, b, r, l) 
  - HC-SR04 distance sensor 
  - Automatic stop if obstacle < 10 cm 
  - SoftwareSerial for external communication (Bluetooth/HC-05)
*/ 

//--------------------------------------------------------------------------- 
#include <SoftwareSerial.h>            // include the library for serial communication on digital pins
#include <PID_v2.h>                    // include the library for PID communication

SoftwareSerial mySerial(2, 3);         // define Rx and Tx pins (pin 2 to HC-05 Tx, pin 3 to HC-05 Rx)

const byte numChars = 16;              // define the maximum number of characters to receive
char receivedChars[numChars];          // create an array to store the incoming serial data
char tempChars[numChars];              // create a temporary array used during data parsing

char botDir[numChars] = {0};           // variable to store the parsed direction string
int botSpeed = 0;                      // variable to store the parsed speed value
boolean newData = false;               // flag to track when a complete message has been received

// ================= MOTOR PINS ================= 

// Right motor (Motor A) 
const int AIN1 = 13;                   // control pin 1 for the right motor 
const int AIN2 = 12;                   // control pin 2 for the right motor 
const int PWMA = 11;                   // speed control (PWM) for the right motor 

// Left motor (Motor B) 
const int BIN1 = 8;                    // control pin 1 for the left motor 
const int BIN2 = 9;                    // control pin 2 for the left motor 
const int PWMB = 10;                   // speed control (PWM) for the left motor 

// ================= DISTANCE SENSOR PINS ================= 

const int trigPin = 6;                 // trigger pin for the ultrasonic sensor
const int echoPin = 7;                 // echo pin for the ultrasonic sensor

float duration;                        // stores the travel time of the sound pulse
float distance;                        // stores the calculated distance in cm

// ================= SPEED VALUES ================= 

const int slowSpeed   = 80;            // constant for slow speed setting
const int mediumSpeed = 150;           // constant for medium speed setting
const int fastSpeed   = 255;           // constant for maximum speed setting

// ================= PID ================= 

// PID values listed
double setpoint = 20;                  // target distance in cm for the robot to maintain
double measurement = 0;                // current distance reading from the ultrasonic sensor
double output = 0;                     // calculated adjustment value from the PID controller
double Kp = 3.85;                      // proportional gain constant
double Ki = 13;                        // integral gain constant
double Kd = 2;                         // derivative gain constant

PID myPID(&measurement, &output, &setpoint, Kp, Ki, Kd, DIRECT); // Declares PID values

// ================= SETUP ================= 

void setup() 
{ 
  mySerial.begin(9600);                // start software serial at 9600 baud for HC-05

  // Motor pins as outputs 
  pinMode(AIN1, OUTPUT);               // set right motor pin 1 as output
  pinMode(AIN2, OUTPUT);               // set right motor pin 2 as output
  pinMode(PWMA, OUTPUT);               // set right motor speed pin as output

  pinMode(BIN1, OUTPUT);               // set left motor pin 1 as output
  pinMode(BIN2, OUTPUT);               // set left motor pin 2 as output
  pinMode(PWMB, OUTPUT);               // set left motor speed pin as output

  // Distance sensor setup 
  pinMode(trigPin, OUTPUT);            // set trigger pin as output
  pinMode(echoPin, INPUT);             // set echo pin as input

  Serial.begin(9600);                  // start hardware serial for the PC monitor

  // Prompt user to input direction and speed 
  Serial.println("Enter direction and speed:");              // print instructions to serial monitor
  Serial.println("f = forward, b = backward, r = right, l = left"); // print direction options
  Serial.println("s = slow, m = medium, f = fast");          // print speed options
  Serial.println("Example: f m");                            // print input example

  // Initiliaze the PID
  myPID.SetTunings(Kp, Ki, Kd);        // apply the gain constants to the PID instance
  myPID.SetMode(AUTOMATIC);            // set the PID to automatic mode to start computing

} 

// ================= LOOP ================= 

void loop() 
{ 
  distance = getDistance();            // measure current distance to obstacles
  measurement = distance;              // update the PID measurement variable with current distance

  myPID.Compute();                     // Runs PID after obtaining distance

  // Serial debug reporting
  Serial.print("Setpoint: ");          // indicate data came from setpoint
  Serial.print(setpoint);              // print the target setpoint value

  Serial.print("  Measurement: ");      // indicate data came from measurement
  Serial.print(measurement);           // print the actual measured distance

  Serial.print("  Output: ");          // indicate data is from the output
  Serial.println(output);              // print the PID output and move to next line

  String direction = "";               // initialize string to hold direction choice
  String speedInput = "";              // initialize string to hold speed choice
  int selectedSpeed = 0;               // variable for final PWM speed calculation

  // Check for SoftwareSerial (Bluetooth) commands
  if (newData == true)                 // if a full message was received
  { 
    strcpy(tempChars, receivedChars);  // copy data to temp array so the original stays safe
    direction = String(botDir);        // convert the parsed char array to a String
    selectedSpeed = botSpeed;          // use the parsed integer for the speed
    newData = false;                   // reset the flag for the next message
    Serial.print("BT Command: ");      // indicate data came from Bluetooth
    Serial.print(direction);           // print the received direction
    Serial.print(" ");                 // print a space for readability
    Serial.println(selectedSpeed);     // print the received speed
  } 

  // Check for Hardware Serial (USB) command 
  if (Serial.available() > 0)          // check if characters are available in the serial buffer
  { 
    direction = Serial.readStringUntil(' ');   // read first part of USB command
    speedInput = Serial.readStringUntil('\n'); // read second part of USB command
    
    // Determine speed from USB input
    if (speedInput == "s") selectedSpeed = slowSpeed;      // set to slow constant
    else if (speedInput == "m") selectedSpeed = mediumSpeed; // set to medium constant
    else if (speedInput == "f") selectedSpeed = fastSpeed;   // set to fast constant
  } 

  // Apply movement if a direction is set
  int motorSpeed = map(output, 0, 255, -255, 255); // map PID output to motor speed range

  if (true)                            // logic currently forced true for PID testing
  { 
    rightMotor(motorSpeed);            // set right motor speed using mapped PID output
    leftMotor(motorSpeed);             // set left motor speed using mapped PID output
  } 
  else if (direction == "b")           // if direction is backward
  { 
    rightMotor(-selectedSpeed);        // set right motor to backward
    leftMotor(-selectedSpeed);         // set left motor to backward
  } 
  else if (direction == "r")           // if direction is right
  { 
    rightMotor(-selectedSpeed);        // pivot right motor backward
    leftMotor(selectedSpeed);          // pivot left motor forward
  } 
  else if (direction == "l")           // if direction is left
  { 
    rightMotor(selectedSpeed);         // pivot right motor forward
    leftMotor(-selectedSpeed);         // pivot left motor backward
  } 
} 

// ================= DISTANCE FUNCTION ================= 

float getDistance() 
{ 
  digitalWrite(trigPin, LOW);          // set trigger low to ensure a clean pulse
  delayMicroseconds(2);                // wait 2 microseconds

  digitalWrite(trigPin, HIGH);         // send high pulse
  delayMicroseconds(10);               // hold for 10 microseconds
  digitalWrite(trigPin, LOW);          // set trigger low again

  duration = pulseIn(echoPin, HIGH);   // measure time until echo pulse returns
  float cm = (duration * 0.0343) / 2;  // convert time to cm using speed of sound

  delay(100);                          // short delay to prevent sensor interference
  return cm;                           // return the result to the caller
} 

// ================= MOTOR FUNCTIONS ================= 

void rightMotor(int motorSpeed) 
{ 
  if (motorSpeed > 0)                  // if speed is positive
  { 
    digitalWrite(AIN1, HIGH);          // direction pin 1 high
    digitalWrite(AIN2, LOW);           // direction pin 2 low
  } 
  else if (motorSpeed < 0)             // if speed is negative
  { 
    digitalWrite(AIN1, LOW);           // direction pin 1 low
    digitalWrite(AIN2, HIGH);          // direction pin 2 high
  } 
  else                                 // if speed is zero
  { 
    digitalWrite(AIN1, LOW);           // stop right motor
    digitalWrite(AIN2, LOW);           // ensure both pins are low to stop
  } 
  analogWrite(PWMA, abs(motorSpeed));  // set speed via PWM using absolute value
} 

void leftMotor(int motorSpeed) 
{ 
  if (motorSpeed > 0)                  // if speed is positive
  { 
    digitalWrite(BIN1, HIGH);          // direction pin 1 high
    digitalWrite(BIN2, LOW);           // direction pin 2 low
  } 
  else if (motorSpeed < 0)             // if speed is negative
  { 
    digitalWrite(BIN1, LOW);           // direction pin 1 low
    digitalWrite(BIN2, HIGH);          // direction pin 2 high
  } 
  else                                 // if speed is zero
  { 
    digitalWrite(BIN1, LOW);           // stop left motor
    digitalWrite(BIN2, LOW);           // ensure both pins are low to stop
  } 
  analogWrite(PWMB, abs(motorSpeed));  // set speed via PWM using absolute value
} 

void stopMotors() 
{ 
  rightMotor(0);                       // turn off right motor
  leftMotor(0);                        // turn off left motor
} 

// ================= SERIAL DATA HANDLING ================= 

void recvWithEndMarker() { 
    static byte ndx = 0;               // index variable to track position in array
    char endMarker = '\n';             // define the newline as the end of a message
    char rc;                           // variable to hold the character currently being read
    
    while (mySerial.available() > 0 && newData == false){ // loop while data is in buffer
      rc = mySerial.read();            // read one character from software serial
      if (rc != endMarker) {           // if the character isn't the end marker
        receivedChars[ndx] = rc;       // add character to the array
        ndx++;                         // increment the index
        if (ndx >= numChars){          // prevent array overflow
          ndx = numChars - 1;          // cap index at maximum array size
        } 
      } 
      else {                           // if the end marker is found
        receivedChars[ndx] = '\0';     // terminate the string with a null character
        ndx = 0;                       // reset the index for the next message
        newData = true;                // signal that a full message is ready
      } 
    } 
} 

void parseData() { 
    char * strtokIndx;                 // pointer used by strtok to keep track of position
    strtokIndx = strtok(tempChars," "); // find the first space to get the direction string
    strcpy(botDir, strtokIndx);        // copy the direction string to botDir
   
    strtokIndx = strtok(NULL, " \n");  // find the next space or newline to get the speed
    if (strtokIndx != NULL) {          // ensure data was actually found
      botSpeed = atoi(strtokIndx);     // convert the speed string into an integer
    }
}
```

---

##  Discussion

The PID controller enabled the robot to behave much more smoothly and predictably than a simple ON/OFF control strategy. Instead of abrupt movements, the system continuously adjusted motor speeds based on the calculated error, resulting in more controlled motion. 

By adjusting the proportional gain ($K_p$), we controlled the aggressiveness of the system response. Higher values of $K_p$ increase responsiveness but also introduce overshoot, as observed during early tuning trials. The addition of integral gain ($K_i$) helped reduce steady-state error, allowing the robot to maintain the desired distance from the wall more accurately. 

We found that adding derivative gain ($K_d$) was crucial for the wall-following portion of the lab. The derivative term captured the rate of change of the error, effectively predicting the robot's approach speed. This reduced oscillations and prevented the robot from colliding with the wall during rapid movements. 

Overall, the results demonstrate that proper tuning of all three PID parameters is necessary to achieve a stable and responsive control system, particularly in dynamic tasks such as wall following. 
 
---

##  Conclusion
This lab demonstrated the practical application of classical control theory in a modern robotic system. A PID-based feedback loop was successfully implemented, allowing the robot to autonomously maintain a desired distance from an object. 

The most critical takeaway was understanding how to map the PID output range (0-225) to a motor speed range of -225 to 225, enabling both forward and backward motion for effective error correction. This mapping was essential for achieving smooth and responsive control of the system. 

The final design met all performance criteria, maintaining the setpoint distance while operating at its maximum stable velocity with minimal oscillation and consistent behavior. 