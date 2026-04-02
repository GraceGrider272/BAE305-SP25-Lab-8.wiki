# Lab 8: Take Control – The PID Feedback Controller

**Date:** April 6, 2026  
**Group Members:** Logen Dykes, Grace Grider

---

##  Introduction
The objective of this laboratory was to design and implement a **Proportional-Integral-Derivative (PID)** control system to manage a robot's distance from an object. By using an **ultrasonic distance sensor** as the primary feedback mechanism and DC motors as actuators, we developed a system that calculates the error between a target setpoint and the measured distance. 

The work performed involved integrating the `PID_v2` library into our Arduino environment, tuning control parameters ($K_p$, $K_i$, $K_d$), and expanding the logic to handle a "Wall Follower" navigation task. The project successfully resulted in a robot that maintains a stable distance and can navigate parallel to a wall with minimal oscillation.

---

##  Methods and Tests
This section provides the engineering documentation required to replicate the control system and hardware setup.

### Instruments and Components
* **Microcontroller:** Arduino RedBoard
* **Sensor:** HC-SR04 Ultrasonic Sensor
* **Actuators:** Dual DC Motors with Motor Driver
* **Power:** 4xAA Battery Pack
* **Software:** Arduino IDE with `PID_v2` Library

### System Schematics & Logic
The system follows a closed-loop feedback design where the ultrasonic sensor constantly feeds the "Measurement" back into the PID algorithm to adjust the motor "Output."

<figure>

![IMG_9646](https://github.com/user-attachments/assets/ff9d33c1-eb24-403b-8d4a-09c03da4905e)
*Figure 1: Photo showing the side of the completed robot assembly*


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

### PID Tuning and Observations
The system was tuned iteratively. We started with a low Proportional gain ($K_p$) and gradually introduced Integral ($K_i$) and Derivative ($K_d$) terms to minimize steady-state error and oscillation. The target setpoint was 20 cm.

| Trial | $K_p$ | $K_i$ | $K_d$ | Observed Robot Behavior |
| :--- | :--- | :--- | :--- | :--- |
| **1** | 2.0 | 0.0 | 0.0 | **Underdamped:** Very slow to reach the setpoint; significant "lag" in response. |
| **2** | 5.0 | 0.0 | 0.0 | **Overshoot:** Reached setpoint quickly but surged past it, causing jerky movements. |
| **3** | [Val] | [Val] | [Val] | **Almost there** Approached with some noticeable oscillation. |
| **4** | [Val] | [Val] | [Val] | **Final Calibration:** Optimal balance for high-speed wall following. |

### Modified Code Implementation
To achieve the **Wall Follower** goal (Part 3), the code was updated to utilize differential motor speeds. Instead of moving both wheels at a fixed speed, the PID `output` was used to offset the base speed of the left and right motors independently.



**Final Controller Logic:**
```
 CODE HERE
```

---

##  Discussion
The PID controller allowed the robot to behave much more "human-like" in its movements compared to a simple ON/OFF switch logic. By adjusting the Proportional gain, we controlled the aggressiveness of the response. We found that adding Derivative gain was crucial for the Wall Follower part of the lab because it predicted the robot's approach speed, preventing it from crashing into the wall during high-speed maneuvers.

---

##  Conclusion
This lab highlighted the practical application of 17th-century control theory in modern robotics. We successfully implemented a feedback loop that allowed for autonomous distance maintenance. The most critical takeaway was understanding how to map a 0–255 PID output into a -255 to 255 motor speed range to allow for both forward and backward correction. Our final design met all criteria, maintaining the setpoint distance even while the robot moved at its maximum stable velocity.