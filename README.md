# Atlas Nautidesign - DUNA 2026 (Electrical Front)

This repository contains the documentation, code, and architecture developed by the electrical front of the Atlas Nautidesign team for the DUNA 2026 competition. The project's focus was the creation of a fully electric, remote-controlled tugboat. The development cycle delivered a functional bench prototype focusing on propulsion control, telemetry, and operational safety.

## 🛠️ Technologies and Components Used

**Software and Integration:**

* The firmware was developed in C++ using Visual Studio Code with the PlatformIO extension.


* A custom library was developed to utilize the BTS7960 power driver, allowing direct motor control without graphical mediators.



**Processing and Communication:**

* Central microcontroller: ESP32-S3 (chosen for native connectivity and wide availability of peripherals such as ADC, PWM, and I2C).



**Propulsion and Steering System:**

* Imobras 101410212 DC Motor (12V, 28A) for main propulsion.


* BTS7960 H-Bridge Driver (supports up to 43A and 3.3V logic level) for bidirectional control and PWM modulation of the DC motor.


* NEMA 17 Stepper Motor (4001HS model, two-phase) coupled to a reduction gearbox for precise rudder control.


* A4988 Driver to drive the rudder's stepper motor.



**Sensing:**

* ACS712 Current Sensor (30A) to measure the instantaneous power consumed by the motor and identify anomalies.


* LM393 optical sensor with an encoder disk for digital reading of the motor's rotation (RPM).


* MPU6050 Gyroscope/Accelerometer module (6-axis via I2C) for tilt and acceleration data.


* AS5600 magnetic angular Hall sensor positioned at the rear of the stepper motor to estimate the exact position of the rudder.


* DS18B20 digital temperature sensors on a 1-Wire bus to monitor the battery, motors, and electronics.



**Power Management:**

* ERBS ERX 6BS Lead-Acid Battery (12V / 6Ah) positioned at the boat's center of gravity.


* LM2596 Buck converter to step down the 12V battery voltage and provide stable 5V/3.3V for the logic circuits.


* Dedicated 35A fuses and a normally open (NO) relay module integrated with a physical emergency button for overall power cutoff.



## ⚙️ Implemented Features

* **Closed-Loop Propulsion Control (Cascade):** The system shifts from "blind" actuation to receiving the target RPM from the pilot via radio. A controller cross-references this target with the actual RPM and current consumption, calculating via PI and PID logic whether to increase or reduce power to achieve maximum efficiency under any water resistance.


* **Radio Communication & Telemetry:** An integrated system that allows continuous transmission of navigation commands and the return of sensor data, which is vital for debugging.


* **Consistent Directional Control:** Implementation of routines to drive the stepper motor, responding stably to rudder commands in bench tests.


* **EMI Protection & Electromagnetic Zoning:** Clear physical separation between the Power Zone (stern, with short, thick-gauge cables) and the Control Zone (bow), with the battery serving as a mechanical barrier and the adoption of a Star Ground topology.



## 🚀 What We Want to Add (2027 Roadmap)

* **Water Validation & Datalogger:** Put the electrical prototype in the water to perform real tuning of the PID loop, saving operation logs on an SD Card.


* **Radio GUI:** Develop a Python/HTML backend and frontend so the team can view telemetry data in real-time and create structured logs of the trials.


* **Sensing Hardware Improvements:** Adopt dedicated ADC converters to bypass ESP32 reading fluctuations and implement a more reliable industrial/Hall RPM encoder.


* **"Hot-Swap" Architecture:** Create a modular assembly culture where batteries and sensors can be attached or replaced in under 1 minute, without using tape or temporary fixes.


* **Power & Safety Updates:** Build a Faraday Cage around the main motor to muffle noise, implement GPS, LoRa data redundancy, and research power drivers submerged in distilled water for cooling.


* **Industry-Standard Software Engineering:** Refactor the firmware following safety standards (ISO 26262 / DO-178C) and document the architecture via StarUML.



## 🧠 Lessons Learned (Development & Management)

* **Implemented vs. Validated:** The biggest technical lesson of the semester was understanding that a sensor or code isn't "ready" just because it outputs a value on the serial monitor; it is only validated when tested at its maximum operational range, under known conditions, with measured errors, and in the water.


* **The Physical Schedule Dictates the Code:** The lack of practical tests made finalizing the boat impossible. Structural delays in the hull prevented PID control calibration in real conditions, proving that engineering development must revolve around the availability of testing.


* **People Management & Trainees:** Training new members is not just delegating broad research tasks, but providing small, progressive deliverables (e.g., budgeting components, testing a specific sensor's communication). The goal of technical leadership is to build autonomy so members can solve problems that not even the leader knows how to solve.


* **Innovation vs. Complexity:** Every new implementation must answer strict criteria: *What real problem does this solve? Is it better than the simple alternative? Has what we built previously been properly validated?* Complexity without prior validation only introduces new points of failure.


* **Recognition Without Overload:** A member's good performance should not be "rewarded" with more work volume. It is management's role to protect the members' workload so that the project complements their degree rather than competing with it.
