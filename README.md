# Actuator Firmware Project

Robot joints and actuators are being developed and produced rapidly, but testing them and verifying that they are safe is just as important.

In this project, I am building a model robot joint actuator and developing the firmware that runs on it. I run simulated fault cases on the motor to test whether the joint reaches a safe state within a set deadline. The hardware consists of an ESP32, an L293D motor driver, and an N20 DC gear motor with an encoder, and the firmware is written in C using ESP-IDF. I use a logic analyzer to capture the encoder and joint signals and accurately measure the time from fault detection to execution of the safety response.
