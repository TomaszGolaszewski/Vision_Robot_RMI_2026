# Vision_Robot_2026

## About
This project is part of my PhD research. 
Its goal is to enhance the capabilities of an industrial robot by integrating machine vision.

**Project under development!!!**

### main_accuracy_measurement.py

Experimental script used to measure the tracking latency of a robotic arm following a target represented by a QR code.

<p align="center">
  <img src="frames/frame000581.jpg" alt="Image from the robot's camera during the process" width="65%">
  <br />
  Image from the robot's camera during the process.
  <br /><br />
  <img src="figures/figure_example_2.png" alt="Measured tracking accuracy" width="65%">
  </br>
  Measured tracking accuracy.
</p>

### main_ultrasound_therapy_2D.py

Experimental script used to simulate an ultrasound treatment procedure on a patient's hand performed by a robotic arm.

<p align="center">
  <img src="screens/screenshot4_20260929.png" alt="Image from the robot's camera during the ultrasound treatment process">
  </br>
  :arrow_left: Image from the robot's camera during the process. 
  :arrow_right: Robot trajectory.
</p>

## Last changes

### Current stage:
v0.6 - Ultrasound Therapy Project (2D)

### Last changes:
v0.6.13 - 11.11.2026

* Renamed files;
* Updated README.

v0.6.12 - 29.09.2026

* Fixed the entry condition for the rotation procedure;
* Changes in workspace parameters to proceed with further testing.

v0.6.11 - 28.09.2026

* Added tool number override (UToolNumber, UFrameNumber).
* Added support for retrieving robot joint positions.
* Added a robot return mechanism.
* Updated the robot's start position to operate in a different configuration.

v0.6.10 - 23.09.2026

* Added robot configuration copying to fix the reorientation issue.

v0.6.9 - 19.08.2026

* Changed the method of calculating the trajectory - now the robot follows the target.

