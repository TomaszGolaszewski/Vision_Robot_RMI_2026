# Vision_Robot_RMI_2026

## About
This project is part of my PhD research. 
Its goal is to enhance the capabilities of an industrial robot by integrating machine vision.

Remote Motion Interface (RMI) - which is used in this project - allows an external device to directly control FANUC robot motion by sending teach pendant (TP) instructions to the robot controller.

**Project under development!!!**

### main_accuracy_measurement_6DOF.py

Experimental script used to measure the tracking latency of a robotic arm following a target represented by a ArUco marker.

<p align="center">
  <img src="screens/screenshot_ArUco_1_20261230.png" alt="Image from the robot's camera during the process" width="65%">
  <br />
  Image from the robot's camera during the process.
  <br /><br />
  <img src="figures/figure_example_ArUco_2.png" alt="Measured tracking accuracy" width="50.1%">
  <img src="figures/figure_example_ArUco_3.png" alt="Robot trajectory." width="47.9%">
  </br>
  :arrow_left: Measured tracking accuracy.
  :arrow_right: Robot trajectory.
</p>

### main_accuracy_measurement_QR.py

Experimental script used to measure the tracking latency of a robotic arm following a target represented by a QR code.

<p align="center">
  <img src="frames/frame000581.jpg" alt="Image from the robot's camera during the process" width="65%">
  <br />
  Image from the robot's camera during the process.
  <br /><br />
  <img src="figures/figure_example_QR_2.png" alt="Measured tracking accuracy" width="65%">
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
v0.7 - ArUco markers

### Last changes:
v0.7.6 - 30.12.2026

* Updated notes and README files.

v0.7.5 - 29.12.2026

* Minor changes following the test with the robot.

v0.7.4 - 28.12.2026

* Stopped sending motion commands when the marker is not visible for longer than MARKER_LOST_TIME (main_accuracy_measurement_6DOF.py);
* Added own function for drawing marker axes - fixed OpenCV warning when the axes extend beyond the image;
* Removed code size parameter from calculate_object_position_3_dof() and QR_SIZE from settings.

v0.7.3 - 28.12.2026

* Added measurement of the marker displacement relative to its first detected position in main_accuracy_measurement_6DOF.py;
* Added displacement (dx, dy, dz) and distance (d) to the camera image;
* Robot target in main_accuracy_measurement_6DOF.py is now based on the start position of the marker instead of a fixed target position.

v0.7.2 - 26.12.2026

* Added main_accuracy_measurement_6DOF.py
    * determines position and orientation of the ArUco marker and draws its axes on the camera image;
* Added vision_ArUco.py with 6 DoF marker pose calculation;
* Added camera calibration file and its loading.

v0.7.1 - 26.12.2026

* Replaced QR code detection with ArUco marker detection in main_accuracy_measurement_ArUco.py;
* Added QR code and ArUco marker parameters to settings (marker ID, marker size);
* Added code size as a parameter of calculate_object_position_3_dof().
