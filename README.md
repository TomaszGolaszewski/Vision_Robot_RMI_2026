# Vision_Robot_RMI_2026

## About
This project is part of my PhD research. 
Its goal is to enhance the capabilities of an industrial robot by integrating machine vision.

Remote Motion Interface (RMI) - which is used in this project - allows an external device—such to directly control FANUC robot motion by sending teach pendant (TP) instructions to the robot controller.

**Project under development!!!**

### main_accuracy_measurement_QR.py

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
v0.7 - ArUco markers

### Last changes:
v0.7.3 - 28.12.2026

* Added measurement of the marker displacement relative to its first detected position in main_accuracy_measurement_6DOF.py;
* Added displacement (dx, dy, dz) and distance (d) to the camera image.

v0.7.2 - 26.12.2026

* Added main_accuracy_measurement_6DOF.py
    * determines position and orientation of the ArUco marker and draws its axes on the camera image;
* Added vision_ArUco.py with 6 DoF marker pose calculation;
* Added camera calibration file and its loading.

v0.7.1 - 26.12.2026

* Replaced QR code detection with ArUco marker detection in main_accuracy_measurement_ArUco.py;
* Added QR code and ArUco marker parameters to settings (marker ID, marker size);
* Added code size as a parameter of calculate_object_position_3_dof().

v0.7.0 - 25.12.2026

* Cloned assets for new main program that will use ArUco markers.

v0.6.13 - 11.11.2026

* Renamed files;
* Updated README.

v0.6.12 - 29.09.2026

* Fixed the entry condition for the rotation procedure;
* Changes in workspace parameters to proceed with further testing.
