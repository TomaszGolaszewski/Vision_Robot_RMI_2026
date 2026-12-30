# Vision_Robot_RMI_2026

## Instalation
Install python packages:
```
pip install -r requirements.txt
```
or (3.12 optional)
```
pip3.12 install -r requirements.txt
```

### Instalation of pyzbar
For 64-bit Python:
https://www.microsoft.com/en-US/download/details.aspx?id=40784
vcredist_x64.exe

pip3 install pyzbar   

## Tests
Run tests:
```
python .\src\blob.py
```
```
python .\src\vision_2D.py
```
```
python .\src\vision_QR.py
```
or (3.12 optional)
```
python3.12 .\src\blob.py
```
```
python3.12 .\src\vision_2D.py
```
```
python3.12 .\src\vision_QR.py
```

## Connection
Address: 
192.168.11.102

Mask: 
255.255.255.0

## Linux
Configuration and launch:
```
sudo apt install python3-venv libzbar0t64
```
```
python3 -m venv .venv
```
```
.venv/bin/pip install numpy matplotlib pyzbar "opencv-python>=4.7"
```
```
.venv/bin/python main_accuracy_measurement_6DOF.py
```