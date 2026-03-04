# Inverted Pendulum Hardware Tuning Guide

This guide details the procedure for deploying and tuning the LQR and EKF controllers on the physical inverted pendulum using the ESP32 Nano.

## Overview
The architecture utilises **Hybrid Intelligence**. Matrix calculations for the Extended Kalman Filter (EKF) and the LQR control action are generated dynamically by CasADi into optimised C++ functions. This means the heavy lifting is mapped symbollically in Python but executed safely on the microcontroller. 

Tuning parameters (such as the LQR Gain Matrix $K$) can be hot-swapped over Wi-Fi using the Python CLI tool, preventing the need to reflash the ESP32 for every tuning adjustment.

## Prerequisites
1) **Characterise the Motor:** First, run the `MotorKalmanEstimation` sketch provided by your colleague to obtain the $R$, $L$, $K_e$, and $K_t$ physical constants of the motor over the Serial Monitor.
2) **Generate the Kinematics:** Open `COMP0216-Systems-Engineering/python_modelling/generate_pendulum_ekf_lqr.py` and replace the default physical constants at the top of the file with the exact numbers you just gathered.
3) **Run the Generator:** Execute the Python generator to create `pendulum_ekf_lqr.cpp` and `pendulum_ekf_lqr.h` locally.
   ```bash
   cd ../../python_modelling
   python3 generate_pendulum_ekf_lqr.py
   ```
4) Install `Motoron` and `ESP32RotaryEncoder` in your Arduino IDE.

## Step 1: Flashing the ESP32
1) Open `inverted_pendulum_control.ino` in your Arduino IDE.
2) Modify the network credentials `ssid` and `password` to match your local Wi-Fi router.
3) Compile and flash the sketch to the ESP32 Nano. 
4) Open the Serial Monitor (115200 baud). Once connected, the ESP32 will print its local IP address. Note this address down.

## Step 2: Wireless Tuning
The control loop runs at a fixed frequency (e.g., 200Hz). It expects a target position and an initialied LQR Gain matrix $K$. By default, $K$ is initialised to zero, so the pendulum will not attempt to balance until you send tuning parameters.

To send tuning parameters from your laptop to the robot:
1) Navigate to the root directory where the tuner script is located.
2) Execute `arduino_tuner.py` targeting the documented IP address.

**Sending $K$ Gains:**
You can pass the 12 floating-point constants comprising the 2x6 $K$ matrix natively using the `--k` flag.
```bash
python3 arduino_tuner.py --ip 192.168.1.100 --k "10.5 1.2 -30.0 4.1 0.0 0.0 10.5 1.2 -30.0 4.1 0.0 0.0"
```

**Sending Target Positions:**
You can instruct the pendulum to move to a new cart location across the surface:
```bash
python3 arduino_tuner.py --ip 192.168.1.100 --target 0.5
```

## Troubleshooting
**Wi-Fi connection fails:** 
Verify the computer and the ESP32 are connected to the same local Subnet. Many university or enterprise Wi-Fi networks block UDP peer-to-peer traffic. If blocked, consider hosting a Mobile Hotspot from your laptop for the ESP32 to connect to.

**Pendulum oscillates violently on startup:**
The default control matrix $K$ is zero, but if you send parameters that destabilise the system, the hardware might rattle. Use a trusted initial $K$ matrix derived exclusively from the GCL simulation software before engaging the motors.

**Cannot compile CasADi references:**
Ensure that `kalman.cpp` and `pendulum_ekf_lqr.cpp` share the directory with the main `.ino` file to be bundled correctly by the Arduino compiler.
