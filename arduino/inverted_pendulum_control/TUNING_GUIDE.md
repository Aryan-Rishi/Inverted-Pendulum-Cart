# Inverted Pendulum Hardware Tuning Guide

This guide details the procedure for deploying and tuning the LQR and EKF controllers on the physical inverted pendulum using the ESP32 Nano.

## Overview
The architecture utilises **Hybrid Intelligence**. Matrix calculations for the Extended Kalman Filter (EKF) and the LQR control action are generated dynamically by CasADi into optimised C++ functions. This means the heavy lifting is mapped symbollically in Python but executed safely on the microcontroller. 

Tuning parameters (such as the LQR Gain Matrix $K$) can be hot-swapped over USB serial using the Python CLI tool, preventing the need to reflash the ESP32 for every tuning adjustment. Note: Wi-Fi tuning was removed due to an ADC2 conflict on the ESP32 Nano.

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
2) Compile and flash the sketch to the ESP32 Nano. 
3) Leave the USB data cable plugged in; this connection will be used for both power and live telemetry/tuning. Note down the **COM Port** (e.g., `COM3`, `/dev/ttyUSB0`, or `/dev/cu.usbserial-...`) that the Arduino is connected to.

## Step 2: Wired USB Tuning
The control loop runs at a fixed frequency (200Hz). It expects a target position and an initialised LQR Gain matrix $K$. By default, $K$ is initialised to a pre-tuned set of values embedded in the sketch, so the pendulum will begin attempting to balance immediately on startup. You can override $K$ at any time via serial commands without reflashing.

To send tuning parameters from your laptop to the robot:
1) Navigate to the root directory where the tuner script is located.
2) Execute `arduino_tuner.py` targeting your specific USB serial port.
3) **CRITICAL:** Before sending new matrices, engage Tuning Mode to disable the motors and prevent violent kickbacks.

**Sending $K$ Gains Safely:**
You can pass the 12 floating-point constants comprising the 2x6 $K$ matrix natively using the `--k` flag.
```bash
python3 arduino_tuner.py --port /dev/ttyUSB0 --tune on
python3 arduino_tuner.py --port /dev/ttyUSB0 --k "10.5 1.2 -30.0 4.1 0.0 0.0 10.5 1.2 -30.0 4.1 0.0 0.0"
python3 arduino_tuner.py --port /dev/ttyUSB0 --tune off
```

**Sending Target Positions:**
You can instruct the pendulum to move to a new cart location across the surface:
```bash
python3 arduino_tuner.py --port /dev/ttyUSB0 --target 0.5
```

### Alternative: Manual Tuning via Arduino IDE
If you prefer not to use the Python script, you can send commands directly from the **Arduino IDE Serial Monitor**:
1) Open the Serial Monitor (**Tools > Serial Monitor**) and ensure the baud rate is **115200**.
2) CRITICALLY, ensure the line-ending dropdown is set to **Newline** or **Both NL & CR**. 
3) Type `TUNE ON` and hit Enter. The motors will deactivate.
4) Paste your array (e.g., `K 10.5 1.2 -30.0 4.1 0.0 0.0 10.5 1.2 -30.0 4.1 0.0 0.0`) and hit Enter to update the gains.
5) Type `TUNE OFF` and hit Enter to resume balancing.
6) You can command targets and missions manually by typing `TARGET 0.5` or `MISSION C`.

## Desktop Testing (without hardware)
Before flashing, you can validate the EKF and LQR logic on your development machine using the included test harness.

**Compile and run:**
```bash
cd arduino/inverted_pendulum_control
g++ -std=c++17 -I. test_ekf_lqr.cpp kalman.cpp pendulum_ekf_lqr.cpp -o test_ekf_lqr -lm
./test_ekf_lqr
```

The test harness uses the same `KalmanFilter` class, CasADi functions, and default $K$ gains as the Arduino sketch. It runs five checks: predict from rest, measurement update convergence, LQR non-zero output, LQR equilibrium, and a 100-step closed-loop simulation. A stub `Arduino.h` in the same directory satisfies the Arduino include without any Arduino SDK installed.

## Troubleshooting
**Serial Port Access Denied:**
Ensure the Arduino IDE's "Serial Monitor" is completely closed before running `arduino_tuner.py`. Only one program can lock onto a serial port at once.

**Pendulum oscillates violently on startup:**
The default control matrix $K$ is zero, but if you send parameters that destabilise the system, the hardware might rattle. Use a trusted initial $K$ matrix derived exclusively from the GCL simulation software before engaging the motors.

**Cannot compile CasADi references:**
Ensure that `kalman.cpp` and `pendulum_ekf_lqr.cpp` share the directory with the main `.ino` file to be bundled correctly by the Arduino compiler.
