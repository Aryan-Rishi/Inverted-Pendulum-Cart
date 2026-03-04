# COMP0216 Simulation


On windows + conda, create the conda environment to run this simulation using the following command
```
conda env create -f conda-env.yml
```
Otherwise, you can use the `requirements.txt` which should achieve parity, but may have issues on some systems - for instance, casadi needs to be installed via conda-forge if using conda.

>If you already have an enviromnent and `conda-env.yml` updates, run `
conda env update -f python_modelling/conda-env.yml --prune` with the enviroment active to update it.

## Running the scripts


Instructions for running the individal elements are in the `dynamic_visualiser/` and `python_modelling/` directories. 

> Note when testing the PID that it currently only responds to the angle element of state - a second coupled or encompassing PID would be needed to control position, which we do not have an implementation for.


## Examples

These were rendered from `python_modelling/main.py`

### Mission A (disturbance sequence)
![Mission A](animations/mission_A_LQRController.gif)

### Mission B
Starting from a 15 degree angle
![Mission A](animations/mission_B_15_LQRController.gif)

### Mission C
![Mission A](animations/mission_C_LQRController.gif)

## Hardware Implementation

The hardware controller for the real inverted pendulum on the ESP32 is implemented using a **Hybrid Intelligence** approach via **CasADi**.
The mathematical estimators (Extended Kalman Filter) and the Linear Quadratic Regulator control action are automatically generated as highly optimised C++ operations from the core Python models.

### Hardware Workflow (3 Steps)
Because the motor physics and the cart kinematics are inherently different problems, the hardware deployment is split into three completely isolated steps:
1. **Characterise (`arduino/MotorKalmanEstimation/`)**: Flash this script first while the cart is stationary. It uses an EKF to print the fundamental electrical traits ($R, L, K_e, K_t$) of your exact motor to the Serial Monitor.
2. **Generate (`python_modelling/generate_pendulum_ekf_lqr.py`)**: Put those printed traits into this script and run it. It generates the bespoke C++ mathematical arrays for your exact physical cart.
3. **Balance (`arduino/inverted_pendulum_control/`)**: Flash this sketch. It imports the arrays you just generated and runs the live balancing loop.

### USB Serial Tuning
The `inverted_pendulum_control` system is additionally designed for native wired tuning over USB. The LQR $K$ matrix and desired target positions can be transmitted instantly using a Python script (`arduino_tuner.py`), circumventing the need to re-compile or re-flash the Arduino code between iterations. (A UDP Wi-Fi variant is also preserved in `inverted_pendulum_control_wifi`).

For full instructions, see the [Hardware Tuning Guide](arduino/inverted_pendulum_control/TUNING_GUIDE.md). You can also automatically tune the physical cart using Gemini AI—see [GCL Hardware Tuning](../gcl_tool/GCL_HARDWARE_TUNING.md).