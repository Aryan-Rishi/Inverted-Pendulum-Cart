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


## Controller Performance

This version of the project uses coulomb friction and a voltage deadband to try and mimic the real hardware for improved tuning. This can all be configured from  `python_modelling/config.py` which drives both the `python_modelling/main.py` simulation, and the `dynamic_visualiser/main_interactive.py` GUI visualiser.

The relevant parameters are `motor_deadband_voltage` and `cart_coulomb_friction`. Zeroing both of these terms will provide optimum controller performance, as most of them cannot naturally account for these effects, requiring manual tuning. 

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
1. **Characterise** (`arduino/MotorKalmanEstimation/`)**: Use these scripts first, according to their respective READMEs. These assess the fundamental electrical traits ($R, L, K_e, K_t$) of the motors.
2. **Generate (`python_modelling/generate_pendulum_ekf_lqr.py`)**: Put those printed traits into the script and generate the C++ mathematical functions.
3. **Balance (`arduino/inverted_pendulum_control/`)**: The final controller. Gains will likely still require tuning, but this should help speed that up