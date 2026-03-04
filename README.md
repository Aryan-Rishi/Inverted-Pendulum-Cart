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