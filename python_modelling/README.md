# Python System Simulation

This script is meant for testing the individual missions and controller response to them. 

The simulation is run from the `main` script (_not_ the `src/` directory).
The function takes two arguments, outlined below:

| Code | Description 
| - | - |
| <span style="white-space:nowrap;">`-c` `--controller` | Select on of `LQR`,`PID`,`MCP` and `pole_placement` to run the simulation with|
| <span style="white-space:nowrap;">`-m` `--mission` | Select a mission by ID from `config.py` |

```
conda activate sys-eng
python main.py -c <controller> -m <mission>
```

## Missions

Mission A:
- Uses real-time inputs or pre-defined disturbance sequences to assess disturbance rejection on the cart and pendulum.

Mission B:
- Uses a defined starting angle to assess the controllers ability to start from a non-equilibrium release point.

Mission C:
- Defines a non-zero target position for the cart to traverse to, while maintaining the stability requirement.

## Force Estimation

Running the following command will produce a data file and a figure

```
python python_modelling/force_characterisation/process.py
```