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