# Python System Simulation

Create the conda environment to run this simulation using the following command
```
conda env create -f python-modelling/conda-env.yml
```

>If you already have an enviromnent and `conda-env.yml` updates, run `
conda env update -f python-modelling/conda-env.yml --prune` with the enviroment active to update it.


The simulation is then run from the `main` script (_not_ the `src/` directory).
The function takes two arguments, outlined below:

| Code | Description 
| - | - |
| <span style="white-space:nowrap;">`-c` `--controller` | Select on of `LQR`,`PID`,`MCP` and `pole_placement` to run the simulation with|
| <span style="white-space:nowrap;">`-m` `--mission` | Select a mission by ID from `config.py` |

```
conda activate sys-eng
python main.py -c <controller> -m <mission>
```