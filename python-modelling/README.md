# Python System Simulation

Create the conda environment to run this simulation using the following command
```
conda env create -f python-modelling/conda-env.yml
```

>If you already have an enviromnent and `conda-env.yml` updates, run `
conda env update -f python-modelling/conda-env.yml --prune` with the enviroment active to update it.


The simulation is then run from the `main` script (_not_ the `src/` directory)

```
conda activate sys-eng
python main.py
```