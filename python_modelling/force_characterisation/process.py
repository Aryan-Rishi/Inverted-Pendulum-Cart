import pickle as pkl
import matplotlib.pyplot as plt
import numpy as np
import os


if __name__ == "__main__":
  if not os.path.exists("python_modelling/force_characterisation/datadump.pkl"):
    from system_characterisation import characterise
    characterise()
  with open("python_modelling/force_characterisation/datadump.pkl", "rb") as f:
    data = pkl.load(f)
    
  if not isinstance(data, dict):
    raise Exception("Invalid data recieved")

  max_signal_data = {}
  for key in data.keys():
    max_signal_data[key] = np.max(data[key])
    

  fig, host = plt.subplots(1,1, figsize=(10,6))
  plots = []
  axs = []
  offst = -45
  symbols = ['x','o','+','*','s']

  for key, axis_label, c in [('cart_mass', 'Cart Mass (kg)', 'tab:blue'), 
                        ('pend_len', 'Pendulum Length (m)', 'tab:orange'), 
                        ('starting_angle', 'Starting Angle (rads)', 'tab:green')]:
    all_keys = list(filter(lambda x : key in x, max_signal_data.keys()))
    
    subkeys = set([x.split(':')[0] for x in all_keys])
    
    if len(axs) == 0:
      axs.append(host)
    else:
      axs.append(host.twinx())
    
    for i, subkey in enumerate(subkeys):
      keys = list(filter(lambda x : subkey in x, all_keys))
    
      values = [float(x.split(':')[1]) for x in keys]
      data = [max_signal_data[key] for key in keys]  
      
      if ';' in subkey:
        label = subkey.split(';')[-1].replace('-', ' ')
        plots.extend(axs[-1].plot(data, values, f'{symbols[i % len(symbols)]}-', label=label, c=c))
      else:
        axs[-1].plot(data, values, 'x-', c=c)
      
      
    axs[-1].set_ylabel(axis_label, c=c)
    if len(axs) != 1:
      axs[-1].spines['right'].set_position(('outward', offst))
    offst += 45
      
  host.set_xlabel("Max Force")
  host.legend(handles=plots, loc='best')
  fig.tight_layout()

  plt.show()