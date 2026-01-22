import matplotlib.pyplot as plt
import numpy as np

timings = []
labels = []

with open("python_modelling/timings.txt") as f:
  line = f.readline()
  while line != '':
    labels.append(line.split(':')[0].replace("Controller",""))
    timings.append((float)(line.split(':')[-1][:-3]))
    
    line = f.readline()

plt.figure(figsize=(5,6))
plt.bar(labels,np.log10(timings))
plt.ylabel("Time (log(ns))")
plt.title("Algorithm Timings (Log scale)")

# plt.show()
plt.savefig("python_modelling/algorithm_timings.png")