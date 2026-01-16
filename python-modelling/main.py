import matplotlib.pyplot as plt
import matplotlib.animation as anim
from matplotlib.lines import Line2D
import numpy as np

from src.pend_system import CartPendulumSystem

sim_timestep = 0.002
render_timestep = 0.01

starting_angle = 10 # Degrees

def step_sys_and_render(sys : CartPendulumSystem, render : list[Line2D]):
  # This technically can skip steps if these don't divide perfectly, but that only affects the rendering desyncing slightly from "true" time,
  # not the actual simulation
  n_controller_steps = int(render_timestep / sim_timestep)
  for _ in range(n_controller_steps):
    control_signal = 0 # Replace with logic to calculate control signal
    sys.step(sim_timestep, control_signal)

  return sys.render(render)

if __name__ == "__main__":
  sys = CartPendulumSystem(pend_damp=0.01)
  sys.init([0,0,starting_angle / 180 * np.pi,0])

  fig, ax = plt.subplots(1,1)
  ax.set_aspect("equal")
  ax.set_xlim(-0.5,0.5); ax.set_ylim(-0.1,1)

  render = sys.render() # Initialise render object
  animation = anim.FuncAnimation(fig, lambda x : step_sys_and_render(sys, render), interval = render_timestep*1000, frames=int(10/render_timestep), repeat=False, blit=True)
  plt.show()