import matplotlib.pyplot as plt
import matplotlib.animation as anim
from matplotlib.lines import Line2D
import numpy as np

from src.pend_system import CartPendulumSystem
from src.disturbance_model import PendulumDisturbanceModel

sim_timestep = 0.002
render_timestep = 0.01

disturbance_torque = 1 # Nm - applied to pendulum
disturbance_force = 10 # N  - applied to cart
disturbance_config = [
  {"t":0, "torque": 0, "force": 20},
  {"t":1, "torque": 25, "force": 0},
]

starting_angle = 0 # Degrees

def step_sys_and_render(sys : CartPendulumSystem, render : list[Line2D], disturbance_model : PendulumDisturbanceModel | None):
  # This technically can skip steps if these don't divide perfectly, but that only affects the rendering desyncing slightly from "true" time,
  # not the actual simulation
  n_controller_steps = int(render_timestep / sim_timestep)
  for _ in range(n_controller_steps):
    control_signal = 0 # Replace with logic to calculate control signal
    
    # Disturbance impulse at pole
    if disturbance_model:
      applied_torque,applied_force = disturbance_model.get_disturbances(sim_timestep)
      sys.step(sim_timestep, control_signal + applied_force, applied_torque)
    
    else: sys.step(sim_timestep, control_signal)

  return sys.render(render)


if __name__ == "__main__":
  sys = CartPendulumSystem(pend_damp=0.01)
  sys.init([0,0,starting_angle / 180 * np.pi,0])

  fig, ax = plt.subplots(1,1)
  ax.set_aspect("equal")
  ax.set_xlim(-0.5,0.5); ax.set_ylim(-0.1,1)

  render = sys.render() # Initialise render object
  # Initialise disturbance model
  disturbance_model = PendulumDisturbanceModel(disturbance_torque, disturbance_force, real_time=False, disturbances=disturbance_config)
  # disturbance_model = PendulumDisturbanceModel(disturbance_torque, disturbance_force, fig=fig, real_time=True)
  
  animation = anim.FuncAnimation(fig, lambda x : step_sys_and_render(sys, render, disturbance_model), interval = render_timestep*1000, frames=int(10/render_timestep), repeat=False, blit=True)
  plt.show()
  
  # Finally
  del PendulumDisturbanceModel